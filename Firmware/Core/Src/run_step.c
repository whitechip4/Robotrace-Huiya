#include "run_step.h"

#include <math.h>
#include <string.h>

#include "fault_map.h"
#include "imu_body_frame.h"
#include "line_process.h"
#include "route_match.h"
#include "route_plan.h"

// M0 moves the Simulator's Step() here unchanged: every
// expression, its operand types and the call order are kept, so the host
// build reproduces the baseline bit for bit. Improvements wait for M1.

// 0.30 m back; 0.10 m was too tight.
const float kRunStepReverseBodyM = .30f;
const float kRunStepReverseWheelM = .30f;
// the course is straight for 100 mm after Start (rule 2-7) and
// the line sensor is 60 mm ahead, so a later fit takes in the next bend.
static const float kStartAlignmentLimitM = .06f;
#if HUIYA_SLOW_BEEP
enum { kSlowBeepRearmUs = 200000 };
#endif

static bool SecondKind(RunKind kind) { return kind != kRunPrimary; }
static bool PathKind(RunKind kind) {
  return kind == kRunPath || kind == kRunAdvanced;
}

static bool Initialized(const RunStep* s) {
  return s != NULL && s->initialized == kRunStepInitialized;
}

// one rule for every consumer of the optical pair. Every period's pair gets one verdict (RunPairVerdict):
// - accepted: new (a forward ID, wrap-safe, and a later capture time than
//   the last accepted pair), complete and 0 to max_age_us (2 ms) old. Only an
//   accepted pair reaches the consumers (tracking, steering, the line
//   features, the dedicated marker) and updates pair-owned state (the pair
//   distance).
// - repeat: the last accepted pair again within its age; the track is
//   stepped with the stored copy (never the input), nothing else.
// - refused (old, future, incomplete, not new) and disordered: no consumer
//   receives the pair. The last accepted outputs are kept, published as not
//   fresh and not continuous.
// - disordered (an older ID, a capture time not after the last accepted
//   pair, or its ID with another time) and an accepted pair more than
//   kLineMaxPairGapUs after the last one also discard the optical context
//   of every feature (DiscardLineContext): Marker resumes conservatively, the
//   crossing hold and the line features restart. Faults and event IDs stay.
// None of these stops the run by itself, nor does a pair LineTrack drops
// (saturated): its last outputs are carried. Only the line-loss time (500 ms, LineTrackConfig recovery_us)
// without an accepted pair while driving stops it, as a lost line does
// (kFaultLineSample, kRunStepNoPairDetail).
enum { kLinePairStaleUs = 500000 };
_Static_assert((int)kLineMaxPairGapUs > 2000 &&
                   (int)kLineMaxPairGapUs < (int)kLinePairStaleUs,
               "a long pair gap resumes the context before the pair-loss stop");

// The run's distance (counted, or the published fused one) at the accepted
// pair's capture time, in both modes never behind the previous pair's and
// never ahead of the run's distance now. Counted: the caller's pair-time
// distance. Fused: the published distance less the counted travel since the
// pair. A non-finite input is refused (the previous value, or the run's
// distance before the first pair).
static float PairDistance(RunStep* s, const RunStepInput* in, float encoder_m,
                          bool fusion) {
  const float value = fusion ? encoder_m - (float)(in->wheel_distance_m -
                                                   in->frame_wheel_distance_m)
                             : (float)in->frame_wheel_distance_m;
  if (!isfinite(value) || !isfinite(encoder_m)) {
    if (!s->pair_distance_seen) {
      s->pair_distance_m = isfinite(encoder_m) ? encoder_m : 0;
      s->pair_distance_seen = isfinite(encoder_m);
    }
    return s->pair_distance_m;
  }
  const float floor = s->pair_distance_seen ? s->pair_distance_m : value;
  s->pair_distance_m = fminf(encoder_m, fmaxf(floor, value));
  s->pair_distance_seen = true;
  return s->pair_distance_m;
}

static bool PairInAge(const RunStep* s, const LineFrame* f, uint64_t now_us) {
  return f->captured_us <= now_us &&
         now_us - f->captured_us <= s->config.line->max_age_us;
}
static bool PairComplete(const LineFrame* f) {
  return f->all_channels_complete && f->off_before_on &&
         f->off_mask == UINT16_MAX && f->on_mask == UINT16_MAX &&
         f->off_id == f->on_id;
}
static RunPairVerdict ClassifyPair(const RunStep* s, const RunStepInput* in) {
  const LineFrame* f = in->frame;
  if (f == NULL) {
    return kRunPairRefused;  // No pair held yet: a period without a pair.
  }
  const bool usable =
      in->frame_new && PairComplete(f) && PairInAge(s, f, in->now_us);
  if (!s->line_pair_seen) {
    return usable ? kRunPairAccepted : kRunPairRefused;
  }
  if (f->on_id == s->line_pair_id && f->captured_us == s->line_pair_us) {
    return PairComplete(f) && PairInAge(s, f, in->now_us) ? kRunPairRepeat
                                                          : kRunPairRefused;
  }
  if (s->line_pair_order_free) {
    return usable ? kRunPairAccepted : kRunPairRefused;
  }
  if (f->on_id == s->line_pair_id ||
      (uint32_t)(f->on_id - s->line_pair_id) > UINT32_MAX / 2u ||
      f->captured_us <= s->line_pair_us) {
    return kRunPairDisordered;
  }
  return usable ? kRunPairAccepted : kRunPairRefused;
}
// Forget the accepted-pair order and the pair distance: a new run or its
// calibration may restart the optical IDs and the distance reference. The
// next new pair may have any ID and time (the last accepted pair again is
// still a repeat); the tracker's own pair order is freed the same way, its
// line state stays.
static void ForgetPairs(RunStep* s) {
  s->line_pair_order_free = true;
  s->pair_distance_m = 0;
  s->pair_distance_seen = false;
  LineTrackRestartOrder(&s->line_steer.track);
}
// The optical context of every feature is unknown (see above).
static void DiscardLineContext(RunStep* s) {
  ++s->line_context_discards;
  if (s->config.course) {
    (void)RunMarkersDiscardObservation(&s->markers);
  }
  (void)LineMarkerDiscardObservation(&s->marker_features);
}
// The pair watch, every period: armed by the first enabled period of a run
// and by each accepted pair, latched until the next RunStepStart.
static void PairWatch(RunStep* s, uint64_t now_us, bool enabled) {
  if (!enabled) {
    s->line_watch_armed = false;
    return;
  }
  if (!s->line_watch_armed || s->line_pair_verdict == kRunPairAccepted) {
    s->line_watch_armed = true;
    s->line_watch_us = now_us;
  }
  if (now_us - s->line_watch_us >= kLinePairStaleUs) {
    s->line_pairs_lost = true;
  }
}

// Structure: what every part needs to be set up. The steering request is
// free for every kind, as the Simulator's `mode` always was.
static bool ConfigValid(const RunStepConfig* c) {
  if (c == NULL || (unsigned)c->kind >= (unsigned)kRunKindCount ||
      (unsigned)c->speed_source >= (unsigned)kRunSpeedSourceCount ||
      c->line_fallback >= (uint8_t)kRunLineFallbackCount || c->line == NULL ||
      !isfinite(c->wheel_radius_m) || c->wheel_radius_m <= 0) {
    return false;
  }
  if (!c->course) {
    return c->kind == kRunPrimary;
  }
  if (SecondKind(c->kind) &&
      (c->plan == NULL || c->record == NULL ||
       ((c->plan_query_index == NULL) != (c->plan_query_blocks == 0)))) {
    return false;
  }
  const RunStepSecondSetup* prepared = c->second_setup;
  if (prepared != NULL &&
      (!SecondKind(c->kind) || prepared->kind != c->kind ||
       !prepared->matching.ready || prepared->matching.plan != c->plan ||
       !c->plan->ready || prepared->matching.match.route != c->record ||
       prepared->matching.match.exclusions != c->exclusions ||
       (PathKind(c->kind) && prepared->follower.path != c->path))) {
    return false;
  }
  if (PathKind(c->kind) &&
      (c->path == NULL || !RouteFollowCorrectionConfigValid(&c->correction))) {
    return false;
  }
  if (c->cross_pose > 2) {
    return false;
  }
  return c->kind != kRunAdvanced || c->guard_plan != NULL;
}

// Every set-up call of a part is collected here: one refusal fails the
// set-up. Tests/test_run_step_setup.py lists the set-up calls of RunStepInit,
// RunStepStart and RunStepResetControllers and fails on an ignored result.
static void Need(bool* ok, bool result) { *ok = *ok && result; }

// false: the profile limits were refused (the profile stays uninitialised;
// at run time its output is then invalid and Velocity refuses the command).
static bool InitProfile(RunStep* s, const SpeedProfileConfig* profile,
                        float initial_speed) {
  s->profile = (SpeedProfile){0};
  const bool ok = SpeedProfileInit(&s->profile, profile, initial_speed);
  s->profiled = (SpeedProfileOutput){0};
  return ok;
}

// The exact speed source and estimator settings InitSpeedSelection gives,
// shared with Init's check.
static void SpeedSelectionConfig(const RunStep* s, SpeedSourceConfig* source,
                                 SpeedEstimateConfig* estimate) {
  const RunSpeedSource fusion = s->config.speed_source;
  *source = SpeedSourceDefaultConfig();
  source->mode = fusion != kRunSpeedWheel ? kSpeedSourceFused : kSpeedSourceRaw;
  source->use_encoder_distance = fusion != kRunSpeedWheel;
  source->max_age_us = s->config.velocity.max_sample_age_us;
  source->max_step_us = s->config.velocity.max_step_us;
  *estimate = SpeedEstimateDefaultConfig();
  estimate->mode =
      fusion == kRunSpeedFixed ? kSpeedEstimateFixed : kSpeedEstimateKalman;
}

// false: the speed source or the estimator refused its settings. At run
// time speed_source_ready keeps the source's own result, as before.
static bool InitSpeedSelection(RunStep* s, uint32_t timestamp_us,
                               double distance_m) {
  SpeedSourceConfig source;
  SpeedEstimateConfig estimate;
  SpeedSelectionConfig(s, &source, &estimate);
  s->speed_source_ready =
      SpeedSourceInit(&s->speed_source, &source, timestamp_us, 0, distance_m);
  s->speed_source_started_us = timestamp_us;
  const bool estimator =
      SpeedEstimateInit(&s->speed_estimator, &estimate, timestamp_us, 0);
  s->speed_estimated = (SpeedEstimateOutput){0};
  s->speed_selected = (SpeedSourceOutput){.distance_m = distance_m};
  return s->speed_source_ready && estimator;
}

// Init's check of the speed selection a course run starts only after its
// stationary calibration: the real inits, with the exact settings, on
// temporary state, so nothing of the run's own state changes. The run-time
// arguments (a timestamp, zero speed, the finite published distance) are
// accepted for any value, so these settings decide the later result.
static bool SpeedSelectionAccepted(const RunStep* s) {
  SpeedSourceConfig source;
  SpeedEstimateConfig estimate;
  SpeedSelectionConfig(s, &source, &estimate);
  SpeedSource source_check;
  SpeedEstimate estimate_check;
  const bool source_ok = SpeedSourceInit(&source_check, &source, 0, 0, 0);
  const bool estimate_ok = SpeedEstimateInit(&estimate_check, &estimate, 0, 0);
  return source_ok && estimate_ok;
}

// The second run's object identification: the
// dedicated sensors' events only. Reset on every new secondary run, before
// SecondRunInit.
static void MarkerIdentityInit(RunStep* s) { MarkerObjectInit(&s->objects); }

// Returns true only for the first delivery of one physical object.
static bool DedicatedIdentify(RunStep* s, RouteEventKind kind, float station_m,
                              uint64_t detected_us, uint32_t* object_id) {
  *object_id = 0;
  MarkerObjectIdentity identity;
  if (!MarkerObjectIdentify(&s->objects, kind, station_m, detected_us,
                            &identity)) {
    return false;
  }
  *object_id = identity.object_id;
  return identity.emit_once;
}

static bool InitMatching(const RunStepConfig* c, const MarkerConfig* marker,
                         SecondRun* matching) {
  // can keep a Start candidate open when a second ON span
  // follows the right response before the OFF clearance expires. Include
  // that gap, ON span and the final OFF clearance in the preview.
  float start_confirmation_m = 0;
  if (c->kind != kRunAdvanced) {
    start_confirmation_m = 1.5f * marker->max_width_m + 2 * marker->clear_m -
                           marker->sensor_forward_m;
  }
  return SecondRunInit(matching, c->plan, c->record,
                       c->plan->geometric ? &kRouteMatchGeometricConfig
                                          : &kRouteMatchDefaultConfig,
                       start_confirmation_m);
}

static bool PrepareMatchingData(const RunStepConfig* c, SecondRun* matching) {
  if (c->plan->geometric &&
      !RouteMatchUseSourceMap(&matching->match, c->plan->points,
                              c->plan->count)) {
    return false;
  }
  // A legacy record lacking complete exclusions keeps correction protected.
  (void)RouteMatchUseExclusions(&matching->match, c->exclusions);
  if (c->plan_query_index == NULL) {
    return c->plan->query_block_min != NULL &&
           c->plan->query_block_count ==
               (c->plan->count + kRoutePlanQueryBlockPoints - 1U) /
                   kRoutePlanQueryBlockPoints;
  }
  return RoutePlanPrepareQueryIndex(c->plan, c->plan_query_index,
                                    c->plan_query_blocks);
}

static const uint32_t* CornerGeometry(const RunStepConfig* c) {
  static const uint32_t kNoCorner[kRouteCornerWords];
  return c->kind != kRunAdvanced ? NULL
         : c->corner_use != NULL ? c->corner_use
                                 : kNoCorner;
}

bool RunStepPrepareSecond(const RunStepConfig* c, RunStepSecondSetup* setup,
                          const RouteCornerConfig* corner_config) {
  if (setup == NULL) {
    return false;
  }
  *setup = (RunStepSecondSetup){0};
  if (c == NULL || !SecondKind(c->kind) ||
      (unsigned)c->kind >= (unsigned)kRunKindCount || c->plan == NULL) {
    return false;
  }
  // The crossing index and the chosen markers are built here, in the
  // background, for N, C and X alike: the start only copies them and never reads the record
  // events. A start without marker anchors clears them again.
  if (!InitMatching(c, &kRunMarkerConfig, &setup->matching) ||
      !RouteMatchUseCrossOnly(&setup->matching.match) ||
      !RouteMatchSelectAnchors(&setup->matching.match,
                               HUIYA_ROUTE_ANCHOR_ERROR_M) ||
      !PrepareMatchingData(c, &setup->matching)) {
    setup->matching.ready = false;
    return false;
  }
  if (PathKind(c->kind) &&
      (!RouteFollowInit(&setup->follower, c->path) ||
       (c->plan->geometric &&
        !RouteFollowAttachPlan(&setup->follower, c->plan)))) {
    setup->matching.ready = false;
    return false;
  }
  RouteMatchPrepareCorners(
      &setup->matching.match,
      corner_config != NULL ? corner_config : &kRouteCornerConfig,
      CornerGeometry(c), &setup->corners);
  setup->kind = c->kind;
  return true;
}

static bool PrepareMatching(RunStep* s) {
  const RunStepConfig* c = &s->config;
  MarkerIdentityInit(s);
  SecondRun* matching = &s->second_run;
  if (c->second_setup != NULL) {
    *matching = c->second_setup->matching;
  } else if (!InitMatching(c, &s->markers.marker.config, matching)) {
    return false;
  }
  // the switch takes the cross-only matching (Goal
  // on the Start reference) to the coordinate run too and lets Corner in.
  // the basic run takes it as C does.
  const bool anchor = SecondKind(c->kind) && c->marker_anchor;
  const bool cross_only =
      anchor || (c->kind == kRunAdvanced && c->cross_correction);
  matching->advanced_goal_start_fallback = c->kind == kRunAdvanced;
  matching->speed_window_reduction_pct = c->speed_window_reduction_pct <= 100U
                                             ? c->speed_window_reduction_pct
                                             : 100U;
  if (!SecondRunSetMarkerCorrectionEnabled(
          matching, c->marker_correction || cross_only) ||
      !SecondRunSetSpeedMargin(matching, c->speed_margin_per_m) ||
      !SecondRunSetSlowSpeed(matching, c->second_slow_m_s) ||
      (cross_only && c->second_setup == NULL &&
       !RouteMatchUseCrossOnly(&matching->match)) ||
      (cross_only &&
       !RouteMatchSetCrossTotalLimit(&matching->match, c->cross_total_m))) {
    return false;
  }
  matching->match.cross_only = cross_only;
  matching->match.basic_run = c->kind == kRunBasic;
  matching->match.wide_cross_only =
      c->kind == kRunAdvanced && c->cross_correction && !anchor;
  if (c->second_setup == NULL) {
    if (!PrepareMatchingData(c, matching)) {
      return false;
    }
  }
  if (anchor) {
    // An advanced run without the plan's choice corrects at crossings only.
    const uint32_t* use = CornerGeometry(c);
    if (c->second_setup == NULL) {
      // Without a prepared setup (host tests): the same choice, made here.
      RouteCornerSelection corners;
      if (!RouteMatchSelectAnchors(&matching->match,
                                   HUIYA_ROUTE_ANCHOR_ERROR_M)) {
        return false;
      }
      RouteMatchPrepareCorners(&matching->match, &kRouteCornerConfig, use,
                               &corners);
    }
    if (!RouteMatchUseMarkerAnchors(&matching->match, use) ||
        (c->kind != kRunAdvanced && c->line_anchor &&
         !RouteMatchUseLineAnchors(&matching->match))) {
      return false;
    }
  }
  if (!cross_only && c->second_setup != NULL) {
    memset(matching->match.cross_index, 0, sizeof matching->match.cross_index);
  }
  if (!anchor) {
    memset(matching->match.anchor_use, 0, sizeof matching->match.anchor_use);
    matching->match.anchor_error_m = 0;
    matching->match.anchor_log = (RouteMatchAnchorLog){0};
  }
  if (c->kind == kRunAdvanced && c->cross_log != NULL) {
    matching->cross_log = c->cross_log;
  }
  s->cross_pose = (RunCrossPose){0};
  s->cross_pose_m = 0;
  s->route_side = (RunRouteSide){0};
  if (c->pose_track != NULL) {
    c->pose_track->next = c->pose_track->count = 0;
#if HUIYA_POSE_TRACE
    c->pose_track->trace_total = 0;
#endif
    matching->pending_next = &c->pose_track->pending_next;
  }
  return true;
}
// A plan that cannot be matched or followed is not ready: it is marked at
// once, so the later parts of the same set-up see it, as before M0.
static bool InitSecondMatching(RunStep* s) {
  s->matching_ready = PrepareMatching(s);
  if (s->matching_ready) {
    return true;
  }
  s->config.plan->ready = false;
  return false;
}

static bool InitRecordOdometry(RunStep* s) {
  const OdometryConfig estimator = {
      .gyro_bias_rad_s = 0, .max_step_us = 2000, .max_sample_age_us = 2000};
  s->record_generation = 0;
  return OdometryInit(&s->record_odometry, &estimator);
}

// The controllers and the line tracking. false: a part refused its settings.
static bool ResetParts(RunStep* s, const SpeedProfileConfig* profile) {
  bool ok = true;
  // only a course run waits for its first line.
  LineSteerConfig steer = s->config.steer;
  steer.track.wait_first_line = s->config.course;
  if (s->config.kind == kRunPath || s->config.kind == kRunAdvanced) {
    // a coordinate run steers by the line alone only
    // for a moment (a lost projection, Start, Goal). The path asks for speed
    // times curvature, so the line must too, or the command steps.
    steer.follow.lookahead_speed_m_s = 0;
  }
  Need(&ok, LineSteerInit(&s->line_steer, &steer));
  Need(&ok, VelocityInit(&s->controller, &s->config.velocity));
  s->output = (VelocityOutput){0};
  s->mixed = (YawReferenceOutput){0};
  Need(&ok, InitProfile(s, profile, 0));
  s->seed_profile = true;
  s->second_brake_seeded = false;
  s->line_steering = (LineFollowOutput){0};
  s->line_tracked = (LineTrackOutput){0};
  Need(&ok, LineMarkerInit(&s->marker_features, s->config.line));
  s->marker_feature_output = (LineMarkerOutput){0};
  ForgetPairs(s);
  return ok;
}

// The step is no longer set up: every period gives a zero command.
static void Unpublish(RunStep* s) {
  s->initialized = 0;
  s->startable = false;
}

bool RunStepResetControllers(RunStep* s, const SpeedProfileConfig* profile) {
  if (!Initialized(s) || profile == NULL) {
    return false;
  }
  if (!ResetParts(s, profile)) {
    Unpublish(s);
    return false;
  }
  return true;
}

bool RunStepInit(RunStep* s, const RunStepConfig* config,
                 const SpeedProfileConfig* profile) {
  if (s == NULL) {
    return false;
  }
  // M0 keeps the last path follower's offsets visible after a set-up of
  // another kind, as the Simulator always did (bit identity, display only);
  // a full per-run reset is M1 (spec 8). Everything else starts from zero.
  const RouteFollower follower = s->route_follower;
  const uint32_t record_run = s->record_run;  // Unique across set-ups.
  memset(s, 0, sizeof(*s));
  s->record_run = record_run;
  if (!ConfigValid(config) || profile == NULL) {
    return false;
  }
  s->route_follower = follower;
  s->config = *config;
  const RunStepConfig* c = &s->config;
  if (c->second_distance_trim_permille != 0.0f) {
    s->second_distance_scale =
        1.0f / (1.0f + c->second_distance_trim_permille * .001f);
  }
  const bool course = c->course;
  // 1. The parts, each from its own settings. One refusal leaves the step
  // uninitialised (zero commands, a fault each period) before the plan or
  // the record is touched.
  bool ok = true;
  SpeedEstimateConfig estimate = SpeedEstimateDefaultConfig();
  estimate.mode = c->speed_source == kRunSpeedFixed ? kSpeedEstimateFixed
                                                    : kSpeedEstimateKalman;
  Need(&ok, SpeedEstimateInit(&s->speed_estimator, &estimate, 0, 0));
  // The speed selection of every kind: a course run starts it only after
  // its calibration (RunStepStep), so its settings are checked here.
  Need(&ok, SpeedSelectionAccepted(s));
  if (!course) {
    Need(&ok, InitSpeedSelection(s, 0, 0));
  }
  AccelForwardConfig accel_config = AccelForwardDefaultConfig();
  if (c->speed_jerk_max_m_s3 != 0.f) {
    accel_config.max_jerk_m_s3 = c->speed_jerk_max_m_s3;
  }
  const float gravity[3] = {0, 0, 9.80665f};
  Need(&ok,
       AccelForwardCalibrate(&s->accel_forward, &accel_config, 0, gravity));
  // The coordinate pose holds over one late, stale or invalid sample and
  // continues; the record's keeps its latch.
  const OdometryConfig pose_config = {.gyro_bias_rad_s = 0,
                                      .max_step_us = 2000,
                                      .max_sample_age_us = 2000,
                                      .skip_bad_samples = true};
  Need(&ok, OdometryInit(&s->path_odometry, &pose_config));
  s->path_generation = 0;
  Need(&ok, InitRecordOdometry(s));
  if (course) {
    Need(&ok, RunMarkersInit(&s->markers) &&
                  MarkerSetMirror(&s->markers.marker, c->marker_mirror) &&
                  MarkerSetMissing(&s->markers.marker, c->marker_missing));
    if (SecondKind(c->kind)) {
      MarkerIdentityInit(s);
    }
  }
  Need(&ok, ResetParts(s, profile));
  if (!ok) {
    Unpublish(s);
    return false;
  }
  s->initialized = kRunStepInitialized;
  // 2. The plans. M0 exception: a plan that cannot be prepared leaves the
  // step set up but not startable (the stopped step still tracks the line).
  if (c->kind == kRunAdvanced && !RouteGuardInit(&s->route_guard, c->guard_plan,
                                                 &kRouteGuardDefaultConfig)) {
    return false;  // The guard plan is not ready; nothing else is touched.
  }
  bool plan_ok = true;
  if (PathKind(c->kind)) {
    if (c->second_setup != NULL) {
      s->route_follower = c->second_setup->follower;
    }
    if ((c->second_setup == NULL &&
         !RouteFollowInit(&s->route_follower, c->path)) ||
        !RouteFollowConfigureCorrections(&s->route_follower, &c->correction) ||
        (c->second_setup == NULL && c->plan->geometric &&
         !RouteFollowAttachPlan(&s->route_follower, c->plan)) ||
        !RouteStartInit(&s->route_start, c->path)) {
      c->plan->ready = false;
      plan_ok = false;
    }
    if (c->path_curvature_limit_per_m != 0.0f) {
      s->route_follower.curvature_limit_per_m = c->path_curvature_limit_per_m;
    }
  }
  if (course && SecondKind(c->kind) && !InitSecondMatching(s)) {
    plan_ok = false;
  }
  s->startable = plan_ok;
  return plan_ok;
}

RunStepStartResult RunStepStart(RunStep* s) {
  if (!Initialized(s)) {
    return kRunStepNotInitialized;
  }
  if (!s->startable) {
    return kRunStepPlanRefused;
  }
  const RunStepConfig* c = &s->config;
  const bool course = c->course;
  // The matching first: a refusal leaves everything else as it was, and the
  // plan's ready flag to its owner. The refused second run does not drive
  // until a start succeeds.
  if (course && SecondKind(c->kind)) {
    s->matching_ready = PrepareMatching(s);
    if (!s->matching_ready) {
      return kRunStepMatchingRefused;
    }
  }
  // Fixed settings, checked at Init: a refusal here means the step is
  // broken, so it stops being set up.: the marker judging starts
  // fresh with each run and does not depend on the optical context.
  if (course && (!RunMarkersInit(&s->markers) ||
                 !MarkerSetMirror(&s->markers.marker, c->marker_mirror) ||
                 !MarkerSetMissing(&s->markers.marker, c->marker_missing) ||
                 (!SecondKind(c->kind) && !InitRecordOdometry(s)))) {
    Unpublish(s);
    return kRunStepNotInitialized;
  }
  if (course && c->kind == kRunPrimary) {
    s->markers.gate.goal_skip_remaining = c->first_goal_skip;
  }
  s->markers.marker.cross_fit_relaxed = c->cross_fit_relaxed;
  if (course && SecondKind(c->kind)) {
    s->markers.gate.brake_now = c->goal_brake_now;
  }
  if (c->kind == kRunAdvanced) {
    // the normal Goal uses RunStop's first-stillness contract. The
    // RouteGuard abnormal stop and the existing deceleration stay separate.
    s->markers.gate.hold_from_first_still = true;
    s->markers.gate.config.stopped_speed_m_s = kRunStopStillWheelMS;
    s->markers.gate.config.stopped_yaw_rad_s = kRunStopStillYawRadS;
    s->markers.gate.config.hold_us = kRunStopFaultHoldUs;
  }
  s->seed_profile = true;
  s->second_brake_seeded = false;
  s->second_goal_seen = false;
  s->start_align_missed = false; // a new run's own.
  s->slowdown_notified = false;
  s->slowdown_clearing = false;
  s->goal_brake_min_decel_m_s2 = 0;
  s->steering_record = (RunSteeringRecord){0};
  memset(s->slow_hold, 0, sizeof(s->slow_hold));
  ++s->record_run;
  s->record_sequence = 0;
  s->record_lost = false;
  // The pair watch belongs to the run, and the run may
  // restart the optical IDs.
  s->line_watch_armed = false;
  s->line_pairs_lost = false;
  ForgetPairs(s);
  // The run's stop reasons, its reverse watch and its pair counts.
  s->stop_reasons = s->new_stop_reasons = 0;
  s->braking = false;
  s->goal_brake_line_lost = false;
  s->goal_brake_line_active = false;
  s->goal_yaw_source = kRunYawSourceNone;
  s->goal_yaw_known = false;
  s->goal_yaw_blending = false;
  s->goal_yaw_rad_s = 0;
  s->line_loss_stop = false; // the deadline's latch is the run's.
  s->line_wait_armed = false; // so is the wait for the first line.
  s->line_fallback_active = false; // the switch to the line is the run's.
  s->line_fallback_path_seen = false;
  s->line_fallback_running = false;
  s->line_fallback_since_us = 0;
  s->line_fallback_usable = 0;
  s->line_fallback_masked = false;
  s->line_fallback_changed = false;
  s->fallback_yaw_known = false;
  s->fallback_yaw_blending = false;
  s->fallback_path_steering = false;
  s->fallback_path_steered = false;
  s->fallback_yaw_rad_s = 0;
  s->reverse_armed = false;
  s->pair_repeats = s->pair_skips = 0;
  // the last run's along-path move and queued amount do
  // not carry into this run (PrepareMatching resets the counts).
  if (PathKind(c->kind)) {
    RouteFollowClearAlong(&s->route_follower);
  }
  s->route_side = (RunRouteSide){0};
  s->follow_window = (RunFollowWindow){0}; //.
  if (!course) {
    return kRunStepStarted;
  }
  // A new run must finish its stationary calibration before the run-scoped
  // speed source starts again; carry the selected distance, not the raw or
  // fused absolute integrals.
  s->speed_source_ready = false;
  s->speed_selected =
      (SpeedSourceOutput){.distance_m = s->published_distance_m};
  return kRunStepStarted;
}

RunRecordEnd RunStepRecordEnd(const RunStep* s) {
  if (s == NULL) {
    return (RunRecordEnd){.lost = true};
  }
  return (RunRecordEnd){.run = s->record_run,
                        .produced = s->record_sequence,
                        .lost = s->record_lost};
}

void RunStepDisable(RunStep* s, uint64_t now_us) {
  if (!Initialized(s)) {
    return;
  }
  const VelocityInput off = {0};
  (void)VelocityStep(&s->controller, &off, now_us, &s->output);
  const YawReferenceInput off_ref = {0};
  (void)YawReferenceStep(&s->line_steer.reference, &off_ref, .001f, &s->mixed);
  s->profiled = (SpeedProfileOutput){0};
}

bool RunStepCalibrateGravity(RunStep* s, uint32_t timestamp_us,
                             const float gravity_m_s2[3]) {
  if (!Initialized(s) || gravity_m_s2 == NULL) {
    return false;
  }
  return AccelForwardCalibrate(&s->accel_forward, &s->accel_forward.config,
                               timestamp_us, gravity_m_s2);
}

void RunStepRaiseFault(RunStep* s, uint16_t code, uint16_t detail,
                       uint64_t now_us) {
  if (s != NULL) {
    FaultRaise(&s->fault, code, detail, now_us);
  }
}

// The crossing hold's stage for LineTrack, from the hold established by
// preceding pairs. X (kRunAdvanced) drives off the line and does not stop on
// a track loss alone, so it keeps the stripe stage for the whole hold.
static LineTrackCrossing CrossingStage(const RunStep* s) {
  if (!s->markers.crossing.active) {
    return kTrackCrossNone;
  }
  return s->config.kind != kRunAdvanced &&
                 LineCrossPastStripe(&s->markers.crossing)
             ? kTrackCrossPastStripe
             : kTrackCrossStripe;
}

// Step 3: LineTrack and LineMarker on this period's pair, by its verdict.
// Only an accepted pair is tracked and
// classified; a repeat is tracked again from the stored copy with this
// period's travel; no other period gives any consumer the input pair, and
// its line features are the last accepted ones, not fresh.
static void SampleLine(RunStep* s, const RunStepInput* in) {
  const RunStepConfig* c = &s->config;
  const uint64_t now_us = in->now_us;
  const double radius = c->wheel_radius_m;
  // Single precision for the division (M1): rounds by 6e-8 of the gap.
  const float elapsed =
      (float)(now_us - s->line_steer.track.last_now_us) / 1000000;
  const float distance =
      (float)(fabs((in->left_rad_s * radius + in->right_rad_s * radius) * .5) *
              (double)elapsed);
  s->line_pair_verdict = ClassifyPair(s, in);
  s->line_pair_accepted = s->line_pair_verdict == kRunPairAccepted;
  if (!s->line_pair_accepted) {
    if (s->line_pair_verdict == kRunPairDisordered) {
      DiscardLineContext(s);
    } else if (s->line_pair_verdict == kRunPairRepeat) {
      (void)LineSteerTrack(&s->line_steer, &s->line_pair_frame, now_us,
                           distance, CrossingStage(s));
      s->line_tracked = s->line_steer.tracked;
      s->line_observation = s->line_tracked.observation;
    }
    s->marker_feature_output.fresh = false;
    s->marker_feature_output.continuous = false;
    return;
  }
  // A long gap since the last accepted pair: its context is unknown too (as
  // is an earlier time, possible only after ForgetPairs), and so is the
  // first pair ever accepted after the run already drove without one.
  if ((s->line_pair_seen &&
       (in->frame->captured_us <= s->line_pair_us ||
        in->frame->captured_us - s->line_pair_us > kLineMaxPairGapUs)) ||
      (!s->line_pair_seen && s->line_watch_armed)) {
    DiscardLineContext(s);
  }
  s->line_pair_seen = true;
  s->line_pair_order_free = false;
  s->line_pair_id = in->frame->on_id;
  s->line_pair_us = in->frame->captured_us;
  s->line_pair_frame = *in->frame;
  const uint32_t dropped = s->line_steer.track.dropped_frames;
  // RunMarkersStep uses this pair's tracking result to release the hold.
  // Pass the hold already established by preceding pairs.
  (void)LineSteerTrack(&s->line_steer, in->frame, now_us, distance,
                       CrossingStage(s));
  s->line_tracked = s->line_steer.tracked;
  s->line_observation = s->line_tracked.observation;
  if (s->line_steer.track.dropped_frames != dropped) {
    // The optical pair was received, but steering did not accept a sample.
    s->line_pair_accepted = false;
    if (!s->line_tracked.held_uncertain) {
      s->marker_feature_output.fresh = false;
      s->marker_feature_output.continuous = false;
      return;
    }
  }
  // Expose whole unmasked groups, but do not invent a map-predicted main mask
  // or marker shape from a single line centroid. Unknown never drives matching.
  const LineMarkerReference features = {
      .selected_main_mask = s->line_tracked.selected_mask,
      .expected_valid = false};
  (void)LineMarkerStep(&s->marker_features, in->frame, &features, now_us,
                       &s->marker_feature_output);
  if (!s->line_pair_accepted) {
    return;
  }
  if (c->kind == kRunAdvanced && s->route_start.aligned &&
      s->path_output.valid && !s->guard_output.stop &&
      !s->markers.crossing.active && s->line_tracked.recovering &&
      !s->line_observation.valid) {
    LineObservation raw;
    RouteFollowInput previous_pose = s->route_pose;
    previous_pose.progress_m = s->path_output.progress_m;
    float expected_y;
    // Only a clean measured group matched to the local original line may
    // reopen the primary tracker's old mask. It remains unconfirmed until
    // subsequent fresh frames pass normal tracking and guard confirmation.
    const float match_limit =
        fminf(.02f, .005f + s->guard_output.uncertainty_m);
    if (LineProcess(c->line, in->frame, now_us, &raw) &&
        RouteFollowPredictLine(&s->route_follower, &previous_pose, raw.x_m,
                               now_us, &expected_y)) {
      (void)LineTrackReanchor(&s->line_steer.track, in->frame, now_us,
                              expected_y, match_limit);
    }
  }
}

void RunStepPrimeLine(RunStep* s, const RunStepInput* in) {
  if (Initialized(s) && in != NULL && in->frame != NULL) {
    SampleLine(s, in);
  }
}

static float SecondDistance(const RunStep* s, float distance_m) {
  return s->second_distance_scale == 0.0f
             ? distance_m
             : distance_m * s->second_distance_scale;
}

typedef struct {
  const RunStep* step;
  float second_m;
  uint64_t now_us;
} SecondGoalContext;

static bool CheckSecondGoal(const void* context, MarkerGoalPoints points,
                            float position_m) {
  const SecondGoalContext* goal = context;
  const SecondRun* run = &goal->step->second_run;
  if (points == kMarkerGoalSplit) {
    // an X that missed the Start alignment follows the line
    // like N and C, so the split candidate stays a Cross there too.
    return !goal->step->start_align_missed &&
           SecondRunAcceptSplitGoal(run, goal->second_m,
                                    SecondDistance(goal->step, position_m),
                                    goal->now_us);
  }
  if (points == kMarkerGoalLone || points == kMarkerGoalLoneLong) {
    return SecondRunAcceptLoneGoal(run, goal->second_m,
                                   SecondDistance(goal->step, position_m),
                                   goal->now_us, points == kMarkerGoalLone);
  }
  return SecondRunAcceptGoal(run, goal->second_m, goal->now_us,
                             points == kMarkerGoalBothPoints);
}

static bool AdvancedGuardExpected(const RunStep* s) {
  return s->config.kind == kRunAdvanced && s->route_start.aligned &&
         s->second_run.match.anchored && s->markers.gate.phase == kGateRunning;
}

// on a coordinate run, drive on
// the line instead of the path when the line nears or leaves the sensor
// edge, or when the path output is lost while the line is still usable. The
// switch hides the path output, so the existing "path invalid" line
// following runs (its speed is the recovering 0.5 m/s cap). No new stop:
// with no line either, the existing line-loss deadline still applies.
// the line is measured this period only with an
// observation of its own; a held one (a saturated search) or a dropped
// pair carries the last position, and the path keeps steering then.
// so does a period whose pair SampleLine did not
// track (missing, incomplete, too old, out of order): its line state is the
// last period's. The last accepted pair again (a repeat, tracked again from
// its copy) is still measured, so the usual repeats do not flip the source.
static bool LinePairCurrent(const RunStep* s) {
  return s->line_pair_verdict == kRunPairAccepted ||
         s->line_pair_verdict == kRunPairRepeat;
}
static bool LineMeasured(const RunStep* s) {
  const LineTrackStatus status = s->line_tracked.status;
  return LinePairCurrent(s) && s->line_observation.valid &&
         !s->line_tracked.recovering && !s->line_tracked.held_uncertain &&
         status != kTrackBadFrame && status != kTrackExpired;
}

static void LineFallbackStep(RunStep* s, float encoder_m, uint64_t now_us) {
  const RunStepConfig* c = &s->config;
  if (c->kind != kRunPath || c->line_fallback == kRunLineFallbackOff) {
    return;
  }
  const bool available = s->path_output.valid;
  const bool running = s->route_start.aligned && s->second_run.match.anchored &&
                       s->markers.gate.phase == kGateRunning &&
                       !s->markers.gate.stop_requested;
  if (running && !s->line_fallback_running) {
    s->line_fallback_running = true;
    s->line_fallback_since_us = now_us;
  }
  const LineTrackStatus status = s->line_tracked.status;
  const bool crossing = s->markers.crossing.active;
  if (s->line_fallback_active) {
    // a projection that alternates valid/invalid must not flip the
    // steering source every period; return after a run of usable periods.
    // the 50 usable periods are consecutive; a period whose pair was
    // not tracked does not count and restarts them.
    const bool usable =
        available && status == kTrackFollowing && LineMeasured(s) && !crossing;
    s->line_fallback_usable = !usable ? 0U
                              : s->line_fallback_usable < UINT16_MAX
                                  ? (uint16_t)(s->line_fallback_usable + 1U)
                                  : UINT16_MAX;
    if (c->line_fallback == kRunLineFallbackResume &&
        s->line_fallback_usable >= RUN_LINE_FALLBACK_RESUME_PERIODS) {
      s->line_fallback_active = false;
    }
  } else if (running && !crossing) {
    const bool edge = status == kTrackEdgeLeft || status == kTrackEdgeRight;
    const bool lost = status == kTrackLostLeft || status == kTrackLostRight;
    RunFallbackReason reason = kRunFallbackNone;
    if (available && edge) {
      reason = kRunFallbackEdge;
    } else if (available && lost) {
      reason = kRunFallbackLost;
    } else if (!available && s->line_fallback_path_seen && LineMeasured(s)) {
      // an observed line, not the tracker's estimate while it is lost.
      reason = kRunFallbackPath;
    }
    if (reason != kRunFallbackNone) {
      RunSteeringRecord* r = &s->steering_record;
      s->line_fallback_active = true;
      s->line_fallback_usable = 0;
      if (r->fallbacks++ == 0U) {
        r->fallback_reason = (uint32_t)reason;
        r->fallback_distance_m = encoder_m;
        r->fallback_after_start_us =
            (uint32_t)(now_us - s->line_fallback_since_us);
      }
    }
  }
  if (running && available) {
    s->line_fallback_path_seen = true;
  }
  // the switch hides the path only while the line is observed. With the
  // line out of view the tracker holds an edge estimate, and turning on it
  // looped the robot back onto the line in reverse (dense_crossings -10 per
  // mille); the path keeps steering then, as with the value 0.
  const bool masked =
      s->line_fallback_active && (!available || LineMeasured(s));
  s->line_fallback_changed = masked != s->line_fallback_masked;
  s->line_fallback_masked = masked;
  if (masked) {
    // the switch is the reason only for a
    // period whose path output it hid; an already invalid one keeps its own.
    if (available) {
      s->path_fail = (uint8_t)kRouteFollowFailLineFallback;
    }
    s->path_output.valid = false;
  }
}

// a coordinate run's periods after the
// Start alignment, with a valid path output or by the reason it had none,
// and those with the line recovering.
static void RecordPathValidity(RunStep* s) {
  if (s->config.kind != kRunPath || !s->route_start.aligned) {
    return;
  }
  RunSteeringRecord* r = &s->steering_record;
  const unsigned fail = (unsigned)s->path_fail;
  const unsigned why = s->path_output.valid ? 0U
                       : fail != 0U && fail < (unsigned)kRouteFollowFailCount
                           ? fail
                           : (unsigned)kRouteFollowFailInput;
  ++r->path_periods[why];
  r->line_recovering_periods += s->line_tracked.recovering ? 1U : 0U;
}

// the pose correction at markers and crossings (C and X).
// The marker strip is square to the line. At position_m, the wheel distance
// with the axle beside the marker, the axle is at the recorded station plus
// side * sin(heading to the line) along the line: side is the sensors' mean
// distance left of the centre line (60 and 78 mm; right of it with
// marker.mirror), 0 for a crossing.
static const float kCornerSensorSideM = .069f;
static const float kPoseTrackStepM = .035f;
static float MarkerSideM(const RunStep* s, RouteEventKind kind) {
  return kind != kRouteCorner      ? 0
         : s->config.marker_mirror ? -kCornerSensorSideM
                                   : kCornerSensorSideM;
}

static RunPoseSample PoseNow(const RunStep* s, float distance_m) {
  const RouteFollowInput* p = &s->route_pose;
  const RouteFollower* f = &s->route_follower;
  return (RunPoseSample){.distance_m = distance_m,
                         .x_m = p->x_m,
                         .y_m = p->y_m,
                         .heading_rad = p->heading_rad,
                         .optical_x_m = f->offset_x_m - f->along_x_m,
                         .optical_y_m = f->offset_y_m - f->along_y_m};
}
static const RunPoseSample* PoseBack(const RunPoseTrack* t, size_t back) {
  return &t->samples[(t->next + 2U * kRunPoseHistory - 1U - back) %
                     kRunPoseHistory];
}
static void RememberPose(RunPoseTrack* t, const RunPoseSample* now) {
  if (t->count != 0 &&
      now->distance_m < PoseBack(t, 0)->distance_m + kPoseTrackStepM) {
    return;
  }
  t->samples[t->next] = *now;
  t->next = (uint8_t)((t->next + 1U) % kRunPoseHistory);
  if (t->count < kRunPoseHistory) {
    ++t->count;
  }
}
// The pose at a wheel distance, between the two samples around it (now is the
// newest).
static bool PoseAt(const RunPoseTrack* t, const RunPoseSample* now,
                   float distance_m, RunPoseSample* pose) {
  const RunPoseSample* right = now;
  for (size_t i = 0; i < t->count; ++i) {
    const RunPoseSample* left = PoseBack(t, i);
    if (left->distance_m <= distance_m) {
      const float span = right->distance_m - left->distance_m;
      const float part =
          span > 0 ? fminf(1, (distance_m - left->distance_m) / span) : 0;
      *pose = (RunPoseSample){
          .distance_m = distance_m,
          .x_m = left->x_m + part * (right->x_m - left->x_m),
          .y_m = left->y_m + part * (right->y_m - left->y_m),
          .heading_rad = left->heading_rad +
                         part * (right->heading_rad - left->heading_rad),
          .optical_x_m = left->optical_x_m +
                         part * (right->optical_x_m - left->optical_x_m),
          .optical_y_m = left->optical_y_m +
                         part * (right->optical_y_m - left->optical_y_m)};
      return true;
    }
    right = left;
  }
  return false;
}
// The progress of the wheels alone from the Start, in plan metres.
static float RouteSideStart(const RouteMatch* m) {
  return m->cross_only ? m->anchor_progress_m : m->raw_m + m->anchor_offset_m;
}
// The floor distance from where the pose (with the offset and what it still
// has to move) puts a marker detected beside it to the recorded marker index,
// both with the Corner sensors' side. False where the path has no point.
static bool MarkerMiss(const RunStep* s, const RunPoseSample* pose,
                       size_t index, float* miss_m) {
  const RouteFollower* f = &s->route_follower;
  const RouteEvent* event = &s->config.record->events[index];
  const float side = MarkerSideM(s, event->kind);
  RoutePathPoint point;
  float heading;
  if (!RoutePathReference(f->path,
                          event->position_m - s->config.record->start_m, &point,
                          &heading)) {
    return false;
  }
  *miss_m =
      hypotf(point.x_m - side * sinf(heading) - pose->x_m - f->offset_x_m -
                 f->move_x_m + side * sinf(pose->heading_rad),
             point.y_m + side * cosf(heading) - pose->y_m - f->offset_y_m -
                 f->move_y_m - side * cosf(pose->heading_rad));
  return isfinite(*miss_m);
}
// a marker found by the wheels alone (no projection at its
// detection) may be the one beside the marker the robot passed. The pose of
// then, even too far off the path for a projection, tells the two apart: the
// one it is nearer to, among those of the kind within twice the miss along
// the line (no marker further off can be nearer, a bend's arc aside). So a
// pose e off always agrees with a marker that has none of its kind within
// 2 e: that marker moves the pose back. Returns the nearer marker's index, or
// index itself.
static size_t MarkerByPose(const RunStep* s, const RunPoseSample* pose,
                           size_t index) {
  const RouteRecord* record = s->config.record;
  const RouteEvent* found = &record->events[index];
  float miss_m, nearest_m;
  if (!MarkerMiss(s, pose, index, &miss_m)) {
    return index;
  }
  const float span_m = 2 * miss_m;
  nearest_m = miss_m;
  for (size_t i = 0; i < record->event_count; ++i) {
    const RouteEvent* event = &record->events[i];
    float other_m;
    if (event->kind == found->kind &&
        fabsf(event->position_m - found->position_m) <= span_m &&
        MarkerMiss(s, pose, i, &other_m) && other_m < nearest_m) {
      nearest_m = other_m;
      index = i;
    }
  }
  return index;
}
static void ShiftWaitingProjections(RunStep* s, float dx, float dy) {
  for (size_t i = 0; i < 2; ++i) {
    RouteMatchAnchorWait* wait = &s->second_run.match.anchor_wait[i];
    if (!wait->active || !wait->have_path) {
      continue;
    }
    const float plan_m = wait->detected_m + wait->path_offset_m;
    float label, tangent;
    RoutePathPoint point;
    if (RoutePlanSourceProgress(s->config.plan, plan_m, &label) &&
        RoutePathQuery(s->route_follower.path, label, &point, &tangent)) {
      wait->path_shift_m += dx * cosf(tangent) + dy * sinf(tangent);
    } else {
      wait->path_shift_m = NAN;
    }
  }
}

// the next record-only trace entry, NULL without a pose track or
// without the trace (the competition image, HUIYA_POSE_TRACE 0).
static RunCrossPoseTrace* CrossPoseTrace(RunStep* s,
                                         const RouteMatchUsed* used) {
#if !HUIYA_POSE_TRACE
  (void)s;
  (void)used;
  return NULL;
#else
  RunPoseTrack* t = s->config.pose_track;
  if (t == NULL) {
    return NULL;
  }
  RunCrossPoseTrace* trace =
      &t->trace[t->trace_total % kRouteMatchUsedCapacity];
  ++t->trace_total;
  *trace = (RunCrossPoseTrace){.used = *used,
                               .pose_x_m = NAN,
                               .pose_y_m = NAN,
                               .line_x_m = NAN,
                               .line_y_m = NAN,
                               .error_m = NAN,
                               .along_m = NAN,
                               .dx_m = NAN,
                               .dy_m = NAN};
  return trace;
#endif
}
static RunCrossPoseSkip CrossPoseUse(RunStep* s, const RouteMatchUsed* used,
                                     const RunPoseSample* now,
                                     RunCrossPoseTrace* trace) {
  const RouteRecord* record = s->config.record;
  RouteFollower* f = &s->route_follower;
  RunPoseSample pose;
  if (s->config.pose_track == NULL ||
      !PoseAt(s->config.pose_track, now, used->detected_m, &pose)) {
    return kRunCrossPoseSkipNoPose;
  }
  if (!used->have_path &&
      MarkerByPose(s, &pose, used->event_index) != used->event_index) {
    return kRunCrossPoseSkipOther;
  }
  // The line's point and direction at the marker, which the strip is square
  // to (a shortened path may be displaced along the line as well), and the
  // direction of the planned path there.
  const float label =
      record->events[used->event_index].position_m - record->start_m;
  RoutePathPoint point, path_point;
  float heading, line_heading;
  if (!RoutePathQuery(f->path, label, &path_point, &heading) ||
      !RoutePathReference(f->path, label, &point, &line_heading)) {
    return kRunCrossPoseSkipNoPath;
  }
  // The optical offset belongs to the detection's pose. Only the marker
  // translations, applied or queued, share the frame of this residual.
  const float ahead_x = pose.optical_x_m + f->along_x_m + f->move_x_m;
  const float ahead_y = pose.optical_y_m + f->along_y_m + f->move_y_m;
  const float side = MarkerSideM(s, (RouteEventKind)used->kind);
  const float tx = cosf(line_heading), ty = sinf(line_heading);
  const float error = (point.x_m - pose.x_m - ahead_x) * tx +
                      (point.y_m - pose.y_m - ahead_y) * ty +
                      side * sinf(pose.heading_rad - line_heading);
  // A later optical update cannot create or enlarge this marker's error.
  // The part that has already closed it stays in the current pose.
  const float optical_travel =
      (f->offset_x_m - f->along_x_m - pose.optical_x_m) * tx +
      (f->offset_y_m - f->along_y_m - pose.optical_y_m) * ty;
  const float already_closed = error < 0
                                   ? fmaxf(error, fminf(0, optical_travel))
                                   : fminf(error, fmaxf(0, optical_travel));
  // Moved along the planned path, as far as closes the error along the line.
  const float along =
      (error - already_closed) / fmaxf(.5f, cosf(heading - line_heading));
  if (trace != NULL) {
    trace->pose_x_m = pose.x_m + ahead_x;
    trace->pose_y_m = pose.y_m + ahead_y;
    trace->line_x_m = point.x_m;
    trace->line_y_m = point.y_m;
    trace->error_m = error;
    trace->along_m = along;
    trace->dx_m = along * cosf(heading);
    trace->dy_m = along * sinf(heading);
  }
  if (along != 0) {
    const float dx = along * cosf(heading), dy = along * sinf(heading);
    if (!RouteFollowMove(f, dx, dy, along)) {
      return kRunCrossPoseSkipNoPath;
    }
    ShiftWaitingProjections(s, dx, dy);
  }
  // The route side stays with the pose's own projection, which the move takes
  // along: where the move over a bend ends beside the marker, the
  // follower's search window would leave the pose on the course side. Without
  // a projection it joins the course side as of this marker (another one of
  // the same period may have moved it since), less what is still to move.
  const RouteMatch* m = &s->second_run.match;
  const float joined_m = m->raw_m + used->target_offset_m - f->along_pending_m;
  s->route_side.table_m = joined_m - RouteSideStart(m) - f->along_applied_m;
  if (!s->path_output.valid) {
    s->route_side.plan_m = joined_m;
    s->route_side.raw_m = m->raw_m;
    s->route_side.along_m = f->along_applied_m;
    s->route_side.known = true;
  }
  s->cross_pose.last_m = along;
  s->cross_pose.sum_m += along;
  return kRunCrossPoseSkipNone;
}
// Every correction the match accepted, once each: the match empties into
// here. A period without a pose leaves them for the next one with it, which
// then has the pose on both sides of the detection.
static void CrossPoseStep(RunStep* s, float distance_m, bool pose_ok) {
  RouteMatch* m = &s->second_run.match;
  if (s->config.cross_pose != 0 && !pose_ok) {
    return;
  }
  const size_t count = m->used_count;
  m->used_count = 0;
  if (s->config.cross_pose == 0) {
    return;
  }
  const RunPoseSample now = PoseNow(s, distance_m);
  if (s->config.pose_track != NULL) {
    RememberPose(s->config.pose_track, &now);
  }
  for (size_t i = 0; i < count; ++i) {
    RunCrossPoseTrace* trace = CrossPoseTrace(s, &m->used[i]);
    if (m->used[i].kind == kRouteCorner && s->config.cross_pose != 2) {
      if (trace != NULL) {
        trace->result = kRunCrossPoseTraceCorner;
      }
      continue;
    }
    const RunCrossPoseSkip skip = CrossPoseUse(s, &m->used[i], &now, trace);
    if (trace != NULL) {
      trace->result = (uint8_t)skip;
      if (skip != kRunCrossPoseSkipNone) {
        trace->along_m = trace->dx_m = trace->dy_m = NAN;
      }
    }
    // After another marker's the pose stands, and so does its projection.
    if (skip != kRunCrossPoseSkipOther) {
      s->route_side.behind = skip != kRunCrossPoseSkipNone;
    }
    s->view.cross_pose[s->view.cross_pose_count++] = (RunCrossPoseUse){
        .used = m->used[i],
        .along_m = skip == kRunCrossPoseSkipNone ? s->cross_pose.last_m : 0,
        .skip = (uint8_t)skip};
    if (skip != kRunCrossPoseSkipNone) {
      ++s->cross_pose.skipped;
      s->cross_pose.last_skip = (uint8_t)skip;
    } else {
      ++s->cross_pose.applied;
    }
  }
}

// the corrected progress is the course side
// (speed table, Goal, markers). The route side, in plan metres, is the
// last valid projection of the pose on the path (C and X), plus the
// wheel distance and the marker moves since; the wheel distance from the Start
// before the first one: the follower's search window and the markers' own
// projection use it, so neither a wrong correction nor one the pose has not
// made pulls the window off the pose. The second reading of the speed table
// (table) goes by the wheels since the last marker that moved the pose, less
// what is still to move: a bend cut on the inside is no reason to slow down.
static bool RouteSideProgress(const RunStep* s, bool table, float* progress_m) {
  const RouteMatch* m = &s->second_run.match;
  // N follows the line: no route side, the speed table is read at the
  // corrected progress alone. An advanced run that corrects
  // at no marker (cross_only off) never moves the pose: main's follow window.
  const bool moves = s->config.cross_pose != 0 &&
                     (m->cross_only || s->config.kind == kRunPath);
  if (!PathKind(s->config.kind) || !m->anchored ||
      (!m->marker_anchor && !moves)) {
    return false;
  }
  const RunRouteSide* side = &s->route_side;
  const float along_m = s->route_follower.along_applied_m;
  const float progress =
      !table && side->known
          ? side->plan_m + m->raw_m - side->raw_m + along_m - side->along_m
          : RouteSideStart(m) + along_m + (table ? side->table_m : 0);
  if (!isfinite(progress)) {
    return false;
  }
  *progress_m = progress;
  return true;
}

// After this period's projection: a valid one is the route side.
static void RouteSideStep(RunStep* s) {
  float plan_m;
  if (s->config.cross_pose != 0 && s->path_output.valid &&
      RouteFollowPlanDistance(&s->route_follower, s->path_output.progress_m,
                              &plan_m)) {
    s->route_side.plan_m = plan_m;
    s->route_side.raw_m = s->second_run.match.raw_m;
    s->route_side.along_m = s->route_follower.along_applied_m;
    s->route_side.known = true;
  }
}
// where a Corner or a crossing detected at event_m (wheel distance)
// lies by the pose of then on the path, in the match's progress. The marker
// is square to the line at its station, the same geometry as CrossPoseUse.
// False, and the wheels' prediction stands: before the Start alignment,
// without a pose of then, off the path, or when the markers do not move the
// pose (or the last one could not).
static bool MarkerOnPath(const RunStep* s, RouteMatchObservation* seen) {
  const RouteFollower* f = &s->route_follower;
  const RouteEventKind kind = seen->kind;
  const float event_m = seen->detected_m;
  if ((kind != kRouteCorner && kind != kRouteCrossAnchor) ||
      !PathKind(s->config.kind) || s->config.cross_pose != 2 ||
      s->config.pose_track == NULL || !s->route_start.aligned ||
      (!seen->have_path && (!s->route_side.known || s->route_side.behind)) ||
      s->path_fail == (uint8_t)kRouteFollowFailPose) {
    return false;
  }
  // route_pose is the last period's, as is cross_pose_m, its distance.
  const RunPoseSample now = PoseNow(s, s->cross_pose_m);
  RunPoseSample pose;
  float side_m, centre, label, line_heading;
  RoutePathPoint line;
  if (!PoseAt(s->config.pose_track, &now, event_m, &pose) ||
      !RouteSideProgress(s, false, &side_m)) {
    return false;
  }
  const float x_m = pose.x_m + f->offset_x_m + f->move_x_m;
  const float y_m = pose.y_m + f->offset_y_m + f->move_y_m;
  const float then_m = seen->have_path ? seen->path_m
                                       : side_m + f->along_pending_m + event_m -
                                             s->second_run.match.raw_m;
  if (!RoutePlanSourceProgress(s->config.plan, then_m, &centre)) {
    return false;
  }
  if (seen->have_path) {
    // The preceding marker's move can be lateral on this branch after a bend.
    float tangent;
    RoutePathPoint seed;
    if (!RoutePathQuery(f->path, centre, &seed, &tangent)) {
      return false;
    }
    centre += (x_m - seen->projected_x_m) * cosf(tangent) +
              (y_m - seen->projected_y_m) * sinf(tangent);
  }
  if (!RouteFollowProject(f, x_m, y_m, pose.heading_rad, centre, &label) ||
      !RoutePathReference(f->path, label, &line, &line_heading)) {
    return false;
  }
  const float ahead =
      (line.x_m - x_m) * cosf(line_heading) +
      (line.y_m - y_m) * sinf(line_heading) +
      MarkerSideM(s, kind) * sinf(pose.heading_rad - line_heading);
  seen->projected_x_m = x_m;
  seen->projected_y_m = y_m;
  return RouteFollowPlanDistance(f, label - ahead, &seen->path_m);
}
// without a projection the wheels choose the marker. The
// pose's own choice goes with the detection, so the match takes the wheels'
// marker only if the two agree, and its drift keeps growing otherwise. 0
// (no pose of then, or before the Start alignment) leaves it to the wheels;
// CrossPoseUse asks again once the pose is there.
static uint32_t MarkerExpected(const RunStep* s, RouteEventKind kind,
                               float event_m) {
  const RunPoseSample now = PoseNow(s, s->cross_pose_m);
  RunPoseSample pose;
  size_t index;
  if ((kind != kRouteCorner && kind != kRouteCrossAnchor) ||
      !PathKind(s->config.kind) || s->config.pose_track == NULL ||
      s->config.cross_pose != 2 || !s->route_start.aligned ||
      s->path_fail == (uint8_t)kRouteFollowFailPose ||
      !PoseAt(s->config.pose_track, &now, event_m, &pose) ||
      !RouteMatchNearestByWheels(&s->second_run.match, kind, event_m, &index)) {
    return 0;
  }
  return s->config.record->events[MarkerByPose(s, &pose, index)].id;
}
static void PlaceMarker(const RunStep* s, RouteMatchObservation* seen) {
  const RouteMatch* m = &s->second_run.match;
  seen->place_after_accept =
      PathKind(s->config.kind) && s->config.cross_pose == 2 &&
      s->config.pose_track != NULL && s->route_start.aligned;
  seen->have_path = MarkerOnPath(s, seen);
  seen->expected_primary_id =
      seen->have_path && !m->wide_cross_only
          ? 0
          : MarkerExpected(s, seen->kind, seen->detected_m);
}

// The one route-side offset (B and in one mechanism): the route
// side less the course side, from the last period (both move by the same
// wheel distance in one period, apart from the slew). With marker anchors it
// is RouteSideProgress's, whether second.follow_window is set or not;
// otherwise the follow window's last valid projection, clamped to its limit;
// otherwise 0. It moves the follower's window and the second reading of the
// speed table, never the course side (Goal, markers, published progress).
static bool RouteOffset(const RunStep* s, bool following, bool table,
                        float* offset_m) {
  float route_m;
  if (RouteSideProgress(s, table, &route_m)) {
    *offset_m = route_m - s->second_run.match.progress_m;
    return true;
  }
  *offset_m = following ? s->follow_window.plan_offset_m : 0;
  return false;
}

// (second.follow_window), after this period's projection. A valid one
// sets the offset: its plan progress minus the match's, clamped to the
// limit. An invalid one, or one outside the plan, keeps the last.
static void FollowWindowUpdate(RunStep* s) {
  RunFollowWindow* f = &s->follow_window;
  ++*(s->path_output.valid ? &f->valid : &f->invalid);
  float plan_m;
  if (!s->path_output.valid ||
      !RouteFollowPlanDistance(&s->route_follower, s->path_output.progress_m,
                               &plan_m)) {
    return;
  }
  const float limit = s->config.follow_window_m;
  const float offset = plan_m - s->second_run.match.progress_m;
  if (isfinite(offset)) {
    f->plan_offset_m = fminf(fmaxf(offset, -limit), limit);
    f->max_offset_m = fmaxf(f->max_offset_m, fabsf(f->plan_offset_m));
  }
}

// after the path and its watch: whether SecondRun's
// slow speed may return, judged by this period's outputs. SecondRunInput's
// `recovering` has the previous period's, as the speed comes first.
// `was_held` and `corrections` are the hold and the accepted Corners and
// crossings before the period. The counts are record only; slow_clear keeps
// the full run only at a return after it, less at a marker's return.
static void SlowHoldStep(RunStep* s, bool was_held, uint32_t corrections) {
  SecondRun* r = &s->second_run;
  if (!r->slow_hold) {
    return;
  }
  const bool opt_mode = s->config.kind == kRunAdvanced;
  const bool path_mode = PathKind(s->config.kind);
  const bool before_path =
      !r->match.anchored || (path_mode && !s->route_start.aligned);
  const bool watch_slow =
      s->guard_output.slow || s->guard_output.reason == kRouteGuardInput;
  // Where the line is the ground for the return, a period whose pair was not
  // tracked (missing, incomplete, too old, out of order) has not seen it: its
  // line state is the last period's, so it breaks the clear run too. The driving on the last line state is unchanged.
  const bool cause =
      !r->target_updated ||
      ((before_path || !opt_mode) &&
       (s->line_tracked.recovering || !LinePairCurrent(s))) ||
      (!before_path &&
       (opt_mode ? watch_slow : path_mode && !s->path_output.valid));
  SecondRunSlowRelease(
      r, cause,
      r->match.accepted_corner + r->match.accepted_cross != corrections);
  s->slow_hold[kRunSlowHoldStarts] += !was_held;
  ++s->slow_hold[kRunSlowHoldPeriods];
  if (!r->slow_hold) {
    ++s->slow_hold[r->slow_clear >= kSecondRunSlowClearPeriods
                       ? kRunSlowHoldReturnClear
                       : kRunSlowHoldReturnMarker];
  }
}

// Steps 6-8: event correspondence, SecondRun, path following and its guard.
// Returns whether the advanced guard could evaluate this period.
static bool SecondStep(RunStep* s, const RunStepInput* in, float encoder_m,
                       float second_m) {
  const RunStepConfig* c = &s->config;
  const uint64_t now_us = in->now_us;
  const bool fusion_mode = c->speed_source != kRunSpeedWheel;
  const bool path_mode = PathKind(c->kind);
  const bool opt_mode = c->kind == kRunAdvanced;
  const float gyro_rad_s = in->gyro_rad_s[2];
  const MarkerEvent* event = &s->markers.latest;
  RouteEventKind kind = kRouteCross;
  bool use = event->kind == kMarkerCorner || event->kind == kMarkerGate;
  if (event->kind == kMarkerCorner) {
    kind = kRouteCorner;
  }
  if (event->kind == kMarkerGate) {
    kind = s->markers.gate.gates == 1 ? kRouteStart : kRouteFinish;
  }
  if (event->kind == kMarkerCross && event->cross_anchor) {
    kind = kRouteCrossAnchor;
    use = true;
  }
  uint32_t common_id = 0;
  s->view.identify_called = use;
  s->view.identify_kind = kind;
  s->view.identify_station_m = event->position_m;
  s->view.identify_detected_us = event->detected_us;
  use = use && DedicatedIdentify(s, kind, event->position_m, event->detected_us,
                                 &common_id);
  s->view.identify_object_id = common_id;
  s->view.identify_emit = use;
  const float event_m = SecondDistance(s, event->position_m);
  RunFollowWindow* follow = &s->follow_window;
  const bool follow_on = opt_mode && c->follow_window_m > 0;
  // Updated after this step, so used from the next period: 1 ms at 1 kHz,
  // 5 mm at the 5 m/s ceiling of second.max_speed (left as is). The
  // follow window's offset is 0 until the Start alignment (reset below).
  float route_offset_m;
  (void)RouteOffset(s, follow_on, true, &route_offset_m);
  const bool before_path =
      !s->second_run.match.anchored || (path_mode && !s->route_start.aligned);
  const bool recapture =
      (before_path || !opt_mode) && s->line_tracked.recovering;
  const bool path_invalid = !before_path && path_mode && !s->path_output.valid;
  const bool guard_slow = !before_path && opt_mode && s->guard_output.slow;
  // X past the Start alignment window unaligned steers by the line;
  // its speed is the first run's at each place (SecondRunInput's
  // first_run_speed), not the path's speed table. Not a hold: a short slow
  // stretch of the record does not limit the rest of the lap.
  const bool align_missed = s->start_align_missed;
  SecondRunInput second = {
      .encoder_m = second_m,
      .launch_encoder_m = encoder_m,
      .progress_offset_m = route_offset_m,
      .approach_valid =
          s->line_observation.valid && !s->line_tracked.recovering,
      .approach_curvature_per_m = s->line_steering.curvature_per_m,
      .tracking_curvature_per_m = s->path_output.curvature_per_m,
      .tracking_speed_m_s =
          fusion_mode
              ? s->speed_selected.speed_m_s
              : .5f * ((float)in->left_rad_s * c->velocity.left_radius_m +
                       (float)in->right_rad_s * c->velocity.right_radius_m),
      .gyro_rad_s = gyro_rad_s,
      .marker = {.kind = kind,
                 .id = common_id,
                 .position_m = event_m,
                 .detected_us = event->detected_us,
                 .confirmed_us = event->confirmed_us},
      .have_marker = use,
      .have_launch_encoder_m = true,
      .tracking_force_valid = opt_mode && !before_path &&
                              s->path_output.valid &&
                              s->markers.gate.phase < kGateClearing,
      .stop_requested = s->markers.gate.stop_requested ||
                        s->guard_output.stop || s->line_loss_stop,
      .recovering = recapture || guard_slow || (!opt_mode && path_invalid),
      .first_run_speed = align_missed,
      .valid = in->wheel_valid && in->gyro_valid &&
               (!fusion_mode || s->speed_selected.valid)};
  if (use) {
    second.have_qualified_observation = true;
    second.qualified_observation =
        (RouteMatchObservation){.kind = kind,
                                .id = common_id,
                                .object_id = common_id,
                                .detected_m = event_m,
                                .source = kRouteExclusionDedicated,
                                .quality = kRouteExclusionObserved,
                                .corner_shape = kind == kRouteCorner,
                                .cross_anchor = kind == kRouteCrossAnchor};
    PlaceMarker(s, &second.qualified_observation);
  }
  // a marker kept for this period is placed again, by the pose as the
  // last marker moved it.
  if (s->path_fail != (uint8_t)kRouteFollowFailPose ||
      s->second_run.match.used_count == 0) {
    for (size_t i = 0; i < s->second_run.pending_count; ++i) {
      SecondRunPendingMarker* pending =
          i == 0 ? &s->second_run.pending : s->second_run.pending_next;
      if (pending->qualified && !pending->bad_observation) {
        PlaceMarker(s, &pending->observation);
      }
    }
  }
  s->view.second_stepped = true;
  s->view.marker_id = second.marker.id;
  s->view.was_anchored = s->second_run.match.anchored;
  s->view.previous_offset_m = s->second_run.match.offset_m;
  s->view.previous_target_m = s->second_run.match.target_offset_m;
  s->view.previous_accepted = s->second_run.match.accepted;
  s->view.second_input = second;
  s->view.second_ok =
      SecondRunStep(&s->second_run, &second, now_us, &s->second_output);
  if (s->second_run.target_updated) {
    const bool capped = s->second_run.recovery_limited;
    if (capped) {
      uint32_t* counts = s->second_run.slow_periods;
      counts[kSlowRecapture] += recapture;
      // a first-run cap (no aligned path) counts as an invalid path,
      // only in the periods it set the target.
      counts[kSlowPathInvalid] +=
          (!opt_mode && path_invalid) || s->second_run.first_run_limited;
      if (guard_slow && s->guard_output.reason != kRouteGuardNone) {
        // RouteGuard publishes the reason used for this cap (previous period).
        static const SecondRunSlowReason reasons[] = {
            [kRouteGuardMissing] = kSlowGuardMissing,
            [kRouteGuardDeviation] = kSlowGuardDeviation,
            [kRouteGuardUncertain] = kSlowGuardUncertain,
            [kRouteGuardInput] = kSlowGuardInput,
        };
        ++counts[reasons[s->guard_output.reason]];
      }
    }
#if HUIYA_SLOW_BEEP
    const uint32_t now = (uint32_t)now_us;
    if (!capped && s->slowdown_notified && !s->slowdown_clearing) {
      s->slowdown_clear_us = now;
      s->slowdown_clearing = true;
    }
    if (s->slowdown_clearing &&
        now - s->slowdown_clear_us >= kSlowBeepRearmUs) {
      s->slowdown_notified = s->slowdown_clearing = false;
    }
    if (capped) {
      s->view.slowdown_started = !s->slowdown_notified;
      s->slowdown_notified = true;
      s->slowdown_clearing = false;
    }
#endif
  }
  if (!path_mode) {
    return false;
  }
  s->view.previous_optical_x_m = s->route_follower.offset_x_m;
  s->view.previous_optical_y_m = s->route_follower.offset_y_m;
  const OdometryInput pose_input = {
      .encoder_distance_m = second_m,
      .gyro_rad_s = gyro_rad_s,
      .captured_us = now_us,
      .encoder_us = fusion_mode ? now_us : in->wheel_us,
      .gyro_us = in->gyro_us,
      // One more each call, as the record's: the period is not exactly
      // 1000 us, and now_us / 1000 skipped or repeated.
      .generation = ++s->path_generation,
      .encoder_valid =
          in->wheel_valid && (!fusion_mode || s->speed_selected.valid),
      .gyro_valid = in->gyro_valid};
  const bool pose_ok =
      OdometryStep(&s->path_odometry, &pose_input, now_us, &s->path_pose);
  // The window's centre is the match's progress plus RouteOffset. With
  // marker anchors that is the route side itself, from the first anchor.
  // Otherwise, with (second.follow_window): before the Start
  // alignment the window is the match's, as without the setting; after it,
  // the offset of the last valid projection (kept while the projection is
  // invalid), in record metres within the limit of the match's, so the
  // window never reaches beyond the match's progress plus the limit and its
  // own half width.
  if (follow_on && !s->route_start.aligned) {
    *follow = (RunFollowWindow){0};
  }
  const bool following = follow_on && s->route_start.aligned;
  float window_m = s->second_output.source_progress_m;
  float offset_m, followed_m;
  const float match_m = s->second_run.match.progress_m;
  if (RouteOffset(s, following, false, &offset_m)) {
    // match_m + offset_m is the route side; the sum is exact enough here.
    if (RoutePlanSourceProgress(c->plan, match_m + offset_m, &followed_m)) {
      window_m = followed_m;
    }
  } else if (offset_m != 0 && RoutePlanSourceProgress(
                                  c->plan, match_m + offset_m, &followed_m)) {
    window_m = fminf(fmaxf(followed_m, window_m - c->follow_window_m),
                     window_m + c->follow_window_m);
  }
  const RouteFollowInput follow_input = {
      .x_m = s->path_pose.x_m,
      .y_m = s->path_pose.y_m,
      .heading_rad = s->path_pose.heading_rad,
      .progress_m = window_m,
      .speed_m_s = s->second_output.speed_m_s,
      .line_x_m = s->line_tracked.x_m,
      .line_y_m = s->line_tracked.y_m,
      .line_valid = s->line_observation.valid && !s->line_tracked.recovering &&
                    !s->markers.crossing.active &&
                    s->line_tracked.observation.status == kLineOk,
      .position_only = opt_mode,
      .forward_uncertainty_m = c->forward_uncertainty_m,
      .pose_us = now_us,
      .line_us = s->line_tracked.observation.captured_us};
  const bool anchored = s->second_run.match.anchored;
  const bool cross_only = s->second_run.match.cross_only;
  // Retain the Start alignment window. keeps steering by the
  // line when it ends; fitting a later bend as the Start straight is unsafe.
  if (!s->route_start.aligned) {
    RouteFollowInput start_input = follow_input;
    const bool start_position_ok =
        !cross_only || !anchored ||
        RoutePlanSourceProgress(c->plan, s->second_run.match.anchor_progress_m,
                                &start_input.progress_m);
    if (pose_ok && start_position_ok &&
        (!anchored || start_input.progress_m <= kStartAlignmentLimitM)) {
      (void)RouteStartObserve(&s->route_start, &start_input);
      if (anchored) {
        (void)RouteStartAlign(&s->route_start, &start_input);
      }
    }
    // past the window unaligned. X's speed table is the smoothed
    // path's (up to 60 mm off the line) while the steering follows the line;
    // SecondStep slows to the first run's speed from the next period. A
    // later progress back inside the window (a marker's correction) clears
    // it while the alignment is still tried there. The progress is the
    // wheels' (the match's), so a period without a usable pose still judges
    // it; one without a usable position keeps the last state.
    if (!anchored) {
      s->start_align_missed = false;
    } else if (start_position_ok) {
      s->start_align_missed = opt_mode && !s->route_start.aligned &&
                              start_input.progress_m > kStartAlignmentLimitM;
    }
  }
  // the queued marker correction, by the wheels' own travel.
  RouteFollowTravel(&s->route_follower, second_m - s->cross_pose_m);
  s->cross_pose_m = fmaxf(s->cross_pose_m, second_m);
  const bool route_pose_ok =
      pose_ok &&
      RouteStartTransform(&s->route_start, &follow_input, &s->route_pose);
  if (!route_pose_ok) {
    s->path_output = (RouteFollowOutput){0};
    s->path_fail = (uint8_t)kRouteFollowFailPose;
  } else {
    (void)RouteFollowStep(&s->route_follower, &s->route_pose, .001f,
                          &s->path_output);
    s->path_fail = s->route_follower.fail;
    s->view.path_stepped = true;
  }
  RouteSideStep(s);
  if (following) {
    FollowWindowUpdate(s);
  }
  CrossPoseStep(s, second_m, route_pose_ok);
  LineFallbackStep(s, encoder_m, now_us);
  RecordPathValidity(s);
  if (AdvancedGuardExpected(s)) {
    const LineStatus raw = s->line_tracked.raw_status;
    float source_progress = s->path_output.valid
                                ? s->path_output.progress_m
                                : s->second_output.source_progress_m;
    const bool guard_position_ok =
        s->path_output.valid || !cross_only ||
        RoutePlanSourceProgress(c->plan, s->second_run.match.anchor_progress_m,
                                &source_progress);
    const RouteGuardInput watch = {
        .source_progress_m = source_progress,
        .encoder_m = encoder_m,
        .x_m = s->route_pose.x_m + s->route_follower.offset_x_m,
        .y_m = s->route_pose.y_m + s->route_follower.offset_y_m,
        .heading_rad = s->route_pose.heading_rad,
        .path_error_m = s->path_output.error_m,
        .path_valid = s->path_output.valid,
        .line_us = s->line_observation.captured_us,
        .acquisition_valid = raw == kLineOk || raw == kLineLost ||
                             raw == kLineEdge || raw == kLineAmbiguous,
        .line_matched = s->path_output.line_matched &&
                        fabsf(s->path_output.line_residual_m) < .02f,
        .ambiguous = s->markers.crossing.active || raw == kLineAmbiguous};
    const bool guard_usable = RouteGuardStep(
        &s->route_guard, route_pose_ok && guard_position_ok ? &watch : NULL,
        now_us, &s->guard_output);
    s->view.guard_stepped = true;
    if (s->guard_output.stop) {
      FaultRaise(&s->fault, kFaultRouteGuard, (uint16_t)s->guard_output.reason,
                 now_us);
    }
    return guard_usable;
  }
  return false;
}

// Step 9: the primary record message (pose, line quality and the marker
// state), by value, for the record owner.
static void RecordSnapshot(RunStep* s, const RunStepInput* in, float encoder_m,
                           bool motion_valid, RunRecordMessage* message) {
  const bool fusion_mode = s->config.speed_source != kRunSpeedWheel;
  const LineTrackOutput* line = &s->line_tracked;
  const OdometryInput input = {
      .encoder_distance_m = encoder_m,
      .gyro_rad_s = in->gyro_rad_s[2],
      .captured_us = in->now_us,
      .encoder_us = fusion_mode ? in->now_us : in->wheel_us,
      .gyro_us = in->gyro_us,
      .generation = ++s->record_generation,
      .encoder_valid = motion_valid,
      .gyro_valid = motion_valid};
  RouteFrame frame = {.line_x_m = line->x_m,
                      .line_y_m = line->y_m,
                      .line_us = line->observation.captured_us,
                      .line_generation = line->observation.generation};
  (void)OdometryRecordStep(&s->record_odometry, &input, in->now_us,
                           &frame.pose);
  if (line->observation.valid) {
    frame.line_flags |= kRouteLineMeasured;
  }
  // Record the selected group's quality. The unmasked array may contain a
  // separate marker group even when tracking resolved the actual main line.
  // Unresolved/wide groups, edge estimates and crossing holds remain unusable.
  const LineStatus status = line->observation.status;
  if (status == kLineAmbiguous) {
    frame.line_flags |= kRouteLineAmbiguous;
  }
  if (status == kLineLost) {
    frame.line_flags |= kRouteLineMissing;
  }
  if (status == kLineStale) {
    frame.line_flags |= kRouteLineStale;
  }
  if (line->recovering || line->stop_required) {
    frame.line_flags |= kRouteLineRecovering | kRouteLineHeld;
  }
  if (s->markers.crossing.active) {
    frame.line_flags |= kRouteLineHeld;
  }
  if (status != kLineOk && status != kLineLost && status != kLineAmbiguous &&
      status != kLineStale && status != kLineEdge) {
    frame.line_flags |= kRouteLineInvalid;
  }
  s->record_ready = true;
  const uint32_t sequence = s->record_sequence++;
  if (message == NULL) {
    s->record_lost = true;  // Produced but never handed over.
    return;
  }
  const RunMarkers* n = &s->markers;
  const Marker* m = &n->marker;
  MarkerEvent event = n->latest;
  if (n->gate.last_event_passed_gate && event.id == n->gate.last_event_id) {
    event.kind = kMarkerPassedGate;
  }
  *message = (RunRecordMessage){
      .run = s->record_run,
      .sequence = sequence,
      .now_us = in->now_us,
      .frame = frame,
      .motion_valid = motion_valid,
      .dedicated_valid = in->marker_valid,
      .event = event,
      .gate_phase = n->gate.phase,
      .gates = n->gate.gates,
      .crossing_active = n->crossing.active,
      .markers_valid = n->valid,
      .last_sides = n->last_sides,
      .classifier = {.config = m->config,
                     .previous = m->previous,
                     .pre_corner_quiet_m = m->pre_corner_quiet_m,
                     .first_m = m->first_m,
                     .last_active_m = m->last_active_m,
                     .active_mask = m->active_mask,
                     .seen_mask = m->seen_mask,
                     .initialized = m->initialized,
                     .fault = m->fault,
                     .have_frame = m->have_frame,
                     .pending = m->pending,
                     .blocked = m->blocked,
                     // no approach or line-loss condition; the
                     // record keeps its shape with the neutral values.
                     .pre_straight = true,
                     .lost_line = false,
                     .saw_wide = m->saw_wide},
      .line_raw_status = line->raw_status,
      .line_status = line->status,
      .line_captured_us = line->observation.captured_us};
}

// the stage times. A NULL clock reads 0 throughout.
static uint32_t Tick(const RunStep* s) {
  return s->config.clock != NULL ? s->config.clock() : 0U;
}
static void Lap(RunStep* s, RunStepStage stage, uint32_t* mark) {
  const uint32_t now = Tick(s);
  s->stage_ticks[stage] = now - *mark;
  *mark = now;
}

// the counted mean distance (whatever the speed source) and each
// wheel's travel integrated from its speed, each against its own furthest
// point while driving. Returns the kFaultGateReverse detail, 0 for none.
// A step longer than Velocity's limit is not integrated (Velocity stops it).
static uint16_t ReverseWatch(RunStep* s, const RunStepInput* in) {
  const double radius = s->config.wheel_radius_m;
  const float wheel[2] = {(float)(in->left_rad_s * radius),
                          (float)(in->right_rad_s * radius)};
  if (!in->wheel_valid || !isfinite(in->wheel_distance_m) ||
      !isfinite(wheel[0]) || !isfinite(wheel[1])) {
    return 0;
  }
  if (!s->reverse_armed) {
    s->reverse_armed = true;
    s->reverse_us = in->now_us;
    s->reverse_body_max_m = in->wheel_distance_m;
    for (unsigned i = 0; i < 2; ++i) {
      s->reverse_wheel_m[i] = s->reverse_wheel_max_m[i] = 0;
    }
    return 0;
  }
  const uint64_t elapsed_us =
      in->now_us > s->reverse_us ? in->now_us - s->reverse_us : 0;
  const float dt_s = elapsed_us <= s->config.velocity.max_step_us
                         ? (float)elapsed_us / 1000000.0f
                         : 0;
  if (in->now_us > s->reverse_us) {
    s->reverse_us = in->now_us;
  }
  s->reverse_body_max_m = fmax(s->reverse_body_max_m, in->wheel_distance_m);
  for (unsigned i = 0; i < 2; ++i) {
    s->reverse_wheel_m[i] += wheel[i] * dt_s;
    s->reverse_wheel_max_m[i] =
        fmaxf(s->reverse_wheel_max_m[i], s->reverse_wheel_m[i]);
  }
  if (s->reverse_body_max_m - in->wheel_distance_m >
      (double)kRunStepReverseBodyM) {
    return kRunStepReverseBodyDetail;
  }
  if (s->reverse_wheel_max_m[0] - s->reverse_wheel_m[0] >
      kRunStepReverseWheelM) {
    return kRunStepReverseLeftDetail;
  }
  if (s->reverse_wheel_max_m[1] - s->reverse_wheel_m[1] >
      kRunStepReverseWheelM) {
    return kRunStepReverseRightDetail;
  }
  return 0;
}

// (see RunStepStep in run_step.h): the line-loss
// deadline of a driving course period, judged before this period's pair.
// before the line is first acquired the same
// deadline runs from T0, the first driven period, whatever the pairs were:
// the recovery time of driving without an acquisition is a line loss, and
// it brakes and holds as one does.
static bool LineLossDue(RunStep* s, uint64_t now_us) {
  const LineTrack* track = &s->line_steer.track;
  if (!s->line_wait_armed) {
    s->line_wait_armed = true;
    s->line_wait_us = now_us;
  }
  const bool waited = !track->acquired && now_us >= s->line_wait_us &&
                      now_us - s->line_wait_us >= track->config.recovery_us;
  return !s->line_loss_stop &&
         (LineSteerLossExpired(&s->line_steer, now_us) || waited);
}

// Advanced handles Goal and line loss through its own stop path.
static bool BrakeOnCoreReasons(const RunStepConfig* c) {
  return c->brake_input && c->kind != kRunAdvanced;
}

static void LatchLineLoss(RunStep* s, const RunStepInput* in) {
  const RunStepConfig* c = &s->config;
  // Already stopping: the Goal's stop stays normal (the brake_input owner
  // counts its reasons while braking, so with it the reason is still found).
  const bool stopping = s->markers.gate.stop_requested || s->guard_output.stop;
  if (stopping && !BrakeOnCoreReasons(c)) {
    return;
  }
  s->line_loss_stop = true;
  // A period whose wheels or gyro are invalid keeps M0's encoder or gyro
  // fault first (step 13); with brake_input FindStopReasons raises it.
  if (!BrakeOnCoreReasons(c) && in->wheel_valid && in->gyro_valid) {
    FaultRaise(&s->fault, kFaultLineLost, (uint16_t)kTrackExpired, in->now_us);
  }
}

// the stop reasons of this driving period (see
// RunStepResult), latched for the run. With brake_input, a newly found
// abnormal reason also raises the fault M0's Velocity stop would have. In a
// period whose wheels or gyro are invalid, Velocity stops anyway and step
// 13 raises the encoder or gyro fault first, as in M0.
static void FindStopReasons(RunStep* s, bool course, uint16_t reverse,
                            bool sensors_valid, bool guard_usable,
                            bool plan_lost, uint64_t now_us) {
  const LineTrackOutput* t = &s->line_tracked;
  const RunGate* gate = &s->markers.gate;
  uint32_t found = 0;
  // the second run's plan refused (the clock going back, a
  // refused match or plan query) has no speed command left; brake in this
  // period on the existing marker latch, the second run's lost position.
  if (plan_lost) {
    found |= RUN_STOP_BIT(kRunStopMarkerLatch);
  }
  if (s->line_pairs_lost) {
    found |= RUN_STOP_BIT(kRunStopOptics);
  }
  const bool track_lost = t->stop_required && !guard_usable;
  if (track_lost || s->line_loss_stop) {
    found |= RUN_STOP_BIT(kRunStopLineLost);
  }
  if (course && gate->fault == kGateReverseFault) {
    found |= RUN_STOP_BIT(kRunStopReverse);
  } else if (course && (gate->fault == kGateInvalidInput ||
                        gate->fault == kGateEventExpired ||
                        gate->fault == kGateSequenceGap ||
                        gate->fault == kGateCaptureLost)) {
    // The section 4.2 latch: a capture failure, and an
    // expired Gate, a sequence gap or a capture loss before the Goal.
    found |= RUN_STOP_BIT(kRunStopMarkerLatch);
  } else if (course && gate->fault != kGateNoFault) {
    found |= RUN_STOP_BIT(kRunStopGateFault);
  } else if (course && gate->stop_requested) {
    found |= RUN_STOP_BIT(kRunStopGoal);
  }
  if (reverse != 0) {
    found |= RUN_STOP_BIT(kRunStopReverse);
  }
  s->new_stop_reasons = found & ~s->stop_reasons;
  s->stop_reasons |= found;
  const uint32_t fresh = s->new_stop_reasons;
  if (!BrakeOnCoreReasons(&s->config) || fresh == 0U || !sensors_valid) {
    return;
  }
  if ((fresh & RUN_STOP_BIT(kRunStopOptics)) != 0U) {
    FaultRaise(&s->fault, kFaultLineSample, (uint16_t)kRunStepNoPairDetail,
               now_us);
  }
  if ((fresh & RUN_STOP_BIT(kRunStopLineLost)) != 0U) {
    FaultRaise(&s->fault, kFaultLineLost,
               track_lost ? (uint16_t)t->status : (uint16_t)kTrackExpired,
               now_us);
  }
  if (course && gate->fault != kGateNoFault &&
      (fresh &
       (RUN_STOP_BIT(kRunStopReverse) | RUN_STOP_BIT(kRunStopMarkerLatch) |
        RUN_STOP_BIT(kRunStopGateFault))) != 0U) {
    FaultRaise(&s->fault, FaultFromGate(gate->fault), (uint16_t)gate->fault,
               now_us);
  }
  if (reverse != 0 && (fresh & RUN_STOP_BIT(kRunStopReverse)) != 0U) {
    FaultRaise(&s->fault, kFaultGateReverse, reverse, now_us);
  }
}

void RunStepObserveStop(const RunStep* s, RunStopInput* in) {
  if (s->config.speed_source != kRunSpeedWheel) {
    // Keep distance and the Start reference in the same frame.
    in->distance_m = s->published_distance_m;
  }
  in->yaw_rad_s = s->markers.gate.stop_yaw_rad_s;
  in->speed_target_m_s = s->profiled.speed_m_s;
  // RunStop takes this estimate only when it starts a normal Goal stop.
  const float goal_decel = s->goal_brake_min_decel_m_s2;
  in->goal_brake_time_s =
      goal_decel > 0
          ? fabsf((in->wheel_m_s[0] + in->wheel_m_s[1]) * .5f) / goal_decel
          : 0;
  in->start_m = s->markers.gate.start_m;
  in->start_seen = s->markers.gate.phase > kGateSeekingStart;
}

// The capture time belongs to the actual measurement, also when the tracker
// carries it across missing or rejected pairs.
static bool LineObservationFresh(const RunStep* s, uint64_t now_us) {
  const uint64_t captured_us = s->line_observation.captured_us;
  return s->line_pair_seen && captured_us <= now_us &&
         now_us - captured_us <= s->config.line->max_age_us;
}

// whether this period's line can steer a
// normal Goal stop. The tracker can carry an older observation across
// missing or rejected pairs, and keeps an inferred point valid while it
// recovers; neither steers the stop. The capture time belongs to the actual
// measurement, even when the most recently classified pair was saturated.
// An unusable line holds the heading in this period only (a pair gap of two
// periods after the Goal must not drop the line for the rest of the stop,
// hw350 Second 3).
static bool GoalLineUsable(const RunStep* s, const RunStepInput* in,
                           bool no_line, bool crossing) {
  return in->wheel_valid && in->gyro_valid && !no_line && !crossing &&
         LineObservationFresh(s, in->now_us) && s->line_observation.valid &&
         s->line_tracked.valid && !s->line_tracked.recovering;
}

// The owner's stop state after this period, from a copy: the same
// classification as the owner, including the reasons the Stop detects itself
// (the time limit) and the board's (the stop button) in this period. The
// owner advances the actual state. Without the owner's stop it is unknown.
static bool PredictStop(const RunStep* s, const RunStepInput* in,
                        RunStopState* state, bool* normal) {
  if (in->run_stop == NULL || in->stop_input == NULL) {
    return false;
  }
  RunStop stop = *in->run_stop;
  RunStopInput observation = *in->stop_input;
  observation.reasons |= s->stop_reasons;
  RunStepObserveStop(s, &observation);
  *state = RunStopStep(&stop, &observation);
  *normal = stop.normal;
  return true;
}

// The primary, basic and coordinate runs. The advanced run brakes for its
// Goal through its own stop path (its hold is AdvancedGoalHold).
static bool GoalBrakeLine(RunStep* s, const RunStepInput* in, bool no_line,
                          bool crossing) {
  if (!s->braking || !(s->stop_reasons & RUN_STOP_BIT(kRunStopGoal)) ||
      (s->config.kind != kRunPrimary && s->config.kind != kRunBasic &&
       s->config.kind != kRunPath) ||
      in->run_stop == NULL || in->stop_input == NULL ||
      s->goal_brake_line_lost) {
    return false;
  }
  // An abnormal reason ends the line steering for the rest of the stop.
  if (s->stop_reasons != RUN_STOP_BIT(kRunStopGoal)) {
    s->goal_brake_line_lost = true;
    return false;
  }
  if (!GoalLineUsable(s, in, no_line, crossing)) {
    return false;
  }
  RunStopState state = kRunStopRunning;
  bool normal = false;
  (void)PredictStop(s, in, &state, &normal);
  if (!normal) {
    s->goal_brake_line_lost = true;
  }
  return state == kRunStopBraking && normal;
}

// the Goal join runs only while the owner's stop stays
// normal in this period (a stop button or a time limit found in this
// period starts the abnormal brake from the unjoined command, as before).
// A caller without a stop owner (the Simulator's run, the Velocity Lab) has
// only this step's own reasons, which the caller checks.
static bool GoalStopStaysNormal(const RunStep* s, const RunStepInput* in) {
  RunStopState state = kRunStopRunning;
  bool normal = false;
  if (!PredictStop(s, in, &state, &normal)) {
    return true;
  }
  return state == kRunStopRunning || (state != kRunStopOff && normal);
}

static float SecondGoalDeceleration(RunStep* s, const RunStepInput* in,
                                    float wheel_speed_m_s) {
  const RunGate* gate = &s->markers.gate;
  if (!gate->stop_requested) {
    return 0;
  }
  const bool entering = !s->second_goal_seen && !s->second_brake_seeded;
  s->second_goal_seen = true;
  // The board keeps brake asserted once RunStop owns even a normal Goal.
  // An ownerless explicit brake has no normal Goal classification.
  const bool ownerless_brake =
      in->brake && (in->run_stop == NULL || in->stop_input == NULL);
  if ((!entering && s->goal_brake_min_decel_m_s2 == 0) || !in->wheel_valid ||
      !isfinite(wheel_speed_m_s) || gate->fault != kGateNoFault ||
      ownerless_brake || s->stop_reasons != RUN_STOP_BIT(kRunStopGoal) ||
      !GoalStopStaysNormal(s, in)) {
    return 0;
  }
  const RoutePlanConfig* plan = &s->config.plan->config;
  const float maximum = plan->goal_decel_max_m_s2;
  // At entry the seed is no faster than either the wheels or the last
  // command. After entry the reference can be faster than the wheels.
  const float speed_m_s =
      fmaxf(wheel_speed_m_s, entering ? 0.f : s->profiled.speed_m_s);
  const float remaining = gate->config.clear_goal_m +
                          RouteGoalBrakeDistance(plan) -
                          (gate->previous_m - gate->goal_m);
  const float requested =
      gate->brake_now || speed_m_s <= 0
          ? maximum
          : RouteGoalDeceleration(speed_m_s, remaining, maximum);
  if (entering) {
    float travel_s = speed_m_s > 0 ? speed_m_s / requested : 0;
    float deadline_cap = maximum;
    if (in->run_stop != NULL && in->stop_input != NULL) {
      const RunPolicy* policy = &in->run_stop->policy;
      travel_s = fminf(travel_s, RunStopGoalBrakeTimeLimit(policy, speed_m_s));
      deadline_cap = fmaxf(maximum, policy->a_decel_m_s2);
    }
    // The deadline may require the slot rate even with a lower Goal setting.
    // Keep that floor when the observed wheels slow before the reference.
    s->goal_brake_min_decel_m_s2 =
        travel_s > 0 ? fminf(deadline_cap, speed_m_s / travel_s) : maximum;
  }
  return fmaxf(requested, s->goal_brake_min_decel_m_s2);
}

// the advanced run's normal Goal stop
// keeps its own speed plan and stop path, and steers on the line as the
// other runs do: a period whose line is unusable, and every period from the
// low-speed end, holds the heading. From the Goal on: also
// while the gate clears the Goal, before the Goal reason is set. Only while
// the stop stays normal in this period: an abnormal stop found
// in this period, such as the stop button, steers as before.
static bool AdvancedGoalHold(const RunStep* s, const RunStepInput* in,
                             bool motion_enabled, bool finishing, bool no_line,
                             bool crossing) {
  return s->config.kind == kRunAdvanced && motion_enabled && finishing &&
         (s->stop_reasons & ~RUN_STOP_BIT(kRunStopGoal)) == 0U &&
         (s->goal_brake_line_lost ||
          !GoalLineUsable(s, in, no_line, crossing)) &&
         GoalStopStaysNormal(s, in);
}

static RunStepResult Result(const RunStep* s, bool record_ready, bool stepped) {
  RunStepResult r = {.left_iq_a = s->output.left_iq_a,
                     .right_iq_a = s->output.right_iq_a,
                     .enabled = s->output.enabled,
                     .holding = s->output.holding,
                     .end_after_hold = s->end_after_hold,
                     .record_ready = record_ready,
                     .gate_phase = s->markers.gate.phase,
                     .fault = s->fault,
                     .stepped = stepped,
#if HUIYA_ANCHOR_BEEP
                     .anchor_accepted = stepped && s->view.second_stepped &&
                                        s->second_run.match.accepted !=
                                            s->view.previous_accepted,
#endif
#if HUIYA_SLOW_BEEP
                     .slowdown_started = stepped && s->view.slowdown_started,
#endif
                     .stop_reasons = s->stop_reasons,
                     .new_stop_reasons = s->new_stop_reasons,
                     .braking = s->braking,
                     .total_ticks = s->total_ticks,
                     .pair_repeats = s->pair_repeats,
                     .pair_skips = s->pair_skips};
  memcpy(r.stage_ticks, s->stage_ticks, sizeof(r.stage_ticks));
  return r;
}

// Not set up, or a period without its inputs: a zero command and a fault.
// On a course a period without a held pair is not refused: it is
// a period whose pair is refused, so the pair watch runs from T0. The
// Velocity Lab (not a course) keeps the input fault.
static RunStepResult Refuse(RunStep* s, const RunStepInput* in) {
  const uint64_t now_us = in != NULL ? in->now_us : 0;
  s->output = (VelocityOutput){0};
  s->profiled = (SpeedProfileOutput){0};
  s->mixed = (YawReferenceOutput){0};
  s->steering_record.previous_valid = false;
  s->record_ready = false;
  s->end_after_hold = false;
  s->new_stop_reasons = 0;
  s->braking = false;
  s->goal_brake_line_active = false;
  s->goal_yaw_known = false;
  s->goal_yaw_blending = false;
  memset(s->stage_ticks, 0, sizeof(s->stage_ticks));
  s->total_ticks = 0;
  FaultRaise(&s->fault,
             Initialized(s) ? kFaultVelocityInput : kFaultVelocityNotReady,
             in == NULL          ? 1U
             : in->frame == NULL ? 2U
                                 : 0U,
             now_us);
  return Result(s, false, false);
}

static void RecordSteering(RunStep* s, const VelocityInput* in,
                           bool path_tracking) {
  RunSteeringRecord* r = &s->steering_record;
  const unsigned gates = s->markers.gate.gates;
  const bool goal = gates == 2U;
  if (in->enable && s->line_pair_accepted && s->line_observation.valid &&
      !s->line_tracked.recovering && !s->markers.crossing.active) {
    RunLineOffsetPeak* peak = &r->line[gates];
    const float y = s->line_observation.y_m;
    if (peak->samples++ == 0U || fabsf(y) > fabsf(peak->peak_y_m)) {
      peak->peak_y_m = y;
      peak->peak_distance_m = s->pair_distance_m;
    }
    if (gates == 1U) {
      if (path_tracking) {
        const RunSteeringCurvature curvature =
            fabsf(s->path_output.curvature_per_m) <= 1.f
                ? kRunSteeringNearStraight
                : kRunSteeringCurve;
        RunLineOffsetStats* stats = &r->lap_line[curvature];
        if (stats->samples++ == 0U || fabsf(y) > fabsf(stats->peak_y_m)) {
          stats->peak_y_m = y;
        }
        stats->sum_y_m += y;
      } else {
        ++r->lap_without_curvature;
      }
    }
  }
  const bool valid = in->enable && in->command_valid;
  if (goal && valid && r->previous_valid && in->command_us > r->previous_us) {
    const float delta = fabsf(in->yaw_ref_rad_s - r->previous_yaw_rad_s);
    ++r->goal_deltas;
    if (delta > r->max_goal_delta_rad_s) {
      r->max_goal_delta_rad_s = delta;
    }
    if (!r->goal_seen) {
      r->goal_pair_valid = true;
      r->before_goal_rad_s = r->previous_yaw_rad_s;
      r->at_goal_rad_s = in->yaw_ref_rad_s;
      r->goal_gap_us = (uint32_t)(in->command_us - r->previous_us);
    }
  }
  r->goal_seen = goal;
  r->previous_valid = valid;
  r->previous_yaw_rad_s = in->yaw_ref_rad_s;
  r->previous_us = in->command_us;
}

// in a normal stop from the Goal on, the
// period that starts the line's own command after the curvature steering
// (the path, or the secondary line correction) or a heading hold
// does not jump to the line's command. The command ramps from the last one at the line
// correction slew of the second runs (YawReferenceConfig.line_slew_rad_s2,
// 100 rad/s^2: a 7.5 rad/s step takes 75 ms) until it meets the line's.
// Leaving the line (heading hold, low-speed end, abnormal stop) stays
// immediate as before.
static void BlendGoalYaw(RunStep* s, bool window, RunYawSource source) {
  if (window && s->mixed.valid && source == kRunYawSourceLine) {
    if (s->goal_yaw_known && s->goal_yaw_source != kRunYawSourceLine) {
      s->goal_yaw_blending = true;
    }
    if (s->goal_yaw_blending) {
      const float limit = s->config.steer.yaw.line_slew_rad_s2 * .001f;
      const float delta = s->mixed.yaw_rad_s - s->goal_yaw_rad_s;
      if (fabsf(delta) <= limit) {
        s->goal_yaw_blending = false;
      } else {
        s->mixed.yaw_rad_s = s->goal_yaw_rad_s + copysignf(limit, delta);
        s->mixed.limited = true;
      }
    }
  } else {
    s->goal_yaw_blending = false;
  }
  s->goal_yaw_source = source;
  s->goal_yaw_known = s->mixed.valid;
  s->goal_yaw_rad_s = s->mixed.valid ? s->mixed.yaw_rad_s : 0;
}

// the period that switches a coordinate run to the line or back
// (second.line_fallback) changes the yaw reference's mode and its request.
// Like BlendGoalYaw, the command ramps from the last period's final command
// at the line correction slew until it meets the new one. A heading hold
// (settling) or an unusable command ends the ramp at once. Off: no change.
// the ramp also starts when the steering source
// itself swaps between the path and the line's primary steering (a lost
// projection with a held line, before any switch), not only when the
// hiding changes.
static void BlendFallbackYaw(RunStep* s, bool ramp_allowed, bool path_steering,
                             bool swap_counts) {
  if (s->config.kind != kRunPath ||
      s->config.line_fallback == kRunLineFallbackOff) {
    return;
  }
  // the run's first period on the path (normal Start alignment) is
  // not a swap; it steers as with value 0.
  const bool swapped = swap_counts && s->fallback_path_steered &&
                       path_steering != s->fallback_path_steering;
  s->fallback_path_steering = path_steering;
  s->fallback_path_steered = s->fallback_path_steered || path_steering;
  if (!ramp_allowed || !s->mixed.valid) {
    s->fallback_yaw_blending = false;
  } else {
    if ((s->line_fallback_changed || swapped) && s->fallback_yaw_known) {
      s->fallback_yaw_blending = true;
    }
    if (s->fallback_yaw_blending) {
      const float limit = s->config.steer.yaw.line_slew_rad_s2 * .001f;
      const float delta = s->mixed.yaw_rad_s - s->fallback_yaw_rad_s;
      if (fabsf(delta) <= limit) {
        s->fallback_yaw_blending = false;
      } else {
        s->mixed.yaw_rad_s = s->fallback_yaw_rad_s + copysignf(limit, delta);
        s->mixed.limited = true;
      }
    }
  }
  s->fallback_yaw_known = s->mixed.valid;
  s->fallback_yaw_rad_s = s->mixed.valid ? s->mixed.yaw_rad_s : 0;
}

RunStepResult RunStepStep(RunStep* s, const RunStepInput* in,
                          RunRecordMessage* record) {
  if (s == NULL) {
    return (RunStepResult){0};
  }
  if (!Initialized(s) || in == NULL ||
      (in->frame == NULL && !s->config.course)) {
    return Refuse(s, in);
  }
  const RunStepConfig* c = &s->config;
  const uint64_t now_us = in->now_us;
  const bool course = c->course;
  const bool second_mode = SecondKind(c->kind);
  // A step whose plan was refused (M0 exception), or a second run whose
  // start refused its matching, tracks the line but never drives: its
  // command stays zero even if the caller enables it.
  const bool motion_enabled =
      in->enable && s->startable && (!second_mode || s->matching_ready);
  const bool fusion_mode = c->speed_source != kRunSpeedWheel;
  const bool path_mode = PathKind(c->kind);
  const bool opt_mode = c->kind == kRunAdvanced;
  const int mode = c->secondary_steering ? 1 : 0;
  const double radius = c->wheel_radius_m;
  const float gyro_rad_s = in->gyro_rad_s[2];
  memset(&s->view, 0, sizeof(s->view));
  s->record_ready = false;
  s->new_stop_reasons = 0;
  s->braking = false;
  memset(s->stage_ticks, 0, sizeof(s->stage_ticks));
  const uint32_t started = Tick(s);
  uint32_t mark = started;
  // 2. Speed estimation and the selected speed source.
  if (now_us != 0) {
    AccelForwardInput accel_input = {
        .timestamp_us = (uint32_t)now_us,
        .accel_timestamp_us = in->accel_us,
        .gyro_timestamp_us = (uint32_t)in->gyro_us,
        .accel_m_s2 = {in->accel_m_s2[0], in->accel_m_s2[1], in->accel_m_s2[2]},
        .gyro_rad_s = {in->gyro_rad_s[0], in->gyro_rad_s[1],
                       in->yaw_blended ? in->imu_yaw_rad_s : gyro_rad_s},
        .accel_valid = in->accel_valid,
        .gyro_valid = in->gyro_valid};
    if (in->fusion_sensor_frame) {
      ImuSensorToBody(accel_input.accel_m_s2);
      ImuSensorToBody(accel_input.gyro_rad_s);
    }
    (void)AccelForwardStep(&s->accel_forward, &accel_input,
                           &s->accel_corrected);
    if (course && motion_enabled && !s->speed_source_ready) {
      // New run's drive-inhibited stationary calibration is complete. Never
      // latch wheel fallback from the deliberately invalid pre-calibration
      // IMU. Carry selected cumulative distance across a new run, not
      // raw/fused absolute estimator integrals. No reset while moving.
      // Run time, not a set-up: speed_source_ready keeps the source's own
      // result and an unready source leaves the selected speed invalid.
      (void)InitSpeedSelection(s, (uint32_t)now_us - 1000U,
                               s->published_distance_m);
      // The calibrated run starts a new pair sequence and pair distance.
      ForgetPairs(s);
    }
    const float encoder_speed = in->wheel_speed_m_s;
    const SpeedEstimateInput estimate_input = {
        .timestamp_us = (uint32_t)now_us,
        .accel_timestamp_us = in->accel_us,
        .encoder_timestamp_us = (uint32_t)in->wheel_us,
        .accel_m_s2 = s->accel_corrected.forward_m_s2,
        .encoder_m_s = encoder_speed,
        .accel_valid = s->accel_corrected.valid,
        .encoder_valid = in->wheel_valid};
    (void)SpeedEstimateStep(&s->speed_estimator, &estimate_input,
                            &s->speed_estimated);
    if (s->speed_source_ready) {
      const uint32_t source_elapsed_us =
          (uint32_t)now_us - s->speed_source.timestamp_us;
      if (fusion_mode &&
          source_elapsed_us > s->speed_source.config.max_step_us &&
          source_elapsed_us < UINT32_C(0x80000000)) {
        // Resume from wheel counts, including travel during the missed cycle.
        if (!s->speed_source.fallback_latched) {
          s->speed_source.fallback_reason = in->imu_wheel_brake
                                                ? kSpeedSourceImuBrake
                                                : kSpeedSourceEstimateStale;
          s->speed_source.fallback_latched = true;
          // No fusion covered the late interval. Use the last finite count
          // even when it was held on the preceding fused period.
          s->speed_source.has_encoder_distance =
              s->speed_source.last_encoder_count_finite;
        }
        s->speed_source.previous_valid = false;
        s->speed_source.timestamp_us = (uint32_t)now_us - 1U;
      }
      const SpeedSourceInput source_input = {
          .timestamp_us = (uint32_t)now_us,
          .encoder_timestamp_us = (uint32_t)in->wheel_us,
          .accel_timestamp_us = in->accel_us,
          .estimate_timestamp_us = (uint32_t)now_us,
          .encoder_m_s = encoder_speed,
          .encoder_distance_m = in->wheel_distance_m,
          .encoder_valid = in->wheel_valid,
          .accel_valid = s->accel_corrected.valid,
          .imu_wheel_brake = in->imu_wheel_brake,
          .estimate = s->speed_estimated};
      (void)SpeedSourceStep(&s->speed_source, &source_input,
                            &s->speed_selected);
    }
  }
  Lap(s, kRunStepStageSpeed, &mark);
  // 3. The line-loss deadline before this period's pair, then line
  // tracking on the pair, if accepted, and the pair watch.
  const bool line_loss_due = course && motion_enabled && LineLossDue(s, now_us);
  // Preserve the pre-pair deadline check. An advanced run that expects a
  // guard verdict must wait for it before latching the common line stop.
  const bool defer_line_loss = line_loss_due && AdvancedGuardExpected(s);
  if (line_loss_due && !defer_line_loss) {
    LatchLineLoss(s, in);
  }
  if (!course || !motion_enabled) {
    // the wait for the first line counts driven time only.
    s->line_wait_armed = false;
  }
  const uint32_t previous_pair_id = s->line_pair_id;
  const bool pair_ordered = s->line_pair_seen && !s->line_pair_order_free;
  SampleLine(s, in);
  PairWatch(s, now_us, motion_enabled);
  if (motion_enabled && !s->line_pair_accepted) {
    ++s->pair_repeats;
  } else if (motion_enabled && pair_ordered) {
    s->pair_skips += s->line_pair_id - previous_pair_id - 1U;  // Forward ID.
  }
  Lap(s, kRunStepStageLine, &mark);
  bool guard_usable = false;
  if (course && motion_enabled) {
    if (fusion_mode && s->speed_selected.valid) {
      // Course runs are forward only. Suppress sub-mm standstill noise
      // without altering the estimator's signed distance contract.
      s->published_distance_m =
          fmaxf(s->published_distance_m, (float)s->speed_selected.distance_m);
    }
    const float encoder_m =
        fusion_mode ? s->published_distance_m : (float)in->wheel_distance_m;
    float measured_speed =
        fusion_mode
            ? s->speed_selected.speed_m_s
            : (float)((in->left_rad_s * radius + in->right_rad_s * radius) *
                      .5);
    if (s->markers.gate.hold_from_first_still) {
      // The largest wheel magnitude checks both wheels independently of the
      // speed source selected for driving. An invalid sample cannot start
      // the hold but still allows the gate to use its distance observation.
      const float left = (float)(in->left_rad_s * radius);
      const float right = (float)(in->right_rad_s * radius);
      const bool valid = in->wheel_valid && in->gyro_valid && isfinite(left) &&
                         isfinite(right);
      measured_speed =
          valid ? fmaxf(fabsf(left), fabsf(right)) : kRunStopStillWheelMS;
    }
    const bool motion_valid = in->wheel_valid && in->gyro_valid &&
                              (!fusion_mode || s->speed_selected.valid);
    // A complete pair can supply marker evidence even if steering is held.
    const bool marker_pair =
        s->line_pair_verdict == kRunPairAccepted &&
        (s->line_pair_accepted || s->line_tracked.held_uncertain);
    const float pair_m = marker_pair
                             ? PairDistance(s, in, encoder_m, fusion_mode)
                             : s->pair_distance_m;
    // 5. Dedicated markers, crossing and gate (synchronous in M0).
    // The pair is the last accepted one: RunMarkers classifies only when
    // this period accepted it, and otherwise only holds the crossing.
    const float second_m =
        second_mode ? SecondDistance(s, encoder_m) : encoder_m;
    const SecondGoalContext goal = {s, second_m, now_us};
    RunMarkersStep(&s->markers, in->marker_reflection, &s->line_pair_frame,
                   s->marker_feature_output.reflection, &s->line_tracked,
                   encoder_m, pair_m, measured_speed, gyro_rad_s,
                   in->frame_gyro_rad_s, now_us, motion_valid, marker_pair,
                   in->marker_missing, !s->line_pairs_lost,
                   second_mode ? CheckSecondGoal : NULL, &goal);
    Lap(s, kRunStepStageMarkers, &mark);
    if (second_mode) {
      const RouteMatch* match = &s->second_run.match;
      const bool slow_held = s->second_run.slow_hold;
      const uint32_t corrections =
          match->accepted_corner + match->accepted_cross;
      guard_usable = SecondStep(s, in, encoder_m, second_m);  // 6-8.
      SlowHoldStep(s, slow_held, corrections);
      Lap(s, kRunStepStageSecond, &mark);
    } else {
      RecordSnapshot(s, in, encoder_m, motion_valid, record);  // 9.
      Lap(s, kRunStepStageRecord, &mark);
    }
  }
  if (defer_line_loss && !guard_usable) {
    LatchLineLoss(s, in);
  }
  // The stop reasons of a driving period, then whether it brakes: a stop
  // request, or (brake_input) a reason this step found itself, so the
  // period that finds a line loss already brakes instead of losing the
  // command. A plan refused once a stop already owns the speed target
  // (RunStop braking, or this run braking since the last period) is not a
  // new reason: a small roll back after the Goal stop keeps it normal.
  // 
  if (motion_enabled) {
    const bool core_stopping =
        opt_mode && (s->markers.gate.stop_requested || s->guard_output.stop ||
                     s->line_loss_stop);
    FindStopReasons(s, course, ReverseWatch(s, in),
                    in->wheel_valid && in->gyro_valid, guard_usable,
                    second_mode && c->brake_input && s->second_run.fault &&
                        !core_stopping && !in->brake && !s->second_brake_seeded,
                    now_us);
  } else {
    s->reverse_armed = false;
  }
  uint32_t braking_reasons = s->stop_reasons;
  if (opt_mode) {
    // Goal and the latched line-loss stop already have a speed target.
    // Reverse is an immediate cut by RunStop.
    braking_reasons &=
        ~(RUN_STOP_BIT(kRunStopGoal) | RUN_STOP_BIT(kRunStopReverse));
    if (s->line_loss_stop) {
      braking_reasons &= ~RUN_STOP_BIT(kRunStopLineLost);
    }
  }
  s->braking =
      c->brake_input && motion_enabled && (in->brake || braking_reasons != 0U);
  const bool braking = s->braking;
  const bool centered_goal = course && second_mode && motion_enabled &&
                             c->plan->config.goal_decel_max_m_s2 > 0;
  const float wheel_center_speed =
      (float)((in->left_rad_s * radius + in->right_rad_s * radius) * .5);
  const float goal_decel =
      centered_goal ? SecondGoalDeceleration(s, in, wheel_center_speed) : 0;
  // After the Goal ramp has started, keep its reference on an abnormal stop
  // and finish the ramp with the base deceleration.
  const bool goal_ramp_active =
      s->second_brake_seeded && s->goal_brake_min_decel_m_s2 > 0;
  // 10. Speed target. A braking second run leaves the plan speed for its
  // stop profile. Capture the slot limits at the first enabled period. A
  // normal stop adapts the deceleration each period.
  if ((c->brake_input || centered_goal) && motion_enabled && second_mode &&
      s->seed_profile && s->controller.fault == kVelocityNoFault) {
    SpeedProfileConfig limits = in->profile;
    const float plan_decel = c->plan->effective_decel_m_s2;
    if (isfinite(plan_decel) && plan_decel > limits.decel_m_s2) {
      limits.decel_m_s2 = plan_decel;
    }
    // Also clears the last run's command, so a run braking from its first
    // period seeds at 0.
    if (!InitProfile(s, &limits, 0)) {
      FaultRaise(&s->fault, kFaultVelocityInput, 3U, now_us);
    }
    s->seed_profile = false;
  }
  if (motion_enabled && second_mode && !braking && goal_decel == 0 &&
      !goal_ramp_active) {
    s->profiled = (SpeedProfileOutput){
        .speed_m_s = s->second_output.speed_m_s,
        .acceleration_m_s2 = s->second_output.acceleration_m_s2,
        .valid = s->second_output.valid &&
                 (!c->brake_input || s->profile.initialized)};
  } else if (motion_enabled && s->controller.fault == kVelocityNoFault) {
    if (second_mode && !s->second_brake_seeded) {
      // Switching from the plan cannot raise the reference or drive a rollback.
      const SpeedProfileConfig limits = s->profile.config;
      const float seed =
          fmaxf(0, fminf(s->profiled.speed_m_s, wheel_center_speed));
      if (!s->profile.initialized || !InitProfile(s, &limits, seed)) {
        s->profile = (SpeedProfile){0};
        s->profiled = (SpeedProfileOutput){0};
        FaultRaise(&s->fault, kFaultVelocityInput, 3U, now_us);
      }
      s->second_brake_seeded = true;
    } else if (s->seed_profile) {
      // The limits are a run input, checked at Init with the value given
      // then. A refused value here (changed since) leaves the profile output
      // invalid, so Velocity outputs zero, and is reported as an input fault.
      const float seed =
          (float)((in->left_rad_s * radius + in->right_rad_s * radius) * .5);
      if (!InitProfile(s, &in->profile, seed)) {
        FaultRaise(&s->fault, kFaultVelocityInput, 3U, now_us);
      }
      s->seed_profile = false;
    }
    float target = braking || goal_ramp_active ||
                           (course && (s->markers.gate.stop_requested ||
                                       s->line_loss_stop))
                       ? 0
                       : in->speed_m_s;
    if (mode == 0) {
      target = LineSteerSpeedLimit(&s->line_steer, target);
    }
    if (second_mode && target == 0 && s->second_output.valid &&
        s->second_output.target_m_s > 0) {
      // The brake profile can replace a still-positive SecondRun target.
      ++s->second_run.slow_periods[kSlowStop];
    }
    const float base_decel = s->profile.config.decel_m_s2;
    if (goal_decel > 0) {
      s->profile.config.decel_m_s2 = goal_decel;
    }
    (void)SpeedProfileStep(&s->profile, target, .001f, &s->profiled);
    s->profile.config.decel_m_s2 = base_decel;
  } else {
    s->profiled = (SpeedProfileOutput){0};
  }
  Lap(s, kRunStepStageTarget, &mark);
  // 11. Yaw reference.
  // before the course run first acquires the line
  // it drives on the path curvature with no line correction, a valid
  // command, and the crossing hold does not steer; the deadline from T0
  // brakes it if no line comes.
  const bool no_line = course && !s->line_steer.track.acquired;
  const bool crossing = course && s->markers.crossing.active && !no_line;
  const bool finishing = course && s->markers.gate.phase >= kGateClearing;
  const bool goal_line = GoalBrakeLine(s, in, no_line, crossing);
  const bool path_tracking =
      path_mode && s->path_output.valid && !finishing && !braking;
  const bool approaching =
      second_mode &&
      (!s->second_run.match.anchored || (path_mode && !s->route_start.aligned));
  const float path_curvature = path_tracking ? s->path_output.curvature_per_m
                               : goal_line   ? 0
                                             : in->curvature_per_m;
  // the line-loss stop (course only) brakes as braking does.
  const bool line_loss_stop = course && s->line_loss_stop;
  const bool stopping =
      braking || line_loss_stop ||
      (course && (s->markers.gate.stop_requested || s->guard_output.stop));
  // follow a usable line during a normal Goal brake. Other
  // braking and the low-speed settling mix hold the yaw reference at zero.
  const bool low_speed =
      stopping &&
      VelocityStopSettling(&s->controller, s->profiled.speed_m_s,
                           (float)in->left_rad_s, (float)in->right_rad_s);
  const bool advanced_goal_hold =
      AdvancedGoalHold(s, in, motion_enabled, finishing, no_line, crossing);
  const bool settling = (braking && !goal_line) || line_loss_stop ||
                        advanced_goal_hold || low_speed;
  // The low-speed end of a Goal stop holds the heading for the rest of the
  // stop, also when it begins in a period whose line is unusable: wheels rolling faster again do not resume the line.
  if ((goal_line && settling) ||
      (low_speed && (s->stop_reasons & RUN_STOP_BIT(kRunStopGoal)) != 0U)) {
    s->goal_brake_line_lost = true;
  }
  // what this period's yaw command is made from.
  RunYawSource source = kRunYawSourceHold;
  if (mode == 0 && !second_mode) {
    // The primary run steers through the code the robot's "T:Line" runs.
    const LineSteerCommandInput steer_input = {
        .speed_m_s = s->profiled.speed_m_s,
        .path_curvature_per_m = path_curvature,
        .line_bias_rad_s = in->line_bias_rad_s,
        .crossing_yaw_rad_s = s->markers.crossing.yaw_rad_s,
        .drive_permitted = motion_enabled,
        .crossing = crossing,
        .settling = settling,
        .no_line = no_line,
        .line_fresh = LineObservationFresh(s, now_us)};
    LineSteerCommandOutput steered;
    (void)LineSteerCommand(&s->line_steer, &steer_input, .001f, &steered);
    s->line_steering = steered.steering;
    s->mixed = steered.yaw;
    source = !settling && !no_line ? kRunYawSourceLine : kRunYawSourceHold;
  } else {
    const bool measured = motion_enabled && s->line_observation.valid &&
                          !s->line_tracked.recovering && !crossing;
    (void)LineFollowStep(
        &s->line_steer.follower,
        s->line_tracked.x_m +
            (path_tracking ? s->path_output.line_shift_x_m : 0),
        s->line_tracked.y_m +
            (path_tracking ? s->path_output.line_shift_y_m : 0),
        s->line_tracked.valid, measured, s->profiled.speed_m_s, path_curvature,
        s->line_observation.captured_us, LineObservationFresh(s, now_us),
        &s->line_steering);
    // An expired line also makes primary steering invalid. While the
    // advanced guard owns the run, keep a curvature command in that case
    // so a temporary path dropout cannot bypass its stop deadlines.
    const bool guard_steering =
        AdvancedGuardExpected(s) && !path_tracking && !crossing &&
        (!s->line_tracked.valid || !s->line_steering.valid);
    const bool secondary_steering = settling || no_line || guard_steering ||
                                    (!approaching && !finishing && mode == 1 &&
                                     (!path_mode || path_tracking));
    // Reverse is available solely for the existing speed-loop experiment with
    // secondary line gain zero; it is not reverse line-following support.
    const bool reverse_speed_test =
        mode == 1 && c->steer.yaw.line_gain == 0 && s->profiled.speed_m_s < 0;
    const float line_request =
        crossing && !path_tracking ? s->markers.crossing.yaw_rad_s
        : secondary_steering       ? s->line_steering.correction_rad_s
                                   : s->line_steering.primary_rad_s;
    const YawReferenceInput request = {
        .speed_ref_m_s = s->profiled.speed_m_s,
        .curvature_per_m = settling ? 0 : path_curvature,
        .line_rad_s = line_request + in->line_bias_rad_s,
        .mode = secondary_steering ? kYawSecondary : kYawPrimary,
        .line_valid =
            (!settling && !no_line &&
             !(path_tracking && (crossing || opt_mode)) &&
             (crossing ||
              ((!secondary_steering ? s->line_tracked.valid
                                    : s->line_observation.valid &&
                                          !s->line_tracked.recovering) &&
               (s->line_steering.valid || reverse_speed_test)))),
        .enable = motion_enabled};
    (void)YawReferenceStep(&s->line_steer.reference, &request, .001f,
                           &s->mixed);
    source = settling ? kRunYawSourceHold
             : !secondary_steering && !crossing && request.line_valid
                 ? kRunYawSourceLine
                 : kRunYawSourceCurvature;
  }
  s->goal_brake_line_active = goal_line && !settling && s->mixed.valid;
  if (goal_line && !s->mixed.valid) {
    // An unusable steering result must leave a valid brake command. It
    // holds the heading in this period only.
    const YawReferenceInput hold = {.speed_ref_m_s = s->profiled.speed_m_s,
                                    .mode = kYawSecondary,
                                    .enable = motion_enabled};
    (void)YawReferenceStep(&s->line_steer.reference, &hold, .001f, &s->mixed);
    source = kRunYawSourceHold;
  }
  // a normal stop from the Goal on (the gate past the Goal,
  // no abnormal reason) joins the line without a step.
  const bool goal_window =
      finishing && motion_enabled && !line_loss_stop && !settling &&
      (s->stop_reasons & ~RUN_STOP_BIT(kRunStopGoal)) == 0U &&
      (goal_line || GoalStopStaysNormal(s, in));
  BlendGoalYaw(s, goal_window, source);
  // only while driving normally; an abnormal stop stays immediate.
  BlendFallbackYaw(s,
                   motion_enabled && !settling && !line_loss_stop &&
                       (s->stop_reasons & ~RUN_STOP_BIT(kRunStopGoal)) == 0U,
                   path_tracking, !finishing && !braking && !crossing);
  const RouteForceModel* force_model =
      opt_mode && path_tracking && !stopping && !approaching
          ? c->plan->config.force_model
          : NULL;
  if (force_model != NULL && s->mixed.valid) {
    // The planned speed, not the wheels: wheels that count high (slip,
    // braking) must not cut the nominal turn. The speed loop holds the
    // wheels at this command, so the real speed is not above it.
    const float speed = s->profiled.speed_m_s;
    const float yaw =
        RouteForceLimitTrackingYaw(force_model, speed, s->mixed.yaw_rad_s);
    if (yaw != s->mixed.yaw_rad_s) {
      s->mixed.yaw_rad_s = yaw;
      s->mixed.limited = true;
    }
  }
  Lap(s, kRunStepStageYaw, &mark);
  // 12. Body speed and yaw rate to left/right Iq. A braking period needs
  // only its wheels and gyro: neither the line, the optical pairs nor the
  // marker part invalidate its command.
  const VelocityInput input = {
      .speed_ref_m_s = s->profiled.speed_m_s,
      .acceleration_ref_m_s2 = s->profiled.acceleration_m_s2,
      .yaw_ref_rad_s = s->mixed.yaw_rad_s,
      .left_rad_s = (float)in->left_rad_s,
      .right_rad_s = (float)in->right_rad_s,
      .gyro_rad_s = gyro_rad_s,
      .command_us = now_us,
      .encoder_us = in->wheel_us,
      .gyro_us = in->gyro_us,
      .use_body_speed = !stopping && fusion_mode && s->speed_selected.valid,
      .body_speed_m_s = s->speed_selected.speed_m_s,
      .body_speed_us = now_us,
      .command_valid =
          s->mixed.valid && s->profiled.valid &&
          (braking || (!s->line_pairs_lost && (!course || s->markers.valid))),
      .encoder_valid = in->wheel_valid,
      .gyro_valid = in->gyro_valid,
      .actuator_limited = c->body_sat_hold && !stopping && in->actuator_limited,
      .drive_permitted = true,
      .stopping = stopping,
      .brake_force_priority = s->goal_brake_line_active ||
                              (goal_decel > 0 && s->markers.gate.brake_now),
      .force_model = force_model,
      .enable = motion_enabled};
  (void)VelocityStep(&s->controller, &input, now_us, &s->output);
  if (course && c->kind == kRunPath) {
    RecordSteering(s, &input, path_tracking);
  }
  // 13. The fault code of a Velocity fault and the stop after a hold.
  if (s->output.fault != kVelocityNoFault) {
    uint16_t code = FaultFromVelocity(s->output.fault);
    uint16_t detail = (uint16_t)s->output.fault;
    if (!input.encoder_valid) {
      code = kFaultEncoder;
    } else if (!input.gyro_valid) {
      code = kFaultGyro;
    } else if (s->line_pairs_lost) {
      code = kFaultLineSample;
      detail = kRunStepNoPairDetail;
    } else if (s->line_tracked.stop_required) {
      code = kFaultLineLost;
      detail = (uint16_t)s->line_tracked.status;
    } else if (course && s->markers.gate.fault != kGateNoFault) {
      code = FaultFromGate(s->markers.gate.fault);
      detail = (uint16_t)s->markers.gate.fault;
    }
    FaultRaise(&s->fault, code, detail, now_us);
  }
  // With brake_input the stop state machine turns the drive off.
  s->end_after_hold =
      course && s->output.holding &&
      (s->guard_output.stop || (line_loss_stop && !BrakeOnCoreReasons(c)));
  Lap(s, kRunStepStageVelocity, &mark);
  s->total_ticks = mark - started;
  return Result(s, s->record_ready && record != NULL, true);
}
