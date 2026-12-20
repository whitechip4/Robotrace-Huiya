#include "second_run.h"

#include <math.h>

_Static_assert(sizeof(SecondRunHeading) == 8, "Heading history entry budget");

static const float kRegulationLaunchDistanceM = 1.0f;  // Rule 3-3.
// adopted the slowdown. The margin is provisional.
static const float kMissedStartMarginM = .04f;

// 仮の値。実機の測定の後に決め直す。
static const float kGoalEarlyMarginRatio = .05f;
// e_pos from (b).
static const float kGoalDistanceScaleError = .01f;
static const float kGoalPositionErrorM = .03f;
static const float kGoalStopBudgetM = .70f;
// The recovering cap before SecondRunSetSlowSpeed (main's; SE/11, Cur/05).
static const float kSecondRunDefaultSlowSpeed = .5f;

static float GoalPositionTolerance(float goal_m) {
  return kGoalDistanceScaleError * (goal_m + kGoalStopBudgetM) +
         kGoalPositionErrorM;
}

// otherwise: the answer without a usable progress or Goal distance.
static bool GoalInRange(float progress_m, float goal_m, bool both_points,
                        bool otherwise) {
  if (!isfinite(progress_m) || !isfinite(goal_m) || goal_m <= 0) {
    return otherwise;
  }
  const float e_pos = GoalPositionTolerance(goal_m);
  if (both_points) {
    return progress_m >= goal_m - e_pos - kGoalEarlyMarginRatio * goal_m;
  }
  return progress_m >= goal_m - e_pos && progress_m <= goal_m + e_pos;
}

bool SecondRunGoalInRange(float progress_m, float goal_m, bool both_points) {
  return GoalInRange(progress_m, goal_m, both_points, both_points);
}

// The distance the route match takes for a wheel distance:
// one more than 1 mm behind the match's waits at the match's. SecondRunStep
// and the Goal judging use the same one.
static bool BehindTheMatch(const SecondRun* r, float encoder_m) {
  return r->match.have_step && isfinite(encoder_m) &&
         encoder_m + .001f < r->match.raw_m;
}

// position_m: judge where the candidate was instead of where the car is now;
// NULL for the car, as before. The way since then is in this run's
// distance, so it comes off before the progress is mapped to the record's,
// whose scale against the plan differs by segment on X.
static bool AcceptGoal(const SecondRun* r, float encoder_m, uint64_t now_us,
                       bool both_points, bool otherwise,
                       const float* position_m) {
  if (BehindTheMatch(r, encoder_m)) {
    encoder_m = r->match.raw_m;
  }
  const float past_m = position_m == NULL ? 0.0f : encoder_m - *position_m;
  float progress, source_progress;
  if (!r->ready || r->fault || !r->match.anchored || r->match.route == NULL ||
      !RouteMatchPredictGateProgress(&r->match, encoder_m, now_us, &progress) ||
      !RoutePlanSourceProgress(r->plan, progress - past_m, &source_progress)) {
    return otherwise;
  }
  const RouteRecord* record = r->match.route;
  const float goal_m = record->goal_m - record->start_m;
  if (GoalInRange(source_progress, goal_m, both_points, otherwise)) {
    return true;
  }
  // X can recover a one-point Goal pushed past the upper
  // limit by a correction. The Start reference cannot admit an earlier Goal.
  const bool advanced_late =
      r->advanced_goal_start_fallback && !both_points &&
      source_progress > goal_m + GoalPositionTolerance(goal_m);
  // N and C with line anchors can recover at either limit.
  float start_progress, start_source;
  return (r->match.line_anchor || advanced_late) &&
         RouteMatchPredictStartProgress(&r->match, encoder_m, now_us,
                                        &start_progress) &&
         RoutePlanSourceProgress(r->plan, start_progress - past_m,
                                 &start_source) &&
         GoalInRange(start_source, goal_m, both_points, otherwise);
}

bool SecondRunAcceptGoal(const SecondRun* r, float encoder_m, uint64_t now_us,
                         bool both_points) {
  return AcceptGoal(r, encoder_m, now_us, both_points, both_points, NULL);
}

bool SecondRunAcceptLoneGoal(const SecondRun* r, float encoder_m,
                             float position_m, uint64_t now_us,
                             bool goal_length) {
  return AcceptGoal(r, encoder_m, now_us, false, goal_length, &position_m);
}

static bool RecordCrossNearGoal(const RouteRecord* record) {
  const float goal_m = record->goal_m - record->start_m;
  const float near_m = 2.0f * GoalPositionTolerance(goal_m);
  for (size_t i = 0; i < record->event_count; ++i) {
    const RouteEvent* event = &record->events[i];
    if ((event->kind == kRouteCross || event->kind == kRouteCrossAnchor) &&
        fabsf(event->position_m - record->goal_m) <= near_m) {
      return true;
    }
  }
  return false;
}

bool SecondRunAcceptSplitGoal(const SecondRun* r, float encoder_m,
                              float position_m, uint64_t now_us) {
  // X only: N and C keep main's Cross. The flag
  // advanced_goal_start_fallback is set exactly when the run is X
  // (RunStepInit, kind == kRunAdvanced).
  return r->advanced_goal_start_fallback && r->match.route != NULL &&
         r->match.route->events != NULL &&
         !RecordCrossNearGoal(r->match.route) &&
         AcceptGoal(r, encoder_m, now_us, false, false, &position_m);
}

static void RememberHeading(SecondRun* r, uint64_t now) {
  const size_t latest =
      ((size_t)r->heading_next + kSecondRunHeadingCapacity - 1) %
      kSecondRunHeadingCapacity;
  if (r->heading_count == 0 ||
      (uint32_t)((uint32_t)now - r->heading_history[latest].time_us) >=
          kSecondRunHeadingPeriodUs) {
    r->heading_history[r->heading_next] = (SecondRunHeading){
        .time_us = (uint32_t)now, .heading_rad = r->heading_rad};
    r->heading_next =
        (uint8_t)((r->heading_next + 1U) % kSecondRunHeadingCapacity);
    if (r->heading_count < kSecondRunHeadingCapacity) {
      ++r->heading_count;
    }
  }
  const size_t oldest =
      ((size_t)r->heading_next + kSecondRunHeadingCapacity - r->heading_count) %
      kSecondRunHeadingCapacity;
  r->heading_history_span_us =
      (uint32_t)now - r->heading_history[oldest].time_us;
}

static bool DetectionHeading(const SecondRun* r, uint64_t detected,
                             float* heading) {
  const uint64_t age = r->now_us - detected;
  const uint32_t now = (uint32_t)r->now_us;
  const size_t oldest =
      ((size_t)r->heading_next + kSecondRunHeadingCapacity - r->heading_count) %
      kSecondRunHeadingCapacity;
  // Full-width age rejects events from an earlier uint32 clock epoch. Within
  // this short ring, unsigned subtraction also handles low-time wrap.
  const uint32_t oldest_age = now - r->heading_history[oldest].time_us;
  if (r->heading_count == 0 || age > oldest_age) {
    return false;
  }
  const SecondRunHeading latest =
      r->heading_history[((size_t)r->heading_next + kSecondRunHeadingCapacity -
                          1) %
                         kSecondRunHeadingCapacity];
  const uint32_t latest_age = now - latest.time_us;
  if (age <= latest_age) {
    // Keep sub-period latency: interpolate with the current virtual endpoint,
    // rather than rounding detection back to the last decimated sample.
    const float fraction =
        latest_age == 0 ? 1 : (float)(latest_age - age) / (float)latest_age;
    *heading =
        latest.heading_rad + fraction * (r->heading_rad - latest.heading_rad);
    return true;
  }
  size_t low = 0, high = (size_t)r->heading_count - 1;
  while (low < high) {
    const size_t mid = low + (high - low) / 2;
    const size_t index = (oldest + mid) % kSecondRunHeadingCapacity;
    if ((uint32_t)(now - r->heading_history[index].time_us) > age) {
      low = mid + 1;
    } else {
      high = mid;
    }
  }
  const SecondRunHeading right =
      r->heading_history[(oldest + low) % kSecondRunHeadingCapacity];
  const uint32_t right_age = now - right.time_us;
  if (right_age == age) {
    *heading = right.heading_rad;
    return true;
  }
  if (low == 0) {
    return false;
  }
  const SecondRunHeading left =
      r->heading_history[(oldest + low - 1) % kSecondRunHeadingCapacity];
  const uint32_t left_age = now - left.time_us;
  const float fraction =
      (float)(left_age - age) / (float)(left_age - right_age);
  *heading =
      left.heading_rad + fraction * (right.heading_rad - left.heading_rad);
  return true;
}

// Observes a qualified crossing and logs it from the same candidate search.
// 
static void ObserveCross(SecondRun* r,
                         const RouteMatchObservation* observation) {
  SecondRunCrossLog* log = r->cross_log;
  if (log->count == kSecondRunCrossLogCapacity) {
    (void)RouteMatchObserve(&r->match, observation);
    log->dropped += !r->match.held;
  } else {
    (void)RouteMatchObserveCross(&r->match, observation,
                                 &log->entries[log->count++]);
    log->count -= r->match.held;  // Logged when it is decided.
  }
}

static void ObserveMarker(SecondRun* r, const SecondRunPendingMarker* pending) {
  r->match.held = false;
  const RouteMatchObservation* seen = &pending->observation;
  if (r->have_marker_id && seen->id <= r->last_marker_id) {
    r->marker_status = kSecondRunMarkerDuplicate;
    return;
  }
  const bool had_id = r->have_marker_id;
  const uint32_t previous_id = r->last_marker_id;
  r->have_marker_id = true;
  r->last_marker_id = seen->id;
  if (pending->bad_observation) {
    r->marker_status = kSecondRunMarkerBadObservation;
    ++r->marker_time_rejected;
    return;
  }
  if (seen->id == 0 || !isfinite(seen->detected_m) ||
      (unsigned)seen->kind > (unsigned)kRouteCrossAnchor ||
      pending->detected_us > pending->confirmed_us ||
      pending->confirmed_us > r->now_us) {
    r->marker_status = kSecondRunMarkerBadTime;
    ++r->marker_time_rejected;
    return;
  }
  const bool aged =
      r->now_us - pending->confirmed_us > kSecondRunMarkerMaxAgeUs;
  if (aged && !pending->held_for_pose) {
    r->marker_status = kSecondRunMarkerTooOld;
    ++r->marker_time_rejected;
    return;
  }
  float heading = r->heading_rad;
  if ((seen->kind == kRouteCorner || seen->kind == kRouteStart ||
       seen->kind == kRouteCrossAnchor) &&
      !DetectionHeading(r, pending->detected_us, &heading)) {
    if (seen->kind == kRouteStart) {
      r->marker_status = kSecondRunMarkerNoHeading;
      ++r->marker_time_rejected;
      return;
    }
    heading = NAN;  // Recorded as unknown: it decides no correction.
  }
  r->marker_status = kSecondRunMarkerProcessed;
  if (pending->qualified) {
    RouteMatchObservation observation = *seen;
    observation.heading_rad = heading;
    if (aged && r->match.used_count != 0) {
      // Already validated on arrival. Use wheels if the accepted move is
      // still waiting for a usable pose at the end of the original age budget.
      observation.have_path = false;
      observation.place_after_accept = false;
      observation.expected_primary_id = 0;
    }
    if (r->cross_log != NULL && observation.kind == kRouteCrossAnchor &&
        observation.cross_anchor) {
      ObserveCross(r, &observation);
    } else {
      (void)RouteMatchObserve(&r->match, &observation);
    }
    if (r->match.held) {  // It comes again in the next period.
      r->have_marker_id = had_id;
      r->last_marker_id = previous_id;
    }
  } else {
    (void)RouteMatchMarker(&r->match, seen->kind, seen->id, seen->detected_m,
                           heading);
  }
  if (r->match.anchored && seen->kind == kRouteFinish && !r->goal_confirmed) {
    r->goal_confirmed = true;
    r->goal_speed_m_s = (float)r->profile.speed_m_s;
  }
}

bool SecondRunInit(SecondRun* r, const RoutePlan* p, const RouteRecord* primary,
                   const RouteMatchConfig* matching,
                   float start_confirmation_m) {
  if (r == NULL) {
    return false;
  }
  *r = (SecondRun){0};
  if (p == NULL || !p->ready || !RouteMatchInit(&r->match, primary, matching)) {
    return false;
  }
  if (p->event_progress_m != NULL &&
      !RouteMatchUseDistances(&r->match, p->event_progress_m,
                              primary->event_count, p->points[0].distance_m)) {
    return false;
  }
  const SpeedProfileConfig config = {p->effective_accel_m_s2,
                                     p->effective_decel_m_s2, .002f};
  if (!SpeedProfileInit(&r->profile, &config, 0)) {
    return false;
  }
  r->plan = p;
  // The preview is advisory. Keep the run available if the estimate lies
  // outside the table's query range. An unknown bound uses the full range.
  r->start_confirmation_m = isnan(start_confirmation_m)
                                ? kRoutePlanQueryMaxUncertaintyM
                                : fminf(fmaxf(start_confirmation_m, 0),
                                        kRoutePlanQueryMaxUncertaintyM);
  r->held = (SecondRunOutput){.valid = true};  // Speed 0 before a Step.
  r->slow_speed_m_s = kSecondRunDefaultSlowSpeed;
  r->ready = true;
  return true;
}
bool SecondRunSetSlowSpeed(SecondRun* r, float speed_m_s) {
  if (r == NULL || !r->ready || r->have_step || r->fault) {
    return false;
  }
  r->slow_speed_m_s = isfinite(speed_m_s) && speed_m_s > 0
                          ? speed_m_s
                          : kSecondRunDefaultSlowSpeed;
  return true;
}
void SecondRunSlowRelease(SecondRun* r, bool cause, bool corrected) {
  if (r == NULL || !r->slow_hold) {
    return;
  }
  if (cause) {
    r->slow_clear = 0;
  } else if (corrected || ++r->slow_clear >= kSecondRunSlowClearPeriods) {
    // A marker's return leaves slow_clear below the full run (RunStep's
    // counts tell the two by it); the next drop restarts it.
    r->slow_hold = false;
  }
}
bool SecondRunSetMarkerCorrectionEnabled(SecondRun* r, bool enabled) {
  return r != NULL && r->ready && !r->have_step && !r->fault &&
         RouteMatchSetCorrectionEnabled(&r->match, enabled);
}
bool SecondRunSetSpeedMargin(SecondRun* r, float per_m) {
  if (r == NULL || !r->ready || r->have_step || r->fault) {
    return false;
  }
  r->speed_margin_per_m = isfinite(per_m) && per_m > 0 ? per_m : 0;
  return true;
}
// the speed margin grows again from a sure reference.
// Only the Start calls it now; a correction later found sure can too.
static void SetSpeedMarginReference(SecondRun* r, float raw_m) {
  r->margin_ref_raw_m = raw_m;
  r->margin_base_max_m = 0;
  r->have_margin_ref = true;
}
// Keeps a period's marker for the first period back at the match (one: the
// markers are confirmed far more than two periods apart). A later marker
// with a higher ID replaces a kept one that is already too old against it,
// which the age check would refuse anyway; the replaced one is counted as
// refused for its time.
static SecondRunPendingMarker PendingMarker(const SecondRunInput* in,
                                            bool waiting_for_pose) {
  const RouteEventInput* marker = &in->marker;
  const RouteMatchObservation* seen = &in->qualified_observation;
  SecondRunPendingMarker pending = {
      .detected_us = marker->detected_us,
      .confirmed_us = marker->confirmed_us,
      .observation = *seen,
      .qualified = in->have_qualified_observation,
      .bad_observation =
          in->have_qualified_observation &&
          (seen->kind != marker->kind || seen->id != marker->id ||
           seen->detected_m != marker->position_m),
      .waiting_for_pose = waiting_for_pose};
  pending.observation.kind = marker->kind;
  pending.observation.id = marker->id;
  pending.observation.detected_m = marker->position_m;
  return pending;
}

static void PopMarker(SecondRun* r) {
  if (--r->pending_count != 0) {
    r->pending = *r->pending_next;
  }
}

static void QueueMarker(SecondRun* r, const SecondRunPendingMarker* received) {
  if (r->pending_count == 0) {
    r->pending = *received;
    r->pending_count = 1;
  } else if (r->pending_count == 1 && r->pending_next != NULL) {
    *r->pending_next = *received;
    r->pending_count = 2;
  } else {
    r->marker_status = kSecondRunMarkerQueueFull;
    ++r->marker_time_rejected;
  }
}

static void CountUnloggedDeferredCross(SecondRun* r,
                                       const SecondRunPendingMarker* pending) {
  if (pending->waiting_for_pose && pending->qualified &&
      pending->observation.kind == kRouteCrossAnchor &&
      pending->observation.cross_anchor && r->cross_log != NULL &&
      r->cross_log->count == kSecondRunCrossLogCapacity) {
    ++r->cross_log->dropped;
  }
}

static void KeepMarker(SecondRun* r, const SecondRunInput* in) {
  if (!in->have_marker) {
    return;
  }
  const SecondRunPendingMarker* first = &r->pending;
  while (r->pending_count != 0 && !first->held_for_pose &&
         in->marker.id > first->observation.id &&
         in->marker.confirmed_us >= first->confirmed_us &&
         in->marker.confirmed_us - first->confirmed_us >
             kSecondRunMarkerMaxAgeUs) {
    ++r->marker_time_rejected;
    CountUnloggedDeferredCross(r, first);
    PopMarker(r);
  }
  const SecondRunPendingMarker received = PendingMarker(in, false);
  QueueMarker(r, &received);
}

static unsigned HeldMarkerKinds(const SecondRun* r) {
  unsigned kinds = 0;
  for (size_t i = 0; i < r->pending_count; ++i) {
    const SecondRunPendingMarker* pending =
        i == 0 ? &r->pending : r->pending_next;
    const RouteEventKind kind = pending->observation.kind;
    if (pending->waiting_for_pose &&
        (kind == kRouteCorner || kind == kRouteCrossAnchor)) {
      kinds |= 1U << kind;
    }
  }
  return kinds;
}

static void ObserveMarkers(SecondRun* r, const SecondRunInput* in) {
  while (r->pending_count != 0) {
    SecondRunPendingMarker* pending = &r->pending;
    ObserveMarker(r, pending);
    if (r->match.held) {
      pending->waiting_for_pose = true;
      pending->held_for_pose = true;
      break;
    }
    if (r->marker_status != kSecondRunMarkerProcessed) {
      CountUnloggedDeferredCross(r, pending);
    }
    PopMarker(r);
  }
  if (!in->have_marker) {
    return;
  }
  SecondRunPendingMarker received = PendingMarker(in, true);
  if (r->pending_count == 0) {
    ObserveMarker(r, &received);
    if (!r->match.held) {
      return;
    }
    received.held_for_pose = true;
  }
  QueueMarker(r, &received);
}

static float CountCap(SecondRun* r, SecondRunSlowReason reason, float target,
                      float limit) {
  r->slow_periods[reason] += limit < target;
  return fminf(target, limit);
}

// the speed table's row whose limit a read lowered the
// target to (the first on a tie), for the catch-up deceleration.
static void TakeRow(float before, float speed, size_t at, size_t* row) {
  if (speed < before) {
    *row = at;
  }
}

bool SecondRunStep(SecondRun* r, const SecondRunInput* in, uint64_t now,
                   SecondRunOutput* out) {
  if (out == NULL) {
    return false;
  }
  *out = (SecondRunOutput){0};
  if (r == NULL) {
    return false;
  }
  r->target_updated = false;
  r->recovery_limited = r->first_run_limited = false;
  if (!r->ready || r->fault) {
    return false;
  }
  if (in != NULL && !in->valid) {
    // One period without wheels or gyro: skip it and keep the state. The next
    // Step advances over the whole gap.
    r->slow_periods[kSlowHeld] += r->held.valid;
    *out = r->held;
    return true;
  }
  // The wheel distance more than 1 mm behind the previous period's:
  // skipped as an invalid input until
  // kSecondRunBackStop in a row, which end the route match as before. A
  // marker of a skipped period, or of one still behind the match, is kept
  // and given in the first period whose distance is back at the match's.
  // 
  float raw_m = in != NULL ? in->encoder_m : 0;
  bool behind = false;
  if (in != NULL && r->match.have_step && isfinite(raw_m)) {
    const bool back = raw_m + .001f < r->last_encoder_m;
    r->last_encoder_m = raw_m;
    if (!back) {
      r->back_run = 0;
      // Still behind the match after a skipped period: the match waits at
      // its distance until the wheels are back there, and is not counted
      // again.
      behind = BehindTheMatch(r, raw_m);
      if (behind) {
        raw_m = r->match.raw_m;
      }
    } else if (++r->back_run < kSecondRunBackStop) {
      ++r->backs_held;
      KeepMarker(r, in);
      r->slow_periods[kSlowHeld] += r->held.valid;
      *out = r->held;
      return true;
    }
  } else if (in != NULL) {
    r->last_encoder_m = raw_m;
  }
  // A late period is not a failure: it advances with its actual time.
  if (in == NULL || !isfinite(in->gyro_rad_s) ||
      (r->have_step && now <= r->now_us) ||
      !RouteMatchStepWithHeld(&r->match, raw_m, now, HeldMarkerKinds(r))) {
    r->fault = true;
    return false;
  }
  const float dt = r->have_step ? (float)(now - r->now_us) / 1000000 : .001f;
  r->heading_rad += in->gyro_rad_s * dt;
  r->now_us = now;
  r->have_step = true;
  RememberHeading(r, now);
  r->marker_status = kSecondRunMarkerNone;
  if (behind) {
    KeepMarker(r, in);
  } else {
    ObserveMarkers(r, in);
  }
  const float width_scale =
      (float)(100U - r->speed_window_reduction_pct) * .01f;
  // Every read below takes at most the query's bound.
  float speed_uncertainty = fminf(kRoutePlanQueryMaxUncertaintyM,
                                  r->match.uncertainty_m * width_scale);
  // while a correction settles, the robot is between the published
  // progress and the corrected one (at low speed a negative correction can
  // hold the monotonic progress ahead even after the offset has settled).
  // Read the limits from one to the other, not as far again on the far side:
  // the lowest falls below the one at the progress only where the corrected
  // place itself, or the way to it, asks for it.
  float settle_low_m = r->match.progress_m, settle_high_m = settle_low_m;
  if (r->match.cross_only) {
    const float corrected = r->match.raw_m + r->match.target_offset_m;
    settle_low_m = fminf(settle_low_m, corrected);
    settle_high_m = fmaxf(settle_high_m, corrected);
  }
  if (r->match.anchored && !r->have_margin_ref) {
    // The Start set anchor_offset_m to minus its raw distance.
    SetSpeedMarginReference(r, -r->match.anchor_offset_m);
  }
  if (r->match.anchored && r->speed_margin_per_m > 0) {
    // wider by the setting times the
    // travel since the last sure reference, around the same centres. Marker
    // and crossing corrections do not narrow it again: the match's own
    // uncertainty counts at its largest since the Start (the settling range
    // is not held).
    r->margin_base_max_m = fmaxf(r->margin_base_max_m, r->match.uncertainty_m);
    speed_uncertainty =
        fminf(kRoutePlanQueryMaxUncertaintyM,
              fmaxf(speed_uncertainty, r->margin_base_max_m * width_scale) +
                  r->speed_margin_per_m *
                      fmaxf(0, r->match.raw_m - r->margin_ref_raw_m));
  }
  const float read_m = .5f * (settle_low_m + settle_high_m);
  const float read_half_m =
      fminf(kRoutePlanQueryMaxUncertaintyM,
            .5f * (settle_high_m - settle_low_m) + speed_uncertainty);
  r->speed_window_m = read_half_m;
  // (second.follow_window) and B (route side): once anchored, the
  // speed table is also read at the followed progress (the match's plus the
  // offset) and over the whole range from the lower of the two to the higher
  // plus the preview lead; the slowest is taken and the curvature is the
  // followed one. The follow can only slow the run. Pose, Goal, markers and
  // the published source progress keep the match's. Offset 0 reads only
  // main's two points.
  const bool follow = r->match.anchored && in->progress_offset_m != 0 &&
                      isfinite(in->progress_offset_m);
  const float follow_m = r->match.progress_m + in->progress_offset_m;
  float target, curvature, source_progress, point_speed, own_speed;
  size_t limit_row = 0, at_row = 0;
  if (!RoutePlanQueryLimit(r->plan, read_m, read_half_m, &target, &curvature,
                           &limit_row) ||
      // The curvature is the published progress's, as the steering's.
      !RoutePlanQueryWithPointSpeed(r->plan, r->match.progress_m, 0, &own_speed,
                                    &curvature, &point_speed) ||
      !RoutePlanSourceProgress(r->plan, r->match.progress_m,
                               &source_progress)) {
    r->fault = true;
    return false;
  }
  r->slow_periods[kSlowWindow] += r->match.anchored && target < point_speed;
  // -01,: the ends of every window the table's limit is
  // read over, and the farthest place the robot may be, for the catch-up
  // deceleration below.
  float search_near_m = read_m - read_half_m;
  float search_far_m = read_m + read_half_m;
  float reach_m = read_m + read_half_m;
  if (follow) {
    // One block-indexed query over [lower - u, higher + lead + u], so a slow
    // section lying only between the two progresses is not skipped. The
    // half-width is capped like every query.
    const float lead =
        fmaxf(0, (float)r->profile.speed_m_s * r->plan->config.response_time_s);
    const float low = settle_low_m + fminf(0, in->progress_offset_m);
    const float high = settle_high_m + fmaxf(0, in->progress_offset_m) + lead;
    float followed, range_speed, range_curvature;
    size_t followed_row, range_row;
    const float range_m = .5f * (low + high);
    const float range_half_m = fminf(kRoutePlanQueryMaxUncertaintyM,
                                     .5f * (high - low) + speed_uncertainty);
    if (!RoutePlanQueryLimit(r->plan, follow_m, speed_uncertainty, &followed,
                             &curvature, &followed_row) ||
        !RoutePlanQueryLimit(r->plan, range_m, range_half_m, &range_speed,
                             &range_curvature, &range_row)) {
      r->fault = true;
      return false;
    }
    reach_m = fmaxf(reach_m, follow_m + speed_uncertainty);
    search_near_m = fminf(search_near_m, fminf(follow_m - speed_uncertainty,
                                               range_m - range_half_m));
    search_far_m = fmaxf(search_far_m, fmaxf(follow_m + speed_uncertainty,
                                             range_m + range_half_m));
    TakeRow(target, followed, followed_row, &limit_row);
    TakeRow(fminf(target, followed), range_speed, range_row, &limit_row);
    target = CountCap(r, kSlowFollow, target, fminf(followed, range_speed));
  }
  bool approach_recovery = false;
  if (!r->match.anchored) {
    // Placement before Start is unknown. Query the start envelope, not the
    // assumed primary launch progress; include confirmation/response travel.
    const RoutePlanConfig* config = &r->plan->config;
    float window =
        fmaxf(r->match.uncertainty_m,
              config->max_speed_m_s * (config->response_time_s + .02f));
    if (r->start_confirmation_m > 0) {
      const float lead_s =
          config->response_time_s + (float)kSecondRunMarkerMaxAgeUs / 1000000;
      window = fmaxf(window, r->start_confirmation_m + r->match.uncertainty_m +
                                 config->max_speed_m_s * lead_s);
    }
    // the record shows the half-width actually read before the Start.
    r->speed_window_m = fminf(window, kRoutePlanQueryMaxUncertaintyM);
    if (!RoutePlanQueryWithPointSpeed(r->plan, 0, r->speed_window_m, &target,
                                      &curvature, &point_speed) ||
        (in->approach_valid && !isfinite(in->approach_curvature_per_m))) {
      r->fault = true;
      return false;
    }
    r->slow_periods[kSlowStartWindow] += target < point_speed;
    target =
        CountCap(r, kSlowStartSpeed, target, r->plan->config.start_speed_m_s);
    const float missed_start_speed_m_s = r->plan->config.missed_start_speed_m_s;
    const float launch_m =
        in->have_launch_encoder_m ? in->launch_encoder_m : in->encoder_m;
    if (missed_start_speed_m_s > 0 &&
        launch_m > kRegulationLaunchDistanceM + kMissedStartMarginM) {
      target = CountCap(r, kSlowMissedStart, target, missed_start_speed_m_s);
    }
    if (!in->approach_valid) {
      // the first run's speed here too, the same cap as
      // a recovering period's below.
      approach_recovery = in->recovering && target > r->slow_speed_m_s;
      target = CountCap(r, kSlowApproachNoLine, target, r->slow_speed_m_s);
    } else if (fabsf(in->approach_curvature_per_m) > .00001f) {
      target = CountCap(r, kSlowApproachCurve, target,
                        sqrtf(r->plan->config.lateral_accel_m_s2 /
                              fabsf(in->approach_curvature_per_m)));
    }
  }
  // Preview ONLY the speed envelope; pose/marker progress and steering remain
  // at the current location. Look ahead for motor/current-loop response time.
  if (r->match.anchored && r->plan->config.response_time_s > 0) {
    float future_speed, future_curvature;
    const float lead =
        (float)r->profile.speed_m_s * r->plan->config.response_time_s;
    if (!RoutePlanQueryLimit(r->plan, read_m + fmaxf(0, lead), read_half_m,
                             &future_speed, &future_curvature, &at_row)) {
      r->fault = true;
      return false;
    }
    const float before_preview = target;
    TakeRow(target, future_speed, at_row, &limit_row);
    target = fminf(target, future_speed);
    search_far_m = fmaxf(search_far_m, read_m + fmaxf(0, lead) + read_half_m);
    if (follow) {
      const float ahead_m = read_m + in->progress_offset_m + fmaxf(0, lead);
      if (!RoutePlanQueryLimit(r->plan, ahead_m, read_half_m, &future_speed,
                               &future_curvature, &at_row)) {
        r->fault = true;
        return false;
      }
      TakeRow(target, future_speed, at_row, &limit_row);
      target = fminf(target, future_speed);
      search_near_m = fminf(search_near_m, ahead_m - read_half_m);
      search_far_m = fmaxf(search_far_m, ahead_m + read_half_m);
    }
    r->slow_periods[kSlowPreview] += target < before_preview;
  }
  // the speed table's limit here, before the recovery, stop and
  // Goal caps below.
  const float table_m_s = target;
  // the first run's speed, not 0.5 m/s, until the
  // recovery has lasted or a marker corrected (SecondRunSlowRelease). Once
  // anchored it is the speed the first run itself ran around this place (the
  // record's segments over the speed table's window and the response lead),
  // at most the set first-run speed; before that, or without a record, the
  // set one. With a follow offset the range also covers the followed
  // progress, as the speed table's does.
  // It only falls while held: a jump of the progress to a faster stretch
  // does not raise it back before the hold returns.
  if (in->recovering) {
    if (!r->slow_hold) {
      r->slow_held_m_s = r->slow_speed_m_s;
    }
    r->slow_hold = true;
    r->slow_clear = 0;
  }
  if (r->slow_hold) {
    float recorded;
    const float lead =
        fmaxf(0, (float)r->profile.speed_m_s * r->plan->config.response_time_s);
    const float offset = follow ? in->progress_offset_m : 0;
    if (r->match.anchored &&
        RoutePlanRecordedSpeed(r->plan, read_m, read_half_m + fmaxf(0, -offset),
                               read_half_m + lead + fmaxf(0, offset),
                               &recorded)) {
      r->slow_held_m_s = fminf(r->slow_held_m_s, recorded);
    }
    r->recovery_limited = approach_recovery || target > r->slow_held_m_s;
    target = fminf(target, r->slow_held_m_s);
  }
  // the first run's speed at this place, read again
  // every period and not latched as the hold's lowest: a short slow stretch
  // of the record limits only while it is in the window, so a run held to it
  // to the Goal is never held at that stretch's speed for the whole lap.
  if (in->first_run_speed) {
    float cap = r->slow_speed_m_s;
    float recorded;
    const float lead =
        fmaxf(0, (float)r->profile.speed_m_s * r->plan->config.response_time_s);
    const float offset = follow ? in->progress_offset_m : 0;
    if (r->match.anchored &&
        RoutePlanRecordedSpeed(r->plan, read_m, read_half_m + fmaxf(0, -offset),
                               read_half_m + lead + fmaxf(0, offset),
                               &recorded)) {
      cap = fminf(cap, recorded);
    }
    r->first_run_limited = target > cap;
    r->recovery_limited = r->recovery_limited || r->first_run_limited;
    target = fminf(target, cap);
  }
  if (in->stop_requested) {
    r->slow_periods[kSlowStop] += target > 0;
    target = 0;
  }
  // The actual Goal has been confirmed. Clearing the rear body is not a
  // reason to reaccelerate when a preceding curve or recovery limit ends.
  if (r->goal_confirmed) {
    r->goal_speed_m_s = fminf(r->goal_speed_m_s, (float)r->profile.speed_m_s);
    target = CountCap(r, kSlowGoal, target, r->goal_speed_m_s);
  }
  const RoutePlanConfig* force_plan = &r->plan->config;
  const bool force_tracking = force_plan->force_model != NULL &&
                              in->tracking_force_valid && r->match.anchored &&
                              !r->goal_confirmed && !in->stop_requested &&
                              !r->slow_hold;
  const float measured_lateral =
      force_tracking ? in->tracking_speed_m_s * in->gyro_rad_s : 0;
  if (force_tracking) {
    const float floor = fminf(target, r->slow_speed_m_s);
    const float k = fabsf(in->tracking_curvature_per_m);
    const float lateral =
        RoutePlanForceLateral(force_plan, (float)r->profile.speed_m_s, 0);
    if (target * target * k > lateral) {
      target = sqrtf(lateral / k);
    }
    const float actual_yaw = fabsf(in->gyro_rad_s);
    // If existing yaw already spends the force budget, reduce the speed
    // target while the current allocator works on recovering heading.
    if (fabsf(measured_lateral) > lateral) {
      target = fminf(target, lateral / actual_yaw);
    }
    target = fmaxf(floor, target);
  }
  if (r->match.anchored) {
    // the table holds the limits only. The acceleration toward them is
    // what the plan gives this place and speed, so a correction that moves
    // the progress back along it does not lower the command.
    const float at = follow ? follow_m : r->match.progress_m;
    const float speed = (float)r->profile.speed_m_s;
    r->profile.config.accel_m_s2 =
        fminf(r->plan->effective_accel_m_s2,
              RoutePlanAccelerationAt(r->plan, at, speed));
    // while the table's limit is the
    // target, the deceleration is what the motors give here with the
    // steering's share kept, at most the plan's; a command a correction left
    // above the ramp of the limiting row comes down at more, continuously in
    // how far above it is, but never more than the least force over every
    // window read (RoutePlanCatchUpDecelerationAt). The recovery hold, a stop
    // and the Goal keep the plan's, even when the table's limit is the lower.
    // 
    const RoutePlanLimitRead read = {.near_m = search_near_m,
                                     .far_m = search_far_m,
                                     .place_m = at,
                                     .reach_m = reach_m,
                                     .row = limit_row};
    r->profile.config.decel_m_s2 =
        target == table_m_s && !r->slow_hold && !in->stop_requested &&
                !r->goal_confirmed
            ? RoutePlanCatchUpDecelerationAt(r->plan, &read, speed)
            : r->plan->effective_decel_m_s2;
    if (force_tracking) {
      const float k = in->tracking_curvature_per_m;
      r->profile.config.accel_m_s2 = RouteForceAlong(
          force_plan->force_model, speed, k, 0, r->profile.config.accel_m_s2);
      if (speed > target) {
        const float requested =
            fmaxf(r->profile.config.decel_m_s2, r->plan->effective_decel_m_s2);
        r->profile.config.decel_m_s2 = RouteForceTrackingDecel(
            force_plan->force_model, speed, k, measured_lateral, requested);
      }
    }
  }
  SpeedProfileOutput profiled;
  // A late period moves the speed by at most one step limit (slower, never
  // a jump); the heading and the match above use the whole time.
  if (!SpeedProfileStep(&r->profile, target,
                        fminf(dt, r->profile.config.max_step_s), &profiled)) {
    r->fault = true;
    return false;
  }
  *out = (SecondRunOutput){.speed_m_s = profiled.speed_m_s,
                           .acceleration_m_s2 = profiled.acceleration_m_s2,
                           .target_m_s = target,
                           .curvature_per_m = curvature,
                           .source_progress_m = source_progress,
                           .valid = true};
  r->held = *out;
  r->target_updated = true;
  r->slow_periods[kSlowProfile] += profiled.speed_m_s < target;
  return true;
}
