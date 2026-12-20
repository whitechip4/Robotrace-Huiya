#include "planner_job.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "crc32.h"

// Phase order. Path mode publishes after the original
// metrics; advanced continues through the width passes and the visibility.
enum {
  kJobPath,
  kJobDensityBegin,
  kJobDensity,
  kJobOriginalBegin,
  kJobOriginalRetime,
  kJobOriginalMetrics,
  kJobWidthBegin,
  kJobWidth,
  kJobCandidateBegin,
  kJobCandidateRetime,
  kJobCandidateMetrics,
  kJobVisibilityBegin,
  kJobVisibility
};

static void PutWord(uint8_t* out, uint32_t word) {
  for (unsigned i = 0; i < 4; ++i) {
    out[i] = (uint8_t)(word >> (8 * i));
  }
}
static uint32_t FoldWord(uint32_t state, uint32_t word) {
  uint8_t bytes[4];
  PutWord(bytes, word);
  return Crc32Update(state, bytes, sizeof(bytes));
}
static uint32_t FoldFloat(uint32_t state, float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return FoldWord(state, bits);
}
PlannerJobIdentity PlannerJobIdentityOf(uint32_t record_id, PlannerJobMode mode,
                                        const RoutePlanConfig* speed,
                                        const RouteSmoothConfig* shape,
                                        const LineProcessConfig* sensors) {
  const bool advanced = mode == kPlannerJobAdvanced;
  // Basic carries no identity (always rebuilt); other values are no mode.
  if ((mode != kPlannerJobPath && !advanced) || speed == NULL ||
      (advanced && (shape == NULL || sensors == NULL))) {
    return (PlannerJobIdentity){0};
  }
  // Declaration order of RoutePlanConfig up to the optional fields.
  const float s[] = {speed->max_speed_m_s,      speed->lateral_accel_m_s2,
                     speed->accel_m_s2,         speed->decel_m_s2,
                     speed->start_speed_m_s,    speed->finish_speed_m_s,
                     speed->curvature_window_m, speed->position_margin_m,
                     speed->curvature_factor,   speed->motor_force_accel_m_s2,
                     speed->motor_drag_per_s,   speed->steering_reserve,
                     speed->response_time_s,    speed->stop_clear_m,
                     speed->stop_limit_m,       speed->stop_margin_m,
                     speed->stop_delay_s};
  _Static_assert(
      offsetof(RoutePlanConfig, force_model) == sizeof(s) + 5 * sizeof(float) &&
          sizeof(RoutePlanConfig) == offsetof(RoutePlanConfig, force_model) +
                                         sizeof(speed->force_model),
      "account for every RoutePlanConfig field");
  uint32_t crc = UINT32_MAX;
  for (size_t i = 0; i < sizeof(s) / sizeof(s[0]); ++i) {
    crc = FoldFloat(crc, s[i]);
  }
  // Fold the cap when enabled (coordinate). Keep the CRC for plans without
  // it, including advanced and legacy coordinate plans.
  if (speed->missed_start_speed_m_s != 0) {
    crc = FoldFloat(crc, speed->missed_start_speed_m_s);
  }
  if (speed->curve_derate != 0) {
    // A zero word distinguishes this from a nonzero approach cap.
    crc = FoldWord(crc, 0);
    crc = FoldFloat(crc, speed->curve_derate);
  }
  if (speed->goal_decel_max_m_s2 != 0) {
    crc = FoldWord(crc, 0);
    crc = FoldWord(crc, 0);
    crc = FoldFloat(crc, speed->goal_decel_max_m_s2);
  }
  if (speed->goal_position_margin_m != 0) {
    crc = FoldWord(crc, 0);
    crc = FoldWord(crc, 0);
    crc = FoldWord(crc, 0);
    crc = FoldFloat(crc, speed->goal_position_margin_m);
  }
  if (speed->yaw_accel_limit_rad_s2 != 0) {
    crc = FoldWord(crc, 0);
    crc = FoldWord(crc, 0);
    crc = FoldWord(crc, 0);
    crc = FoldWord(crc, 0);
    crc = FoldFloat(crc, speed->yaw_accel_limit_rad_s2);
  }
  if (speed->force_model != NULL) {
    // Only fold model values when selected. An identical model at another
    // address is the same plan; a NULL model keeps the existing identity.
    const RouteForceModel* m = speed->force_model;
    const float force[] = {m->mass_kg,           m->track_m,
                           m->yaw_inertia_kg_m2, m->mu,
                           m->center_m,          m->height_m,
                           m->support_m,         m->suction_n,
                           m->voltage_v,         m->resistance_ohm,
                           m->pole_inductance_h, m->bemf_v_s_rad,
                           m->current_a,         m->radius_m[0],
                           m->radius_m[1],       m->force_per_amp[0],
                           m->force_per_amp[1],  m->drag_n_s_m,
                           m->rolling_n};
    _Static_assert(sizeof(RouteForceModel) == sizeof(force),
                   "fold every RouteForceModel field");
    crc = FoldWord(crc, 0x464f5243U);  // FORC
    for (size_t i = 0; i < sizeof(force) / sizeof(force[0]); ++i) {
      crc = FoldFloat(crc, force[i]);
    }
  }
  if (advanced) {
    // Declaration order of RouteSmoothConfig (route_smooth.h).
    _Static_assert(sizeof(RouteSmoothConfig) == 10 * 4,
                   "fold every RouteSmoothConfig field");
    crc = FoldFloat(crc, shape->max_offset_m);
    crc = FoldFloat(crc, shape->body_radius_m);
    crc = FoldFloat(crc, shape->line_width_m);
    crc = FoldFloat(crc, shape->position_margin_m);
    crc = FoldFloat(crc, shape->marker_lock_m);
    crc = FoldWord(crc, shape->iterations);
    crc = FoldWord(crc, shape->max_point_visits);
    crc = FoldFloat(crc, shape->body_width_m);
    crc = FoldFloat(crc, shape->body_depth_m);
    crc = FoldFloat(crc, shape->smoothing_span_m);
    // x_m, y_m and the two calibration deltas; a new geometry field must be
    // folded (or shown not to change the plan) before this is raised.
    _Static_assert(sizeof(LineChannel) == 16, "LineChannel fields");
    for (size_t i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
      crc = FoldFloat(crc, sensors->channel[i].x_m);
      crc = FoldFloat(crc, sensors->channel[i].y_m);
    }
  }
  return (PlannerJobIdentity){.record_id = record_id,
                              .mode = (uint32_t)mode,
                              .config_crc32 = crc ^ UINT32_MAX,
                              .version = kPlannerJobVersion,
                              .valid = true};
}
bool PlannerJobIdentitySame(const PlannerJobIdentity* a,
                            const PlannerJobIdentity* b) {
  return a != NULL && b != NULL && a->valid && b->valid && a->record_id != 0 &&
         a->record_id == b->record_id && a->mode == b->mode &&
         a->config_crc32 == b->config_crc32 && a->version == b->version;
}
void PlannerJobIdentityEncode(const PlannerJobIdentity* identity,
                              uint8_t out[kPlannerJobIdentityBytes]) {
  const PlannerJobIdentity none = {0};
  const PlannerJobIdentity* q = identity == NULL ? &none : identity;
  PutWord(out, q->record_id);
  PutWord(out + 4, q->mode);
  PutWord(out + 8, q->config_crc32);
  PutWord(out + 12, q->version);
}
static void Fail(PlannerJob* job, PlannerJobReason reason) {
  if (job->geometric && job->phase == kJobWidth) {
    RouteWidthCancel(&job->width_builder);
  }
  job->status = kPlannerJobFailed;
  job->reason = reason;
  job->identity = (PlannerJobIdentity){0};
  job->pending_publish = false;
  job->candidate.ready = false;
  job->candidate_path.shifts = NULL;
  job->candidate_path.ready = false;
  job->candidate_result.accepted = job->candidate_result.ready = false;
  job->candidate_guard = (RouteGuardPlan){0};
  if (job->output != NULL) {
    *job->output = (RoutePlan){0};
  }
  if (job->output_path != NULL) {
    *job->output_path = (RoutePath){0};
  }
  if (job->output_result != NULL) {
    *job->output_result = (RouteOptResult){0};
  }
  if (job->output_guard != NULL) {
    *job->output_guard = (RouteGuardPlan){0};
  }
}
// The failure reason of an invalid slice in a given phase.
static PlannerJobReason PhaseReason(unsigned phase) {
  return phase == kJobDensityBegin || phase == kJobDensity ? kPlannerJobDensity
         : phase == kJobVisibilityBegin || phase == kJobVisibility
             ? kPlannerJobVisibility
             : kPlannerJobInput;
}
static bool Initialize(PlannerJob* job, RoutePlan* output,
                       const PlannerJobConfig* config, uint64_t now_us,
                       bool outputs_disabled) {
  if (output != NULL) {
    *output = (RoutePlan){0};
  }
  if (job == NULL) {
    return false;
  }
  // Ownership comparison happens before any status read, so a fresh
  // uninitialized job is safe and re-Begin releases a live width workspace.
  RouteWidthCancel(&job->width_builder);
  *job =
      (PlannerJob){.output = output, .started_us = now_us, .last_us = now_us};
  if (config == NULL || output == NULL || config->work_budget == 0 ||
      config->work_budget > kPlannerJobMaxWorkBudget ||
      config->deadline_us == 0 ||
      config->deadline_us > kPlannerJobMaxDeadlineUs) {
    Fail(job, kPlannerJobConfiguration);
    return false;
  }
  job->config = *config;
  if (!outputs_disabled) {
    Fail(job, kPlannerJobNotStopped);
    return false;
  }
  return true;
}
bool PlannerJobBegin(PlannerJob* job, RoutePlan* output,
                     const RouteRecord* record, const PlannerJobConfig* config,
                     RoutePlanPoint* points, size_t capacity, uint64_t now_us,
                     bool outputs_disabled) {
  if (!Initialize(job, output, config, now_us, outputs_disabled)) {
    return false;
  }
  if (config->mode != kPlannerJobBasic) {
    Fail(job, kPlannerJobUnsupported);
    return false;
  }
  if (!RoutePlanBegin(&job->builder, &job->candidate, record, &config->speed,
                      points, capacity)) {
    Fail(job, kPlannerJobInput);
    return false;
  }
  job->status = kPlannerJobRunning;
  return true;
}
bool PlannerJobBeginWidth(PlannerJob* job, RoutePlan* output,
                          RoutePath* output_path, RouteOptResult* output_result,
                          RouteGuardPlan* output_guard,
                          const RouteRecord* record, uint32_t record_id,
                          const PlannerJobConfig* config,
                          const RouteSmoothConfig* shape,
                          const LineProcessConfig* sensors,
                          const PlannerJobWorkspace* workspace, uint64_t now_us,
                          bool outputs_disabled) {
  if (output_path != NULL) {
    *output_path = (RoutePath){0};
  }
  if (output_result != NULL) {
    *output_result = (RouteOptResult){0};
  }
  if (output_guard != NULL) {
    *output_guard = (RouteGuardPlan){0};
  }
  if (!Initialize(job, output, config, now_us, outputs_disabled)) {
    return false;
  }
  job->output_path = output_path;
  job->output_result = output_result;
  job->output_guard = output_guard;
  if (config->mode != kPlannerJobAdvanced || shape == NULL ||
      shape->body_width_m == 0) {
    Fail(job, kPlannerJobUnsupported);
    return false;
  }
  if (!RouteGuardGeometryValid(sensors, shape)) {
    Fail(job, kPlannerJobVisibility);
    return false;
  }
  if (output_path == NULL || output_result == NULL || output_guard == NULL ||
      workspace == NULL || workspace->plan_points == NULL ||
      workspace->shifts == NULL || workspace->event_progress_m == NULL ||
      workspace->visibility == NULL || record == NULL ||
      workspace->event_capacity < record->event_count ||
      !RouteWidthConfigValid(shape) ||
      !RoutePathBegin(&job->path_builder, &job->candidate_path, record,
                      workspace->path_points, workspace->point_capacity)) {
    Fail(job, kPlannerJobInput);
    return false;
  }
  job->shape = *shape;
  job->sensors = *sensors;
  job->workspace = *workspace;
  job->identity = PlannerJobIdentityOf(record_id, kPlannerJobAdvanced,
                                       &config->speed, shape, sensors);
  job->identity.valid = false;  // Until the publication.
  job->geometric = true;
  job->status = kPlannerJobRunning;
  return true;
}
bool PlannerJobBeginPath(PlannerJob* job, RoutePlan* output,
                         RoutePath* output_path, const RouteRecord* record,
                         uint32_t record_id, const PlannerJobConfig* config,
                         const PlannerJobWorkspace* workspace, uint64_t now_us,
                         bool outputs_disabled) {
  if (output_path != NULL) {
    *output_path = (RoutePath){0};
  }
  if (!Initialize(job, output, config, now_us, outputs_disabled)) {
    return false;
  }
  job->output_path = output_path;
  if (config->mode != kPlannerJobPath) {
    Fail(job, kPlannerJobUnsupported);
    return false;
  }
  if (output_path == NULL || workspace == NULL ||
      workspace->plan_points == NULL || workspace->event_progress_m == NULL ||
      record == NULL || workspace->event_capacity < record->event_count ||
      !RoutePathBegin(&job->path_builder, &job->candidate_path, record,
                      workspace->path_points, workspace->point_capacity)) {
    Fail(job, kPlannerJobInput);
    return false;
  }
  job->workspace = *workspace;
  job->identity = PlannerJobIdentityOf(record_id, kPlannerJobPath,
                                       &config->speed, NULL, NULL);
  job->identity.valid = false;  // Until the publication.
  job->geometric = job->path_only = true;
  job->status = kPlannerJobRunning;
  return true;
}
static bool MetricPoint(const RoutePlan* plan, size_t i, float* time,
                        float* peak, float* speed) {
  const float before = *speed;
  const float reached = *speed = RoutePlanReach(plan, i, before);
  *peak = fmaxf(*peak, fabsf(plan->points[i].curvature_per_m));
  if (i) {
    const RoutePlanPoint a = plan->points[i - 1], b = plan->points[i];
    const float from = fmaxf(0, a.distance_m);
    const float to = fminf(plan->length_m, b.distance_m);
    if (to > from) {
      const float slope =
          (reached * reached - before * before) / (b.distance_m - a.distance_m);
      const float v0 =
          sqrtf(fmaxf(0, before * before + slope * (from - a.distance_m)));
      const float v1 =
          sqrtf(fmaxf(0, before * before + slope * (to - a.distance_m)));
      *time += 2 * (to - from) / (v0 + v1);
    }
  }
  return isfinite(*time) && *time >= 0 && isfinite(*peak);
}
_Static_assert(kJobVisibility + 1 == kPlannerJobPhases,
               "planner_job.h kPlannerJobPhases");
static void GeometricStep(PlannerJob* job) {
  const size_t budget = job->config.work_budget;
  while (job->last_work < budget && job->status == kPlannerJobRunning &&
         !job->pending_publish) {
    const size_t remaining = budget - job->last_work;
    size_t used = 0;
    bool done = false, invalid = false;
    switch (job->phase) {
      case kJobPath: {
        const RoutePathStatus status =
            RoutePathStep(&job->path_builder, remaining);
        used = job->path_builder.last_work;
        done = status == kRoutePathDone;
        invalid = status == kRoutePathInvalid;
        break;
      }
      case kJobDensityBegin:
        used = 1;
        invalid = !RouteFollowBudgetBegin(&job->density, &job->candidate_path);
        done = !invalid;
        break;
      case kJobDensity: {
        const RouteFollowBudgetStatus status =
            RouteFollowBudgetStep(&job->density, remaining);
        used = job->density.last_work;
        done = status == kRouteFollowBudgetPassed;
        invalid = status == kRouteFollowBudgetFailed;
        break;
      }
      case kJobVisibilityBegin:
        used = 1;
        invalid = !RouteGuardPlanBegin(
            &job->guard_builder, &job->candidate_guard, &job->candidate_path,
            &job->sensors, &job->shape, job->workspace.visibility,
            job->workspace.point_capacity);
        done = !invalid;
        break;
      case kJobVisibility: {
        const RouteGuardBuildStatus status =
            RouteGuardPlanStep(&job->guard_builder, remaining);
        used = job->guard_builder.last_work;
        done = status == kRouteGuardBuildDone;
        invalid = status == kRouteGuardBuildInvalid;
        if (done) {
          job->pending_publish = true;
        }
        break;
      }
      case kJobOriginalBegin:
      case kJobCandidateBegin:
        used = 1;
        invalid = !RouteRetimeBegin(
            &job->retime_builder, &job->candidate, &job->candidate_path,
            &job->config.speed, job->workspace.plan_points,
            job->workspace.point_capacity, job->workspace.event_progress_m,
            job->workspace.event_capacity);
        done = !invalid;
        break;
      case kJobOriginalRetime:
      case kJobCandidateRetime: {
        const RouteRetimeStatus status =
            RouteRetimeStep(&job->retime_builder, remaining);
        used = job->retime_builder.last_work;
        done = status == kRouteRetimeDone;
        invalid = status == kRouteRetimeInvalid;
        if (done) {
          job->index = 0;
        }
        break;
      }
      case kJobOriginalMetrics:
      case kJobCandidateMetrics: {
        const bool original = job->phase == kJobOriginalMetrics;
        float* time = original ? &job->candidate_result.original_time_s
                               : &job->candidate_result.candidate_time_s;
        float* peak = original
                          ? &job->candidate_result.original_peak_curvature
                          : &job->candidate_result.candidate_peak_curvature;
        used = 1;
        invalid = !MetricPoint(&job->candidate, job->index, time, peak,
                               &job->metric_speed_m_s);
        done = ++job->index == job->candidate.count;
        if (done && !invalid && (job->path_only || !original)) {
          job->candidate_result.accepted = job->candidate_result.ready = true;
          // Advanced still builds the visibility of the final path.
          job->pending_publish = job->path_only;
        }
        break;
      }
      case kJobWidthBegin:
        used = 1;
        invalid = !RouteWidthBegin(&job->width_builder, &job->candidate_path,
                                   &job->shape, job->workspace.shifts,
                                   job->workspace.point_capacity,
                                   &job->candidate_result.geometry);
        done = !invalid;
        break;
      case kJobWidth: {
        const RouteWidthStatus status =
            RouteWidthStep(&job->width_builder, remaining);
        used = job->width_builder.last_work;
        done = status == kRouteWidthDone;
        invalid = status == kRouteWidthInvalid;
        break;
      }
      default:
        invalid = true;
        break;
    }
    if (used == 0 && !done) {
      invalid = true;
    }
    job->last_work += used;
    job->total_work += used;
    if (job->phase < kPlannerJobPhases) {
      job->phase_work[job->phase] += used;
    }
    if (invalid) {
      Fail(job, PhaseReason(job->phase));
    } else if (done) {
      ++job->phase;
    }
  }
}
PlannerJobStatus PlannerJobStep(PlannerJob* job, uint64_t now_us,
                                bool outputs_disabled) {
  if (job == NULL) {
    return kPlannerJobFailed;
  }
  job->last_work = 0;
  if (job->status != kPlannerJobRunning) {
    return job->status;
  }
  if (!outputs_disabled) {
    Fail(job, kPlannerJobNotStopped);
    return job->status;
  }
  if (now_us < job->last_us) {
    Fail(job, kPlannerJobClock);
    return job->status;
  }
  job->last_us = now_us;
  if (now_us - job->started_us >= job->config.deadline_us) {
    Fail(job, kPlannerJobDeadline);
    return job->status;
  }
  ++job->steps;
  if (job->pending_publish) {
    *job->output = job->candidate;
    if (job->geometric) {
      *job->output_path = job->candidate_path;
      if (job->output_result != NULL) {
        *job->output_result = job->candidate_result;
      }
      if (job->output_guard != NULL) {
        *job->output_guard = job->candidate_guard;
        job->output_guard->path = job->output_path;
      }
      job->identity.valid = true;
    }
    job->status = kPlannerJobDone;
    return job->status;
  }
  if (job->geometric) {
    GeometricStep(job);
    return job->status;
  }
  const RoutePlanBuildStatus status =
      RoutePlanStep(&job->builder, job->config.work_budget);
  job->last_work = job->builder.last_work;
  job->total_work += job->last_work;
  job->phase_work[0] += job->last_work;
  if (status == kRoutePlanBuildInvalid) {
    Fail(job, kPlannerJobInput);
  } else if (status == kRoutePlanBuildDone) {
    job->pending_publish = true;
  }
  return job->status;
}
void PlannerJobCancel(PlannerJob* job) {
  if (job != NULL && job->status == kPlannerJobRunning) {
    Fail(job, kPlannerJobUserCancel);
    job->status = kPlannerJobCancelled;
  }
}
