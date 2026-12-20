#include "route_follow.h"

#include <math.h>

static const float kFallbackErrorM = .08f;
static const uint64_t kLineMaxAgeUs = 3000;
// the sideways pull of the pose onto the line, one
// rule for both coordinate runs (C and X). In a bend the tires slip, so the
// pose drifts sideways at the speed times the slip angle, about 0.13 m/s at
// 0.9 G and 1.6 m/s; a slower limit (C had 0.05 m/s) leaves the pose up to
// 28 mm off and C steers wide.
static const float kOpticalCorrectionRateMps = .2f;
static const float kOpticalCorrectionTimeS = .02f;
const RouteFollowCorrectionConfig kRouteFollowDefaultCorrectionConfig = {
    .enabled = true,
    .forward_guard = false,
    .max_forward_uncertainty_m = .12f,
    .max_prediction_spread_m = .003f};

// Select every segment overlapping the source-distance window before testing
// any geometry. A dense recording must never silently become its first 64
// candidates, even if one of those candidates looks plausible.
static RouteFollowStatus LocalWindow(const RoutePath* p, float center,
                                     size_t* begin, size_t* end) {
  size_t low = 1, high = p->count;
  while (low < high) {
    const size_t mid = low + (high - low) / 2;
    if (p->source->points[mid].distance_m < center - kRouteFollowSearchM) {
      low = mid + 1;
    } else {
      high = mid;
    }
  }
  *begin = low;
  low = 0;
  high = p->count - 1;
  while (low < high) {
    const size_t mid = low + (high - low) / 2;
    if (p->source->points[mid].distance_m <= center + kRouteFollowSearchM) {
      low = mid + 1;
    } else {
      high = mid;
    }
  }
  *end = low + 1;
  if (*begin >= *end) {
    return kRouteFollowNoMatch;
  }
  return *end - *begin > kRouteFollowMaxSegments ? kRouteFollowSearchLimit
                                                 : kRouteFollowValid;
}

enum { kBudgetProbes = 6 };
bool RouteFollowBudgetBegin(RouteFollowBudgetCheck* check, const RoutePath* p) {
  if (check == NULL) {
    return false;
  }
  *check =
      (RouteFollowBudgetCheck){.path = p, .status = kRouteFollowBudgetFailed};
  if (p == NULL || !p->ready || p->points == NULL || p->source == NULL ||
      p->source->points == NULL || p->count < 3 ||
      p->count > kRoutePlanMaxPoints || p->count != p->source->point_count ||
      !isfinite(p->source->start_m)) {
    return false;
  }
  check->status = kRouteFollowBudgetRunning;
  return true;
}
// One unit: the distance check of one source point (cursor < count), then one
// window probe. Candidate count changes at a source vertex +/- the search
// radius, not only at source-centred windows. Test both closed boundaries and
// adjacent representable centres using exactly the runtime selection
// convention.
static bool BudgetUnit(const RoutePath* p, size_t cursor) {
  if (cursor < p->count) {
    const float distance = p->source->points[cursor].distance_m;
    return isfinite(distance) && fabsf(distance) <= 1000 &&
           (cursor == 0 || distance > p->source->points[cursor - 1].distance_m);
  }
  const size_t at = cursor - p->count, i = at / kBudgetProbes;
  const unsigned probe = (unsigned)(at % kBudgetProbes);
  const float center = p->source->points[i].distance_m +
                       (probe < 3 ? -kRouteFollowSearchM : kRouteFollowSearchM);
  const float value = probe % 3 == 0   ? center
                      : probe % 3 == 1 ? nextafterf(center, -INFINITY)
                                       : nextafterf(center, INFINITY);
  size_t begin, end;
  return LocalWindow(p, value, &begin, &end) != kRouteFollowSearchLimit;
}
RouteFollowBudgetStatus RouteFollowBudgetStep(RouteFollowBudgetCheck* check,
                                              size_t budget) {
  if (check == NULL) {
    return kRouteFollowBudgetFailed;
  }
  check->last_work = 0;
  if (check->status != kRouteFollowBudgetRunning) {
    return check->status;
  }
  const RoutePath* p = check->path;
  const size_t units = p->count * (1 + kBudgetProbes);
  while (check->last_work < budget && check->cursor < units) {
    ++check->last_work;
    ++check->total_work;
    if (!BudgetUnit(p, check->cursor++)) {
      check->status = kRouteFollowBudgetFailed;
      return check->status;
    }
  }
  if (check->cursor == units) {
    check->status = kRouteFollowBudgetPassed;
  }
  return check->status;
}
bool RouteFollowCheckBudget(const RoutePath* p) {
  RouteFollowBudgetCheck check;
  return RouteFollowBudgetBegin(&check, p) &&
         RouteFollowBudgetStep(&check, SIZE_MAX) == kRouteFollowBudgetPassed;
}

// Predict the original line at the measured forward sensor coordinate. Use
// only the local recorded branch; the deliberately shifted path is not a
// landmark. One optical point constrains the normal, not heading/progress.
static RouteFollowStatus PredictLine(const RouteFollower* f,
                                     const RouteFollowInput* in, float progress,
                                     float forward_m, float* prediction,
                                     float* normal_x, float* normal_y,
                                     size_t* segments, float uncertainty,
                                     float* minimum, float* maximum) {
  const RoutePath* p = f->path;
  const float x = in->x_m + f->offset_x_m, y = in->y_m + f->offset_y_m;
  const float c = cosf(in->heading_rad), s = sinf(in->heading_rad);
  const float center = progress + p->source->start_m + forward_m;
  size_t begin, end;
  const RouteFollowStatus window = LocalWindow(p, center, &begin, &end);
  if (window != kRouteFollowValid) {
    return window;
  }
  unsigned matches = 0;
  float predicted = 0, nx = 0, ny = 0;
  float low_y = INFINITY, high_y = -INFINITY;
  const float low_x = forward_m - uncertainty;
  const float high_x = forward_m + uncertainty;
  bool low_covered = false, high_covered = false;
  for (size_t i = begin; i < end; ++i) {
    ++*segments;
    const RoutePathPoint a = p->points[i - 1], b = p->points[i];
    const float dx = b.x_m - a.x_m, dy = b.y_m - a.y_m;
    const float forward = c * dx + s * dy;
    const float length2 = dx * dx + dy * dy;
    const float ax = c * (a.x_m - x) + s * (a.y_m - y);
    const float ay = -s * (a.x_m - x) + c * (a.y_m - y);
    const float lateral = -s * dx + c * dy;
    if (forward <= 1e-6f || forward * forward < .25f * length2) {
      if (uncertainty > 0 && fmaxf(ax, ax + forward) >= low_x &&
          fminf(ax, ax + forward) <= high_x) {
        return kRouteFollowAmbiguous;
      }
      continue;
    }
    if (uncertainty > 0) {
      const float lo = fmaxf(0, (low_x - ax) / forward);
      const float hi = fminf(1, (high_x - ax) / forward);
      if (lo <= hi) {
        const float a_y = ay + lo * lateral, b_y = ay + hi * lateral;
        if (fabsf(a_y) > .15f || fabsf(b_y) > .15f) {
          return kRouteFollowNoMatch;
        }
        low_y = fminf(low_y, fminf(a_y, b_y));
        high_y = fmaxf(high_y, fmaxf(a_y, b_y));
        low_covered |= ax <= low_x + 1e-6f && ax + forward >= low_x - 1e-6f;
        high_covered |= ax <= high_x + 1e-6f && ax + forward >= high_x - 1e-6f;
      }
    }
    const float t = (forward_m - ax) / forward;
    if (t < 0 || t > 1) {
      continue;
    }
    const float observed_y =
        -s * (a.x_m + t * dx - x) + c * (a.y_m + t * dy - y);
    if (fabsf(observed_y) > .15f) {
      continue;
    }
    // A shared vertex is one intersection, not an ambiguous second branch.
    if (matches != 0 && fabsf(observed_y - predicted) > 1e-5f) {
      return kRouteFollowAmbiguous;
    }
    ++matches;
    predicted = observed_y;
    const float length = sqrtf(length2);
    nx = -dy / length;
    ny = dx / length;
  }
  if (matches == 0) {
    return kRouteFollowNoMatch;
  }
  // Never infer a tight spread from only the covered prefix of an uncertainty
  // interval. The fixed local window and its 64-test budget remain unchanged.
  if (uncertainty > 0 && (!low_covered || !high_covered)) {
    return kRouteFollowNoMatch;
  }
  *prediction = predicted;
  *normal_x = nx;
  *normal_y = ny;
  *minimum = uncertainty > 0 ? low_y : predicted;
  *maximum = uncertainty > 0 ? high_y : predicted;
  return kRouteFollowValid;
}

RouteFollowStatus RouteFollowPredictLineStatus(const RouteFollower* f,
                                               const RouteFollowInput* in,
                                               float forward_m, uint64_t now_us,
                                               float* expected_y_m,
                                               size_t* segments) {
  size_t tested = 0;
  if (segments != NULL) {
    *segments = 0;
  }
  if (!f || !f->ready || !in || !expected_y_m || !isfinite(in->x_m) ||
      !isfinite(in->y_m) || !isfinite(in->heading_rad) ||
      !isfinite(in->progress_m) || fabsf(in->x_m) > 100 ||
      fabsf(in->y_m) > 100 || fabsf(in->heading_rad) > 10000 ||
      fabsf(in->progress_m) > 1000 || !isfinite(forward_m) ||
      forward_m < .02f || forward_m > .25f || in->pose_us > now_us ||
      now_us - in->pose_us > 2000) {
    return kRouteFollowInvalid;
  }
  float nx, ny, minimum, maximum;
  const RouteFollowStatus status =
      PredictLine(f, in, in->progress_m, forward_m, expected_y_m, &nx, &ny,
                  &tested, 0, &minimum, &maximum);
  if (segments != NULL) {
    *segments = tested;
  }
  return status;
}

bool RouteFollowPredictLine(const RouteFollower* f, const RouteFollowInput* in,
                            float forward_m, uint64_t now_us,
                            float* expected_y_m) {
  return RouteFollowPredictLineStatus(f, in, forward_m, now_us, expected_y_m,
                                      NULL) == kRouteFollowValid;
}

static bool FreshObservation(RouteFollower* f, const RouteFollowInput* in,
                             RouteFollowOutput* out) {
  if (!in->line_valid || in->line_us > in->pose_us) {
    out->correction_reason = kRouteFollowCorrectionInvalid;
    return false;
  }
  if (in->pose_us - in->line_us > kLineMaxAgeUs) {
    out->correction_reason = kRouteFollowCorrectionStale;
    return false;
  }
  if (f->have_line && in->line_us <= f->last_line_us) {
    out->correction_reason = kRouteFollowCorrectionRepeated;
    return false;
  }
  f->last_line_us = in->line_us;
  f->have_line = true;
  if (!isfinite(in->forward_uncertainty_m) || in->forward_uncertainty_m < 0) {
    out->correction_reason = kRouteFollowCorrectionInvalid;
    return false;
  }
  if (f->correction.forward_guard &&
      in->forward_uncertainty_m > f->correction.max_forward_uncertainty_m) {
    out->correction_reason = kRouteFollowCorrectionUncertainty;
    return false;
  }
  return true;
}
static bool PredictObservation(RouteFollower* f, const RouteFollowInput* in,
                               float progress, float* nx, float* ny,
                               RouteFollowOutput* out) {
  float predicted;
  out->prediction_status =
      PredictLine(f, in, progress, in->line_x_m, &predicted, nx, ny,
                  &out->prediction_segments,
                  f->correction.forward_guard ? in->forward_uncertainty_m : 0,
                  &out->predicted_line_y_min_m, &out->predicted_line_y_max_m);
  if (out->prediction_status != kRouteFollowValid) {
    out->correction_reason = out->prediction_status == kRouteFollowSearchLimit
                                 ? kRouteFollowCorrectionSearchLimit
                                 : kRouteFollowCorrectionPrediction;
    return false;
  }
  out->line_matched = true;
  out->predicted_line_y_m = predicted;
  out->line_residual_m = predicted - in->line_y_m;
  if (!f->correction.enabled) {
    out->correction_reason = kRouteFollowCorrectionDisabled;
    return false;
  }
  if (f->correction.forward_guard &&
      out->predicted_line_y_max_m - out->predicted_line_y_min_m >
          f->correction.max_prediction_spread_m) {
    out->correction_reason = kRouteFollowCorrectionForwardAmbiguous;
    return false;
  }
  return true;
}
// Moves the offset along the line's normal (nx, ny) towards residual_m = 0.
// The caller has checked that the line is a new one and the residual is small.
static void PullToLine(RouteFollower* f, float residual_m, float nx, float ny,
                       float dt, RouteFollowOutput* out) {
  const float limit = kOpticalCorrectionRateMps * dt;
  const float update =
      fmaxf(-limit, fminf(limit, residual_m * dt / kOpticalCorrectionTimeS));
  f->offset_x_m += update * nx;
  f->offset_y_m += update * ny;
  out->pose_corrected = update != 0;
  out->correction_reason = out->pose_corrected ? kRouteFollowCorrectionApplied
                                               : kRouteFollowCorrectionNone;
}
static void ObservePosition(RouteFollower* f, const RouteFollowInput* in,
                            float progress, float dt, RouteFollowOutput* out) {
  if (!FreshObservation(f, in, out)) {
    return;
  }
  float nx, ny;
  if (!PredictObservation(f, in, progress, &nx, &ny, out)) {
    return;
  }
  const float c = cosf(in->heading_rad), s = sinf(in->heading_rad);
  const float residual = out->line_residual_m * (-s * nx + c * ny);
  if (fabsf(out->line_residual_m) >= .05f) {
    out->correction_reason = kRouteFollowCorrectionResidual;
    return;
  }
  PullToLine(f, residual, nx, ny, dt, out);
}

bool RouteFollowInit(RouteFollower* f, const RoutePath* p) {
  if (f == NULL) {
    return false;
  }
  *f = (RouteFollower){0};
  if (p == NULL || !p->ready || p->points == NULL || p->source == NULL ||
      p->source->points == NULL || p->count < 3 ||
      p->count > kRoutePlanMaxPoints || p->count != p->source->point_count ||
      !isfinite(p->source->start_m)) {
    return false;
  }
  *f = (RouteFollower){.path = p,
                       .correction = kRouteFollowDefaultCorrectionConfig,
                       .curvature_limit_per_m = 30.0f,
                       .ready = true};
  return true;
}
bool RouteFollowCorrectionConfigValid(
    const RouteFollowCorrectionConfig* config) {
  return config != NULL && isfinite(config->max_forward_uncertainty_m) &&
         config->max_forward_uncertainty_m > 0 &&
         config->max_forward_uncertainty_m <= .5f &&
         isfinite(config->max_prediction_spread_m) &&
         config->max_prediction_spread_m > 0 &&
         config->max_prediction_spread_m <= .05f;
}

bool RouteFollowConfigureCorrections(
    RouteFollower* f, const RouteFollowCorrectionConfig* config) {
  if (f == NULL || !f->ready || f->have_step ||
      !RouteFollowCorrectionConfigValid(config)) {
    return false;
  }
  f->correction = *config;
  return true;
}

bool RouteFollowAttachPlan(RouteFollower* f, const RoutePlan* plan) {
  if (f == NULL) {
    return false;
  }
  f->distance_plan = NULL;
  if (!f->ready || plan == NULL || !plan->ready || !plan->geometric ||
      plan->points == NULL || plan->source != f->path->source ||
      plan->count != f->path->count) {
    return false;
  }
  const RoutePath* p = f->path;
  for (size_t i = 0; i < p->count; ++i) {
    const RoutePathPoint point = RoutePathAt(p, i);
    if (!isfinite(point.x_m) || !isfinite(point.y_m) ||
        !isfinite(plan->points[i].distance_m) ||
        !isfinite(p->source->points[i].distance_m) ||
        (i && p->source->points[i].distance_m <=
                  p->source->points[i - 1].distance_m)) {
      return false;
    }
    if (i) {
      const RoutePathPoint before = RoutePathAt(p, i - 1);
      const float length =
          hypotf(point.x_m - before.x_m, point.y_m - before.y_m);
      const float delta =
          plan->points[i].distance_m - plan->points[i - 1].distance_m;
      // Cumulative distances were rounded at each addition and START shift.
      // Permit that rounding, but reject a different path's distance table.
      const float tolerance =
          1e-6f + 4e-7f * (fabsf(plan->points[0].distance_m) +
                           fmaxf(fabsf(plan->points[i].distance_m),
                                 fabsf(plan->points[i - 1].distance_m)));
      if (delta <= 0 || fabsf(delta - length) > tolerance) {
        return false;
      }
    }
  }
  f->distance_plan = plan;
  return true;
}
// a marker correction is made over this travel. At once the path
// curvature jumps by up to 31 1/m; over 50 mm by less than it does anyway,
// and the same runs finish.
static const float kMarkerMoveM = .05f;
// in the fixed direction it was queued with, apart from
// the projection: a period without a projection moves as well.
void RouteFollowTravel(RouteFollower* f, float travel) {
  if (f == NULL || !(travel > 0) || (f->move_x_m == 0 && f->move_y_m == 0)) {
    return;
  }
  const float part = travel < f->move_left_m ? travel / f->move_left_m : 1;
  f->move_left_m -= travel;
  const float x = part * f->move_x_m, y = part * f->move_y_m;
  const float along = part * f->along_pending_m;
  f->offset_x_m += x;
  f->offset_y_m += y;
  f->along_x_m += x;
  f->along_y_m += y;
  f->along_applied_m += along;
  f->move_x_m = part < 1 ? f->move_x_m - x : 0;
  f->move_y_m = part < 1 ? f->move_y_m - y : 0;
  f->along_pending_m = part < 1 ? f->along_pending_m - along : 0;
}
void RouteFollowClearAlong(RouteFollower* f) {
  if (f == NULL) {
    return;
  }
  f->offset_x_m -= f->along_x_m;
  f->offset_y_m -= f->along_y_m;
  f->along_x_m = f->along_y_m = f->along_pending_m = f->along_applied_m = 0;
  f->move_x_m = f->move_y_m = f->move_left_m = 0;
}
bool RouteFollowPlanDistance(const RouteFollower* f, float progress_m,
                             float* plan_m) {
  if (f == NULL || !f->ready || plan_m == NULL || !isfinite(progress_m)) {
    return false;
  }
  const RoutePath* p = f->path;
  const RoutePoint* points = p->source->points;
  const float raw = progress_m + p->source->start_m;
  if (raw < points[0].distance_m || raw > points[p->count - 1].distance_m) {
    return false;
  }
  if (f->distance_plan == NULL) {
    // Without a geometric plan the path keeps the record's distance grid, so
    // the record label is already the distance along it.
    *plan_m = progress_m;
    return true;
  }
  size_t low = 1, high = p->count - 1;
  while (low < high) {
    const size_t mid = low + (high - low) / 2;
    if (points[mid].distance_m < raw) {
      low = mid + 1;
    } else {
      high = mid;
    }
  }
  const float a = points[low - 1].distance_m, b = points[low].distance_m;
  const RoutePlanPoint* plan = f->distance_plan->points;
  *plan_m =
      plan[low - 1].distance_m +
      (raw - a) / (b - a) * (plan[low].distance_m - plan[low - 1].distance_m);
  return true;
}
bool RouteFollowMove(RouteFollower* f, float x_m, float y_m, float along_m) {
  if (f == NULL || !f->ready || !isfinite(x_m) || !isfinite(y_m) ||
      !isfinite(along_m)) {
    return false;
  }
  f->move_x_m += x_m;
  f->move_y_m += y_m;
  f->along_pending_m += along_m;
  f->move_left_m = kMarkerMoveM;
  return true;
}
// a refused Step names its reason (record only).
static bool Fail(RouteFollowFail* why, RouteFollowFail reason) {
  *why = reason;
  return false;
}

// The nearest point of the path in the window to a pose.
typedef struct {
  float progress_m, fraction, error2_m2;
  size_t segment, tested;
} PathProjection;
static bool ProjectPose(const RoutePath* p, size_t begin, size_t end, float x,
                        float y, float heading, PathProjection* out,
                        RouteFollowFail* why) {
  const float c = cosf(heading), s = sinf(heading);
  *out = (PathProjection){.error2_m2 = 1e9f, .segment = 1};
  for (size_t i = begin; i < end; ++i) {
    ++out->tested;
    const float a = p->source->points[i - 1].distance_m;
    const RoutePathPoint left = RoutePathAt(p, i - 1),
                         right = RoutePathAt(p, i);
    const float dx = right.x_m - left.x_m;
    const float dy = right.y_m - left.y_m;
    const float length2 = dx * dx + dy * dy;
    const float forward = c * dx + s * dy;
    if (length2 < 1e-10f || forward <= 0 ||
        forward * forward < .25f * length2) {
      continue;
    }
    const float projection =
        ((x - left.x_m) * dx + (y - left.y_m) * dy) / length2;
    float t = fmaxf(0, fminf(1, projection));
    if (i + 1 == p->count && projection > 1) {
      // Only the local terminal straight is known. Move the lookahead origin
      // with the axle during marker confirmation, within the search horizon.
      if ((projection - 1) * sqrtf(length2) > kRouteFollowSearchM) {
        return Fail(why, kRouteFollowFailPastEnd);
      }
      t = projection;
    }
    const float ex = x - (left.x_m + t * dx);
    const float ey = y - (left.y_m + t * dy);
    const float error2 = ex * ex + ey * ey;
    if (error2 < out->error2_m2) {
      out->error2_m2 = error2;
      out->segment = i;
      out->fraction = t;
      out->progress_m =
          a + t * (p->source->points[i].distance_m - a) - p->source->start_m;
    }
  }
  if (out->error2_m2 > kFallbackErrorM * kFallbackErrorM) {
    // No segment passed the heading check, or the nearest is too far.
    return Fail(why, out->error2_m2 >= 1e9f ? kRouteFollowFailHeading
                                            : kRouteFollowFailError);
  }
  return true;
}
bool RouteFollowProject(const RouteFollower* f, float x_m, float y_m,
                        float heading_rad, float centre_m, float* progress_m) {
  size_t begin, end;
  PathProjection found;
  RouteFollowFail why;
  if (f == NULL || !f->ready || progress_m == NULL || !isfinite(x_m) ||
      !isfinite(y_m) || !isfinite(heading_rad) || !isfinite(centre_m) ||
      LocalWindow(f->path, centre_m + f->path->source->start_m, &begin, &end) !=
          kRouteFollowValid ||
      !ProjectPose(f->path, begin, end, x_m, y_m, heading_rad, &found, &why)) {
    return false;
  }
  *progress_m = found.progress_m;
  return true;
}

static bool StepOnce(RouteFollower* f, const RouteFollowInput* in, float dt,
                     RouteFollowOutput* out, RouteFollowFail* why) {
  if (out == NULL) {
    return false;
  }
  *out = (RouteFollowOutput){0};
  if (f == NULL || !f->ready || in == NULL || !isfinite(dt) || dt <= 0 ||
      dt > .002f || !isfinite(in->x_m) || !isfinite(in->y_m) ||
      !isfinite(in->heading_rad) || !isfinite(in->progress_m) ||
      !isfinite(in->speed_m_s) || in->speed_m_s < 0 || in->speed_m_s > 10 ||
      fabsf(in->x_m) > 100 || fabsf(in->y_m) > 100 ||
      fabsf(in->progress_m) > 1000 || fabsf(in->heading_rad) > 10000 ||
      (in->line_valid && (!isfinite(in->line_x_m) || !isfinite(in->line_y_m) ||
                          in->line_x_m < .02f || in->line_x_m > .25f ||
                          fabsf(in->line_y_m) > .15f))) {
    return Fail(why, kRouteFollowFailInput);
  }
  f->have_step = true;
  const RoutePath* p = f->path;
  const float raw = in->progress_m + p->source->start_m;
  size_t begin, end;
  out->status = LocalWindow(p, raw, &begin, &end);
  if (out->status != kRouteFollowValid) {
    return Fail(why, kRouteFollowFailWindow);
  }
  out->status = kRouteFollowNoMatch;
  // Do not publish a partial optical update when a later geometry/budget
  // check rejects this step.
  RouteFollower next = *f;
  RouteFollower* publish = f;
  f = &next;
  float x = in->x_m + f->offset_x_m, y = in->y_m + f->offset_y_m;
  const float c = cosf(in->heading_rad), s = sinf(in->heading_rad);
  PathProjection found;
  const bool projected =
      ProjectPose(p, begin, end, x, y, in->heading_rad, &found, why);
  out->projection_segments = found.tested;
  if (!projected) {
    return false;
  }
  const float best2 = found.error2_m2, progress = found.progress_m;
  const size_t nearest = found.segment;
  const float nearest_fraction = found.fraction;
  float shift_x = 0, shift_y = 0;
  if (in->position_only) {
    ObservePosition(f, in, progress, dt, out);
    x = in->x_m + f->offset_x_m;
    y = in->y_m + f->offset_y_m;
  } else if (in->line_valid) {
    const float lx = in->line_x_m, ly = in->line_y_m;
    const float k = 2 * ly / (lx * lx + ly * ly);
    const float arc = fabsf(k) < .0001f ? lx : 2 * atan2f(ly, lx) / k;
    RoutePathPoint expected;
    float tangent;
    if (!RoutePathReference(p, progress + arc, &expected, &tangent)) {
      return Fail(why, kRouteFollowFailReference);
    }
    if (p->shifts != NULL) {
      RoutePathPoint desired;
      float direction;
      if (!RoutePathQuery(p, progress + arc, &desired, &direction)) {
        return Fail(why, kRouteFollowFailReference);
      }
      shift_x =
          c * (desired.x_m - expected.x_m) + s * (desired.y_m - expected.y_m);
      shift_y =
          -s * (desired.x_m - expected.x_m) + c * (desired.y_m - expected.y_m);
    }
    const float nx = -sinf(tangent), ny = cosf(tangent);
    const float residual = (expected.x_m - (x + c * lx - s * ly)) * nx +
                           (expected.y_m - (y + s * lx + c * ly)) * ny;
    float prediction_nx, prediction_ny;
    if (!f->correction.enabled) {
      out->correction_reason = kRouteFollowCorrectionDisabled;
    } else if (FreshObservation(f, in, out) &&
               (!f->correction.forward_guard ||
                PredictObservation(f, in, progress, &prediction_nx,
                                   &prediction_ny, out))) {
      // One pull for each new line, as in X: the last line is read again while
      // a pair is missing.
      if (fabsf(residual) < .05f) {
        PullToLine(f, residual, nx, ny, dt, out);
      } else {
        out->correction_reason = kRouteFollowCorrectionResidual;
      }
    }
  }
  // Pose-only tracking has no optical steering to counter early corner
  // cutting. Keep its geometric lookahead closer to the current branch.
  const float ahead = in->position_only
                          ? RoutePlanAdvancedLookahead(in->speed_m_s)
                          : fminf(.11f, .06f + .015f * in->speed_m_s);
  RoutePathPoint target;
  // Source labels identify the local branch, while cumulative plan distance
  // measures metres along a shortened path. An attached validated table skips
  // arbitrarily many dense generated segments with one binary search.
  float remaining = ahead;
  target = RoutePathAt(p, nearest - 1);
  RoutePathPoint endpoint = RoutePathAt(p, nearest);
  target.x_m += nearest_fraction * (endpoint.x_m - target.x_m);
  target.y_m += nearest_fraction * (endpoint.y_m - target.y_m);
  if (f->distance_plan != NULL) {
    const RoutePlan* plan = f->distance_plan;
    const float a = plan->points[nearest - 1].distance_m;
    const float b = plan->points[nearest].distance_m;
    const float distance = a + nearest_fraction * (b - a) + ahead;
    size_t low = 1, high = plan->count - 1;
    while (low < high) {
      const size_t mid = low + (high - low) / 2;
      if (plan->points[mid].distance_m < distance) {
        low = mid + 1;
      } else {
        high = mid;
      }
    }
    const RoutePathPoint left = RoutePathAt(p, low - 1);
    const RoutePathPoint right = RoutePathAt(p, low);
    const float delta =
        plan->points[low].distance_m - plan->points[low - 1].distance_m;
    if (distance > plan->points[plan->count - 1].distance_m &&
        hypotf(right.x_m - left.x_m, right.y_m - left.y_m) < .0001f) {
      return Fail(why, kRouteFollowFailLookahead);
    }
    const float fraction =
        (distance - plan->points[low - 1].distance_m) / delta;
    target = (RoutePathPoint){left.x_m + fraction * (right.x_m - left.x_m),
                              left.y_m + fraction * (right.y_m - left.y_m)};
    out->lookahead_segments = 1;
    remaining = 0;
  } else {
    for (size_t i = nearest_fraction > 1 ? p->count : nearest; i < p->count;
         ++i) {
      if (out->lookahead_segments == kRouteFollowMaxSegments) {
        out->status = kRouteFollowLookaheadLimit;
        return Fail(why, kRouteFollowFailLookahead);
      }
      ++out->lookahead_segments;
      endpoint = RoutePathAt(p, i);
      const float dx = endpoint.x_m - target.x_m;
      const float dy = endpoint.y_m - target.y_m;
      const float length = hypotf(dx, dy);
      if (length >= remaining && length > 0) {
        target.x_m += remaining / length * dx;
        target.y_m += remaining / length * dy;
        remaining = 0;
        break;
      }
      remaining -= length;
      target = endpoint;
    }
  }
  if (remaining > 0) {
    // The recording may stop before the next run finishes confirming Goal.
    // Preserve a full lookahead along its terminal tangent, not a zero-length
    // target. The run owner still requires the actual goal marker to stop.
    const RoutePathPoint a = RoutePathAt(p, p->count - 2);
    const RoutePathPoint b = RoutePathAt(p, p->count - 1);
    const float length = hypotf(b.x_m - a.x_m, b.y_m - a.y_m);
    if (length < .0001f) {
      return Fail(why, kRouteFollowFailLookahead);
    }
    target.x_m += remaining / length * (b.x_m - a.x_m);
    target.y_m += remaining / length * (b.y_m - a.y_m);
  }
  const float dx = target.x_m - x, dy = target.y_m - y;
  const float forward = c * dx + s * dy, lateral = -s * dx + c * dy;
  const float length2 = dx * dx + dy * dy;
  if (forward <= .005f || length2 < .0001f) {
    return Fail(why, kRouteFollowFailTarget);
  }
  const float limit = next.curvature_limit_per_m;
  const float curvature = fmaxf(-limit, fminf(limit, 2 * lateral / length2));
  out->curvature_per_m = curvature;
  out->progress_m = progress;
  out->error_m = sqrtf(best2);
  out->target = target;
  out->line_shift_x_m = shift_x;
  out->line_shift_y_m = shift_y;
  out->valid = true;
  out->status = kRouteFollowValid;
  *publish = *f;
  return true;
}
bool RouteFollowStep(RouteFollower* f, const RouteFollowInput* in, float dt,
                     RouteFollowOutput* out) {
  RouteFollowFail reason = kRouteFollowFailInput;
  const bool ok = StepOnce(f, in, dt, out, &reason);
  if (f != NULL) {
    f->fail = (uint8_t)(ok ? kRouteFollowFailNone : reason);
  }
  return ok;
}
