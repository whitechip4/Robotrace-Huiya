#include "route_opt.h"

#include <math.h>

static bool Metrics(const RoutePlan* plan, float* time_s, float* peak) {
  *time_s = *peak = 0;
  float reached = 0;
  for (size_t i = 0; i < plan->count; ++i) {
    const float before = reached;
    reached = RoutePlanReach(plan, i, before);
    *peak = fmaxf(*peak, fabsf(plan->points[i].curvature_per_m));
    if (i) {
      const RoutePlanPoint a = plan->points[i - 1], b = plan->points[i];
      const float from = fmaxf(0, a.distance_m);
      const float to = fminf(plan->length_m, b.distance_m);
      if (to <= from) {
        continue;
      }
      // Constant acceleration on each segment makes v^2 linear in distance.
      // Clip to the gates, excluding recorded approach and braking overrun.
      const float slope =
          (reached * reached - before * before) / (b.distance_m - a.distance_m);
      const float v0 =
          sqrtf(fmaxf(0, before * before + slope * (from - a.distance_m)));
      const float v1 =
          sqrtf(fmaxf(0, before * before + slope * (to - a.distance_m)));
      *time_s += 2 * (to - from) / (v0 + v1);
    }
  }
  return isfinite(*time_s) && *time_s >= 0 && isfinite(*peak);
}
bool RouteOptimize(RoutePath* path, RoutePlan* plan,
                   const RoutePlanConfig* speed, const RouteSmoothConfig* shape,
                   RoutePathShift* shifts, RoutePlanPoint* points,
                   size_t capacity, float* event_progress_m,
                   size_t event_capacity, RouteOptResult* result) {
  if (result == NULL || path == NULL || plan == NULL) {
    return false;
  }
  *result = (RouteOptResult){0};
  plan->ready = false;
  path->shifts = NULL;
  if (!RouteRetime(plan, path, speed, points, capacity, event_progress_m,
                   event_capacity)) {
    return false;
  }
  if (!Metrics(plan, &result->original_time_s,
               &result->original_peak_curvature)) {
    plan->ready = false;
    return false;
  }
  if (!RouteSmooth(path, shape, shifts, capacity, &result->geometry) ||
      !RouteRetime(plan, path, speed, points, capacity, event_progress_m,
                   event_capacity)) {
    path->shifts = NULL;
    plan->ready = false;
    return false;
  }
  if (!Metrics(plan, &result->candidate_time_s,
               &result->candidate_peak_curvature)) {
    path->shifts = NULL;
    plan->ready = false;
    return false;
  }
  // Advanced mode always follows its generated, validated geometry. The
  // baseline metrics describe the result; they never select another mode.
  result->accepted = true;
  result->ready = true;
  return true;
}
