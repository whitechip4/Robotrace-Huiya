#ifndef HUIYA_CORE_INC_ROUTE_OPT_H_
#define HUIYA_CORE_INC_ROUTE_OPT_H_
#include "route_retime.h"
#include "route_smooth.h"
typedef struct {
  RouteSmoothResult geometry;
  float original_time_s, candidate_time_s;
  float original_peak_curvature, candidate_peak_curvature;
  bool accepted, ready;
} RouteOptResult;
// Preserve the optical reference and retime the generated advanced path.
// Metrics never reject a valid result. Invalid geometry leaves no ready plan.
bool RouteOptimize(RoutePath* path, RoutePlan* plan,
                   const RoutePlanConfig* speed, const RouteSmoothConfig* shape,
                   RoutePathShift* shifts, RoutePlanPoint* points,
                   size_t capacity, float* event_progress_m,
                   size_t event_capacity, RouteOptResult* result);
#endif  // HUIYA_CORE_INC_ROUTE_OPT_H_
