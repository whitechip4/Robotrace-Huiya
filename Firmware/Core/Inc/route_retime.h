#ifndef HUIYA_CORE_INC_ROUTE_RETIME_H_
#define HUIYA_CORE_INC_ROUTE_RETIME_H_
#include "route_path.h"
#include "route_plan.h"
typedef enum {
  kRouteRetimeIdle,
  kRouteRetimeRunning,
  kRouteRetimeDone,
  kRouteRetimeInvalid
} RouteRetimeStatus;
typedef struct {
  RoutePlanBuilder plan_builder;
  RoutePlan candidate;
  RoutePlan* output;
  const RoutePath* path;
  RoutePlanConfig config;
  RoutePlanPoint* points;
  float* event_progress_m;
  size_t capacity, index, left, right, map_left, map_right;
  size_t last_work, total_work;
  float length_m, start_m, map_raw_m, map_value_m;
  unsigned phase, map_phase;
  RouteRetimeStatus status;
} RouteRetimeBuilder;
bool RouteRetimeBegin(RouteRetimeBuilder* builder, RoutePlan* plan,
                      const RoutePath* path, const RoutePlanConfig* config,
                      RoutePlanPoint* points, size_t capacity,
                      float* event_progress_m, size_t event_capacity);
// Budget includes both production speed-building passes, every geometric
// point/window advance, and each event-coordinate binary-search iteration.
RouteRetimeStatus RouteRetimeStep(RouteRetimeBuilder* builder, size_t budget);

// Geometric arc length, curvature and marker coordinates for either the
// original or shifted path. Preserves all acquisition data. Stopped work.
bool RouteRetime(RoutePlan* plan, const RoutePath* path,
                 const RoutePlanConfig* config, RoutePlanPoint* points,
                 size_t capacity, float* event_progress_m,
                 size_t event_capacity);

// the Corners an advanced run may re-anchor at, a
// bit per record event in bits[words] (all others cleared). A Corner is
// chosen when it is certainly seen (the path's shift within 10.5 mm from
// 10.5 mm before the marker plane to it) and on a gentle bend (|curvature| x
// max speed^2 below the lateral limit within 120 mm). RouteMatchPrepareCorners
// adds the record's own conditions before and after the marker, and the
// run tells neighbours apart. plan and path are the final
// advanced ones over the same record rows; on anything else none is chosen
// (crossings only), never a refusal.
typedef struct {
  const RoutePlan* plan;
  const RoutePath* path;
  const RouteRecord* record;
  uint32_t* bits;
  size_t words, event, row, chosen, total_work;
  float at;
  float seen_m, lead_m;
  uint8_t check;  // 0 next Corner, 1 seen, 2 gentle.
  bool running;
} RouteCornerUseBuilder;
// Clears bits and starts; false only for bits == NULL.
bool RouteCornerUseBegin(RouteCornerUseBuilder* builder, const RoutePlan* plan,
                         const RoutePath* path, uint32_t* bits, size_t words);
// One unit is one event or one record row read; a step stops once budget is
// reached. Returns true while running.
bool RouteCornerUseStep(RouteCornerUseBuilder* builder, size_t budget);
// Begin and step to the end. Returns the number chosen.
size_t RouteCornerUse(const RoutePlan* plan, const RoutePath* path,
                      uint32_t* bits, size_t words);
#endif  // HUIYA_CORE_INC_ROUTE_RETIME_H_
