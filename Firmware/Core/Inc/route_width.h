#ifndef HUIYA_CORE_INC_ROUTE_WIDTH_H_
#define HUIYA_CORE_INC_ROUTE_WIDTH_H_
#include "route_smooth.h"
#include "route_straight.h"
extern const size_t kRouteWidthWorkspaceBytes;
typedef enum {
  kRouteWidthIdle,
  kRouteWidthRunning,
  kRouteWidthDone,
  kRouteWidthInvalid,
  kRouteWidthCancelled
} RouteWidthStatus;
typedef struct {
  RoutePath* path;
  RoutePathShift* shifts;
  RouteSmoothResult* result;
  RouteSmoothConfig config;
  RouteStraightBuilder straight;
  size_t index, event, last_work, total_work;
  unsigned phase, next_phase, event_phase, energy_phase, check_phase;
  unsigned solve_pass, trial, repair_pass, rejected_directions;
  float previous_gate, spacing, requested_weight, weight, length_limit;
  float path_length, conditioning, strength, energy, next_energy, next_length;
  float energy_sum, length_sum, previous_length, peak, scale, movement,
      fraction;
  RoutePathPoint previous;
  uint32_t changed;
  RouteWidthStatus status;
  bool previous_fixed, refining, valid, check_valid;
} RouteWidthBuilder;
// Uses the same one shared 192KiB workspace as Smooth. Only one active builder
// is allowed. Every Step work unit is a bounded state/point/event transition;
// no full scan or memset is hidden inside a unit. Caller owns exclusive path,
// shifts and result until Done. Partial shifts are not a published plan.
// First moves path->points onto a straight line around Start, Goal and every
// crossing (route_straight.h, marker_lock_m); shifts stay zero there.
bool RouteWidthBegin(RouteWidthBuilder* builder, RoutePath* path,
                     const RouteSmoothConfig* config, RoutePathShift* shifts,
                     size_t capacity, RouteSmoothResult* result);
RouteWidthStatus RouteWidthStep(RouteWidthBuilder* builder, size_t budget);
void RouteWidthCancel(RouteWidthBuilder* builder);

// A continuous solid transverse capsule centered on the axle. The physical
// footprint must contain it; an outer bounding box or a thin remote bar does
// not establish that. Margin includes localization/tracking uncertainty.
bool RouteWidthConfigValid(const RouteSmoothConfig* config);
// Continuous correspondence to the same recorded segment; includes rotation
// between segment headings at vertices. No nearest-branch substitution.
bool RouteWidthCheck(const RoutePath* path, const RouteSmoothConfig* config,
                     float* min_margin_m);
bool RouteWidthSmooth(RoutePath* path, const RouteSmoothConfig* config,
                      RoutePathShift* shifts, size_t capacity,
                      RouteSmoothResult* result);
#endif  // HUIYA_CORE_INC_ROUTE_WIDTH_H_
