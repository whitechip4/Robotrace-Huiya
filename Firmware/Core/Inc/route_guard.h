#ifndef HUIYA_CORE_INC_ROUTE_GUARD_H_
#define HUIYA_CORE_INC_ROUTE_GUARD_H_
#include "line_process.h"
#include "route_smooth.h"

// Visibility window: +-kRouteGuardSearchM of source distance, at most
// kRouteGuardMaxSegments segments. Shared with the record acceptance contract.
// 
enum { kRouteGuardMaxSegments = 128 };
static const float kRouteGuardSearchM = .24f;
typedef enum { kRouteBoundary, kRouteVisible, kRouteBlind } RouteVisibility;
typedef enum {
  kRouteGuardNone,
  kRouteGuardMissing,
  kRouteGuardDeviation,
  kRouteGuardUncertain,
  kRouteGuardInput
} RouteGuardReason;
typedef struct {
  const RoutePath* path;
  const uint8_t* zones;
  float width_m, depth_m, line_width_m;
  size_t counts[3];
  bool ready;
} RouteGuardPlan;
typedef struct {
  float missing_slow_m, missing_stop_m;
  float error_slow_m, error_stop_m;
  float overlap_stop_margin_m;
  // Soft drift/time budgets: warning and slowdown, never stop by themselves.
  float initial_uncertainty_m, drift_per_m, uncertainty_limit_m;
  uint32_t missing_slow_us, missing_stop_us, blind_limit_us;
  uint32_t deviation_stop_us;
} RouteGuardConfig;
typedef struct {
  float source_progress_m, encoder_m, x_m, y_m, heading_rad, path_error_m;
  uint64_t line_us;
  bool path_valid, acquisition_valid, line_matched, ambiguous;
} RouteGuardInput;
typedef struct {
  RouteVisibility zone;
  RouteGuardReason reason;
  float blind_m, missing_m, uncertainty_m, overlap_m;
  uint64_t blind_us, missing_us, deviation_us;
  bool slow, stop, observed;
} RouteGuardOutput;
typedef struct {
  const RouteGuardPlan* plan;
  RouteGuardConfig config;
  RouteGuardOutput output;
  float encoder_high_water_m;
  uint64_t now_us, line_us;
  uint8_t confirmations;
  bool ready, have_step, deviating;
} RouteGuard;
extern const RouteGuardConfig kRouteGuardDefaultConfig;
// Stopped work. Each byte classifies one reference-grid position from the
// generated axle pose and the supplied sensor centers. No course truth.
bool RouteGuardPlanBuild(RouteGuardPlan* plan, const RoutePath* path,
                         const LineProcessConfig* sensors,
                         const RouteSmoothConfig* body, uint8_t* zones,
                         size_t capacity);
// The body and sensor checks of RouteGuardPlanBuild alone, so a planner can
// refuse unusable geometry before it starts the long stopped work.
bool RouteGuardGeometryValid(const LineProcessConfig* sensors,
                             const RouteSmoothConfig* body);
// The same build in bounded slices. One work unit is one
// point check, one window set-up, one segment distance test of one sensor,
// one channel or point verdict, one crossing-event or erosion cursor move, or
// one final count; about 16 x window segments units per point. Begin only
// checks O(1) input; the path is validated in the slices. RouteGuardPlanBuild
// runs these exact steps in one call, so the bytes do not depend on the budget.
// sensors, path and zones must stay unchanged until Done or Invalid; plan is
// written only at Done.
typedef enum {
  kRouteGuardBuildRunning,
  kRouteGuardBuildDone,
  kRouteGuardBuildInvalid
} RouteGuardBuildStatus;
typedef struct {
  RouteGuardPlan* plan;
  const RoutePath* path;
  const LineProcessConfig* sensors;
  uint8_t* zones;
  float width_m, depth_m, line_width_m, half_m;
  // Current point (visibility): pose, window and per-sensor search state.
  float c, s, qx_m, qy_m, x_m, y_m, best;
  size_t counts[3];
  size_t lo, hi, j;
  uint16_t inner, outer;
  unsigned channel;
  bool open;
  // Crossing events and erosion.
  size_t event, left, right;
  uint8_t zone;
  unsigned phase, sub;
  size_t index, last_work, total_work;
  RouteGuardBuildStatus status;
} RouteGuardPlanBuilder;
// False (status Invalid, plan cleared) for unusable O(1) input.
bool RouteGuardPlanBegin(RouteGuardPlanBuilder* builder, RouteGuardPlan* plan,
                         const RoutePath* path,
                         const LineProcessConfig* sensors,
                         const RouteSmoothConfig* body, uint8_t* zones,
                         size_t capacity);
// At most budget units. Budget 0 makes no progress.
RouteGuardBuildStatus RouteGuardPlanStep(RouteGuardPlanBuilder* builder,
                                         size_t budget);
RouteVisibility RouteGuardZone(const RouteGuardPlan* plan,
                               float source_progress_m);
bool RouteGuardInit(RouteGuard* guard, const RouteGuardPlan* plan,
                    const RouteGuardConfig* config);
// Only while tracking the anchored advanced route. Drive owner brakes on
// stop, then disables actuators; fault stays latched until explicit Init.
// Uncertainty is a configurable drift budget, not a measured covariance.
// Visible-line missing stops only after BOTH distance and time limits. Severe
// geometric deviation must persist for deviation_stop_us continuously; normal
// geometry cancels that pending stop. Defaults are tuning values, not measured
// course-out guarantees. Unusable pose, clock or reference data return false
// and interrupt deviation evidence without requesting a stop. In a visible
// zone only a confirmed observation resets the missing budget.
bool RouteGuardStep(RouteGuard* guard, const RouteGuardInput* input,
                    uint64_t now_us, RouteGuardOutput* output);
#endif  // HUIYA_CORE_INC_ROUTE_GUARD_H_
