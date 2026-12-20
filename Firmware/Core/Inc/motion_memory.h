#ifndef HUIYA_CORE_INC_MOTION_MEMORY_H_
#define HUIYA_CORE_INC_MOTION_MEMORY_H_

#include "accel_forward.h"
#include "line_marker.h"
#include "marker.h"
#include "marker_object.h"
#include "route_exclusion.h"
#include "route_follow.h"
#include "second_run.h"
#include "speed_estimate.h"
#include "velocity.h"

// One application's prospective persistent working set. The caller owns the
// instance; this header allocates nothing and never changes the linker layout.
// Include outputs as well as state so the budget cannot count them twice as
// free stack space. Existing primary/path/planner arrays are separate.
//
// Incremental ledger against: unchanged Velocity and RoutePlan storage
// is excluded, but their FULL sizeof growth (including padding) is reserved.
// Baseline Velocity is 136 B on both supported ABIs; baseline RoutePlan is
// 116 B on ARM32 and 144 B on Host64. All SecondRun/RouteFollower state and
// outputs are counted in full, which conservatively also counts their old
// baseline. This is a portable computation-state budget, not a claim about
// sensor-driver buffers, transport/Flash management, task stacks or host-only
// fault/oracle storage; those require separate accounting and final link-map
// validation. No symbol is allocated by this header.
// Cross qualification additionally includes FULL Marker growth against
// (688 B on ARM32 and Host64); the observation frame is embedded there.
enum {
  // The route's own exclusion capacity, never a
  // separate copy: the ledger counts the intervals the record really keeps.
  kMotionExclusionCapacity = kRouteExclusionMaxIntervals,
  // 5 KiB plus the 64 more 20 B exclusion intervals (1,280 B) of the route's
  // 128, rounded up: ARM 5,888 B, Host64 6,072 B (4,608 / 4,792 B with 64).
  // Plus the 2 KiB of the speed index's force summaries.
  kMotionMemoryBudgetBytes = 6144 + 2048,
  kMotionBaselineMarkerBytes = 688,
  kMotionBaselineVelocityBytes = 136,
  kMotionBaselineRoutePlanBytes = sizeof(void*) == 4 ? 116 : 144
};
_Static_assert((int)kMotionExclusionCapacity ==
                   (int)kRouteExclusionMaxIntervals,
               "Motion ledger exclusion capacity follows the route");
_Static_assert(sizeof(void*) == 4 || sizeof(void*) == 8,
               "Motion baseline ledger requires a supported pointer ABI");
_Static_assert(sizeof(Velocity) > kMotionBaselineVelocityBytes,
               "Reaudit Velocity baseline/growth ledger");
_Static_assert(sizeof(RoutePlan) > kMotionBaselineRoutePlanBytes,
               "Reaudit RoutePlan baseline/growth ledger");
typedef struct {
  SpeedEstimate speed;
  SpeedEstimateOutput speed_output;
  AccelForward accel;
  AccelForwardOutput accel_output;
  RouteExclusion exclusions;
  RouteExclusionInterval intervals[kMotionExclusionCapacity];
  float speed_minimum[kRoutePlanQueryIndexPerBlock * kRoutePlanQueryMaxBlocks];
  LineMarker line_marker;
  LineMarkerOutput line_output;
  // The shape table, its capture and the line view are gone; the dedicated sensors' object owner stays.
  MarkerObjectOwner marker_objects;
  SecondRun secondary;
  SecondRunOutput secondary_output;
  RouteFollower follower;
  RouteFollowOutput follower_output;
  uint8_t velocity_growth[sizeof(Velocity) - kMotionBaselineVelocityBytes];
  uint8_t plan_growth[sizeof(RoutePlan) - kMotionBaselineRoutePlanBytes];
  // Cross qualification grows the existing marker owner, rather than adding
  // an independently allocated event/template array. Include all that growth.
  // dropped the corner history: the Marker may be at or
  // below the baseline, then 1 B stands for no growth.
  uint8_t marker_growth[sizeof(Marker) > kMotionBaselineMarkerBytes
                            ? sizeof(Marker) - kMotionBaselineMarkerBytes
                            : 1];
} MotionMemory;

_Static_assert(sizeof(MotionMemory) <= kMotionMemoryBudgetBytes,
               "Combined motion estimation working set exceeds 6 KiB");

#endif  // HUIYA_CORE_INC_MOTION_MEMORY_H_
