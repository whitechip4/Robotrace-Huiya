#ifndef HUIYA_CORE_INC_ROUTE_PLAN_H_
#define HUIYA_CORE_INC_ROUTE_PLAN_H_
#include "route_force.h"
#include "route_record.h"

typedef struct {
  float max_speed_m_s;
  float lateral_accel_m_s2;
  float accel_m_s2, decel_m_s2;  // Independently tuned longitudinal limits.
  float start_speed_m_s, finish_speed_m_s;
  float curvature_window_m, position_margin_m;
  float curvature_factor;
  // Motor force model; motor_force_accel_m_s2 = 0 disables it. It is the force
  // of both wheels at the current limit divided by mass. Each segment keeps
  // steering_reserve * min(1, max_speed^2 * |curvature| / lateral) of it for
  // steering: none on straights, all of it where the lateral cap binds.
  // Drag per mass reduces acceleration at the current speed; braking ignores
  // drag. Tuning values until measured on the robot.
  float motor_force_accel_m_s2, motor_drag_per_s, steering_reserve;
  float response_time_s;  // Speed-command preview for actuation/loop latency.
  // Distances from the goal marker plane in measured axle progress. The run
  // supervisor must use the same clear/limit values; tune margins on hardware.
  float stop_clear_m, stop_limit_m, stop_margin_m, stop_delay_s;
  // Approach cap after a missed Start. Zero keeps the regular approach cap.
  float missed_start_speed_m_s;
  // Additional reduction of requested accel/decel at full lateral share.
  // Zero keeps the original speed table. Used only by the planner.
  float curve_derate;
  // Zero keeps the legacy Goal envelope for callers without.
  float goal_decel_max_m_s2;
  // Zero uses position_margin_m for Goal as well as for the curvature scan.
  float goal_position_margin_m;
  // Yaw acceleration with the wheels at the current limit in opposite
  // directions, rad/s^2 (VelocityYawAccelerationLimit); zero disables it.
  // Where the curvature changes, v^2 * |dk/ds| turns the body faster or
  // slower: the table keeps that within kRoutePlanYawShare of it, and the
  // acceleration and braking get only what it leaves.
  float yaw_accel_limit_rad_s2;
  // Optional X comparison input. The caller keeps this model for the plan's
  // whole lifetime. NULL selects the regular plan and current allocation.
  const RouteForceModel* force_model;
} RoutePlanConfig;
typedef struct {
  float distance_m;  // Axle progress relative to recorded START marker plane.
  float curvature_per_m;
  // The speed limit here: lateral, the curvature change, the braking for what
  // follows, the Goal and, up to the Start plane, the start speed. The
  // acceleration from behind is not in it: the run accelerates by
  // RoutePlanAccelerationAt, and RoutePlanReach gives the speed a run from the
  // first point gets to.
  float speed_m_s;
} RoutePlanPoint;
typedef struct {
  RoutePlanConfig config;
  RoutePlanPoint* points;
  size_t count;
  float length_m;
  // Straight-line caps, the largest used anywhere; the run ramp uses these.
  float effective_accel_m_s2, effective_decel_m_s2;
  // Caps with the full steering reserve, accel at max speed. Goal braking uses
  // turn_decel_m_s2 because the stopping area may curve.
  float turn_accel_m_s2, turn_decel_m_s2;
  float goal_speed_m_s, stop_distance_m;
  bool geometric;
  bool ready;
  const RouteRecord* source;
  const float* event_progress_m;  // Optional positions along a modified path.
  // Optional caller-owned immutable index: query_block_count least speeds,
  // then as many largest curvatures and as many largest curvature changes.
  const float* query_block_min;
  size_t query_block_count;
} RoutePlan;
enum {
  // Tied to the record capacity (route_memory.c asserts the whole chain).
  kRoutePlanMaxPoints = HUIYA_ROUTE_POINTS,
  kRoutePlanQueryBlockPoints = 32,
  kRoutePlanQueryMaxBlocks = kRoutePlanMaxPoints / kRoutePlanQueryBlockPoints,
  // Floats per block in a query index: the least speed, and the largest curvature and change of curvature of its segments.
  kRoutePlanQueryIndexPerBlock = 3
};
typedef struct {
  size_t point_reads, block_reads;
} RoutePlanQueryStats;
extern const RoutePlanConfig kRoutePlanDefaultConfig;
extern const float kRoutePlanQueryMaxUncertaintyM;
// Supported configuration range, not measured grip of this robot.
extern const float kRoutePlanMaxSpeed;         // m/s, configuration ceiling.
extern const float kRoutePlanMaxLateralAccel;  // m/s^2, 4 G.
// Part of yaw_accel_limit_rad_s2 the speed table may use.
extern const float kRoutePlanYawShare;
extern const float
    kRoutePlanMaxLongitudinalAccel;  // m/s^2, configuration ceiling.
float RouteGoalBrakeDistance(const RoutePlanConfig* config);
float RouteGoalDeceleration(float speed_m_s, float remaining_m,
                            float max_decel_m_s2);
typedef enum {
  kRoutePlanBuildIdle,
  kRoutePlanBuildRunning,
  kRoutePlanBuildDone,
  kRoutePlanBuildInvalid
} RoutePlanBuildStatus;
// Fixed-size stopped/background iterator. No point-sized workspace. Input and
// output buffers must remain exclusive and alive until completion. Each work
// unit performs one bounded state transition or one point/event/window item;
// even dense speed windows and event validation yield to the supplied budget.
typedef struct {
  RoutePlan candidate;
  RoutePlan* output;
  const RouteRecord* record;
  RoutePlanPoint* points;
  RoutePlanConfig config;
  size_t count, index, left, right, scan, last_work, total_work;
  float length_m, peak_curvature, peak_slope;
  const void* preview_context;
  float (*preview_curvature)(const void*, const RoutePlanPoint*, size_t, size_t,
                             float);
  unsigned phase;
  RoutePlanBuildStatus status;
  bool curve;
} RoutePlanBuilder;
static inline float RoutePlanAdvancedLookahead(float speed_m_s) {
  return fminf(.09f, .05f + .01f * speed_m_s);
}
static inline float RoutePlanForceLateral(const RoutePlanConfig* config,
                                          float speed, float acceleration) {
  return fminf(config->lateral_accel_m_s2,
               RouteForceLateral(config->force_model, speed, acceleration));
}
bool RoutePlanBegin(RoutePlanBuilder* builder, RoutePlan* plan,
                    const RouteRecord* record, const RoutePlanConfig* config,
                    RoutePlanPoint* points, size_t capacity);
bool RoutePlanBeginCurve(RoutePlanBuilder* builder, RoutePlan* plan,
                         const RoutePlanConfig* config, RoutePlanPoint* points,
                         size_t count, float length_m);
// Zero budget makes no progress. output.ready stays false until Done. The
// caller owns cancellation/deadline policy; simply abandon the builder to
// cancel, and invalidate the externally visible plan before reusing buffers.
RoutePlanBuildStatus RoutePlanStep(RoutePlanBuilder* builder, size_t budget);
// Stopped/background work. Immutable complete RAM or decoded Flash record;
// caller keeps input alive, supplies independent output memory. No heap/I/O.
// On any failure the plan is not ready; partial output must not be driven.
bool RoutePlanBuild(RoutePlan* plan, const RouteRecord* record,
                    const RoutePlanConfig* config, RoutePlanPoint* points,
                    size_t capacity);
// Acceleration available at a curvature, its change along the path and a
// speed: the requested one and the motor's, less the steering share
// and the share turning the body takes, and within what the
// yaw share leaves the speed change on a curve. Never negative.
float RoutePlanAcceleration(const RoutePlanConfig* config,
                            float curvature_per_m, float slope_per_m2,
                            float speed_m_s);
// The same for the segment of a ready plan that holds distance_m. O(log N).
float RoutePlanAccelerationAt(const RoutePlan* plan, float distance_m,
                              float speed_m_s);
// where the speed table's limit was
// read this period, for RoutePlanCatchUpDecelerationAt.
typedef struct {
  float near_m, far_m;  // The ends of every window the limit was read over.
  float place_m;        // Where the robot is taken to be (its acceleration's).
  float reach_m;        // The farthest place the robot may be.
  size_t row;           // The row whose limit is the target.
} RoutePlanLimitRead;
// The deceleration a run's command may use while the table's limit is its
// target, at the command's speed:
// - Within what the motors give wherever the robot may be (place_m to
//   reach_m), after the steering share and the share turning the body takes
//   (MotorForce), plus the drag that brakes with no force (motor_drag_per_s):
//   the plan's deceleration where they give that much, else theirs. Where the steering takes every wheel's current, the
//   drag's alone. The velocity loop keeps the steering's current first when
//   the wheels saturate (velocity.c PreserveYaw), so asking more would not
//   take it, but the command would run ahead of the body.
// - More only while the command is above the ramp into the limiting row:
//   the table's speed at the windows' far end (never past that row) less one
//   row, between rows along v^2 (an ordinary brake stays within a row above
//   the target, which steps down a row at a time). Then the plan's
//   deceleration plus what the excess needs on the way from reach_m to the
//   limiting row, at least one row's way, so it grows from the plan's with
//   the excess and moves with the windows, not by rows. At
//   most the least the motors give, with the drag, on any segment over
//   [near_m, far_m], the whole of it: MotorForce, and the yaw share
//   the speed change takes on a curve.
// Without a motor model, the plan's.
float RoutePlanCatchUpDecelerationAt(const RoutePlan* plan,
                                     const RoutePlanLimitRead* read,
                                     float speed_m_s);
// Speed reached at point index from before_m_s at the point before it, within
// the limit there. Index 0 starts the sequence at its limit.
float RoutePlanReach(const RoutePlan* plan, size_t index, float before_m_s);
// Caller has filled strictly increasing distances and finite curvature.
// Apply the same lateral/window/braking limits used by Build.
bool RoutePlanBuildCurve(RoutePlan* plan, const RoutePlanConfig* config,
                         RoutePlanPoint* points, size_t count, float length_m);
bool RoutePlanSourceProgress(const RoutePlan* plan, float progress_m,
                             float* source_progress_m);
// the first run's own speed near a plan progress: the
// lowest of the recorded segment speeds (distance over elapsed time) between
// the places the first run had at progress_m - before_m (not before the
// Start) and progress_m + after_m. The distances are the plan's, as the speed
// table's; each end is turned into the record's. False without a record, a
// usable segment, or when the record ends before the range begins.
bool RoutePlanRecordedSpeed(const RoutePlan* plan, float progress_m,
                            float before_m, float after_m, float* speed_m_s);
// Stopped/background work after the final speed plan. capacity is in blocks:
// needs ceil(count/32) <= capacity blocks and kRoutePlanQueryIndexPerBlock
// floats per block of capacity (at most 3 KiB), separate from the plan's
// point buffer. Plan points
// and workspace must remain immutable and alive until the plan is replaced.
// Rebuilding a plan detaches its index.
// Failure detaches any previous index; partial workspace is never queried.
bool RoutePlanPrepareQueryIndex(RoutePlan* plan, float* block_min,
                                size_t capacity);
// With a prepared index: O(log N + 256 summaries + 62 boundary points), even
// for arbitrarily dense nodes. Without one, retains the legacy O(log N + W)
// lookup, W = points inside the local uncertainty window (at most 8192).
// Speed is the minimum at both brackets. Out-of-map positions hold endpoints.
bool RoutePlanQuery(const RoutePlan* plan, float distance_m,
                    float uncertainty_m, float* speed_m_s,
                    float* curvature_per_m);
// Same query; also the row whose limit is the speed (the first of equal ones).
bool RoutePlanQueryLimit(const RoutePlan* plan, float distance_m,
                         float uncertainty_m, float* speed_m_s,
                         float* curvature_per_m, size_t* row);
// Same query with optional work counters for runtime-budget verification.
bool RoutePlanQueryWithStats(const RoutePlan* plan, float distance_m,
                             float uncertainty_m, float* speed_m_s,
                             float* curvature_per_m,
                             RoutePlanQueryStats* stats);
// Also returns the speed of the centre point, using the same lookup.
bool RoutePlanQueryWithPointSpeed(const RoutePlan* plan, float distance_m,
                                  float uncertainty_m, float* speed,
                                  float* curvature, float* point_speed);
#endif  // HUIYA_CORE_INC_ROUTE_PLAN_H_
