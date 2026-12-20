// Shared 1 ms run step. From the measured
// wheel, IMU, optical and dedicated marker inputs of one control period it
// produces the left/right Iq command and the stop decision of the primary
// run and the three secondary runs. Moved from the Simulator's Step()
// without behaviour change (section 1.5 bit identity): markers stay
// synchronous, double/float use is as it was. M1 changes since: the line
// loss stops through the deadline (RunStepStep). The Simulator and,
// later, the firmware call it once per period.
//
// Portable C: no allocation, recursion, I/O or clock. The caller owns every
// large array (record, plan, path, visibility, record ring);
// RunStep keeps pointers and its own working state only.
//
// Ownership: every RunStep* function belongs to the control task (on the
// robot, controlTask) and runs there only; others read a RunStepResult copy.
// RunStepInit and RunStepStart run only while stopped: they prepare the
// plan's query index, O(plan points). Another owner's fault (the gyro
// calibration, the record task) is a request that the control task applies
// with RunStepRaiseFault in its own period.
//
// Configuration: RunStepConfig is structural and fixed by RunStepInit; a
// change of kind, path, guard plan, speed source, current limit or other
// Velocity value, steering or line calibration needs a new RunStepInit
// before the next RunStepStart, which takes no configuration. Values that
// may change between set-up and the run arrive as inputs: the speed request
// each period and the speed-profile limits when the profile is seeded.
//
// Order of one period, section 1.3 (RunStepStep): 1 inputs and time, 2
// AccelForward -> SpeedEstimate -> SpeedSource, 3 the line-loss deadline
// -> LineTrack -> LineMarker
// (advanced: re-anchor), 4 the pair distance (at the pair's capture time,
// once per new pair), 5 RunMarkers
// (LineCross, Marker, RunGate), 6 events -> SecondRun, 7 path Odometry ->
// RouteStart -> RouteFollow, 8 RouteGuard, 9 record message (primary), the
// stop reasons and the braking decision, 10 speed
// target, 11 LineFollow/LineSteer -> YawReference, 12 Velocity, 13 the
// fault code. The record owner (run_record.h) and the host displays run
// after it.
#ifndef HUIYA_CORE_INC_RUN_STEP_H_
#define HUIYA_CORE_INC_RUN_STEP_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "accel_forward.h"
#include "fault.h"
#include "line_marker.h"
#include "line_steer.h"
#include "marker_object.h"
#include "odometry.h"
#include "route_follow.h"
#include "route_guard.h"
#include "route_start.h"
#include "run_markers.h"
#include "run_record.h"
#include "run_stop.h"
#include "second_run.h"
#include "speed_estimate.h"
#include "speed_profile.h"
#include "speed_source.h"
#include "velocity.h"

#ifndef HUIYA_ANCHOR_BEEP
#define HUIYA_ANCHOR_BEEP 1
#endif
#ifndef HUIYA_SLOW_BEEP
#define HUIYA_SLOW_BEEP 1
#endif

typedef enum {
  kRunPrimary,   // First run: line steering, record messages.
  kRunBasic,     // Basic second run: speed plan + line steering.
  kRunPath,      // Coordinate second run: path following.
  kRunAdvanced,  // Advanced second run: shifted path + RouteGuard.
  kRunKindCount
} RunKind;

// the steering source of one period after the Goal.
typedef enum {
  kRunYawSourceNone,
  // The path's or the plan's curvature, at most with the secondary line
  // correction (path following, the second runs before the Goal).
  kRunYawSourceCurvature,
  kRunYawSourceLine,  // The line's own command (primary line steering).
  kRunYawSourceHold,  // Heading hold (yaw 0).
} RunYawSource;

// a coordinate run may drive on
// the line instead of the path. Off keeps main's run.
typedef enum {
  kRunLineFallbackOff,
  kRunLineFallbackStay,    // Switched: the line until the end of the run.
  kRunLineFallbackResume,  // Switched: the path again once usable.
  kRunLineFallbackCount
} RunLineFallback;
// Resume (value 2) returns to the path after this many consecutive usable
// periods (50 ms at 1 kHz; 5 cm at 1 m/s), not on one usable period (F3).
#define RUN_LINE_FALLBACK_RESUME_PERIODS 50U

// Why a coordinate run switched to the line (RunSteeringRecord).
typedef enum {
  kRunFallbackNone,
  kRunFallbackEdge,  // The line at a sensor edge (LineTrack kTrackEdge*).
  kRunFallbackLost,  // The line outside the sensors (kTrackLost*).
  kRunFallbackPath,  // The path output became invalid, the line usable.
} RunFallbackReason;

typedef enum {
  kRunSpeedWheel,  // Wheel speed and counted distance.
  kRunSpeedFused,  // SpeedSource over the Kalman estimate.
  kRunSpeedFixed,  // SpeedSource over the fixed-gain estimate.
  kRunSpeedSourceCount
} RunSpeedSource;

// a free-running tick counter (DWT cycles on the
// robot). RunStepResult gives each stage's ticks; a NULL clock gives 0.
typedef uint32_t (*RunStepClock)(void);

// The stages timed in RunStepResult (the period's order, above).
typedef enum {
  kRunStepStageSpeed,     // 2: AccelForward, SpeedEstimate, SpeedSource.
  kRunStepStageLine,      // 3: the pair verdict, LineTrack, LineMarker.
  kRunStepStageMarkers,   // 4-5: the pair distance and RunMarkers.
  kRunStepStageSecond,    // 6-8: second runs only.
  kRunStepStageRecord,    // 9: the record message, primary only.
  kRunStepStageTarget,    // The stop reasons, then 10: the speed target.
  kRunStepStageYaw,       // 11: LineSteer / LineFollow, YawReference.
  kRunStepStageVelocity,  // 12-13: Velocity and the fault code.
  kRunStepStageCount
} RunStepStage;

// Structural: fixed by RunStepInit, never changed by a start or a period.
// second.cross_pose, coordinate and advanced runs. Every
// marker that corrected the progress also moves the pose along the path.
// applied: moved; skipped: not moved, for last_skip. last_m, sum_m: the last
// amount and the signed sum, along the path.
typedef enum {
  kRunCrossPoseSkipNone,
  kRunCrossPoseSkipNoPose,  // No pose kept from the detection.
  kRunCrossPoseSkipNoPath,  // The path has no point at the marker.
  // Found by the wheels, and the pose was beside another marker.
  kRunCrossPoseSkipOther,
} RunCrossPoseSkip;
typedef struct {
  uint32_t applied, skipped;
  float last_m, sum_m;
  uint8_t last_skip;  // RunCrossPoseSkip.
} RunCrossPose;
// What became of one marker the progress was corrected at.
typedef struct {
  RouteMatchUsed used;
  float along_m;  // Moved by; 0 when skipped.
  uint8_t skip;   // RunCrossPoseSkip.
} RunCrossPoseUse;
// The route pose with the optical offset of that period, by wheel distance.
// Marker corrections are kept separately by the follower. One
// sample each 35 mm, 2.2 m in all. A C run's Corner is accepted at most 2.1 m
// after it was seen (a range of 1 m either side, then 60 mm). The straight
// line between two samples is within 1.6 mm of an R100 arc.
// The caller owns it (RunStepConfig.pose_track); the step empties it at each
// start.
enum { kRunPoseHistory = 64 };
typedef struct {
  float distance_m, x_m, y_m, heading_rad;
  float optical_x_m, optical_y_m;
} RunPoseSample;
// record only: the trace below is built where the run
// log reads it, the run-log image (toolchain/project.mk sets
// HUIYA_POSE_TRACE=1 only for RUNLOG=1 without FUSION_LOG), and on the host
// (tests, Simulator: the default 1, the same in every unit). The competition
// image leaves it out, so its RAM, code and steps are main's.
#ifndef HUIYA_POSE_TRACE
#define HUIYA_POSE_TRACE 1
#endif
// record only: every marker cross_pose looked at, with
// what the correction saw. The step writes it and never reads it back; the
// run log (run_pose_log.c) reads the entries past the total it last saw.
// pose: the pose at the detection with the optical offset and the marker
// moves applied or queued then (the estimate the error is taken from);
// line: the record's point on the line at the marker; error: along the line;
// along, dx, dy: what the pose was moved by. Unreached fields stay NAN.
enum { kRunCrossPoseTraceCorner = 0x10 };  // A Corner cross_pose 1 leaves.
typedef struct {
  RouteMatchUsed used;
  float pose_x_m, pose_y_m, line_x_m, line_y_m;
  float error_m, along_m, dx_m, dy_m;
  uint8_t result;  // RunCrossPoseSkip or kRunCrossPoseTraceCorner.
} RunCrossPoseTrace;
typedef struct {
  RunPoseSample samples[kRunPoseHistory];
  SecondRunPendingMarker pending_next;
  uint8_t next, count;
#if HUIYA_POSE_TRACE
  uint32_t trace_total;  // Entries written since the start.
  RunCrossPoseTrace trace[kRouteMatchUsedCapacity];  // [total % capacity].
#endif
} RunPoseTrack;
// the route side of a run whose pose the markers move (C and X): the
// last valid projection of the pose on the path in plan metres from the Start
// (the match's progress is in the same metres), with the wheel distance and
// the follower's along_applied_m of that period. known: there was one, or a
// marker correction without one set it. behind: the last correction did not
// reach the pose. table_m: what the last marker that moved the pose adds to the
// wheels' progress and along_applied_m, for the speed table's second reading.
// Reset at each start.
typedef struct {
  float plan_m, raw_m, along_m, table_m;
  bool known, behind;
} RunRouteSide;
// advanced run only. plan_offset_m:
// plan progress of the last valid projection minus the match's plan progress
// of that period, clamped to the setting's limit; the route search window is
// centred at the match's progress plus it. max_offset_m: the largest
// |plan_offset_m| of the run. valid / invalid: periods whose window followed,
// with the projection valid / not. The last three are record only, read over
// SWD after a run. Reset at each start.
typedef struct {
  float plan_offset_m, max_offset_m;
  uint32_t valid, invalid;
} RunFollowWindow;

// Initial state validated against one immutable secondary plan and record.
// The owner publishes it with the plan and keeps it alive through the run.
typedef struct {
  SecondRun matching;
  RouteFollower follower;
  RouteCornerSelection corners;
  RunKind kind;
} RunStepSecondSetup;

typedef struct {
  RunKind kind;
  // false: the Simulator's Velocity Lab bench (no markers, gate, record or
  // secondary run; primary kind only). The robot always runs a course.
  bool course;
  // Yaw request from LineFollow's secondary correction ("mode 1"); any kind
  // may ask for it, as in the Simulator (the coordinate kinds always do).
  bool secondary_steering;
  RunSpeedSource speed_source;
  LineSteerConfig steer;  // The yaw part carries the secondary line gain.
  VelocityConfig velocity;
  double wheel_radius_m;  // Controller's wheel radius.
  const LineProcessConfig* line;
  // Secondary runs. The record and exclusions are the primary's, read only;
  // exclusions NULL means unavailable.
  RoutePlan* plan;
  // Writable storage to build the index, or NULL/0 to use the immutable
  // index prepared by the owner of the plan before it was published. The
  // count is in blocks; the storage holds kRoutePlanQueryIndexPerBlock floats
  // per block.
  float* plan_query_index;
  size_t plan_query_blocks;
  const RouteRecord* record;
  const RouteExclusion* exclusions;
  const RunStepSecondSetup* second_setup;
  bool marker_correction;
  bool cross_correction;         // Advanced only; no Corner correction.
  // Limit of the sum of crossing corrections since Start with
  // cross_correction. Zero: no limit.
  float cross_total_m;
  // second.cross_pose: 0 off, 1 crossings, 2 crossings and Corner. A
  // marker that corrected the progress also corrects the pose (RunCrossPose).
  uint8_t cross_pose;
  // coordinate and advanced
  // runs re-anchor progress at Corner and crossing markers. It replaces
  // cross_correction and cross_total_m (crossings have no sum cap).
  // The basic (N; set from second.line_anchor) and the
  // coordinate run use every Corner. The advanced run uses only the
  // Corners set in corner_use (a bit per record event, chosen by the plan;
  // it outlives the run); NULL leaves it the crossings alone.
  bool marker_anchor;
  // (second.line_anchor): with marker_anchor on N or C, the line
  // runs' Corner range and Goal (RouteMatch line_anchor). Ignored on X.
  bool line_anchor;
  uint8_t speed_window_reduction_pct;  // 0 keeps the original base half-width.
  float path_curvature_limit_per_m;  // C/X only. Zero keeps the default 30 /m.
  const uint32_t* corner_use;
  // advanced only: the largest
  // distance the route search window may follow the projection away from
  // the match's progress, in metres. The speed table is also read there and
  // the slower taken. Zero, negative or not finite: the window and the speed
  // table use the match's progress (bit for bit as before).
  float follow_window_m;
  // every second run: metres per
  // metre travelled since the Start added to the speed table's half-width
  // (SecondRunSetSpeedMargin). Zero, negative or not finite: main's width.
  float speed_margin_per_m;
  // every second run: the first run's speed (tune.speed)
  // a recovering period drops the target to (SecondRunSetSlowSpeed). Zero,
  // negative or not finite: 0.5 m/s.
  float second_slow_m_s;
  float second_distance_trim_permille;
  SecondRunCrossLog* cross_log;  // Optional record-only advanced diagnostics.
  RunPoseTrack* pose_track;  // cross_pose 1 or 2 only. NULL: no move.
  uint8_t first_goal_skip;  // Explicit practice setting, first run only.
  bool goal_brake_now;      // RAM-only practice setting, second runs only.
  uint8_t line_fallback;    // RunLineFallback; coordinate runs only.
  // a test setting for running the
  // course the other way; the marker judging takes its left and right
  // channels swapped (MarkerSetMirror). Every run kind; false = as before.
  bool marker_mirror;
  // marker points (bit 0..3 = CI, CO, GI, GO, the
  // sensors themselves) this run goes without (MarkerSetMissing). 0 = all 4.
  // Not RunStepInput.marker_missing (one period without the four's values).
  uint8_t marker_missing;
  bool cross_fit_relaxed;  // marker.cross_fit, captured when arming.
  bool body_sat_hold;  // Hold PI error integration on inner-loop saturation.
  // the primary run brakes on a stop request
  // instead of losing its command. A braking
  // second run leaves the plan's speed: the profile, seeded once with this
  // run's last plan command (the measured speed when lower, at least 0), ramps
  // to 0 at the stronger of in->profile's deceleration and the plan's effective
  // one (the plan's Goal entry speed assumes the latter), both taken at the
  // run's first enabled period. false keeps the M0 behaviour bit for bit (the
  // Simulator's default, M0 hash). With it, a period brakes when `brake` is set
  // or the step itself has found a stop reason this run (stop_reasons): speed
  // target 0, Velocity's terminal stop, yaw reference 0 held by the gyro, and
  // the command stays valid through line loss and lost optical pairs.
  // Advanced uses the external brake request only. Its Goal and route
  // guard use the same completion events as without brake_input.
  bool brake_input;
  // Coordinate and advanced runs.
  const RoutePath* path;
  RouteFollowCorrectionConfig correction;
  float forward_uncertainty_m;
  const RouteGuardPlan* guard_plan;  // Advanced only.
  // Zero selects the default for callers without a registry.
  float speed_jerk_max_m_s3;
  RunStepClock clock;  // NULL: every stage time is 0.
} RunStepConfig;

// Pass the secondary kind, plan, record, exclusions, path (for C/X), and
// query-index storage if the index is not yet built. Call before publishing
// the immutable plan, record and setup to RunStepInit.
bool RunStepPrepareSecond(const RunStepConfig* config,
                          RunStepSecondSetup* setup,
                          const RouteCornerConfig* corner_config);

// One control period. Times are the sensor owners' capture times.
typedef struct {
  uint64_t now_us;
  bool enable;  // Drive requested and the stationary gyro calibration done.
  // Wheels: filtered angular speeds, counted mean distance, raw mean speed.
  double left_rad_s, right_rad_s;
  double wheel_distance_m;
  float wheel_speed_m_s;
  uint64_t wheel_us;
  bool wheel_valid;
  // IMU: calibrated roll, pitch, yaw rate and raw specific force.
  float gyro_rad_s[3];
  uint64_t gyro_us;
  bool gyro_valid;
  // gyro_rad_s[2] blends in the wheel-speed yaw; then
  // imu_yaw_rad_s is the IMU sample's own yaw rate, which AccelForward gets,
  // so a sample held at the same time keeps the same value there. false: AccelForward gets gyro_rad_s[2].
  bool yaw_blended;
  float imu_yaw_rad_s;
  float accel_m_s2[3];
  uint32_t accel_us;
  bool accel_valid;
  bool fusion_sensor_frame;  // The IMU vectors above use sensor coordinates.
  bool imu_wheel_brake;      // Caller is braking on wheels after IMU loss.
  bool actuator_limited;     // Either drive was limited since the last period.
  // Optical: the latest pair; frame_new false re-uses a held pair. RunStep
  // accepts a pair only when it is new, complete and at most 2 ms old;
  // 500 ms (the line-loss time) without an
  // accepted pair while enabled stops the run; a saturated pair is
  // dropped and the last outputs carried. An out-of-order pair
  // or a capture-time gap above kLineMaxPairGapUs discards the optical
  // context of every feature.
  const LineFrame* frame;
  bool frame_new;
  // The motion at the pair's own capture time, frame->captured_us:
  // the counted mean distance (as wheel_distance_m)
  // and the calibrated yaw rate (as gyro_rad_s[2]), read by the caller from
  // its short history of its own wheel and gyro samples (interpolated; the
  // newest values for a pair not older than this period). Core uses them for
  // the dedicated marker frame and the pair distance, with an accepted pair
  // only; the distance is kept monotonic and
  // never ahead of the run's distance, and a non-finite value is refused.
  double frame_wheel_distance_m;
  float frame_gyro_rad_s;
  // Dedicated marker channels, zero where unavailable, and whether all are.
  float marker_reflection[4];
  bool marker_valid;
  // this period's pair has no dedicated values (one of
  // the four at the rail): RunMarkers takes no marker observation from it.
  // false (zero) keeps the values in use. Not RunStepConfig.marker_missing
  // (the uint8_t mask of points calibration left out for the whole run).
  bool marker_missing;
  // Primary speed request and the bench's path curvature and steering bias
  // (both 0 on a course).
  float speed_m_s;
  float curvature_per_m;
  float line_bias_rad_s;
  // The primary speed-profile limits as they are now. Read only in the
  // period that seeds the profile (the first enabled period of a run).
  // RunStepInit checks the limits it is given; a value refused at the seed
  // gives a zero command and kFaultVelocityInput with detail 3.
  SpeedProfileConfig profile;
  // The stop state machine brakes (RunStop Braking or Holding). Read only
  // with RunStepConfig.brake_input; it never ends by itself within a run.
  bool brake;
  // Optional, read-only RunStop state and caller inputs for this period.
  // The caller still advances RunStop and decides whether to publish Iq.
  const RunStop* run_stop;
  const RunStopInput* stop_input;
} RunStepInput;

typedef enum {
  kRunStepStarted,
  kRunStepNotInitialized,  // No successful RunStepInit.
  kRunStepPlanRefused,     // RunStepInit could not prepare the plan.
  kRunStepMatchingRefused  // The second run's matching could not start.
} RunStepStartResult;

// A copy of one period's outcome for other owners.
typedef struct {
  float left_iq_a, right_iq_a;  // The command; 0 when not enabled.
  bool enabled, holding;
  bool end_after_hold;  // Turn the drive off now (the hold is reached).
  bool record_ready;    // The record message was written.
  RunGatePhase gate_phase;
  FaultRecord fault;  // First fault of the run (code, detail, time).
  bool stepped;       // false: refused (not initialised or a NULL input).
#if HUIYA_ANCHOR_BEEP
  bool anchor_accepted;  // A progress correction was accepted this period.
#endif
  bool slowdown_started;  // A recovery cap starts after rearming.
  // the stop reasons this step finds while driving, as
  // RUN_STOP_BIT(RunStopReason) for RunStopInput.reasons. `stop_reasons`
  // keeps every reason found since RunStepStart; `new_stop_reasons` has a
  // reason only in the period it was first found. Found with or without
  // brake_input (the M0 behaviour stays; only the bits are new):
  // - kRunStopLineLost: the line-loss deadline (RunStepStep), or
  //   LineTrack's loss expired (500 ms) or the line is not tracked;
  // - kRunStopOptics: 500 ms without an accepted pair;
  // - kRunStopGoal: RunGate's Goal stop request (course);
  // - kRunStopReverse: RunGate's reverse fault (0.05 mm, kept for the M0
  //   hash), or the counted mean distance 0.30 m or one wheel 0.30 m behind
  //   its own furthest point;
  // - kRunStopMarkerLatch: the section 4.2 latch: RunGate refused its input
  //   (the capture failure), or failed on an
  //   expired Gate, a sequence gap or a capture loss (RunGateCaptureLost)
  // before the Goal; kRunStopGateFault: RunGate's other faults.:
  // RunGate no longer produces any of these but the Overrun
  //   (kRunStopGateFault); the branches stay for the fault codes.
  uint32_t stop_reasons, new_stop_reasons;
  bool braking;  // brake_input only: this period braked.
  // clock ticks of each stage and of the whole step.
  uint32_t stage_ticks[kRunStepStageCount];
  uint32_t total_ticks;
  // 2.3: enabled periods of this run without an accepted pair (a repeat or
  // a refusal), and pair IDs skipped between accepted pairs.
  uint32_t pair_repeats, pair_skips;
} RunStepResult;

// what RunStep did with this period's optical pair.
typedef enum {
  kRunPairAccepted,  // New, complete, 0..max_age_us old: every consumer.
  // The last accepted pair again (same ID and capture time, complete, still
  // within its age): tracked again from the stored copy, no new observation.
  kRunPairRepeat,
  // Not used and no new observation: too old, in the future, incomplete,
  // not new this period, or a repeat past its age. Stops nothing alone.
  kRunPairRefused,
  // Out of order against the last accepted pair: an older ID, a capture
  // time not after it, or its ID with another capture time. Not used, and
  // the optical context of every feature is discarded.
  kRunPairDisordered
} RunPairVerdict;

typedef struct {
  uint32_t samples;
  float peak_y_m, peak_distance_m;
} RunLineOffsetPeak;

typedef enum {
  kRunSteeringNearStraight,
  kRunSteeringCurve,
  kRunSteeringCurvatureCount
} RunSteeringCurvature;

typedef struct {
  uint32_t samples;
  float peak_y_m, sum_y_m;
} RunLineOffsetStats;

typedef struct {
  // Optical observations in sensor coordinates, before Start, Start–Goal,
  // then after Goal. The distance is the run's distance at the optical pair.
  RunLineOffsetPeak line[3];
  // Command on the consecutive periods straddling Goal acceptance.
  bool goal_pair_valid;
  float before_goal_rad_s, at_goal_rad_s;
  uint32_t goal_gap_us;
  // Includes the transition at Goal and subsequent valid adjacent commands.
  uint32_t goal_deltas;
  float max_goal_delta_rad_s;
  uint64_t previous_us;
  float previous_yaw_rad_s;
  bool previous_valid, goal_seen;
  // Between Start and Goal, classified by the active path steering curvature.
  RunLineOffsetStats lap_line[kRunSteeringCurvatureCount];
  uint32_t lap_without_curvature;
  // switches to the line this run, and the first one's reason
  // (RunFallbackReason), run distance and time since the run's Start mark.
  uint32_t fallbacks;
  uint32_t fallback_reason;
  float fallback_distance_m;
  uint32_t fallback_after_start_us;
  // periods after the Start alignment, [0]
  // with a valid path output, [n] without one by RouteFollowFail n; and those
  // with the line recovering (counted apart: both can hold).
  uint32_t path_periods[kRouteFollowFailCount];
  uint32_t line_recovering_periods;
} RunSteeringRecord;

// starts of the slow hold (whether or not the cap was below the
// target then), periods held (recovering or not), and returns after the
// clear periods or at a marker correction. A record of the hold's state, not
// of how much it lowered the target.
enum {
  kRunSlowHoldStarts,
  kRunSlowHoldPeriods,
  kRunSlowHoldReturnClear,
  kRunSlowHoldReturnMarker,
  kRunSlowHoldCount
};

typedef struct {
  RunStepConfig config;
  float second_distance_scale;  // Zero bypasses the conversion.
  // kRunStepInitialized once every part accepted its settings in
  // RunStepInit; cleared when a later reset of a part fails.
  uint32_t initialized;
  bool startable;  // false: the plan could not be prepared.
  // Second runs: the last matching set-up (RunStepInit or RunStepStart)
  // succeeded. false: the run does not drive.
  bool matching_ready;
  // an advanced run's Start alignment window (kStartAlignmentLimitM
  // after the anchor) passed without an alignment. The steering stays on the
  // line, so the speed is the first run's at each place
  // (SecondRunInput first_run_speed), not the smoothed path's table.
  // Never a stop. Kept beside the other flags: RunStep's 7200 B budget.
  bool start_align_missed;
  // 2. Speed estimation.
  AccelForward accel_forward;
  AccelForwardOutput accel_corrected;
  SpeedEstimate speed_estimator;
  SpeedEstimateOutput speed_estimated;
  SpeedSource speed_source;
  SpeedSourceOutput speed_selected;
  bool speed_source_ready;
  uint32_t speed_source_started_us;
  float published_distance_m;
  // 3-4. Line.
  LineSteer line_steer;
  LineTrackOutput line_tracked;
  LineObservation line_observation;
  LineMarker marker_features;
  LineMarkerOutput marker_feature_output;
  LineFollowOutput line_steering;
  // The pair distance of the last accepted pair.
  float pair_distance_m;
  bool pair_distance_seen;
  // pair acceptance: the last accepted pair
  // and its stored copy (a repeat is tracked from it), this period's
  // verdict, the pair watch and its latch (until RunStepStart) and the
  // discarded contexts.
  LineFrame line_pair_frame;
  uint32_t line_pair_id;
  uint64_t line_pair_us, line_watch_us;
  RunPairVerdict line_pair_verdict;
  uint32_t line_context_discards;
  bool line_pair_seen, line_pair_accepted, line_watch_armed, line_pairs_lost;
  // ForgetPairs (a run start, its calibration, a controller reset): the
  // next new pair may have any ID and time.
  bool line_pair_order_free;
  // 5. Dedicated markers, crossing and gate.
  RunMarkers markers;
  // 6. Second run and the dedicated sensors' object identification.
  SecondRun second_run;
  SecondRunOutput second_output;
  MarkerObjectOwner objects;
  // 7-8. Path following and its guard.
  Odometry path_odometry;
  uint32_t path_generation;  // One more per path_odometry call.
  OdometryOutput path_pose;
  RouteStart route_start;
  RouteFollowInput route_pose;
  RouteFollower route_follower;
  RouteFollowOutput path_output;
  RunCrossPose cross_pose; // reset at each start.
  float cross_pose_m; // the furthest wheel distance already moved for.
  RunRouteSide route_side; // reset at each start.
  RunFollowWindow follow_window; // reset at each start.
  // (record only, reset at each start): SecondRun's slow hold.
  uint32_t slow_hold[kRunSlowHoldCount];
  RouteGuard route_guard;
  RouteGuardOutput guard_output;
  // 9. Primary record messages: the run counter and its sequence.
  Odometry record_odometry;
  uint32_t record_generation;
  uint32_t record_run, record_sequence;  // record_sequence: produced so far.
  bool record_lost;    // A produced message had no output (latched per run).
  bool record_ready;   // This period produced a record message.
  bool launch_failed;  // Legacy Simulator trace field, always false.
  // 10-12. Speed, yaw and body command.
  SpeedProfile profile;
  SpeedProfileOutput profiled;
  bool seed_profile;
  // A basic second run's braking: seeded once, at the first
  // braking period, from the limits fixed at the run's first enabled period.
  bool second_brake_seeded;
  bool second_goal_seen;
  float goal_brake_min_decel_m_s2;
  YawReferenceOutput mixed;
  RunSteeringRecord steering_record;
  Velocity controller;
  VelocityOutput output;
  // 13. First fault of the run (code, detail, time).
  FaultRecord fault;
  // the run's stop reasons (RunStepResult), whether
  // this period braked, and the reverse watch: the counted mean distance
  // and each wheel's integrated travel, against their furthest points.
  uint32_t stop_reasons, new_stop_reasons;
  bool braking;
  // latched by an abnormal stop or the
  // low-speed end only. A period whose line is unusable holds the heading
  // for that period and the line steering resumes when the line returns.
  bool goal_brake_line_lost;
  bool goal_brake_line_active;  // This period's steering command uses the line.
  // from the Goal on, a change of the steering source into the
  // line (the path or the heading hold before) ramps the yaw reference at
  // the line correction slew instead of one period's step.
  uint8_t goal_yaw_source;  // RunYawSource of the last period.
  bool goal_yaw_known;      // goal_yaw_rad_s is the last valid command.
  bool goal_yaw_blending;
  float goal_yaw_rad_s;
  bool reverse_armed;
  uint64_t reverse_us;
  double reverse_body_max_m;
  float reverse_wheel_m[2], reverse_wheel_max_m[2];
  // 2.3 and 4.4 counts and times of the run (RunStepResult).
  uint32_t pair_repeats, pair_skips;
  uint32_t stage_ticks[kRunStepStageCount];
  uint32_t total_ticks;
  // Read-only view of this period for displays (not control inputs).
  struct {
    bool second_stepped;  // SecondRunStep ran.
    bool second_ok;
    bool slowdown_started;
    uint32_t marker_id;  // The SecondRunInput marker ID.
    bool was_anchored;
    float previous_offset_m, previous_target_m;
    uint32_t previous_accepted;
    bool path_stepped;  // RouteFollowStep ran.
    float previous_optical_x_m, previous_optical_y_m;
    bool guard_stepped;  // RouteGuardStep ran.
    // The second-run trace: this period's
    // SecondRunStep input and the dedicated identification (called, its
    // event, the object ID (0: refused) and whether it was emitted).
    SecondRunInput second_input;
    RouteEventKind identify_kind;
    float identify_station_m;
    uint64_t identify_detected_us;
    uint32_t identify_object_id;
    bool identify_called, identify_emit;
    // the markers cross_pose took this period, in order.
    uint8_t cross_pose_count;
    RunCrossPoseUse cross_pose[kRouteMatchUsedCapacity];
  } view;
  // the line-loss deadline latched this run (until
  // RunStepStart), see RunStepStep.
  bool line_loss_stop;
  // the run drives on the line (path output unused) under
  // config.line_fallback; path_seen: a usable path since the Start mark.
  bool line_fallback_active;
  bool line_fallback_path_seen;
  bool line_fallback_running;       // since_us holds the first running period.
  uint64_t line_fallback_since_us;  // First period after the Start alignment.
  // consecutive periods the path was usable while on the line;
  // value 2 returns only after RUN_LINE_FALLBACK_RESUME_PERIODS of them.
  uint16_t line_fallback_usable;
  // the path is hidden this period (on the line and the line observed,
  // or no path); changed: the hiding went on or off this period.
  bool line_fallback_masked;
  bool line_fallback_changed;
  // (record only): the RouteFollowFail of path_output this period.
  uint8_t path_fail;
  // the final yaw command of the last period, and a ramp from it
  // at the line correction slew after a switch.
  bool fallback_yaw_known;
  bool fallback_yaw_blending;
  float fallback_yaw_rad_s;
  // the last period steered on the path (not the line's primary).
  bool fallback_path_steering;
  // the run has steered on the path at least once (the first path
  // period after Start alignment is not a swap).
  bool fallback_path_steered;
  // T0 of the wait for the first line, the first
  // driven course period (armed false: not driven yet, or since a period
  // that was not driven). 500 ms from it without an acquisition is the
  // line-loss deadline above.
  uint64_t line_wait_us;
  bool line_wait_armed;
  // A guard stop or a Core-owned line-loss stop has reached
  // the hold: the caller turns the drive off (output zero).
  bool end_after_hold;
  bool slowdown_notified;
  bool slowdown_clearing;
  uint32_t slowdown_clear_us;  // Low bits of the first uncapped period.
} RunStep;

enum { kRunStepInitialized = 0x52535431u };  // "RST1".
// kFaultLineSample detail: 500 ms without an accepted optical pair.
// LineTrack statuses, the other details of this code, are below 0x100.
enum { kRunStepNoPairDetail = 0x100u };
// kFaultGateReverse details of the step's own reverse watch (brake_input);
// RunGate's own reverse fault keeps detail kGateReverseFault.
enum {
  kRunStepReverseBodyDetail = 0x100u,
  kRunStepReverseLeftDetail = 0x101u,
  kRunStepReverseRightDetail = 0x102u
};
// reverse travel behind the furthest point that is a stop reason.
extern const float kRunStepReverseBodyM;   // 0.30 m, counted mean distance.
extern const float kRunStepReverseWheelM;  // 0.30 m, each wheel.

// RunStep is budgeted at 7200 B of DTCM. The x86-64 host
// lays it out larger (pointers, alignment), over 7168 B with 's path
// counts.
#if defined(__arm__)
_Static_assert(sizeof(RunStep) <= 7200, "RunStep exceeds its 7200 B budget");
#else
_Static_assert(sizeof(RunStep) <= 7680, "RunStep exceeds its host layout");
#endif
// and 4.6: the message without the shape fields is
// 288 B on the MCU (the x86-64 host lays it out in 296 B).
#if defined(__arm__)
_Static_assert(sizeof(RunRecordMessage) <= 288,
               "RunRecordMessage exceeds 288 bytes");
#endif

// Zeroes the step, checks the configuration and sets up every part, then
// the plans. false: the configuration or a part's settings were refused
// (Velocity, steering, line calibration, the speed estimate and source, the
// profile limits, the odometries, the markers, the follow
// corrections): the step stays uninitialised, every period gives a zero
// command and a fault, and neither the plan nor the record is touched. Or
// the plan could not be prepared (M0 exception: a path or matching refusal
// marks the plan not ready, a guard-plan refusal leaves it; the stopped step
// still tracks the line, as before M0, but RunStepStart refuses). Stopped
// only.
bool RunStepInit(RunStep* step, const RunStepConfig* config,
                 const SpeedProfileConfig* profile);
// Clears the controllers and the line tracking only (Velocity Lab `clear`).
// false: not set up, or a part refused (the step is then uninitialised).
bool RunStepResetControllers(RunStep* step, const SpeedProfileConfig* profile);
// The pair seen while stopped, before the first step (reset only).
void RunStepPrimeLine(RunStep* step, const RunStepInput* input);
// A new run from standstill with the configuration of RunStepInit: the
// profile seed, the speed source, the marker and gate state, the record run
// and the second-run matching, the pair watch and the accepted-pair
// sequence and pair distance (the optical IDs may restart; so does the
// calibration at the run's first enabled period). Stopped only. A refusal
// changes neither the record nor the plan.
RunStepStartResult RunStepStart(RunStep* step);
// One control period. On a primary course period `record` receives the
// record message; the result says whether it was written. A NULL `record`
// in such a period loses the message: the run's record end says so.
//
// (every kind on a course): in every driving period,
// before this period's pair and whether or not one is accepted, an optical
// loss (LineSteerLossExpired: LineTrack's loss_active, not edge following)
// that has lasted the recovery time (500 ms) latches line_loss_stop until
// RunStepStart. Without brake_input, it is not latched during a Goal or guard
// stop. On an advanced run a usable guard verdict takes priority, even
// when path following drops out. If the guard cannot evaluate the period,
// the common line-loss deadline applies. The latch is
// a stop request, not a Velocity fault: kFaultLineLost (detail
// kTrackExpired) is raised and kRunStopLineLost found; without brake_input
// the run brakes as a guard stop does (speed target 0, Velocity's terminal
// stop, the yaw reference 0 held by the gyro, a command that stays valid
// through the lost line) and sets end_after_hold at the hold; with it, the
// reason brakes and the stop state machine turns the drive off. Without
// brake_input, 500 ms without an accepted pair still invalidates the command
// as section 1.4's optical row says: Velocity faults and the output is zero
// (it coasts), with no end_after_hold.
RunStepResult RunStepStep(RunStep* step, const RunStepInput* input,
                          RunRecordMessage* record);
// Fill the observations RunStep owns; leaves the run clock, wheels,
// distance, stop reasons and button state to the caller.
void RunStepObserveStop(const RunStep* step, RunStopInput* input);
// The producer's end of the record run, published once the drive is off
// (RunRecordQueueEnd): the run, the messages produced and the loss latch.
RunRecordEnd RunStepRecordEnd(const RunStep* step);
// Drive off now: zero command, yaw and speed references.
void RunStepDisable(RunStep* step, uint64_t now_us);
// The stationary gravity average, once the gyro calibration is ready.
bool RunStepCalibrateGravity(RunStep* step, uint32_t timestamp_us,
                             const float gravity_m_s2[3]);
// A fault found by another owner, applied by the control task.
void RunStepRaiseFault(RunStep* step, uint16_t code, uint16_t detail,
                       uint64_t now_us);

#endif  // HUIYA_CORE_INC_RUN_STEP_H_
