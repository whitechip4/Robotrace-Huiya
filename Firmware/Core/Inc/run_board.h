#ifndef HUIYA_CORE_INC_RUN_BOARD_H_
#define HUIYA_CORE_INC_RUN_BOARD_H_

/* The normal image's first run: RunStep drives through the external Iq of motor_board,
   RunStop decides how the drive ends, and the record task side seals the
   record. Three callers:

   - RunBoardArm (the operator's request, any task but the control task)
     only posts the request. The next control period performs it (the
     record's Prepare, Off, Finalize and Watch belong to the control task,
     and the run clock has one writer): it fixes the run's policy, prepares
     RunStep, RunStop and the record, then asks motor_board for an external
     run. A refused step writes no Iq, finalizes a prepared record as lost
     and leaves the board Idle or Done; the result is view.last_arm.
   - RunBoardControlStep (controlTask, every 1 ms period) waits for both
     wheels in Run (T0), steps RunStep, feeds its stop reasons with the
     board's own (button, supervisor brake, stale wheels or IMU, a late
     period) to RunStop, and publishes Iq. A brakeable reason brakes from the
     next period through RunStepInput.brake; a non-brakeable one stops the
     bridges in the same period. At Off: the drive stops, the record's end is
     published and the optics demand closes.
   - RunBoardBackground (defaultTask) drains the record ring and, once the
     control task finalizes, finishes, closes and returns the record.

   Off + 1 s without a sealed record is Failed and Off + 3 s without the
   return is Fatal (run_record_state.h); doctor reads RunBoardRecordFatal. */

#include <stdbool.h>
#include <stdint.h>

#include "line_cal.h"
#include "line_process.h"
#include "record_flash.h"
#include "run_record_state.h"
#include "run_step.h"
#include "run_stop.h"

typedef enum {
  kRunBoardIdle = 0,
  kRunBoardArmed,    // External run requested, waiting for T0.
  kRunBoardRunning,  // From T0 to Off.
  kRunBoardDone      // Off; the next arm may start once the record returned.
} RunBoardState;

typedef enum {
  kRunBoardArmOk = 0,
  kRunBoardArmNoConfig,  // RunBoardConfigure never succeeded.
  kRunBoardArmBusy,      // Armed or running.
  kRunBoardArmPolicy,    // RunPolicyArm refused the speed or the Iq limit.
  kRunBoardArmStep,      // RunStepInit or RunStepStart refused.
  kRunBoardArmRecord,    // The record storage is not free (run_record_state).
  kRunBoardArmMotor,     // MotorBoardRequestExternal refused.
  kRunBoardArmPending,   // Posted; the next control period decides.
  kRunBoardArmNoCalibration,
  kRunBoardArmParams,
  kRunBoardSwdIdle,
  kRunBoardSwdUnknownAction,
  kRunBoardSwdStopAccepted,
  // no ready plan, or the RAM record is not the one it was
  // planned from (generation or record id changed).
  kRunBoardArmPlan,
  // no optical pair since the arm, or the last one is
  // too old, at T0. last_arm changes from Ok to this; nothing drove.
  kRunBoardArmOptics
} RunBoardArmResult;

// Oldest pair at T0 that still starts a run. Pairs come every 1 ms, so the
// last one is 1-2 ms old; 20 ms lets several missed pairs pass. An optical
// fault before T0 needs no margin: the motor side cuts it first (it is
// tolerated only while driving). Only the start is judged, never the run.
enum { kRunBoardStartPairMaxUs = 20000 };

/* The basic second run's plan:
   built in RunBoardBackground from the readable RAM record of the first run,
   on the same power-up, into gRoutePlanMemory. Only defaultTask requests,
   steps and cancels it; the control task takes it at the second run's arm
   (Ready -> InUse) and gives it back at Off, so the background never
   rebuilds a plan a run drives with. */
typedef enum {
  kRunBoardPlanIdle = 0,  // None asked for, or cancelled.
  kRunBoardPlanBuilding,  // Stepped in RunBoardBackground.
  kRunBoardPlanReady,     // For the record it names.
  kRunBoardPlanInUse,     // A second run drives with it.
  kRunBoardPlanNoRecord,  // No readable RAM record (or it changed meanwhile).
  kRunBoardPlanParams,    // A UART value or the line calibration is missing.
  kRunBoardPlanRefused    // The build refused the record or values (fail).
} RunBoardPlanState;

// Which build stage refused a plan.
typedef enum {
  kRunBoardPlanFailNone = 0,
  kRunBoardPlanFailSpeed,    // RoutePlanBegin/Step: the speed table.
  kRunBoardPlanFailPath,     // RoutePathBegin/Step: a line-observation gap.
  kRunBoardPlanFailDensity,  // RouteFollowBudget: the path's record density.
} RunBoardPlanFail;

enum { kRunBoardPlanPhases = 13 };  // kPlannerJobPhases (run_board.c checks).

typedef struct {
  RunBoardPlanState state;
  uint32_t generation, record_id;  // The record planned from.
  uint8_t slot;                    // Menu number, 1 through 5.
  // the plan also holds the coordinate path, and the
  // stage that refused it. path_points: the path's points (0 before Ready).
  bool path, advanced;
  RunBoardPlanFail fail;
  uint32_t path_points;
  uint32_t phase;  // Advanced planner step, 1..kPlannerJobPhases.
  // The build's time: Begin, the slices and the summary, each
  // timed on defaultTask including any preemption inside it (an upper bound
  // of the CPU time; the waits between passes not). 0 before Ready.
  uint32_t build_us;
  uint32_t passes;      // Background passes it took (10 ms each: wall time).
  uint32_t work;        // The builder's work units.
  float length_m;       // Start -> Goal of the plan.
  float predicted_s;    // Start -> Goal at the plan's speeds.
  float max_speed_m_s;  // The plan's highest speed.
  // (record only, read over SWD after a run): where the advanced
  // build spent its time. phase_us: planner calls attributed to their opening
  // phase (Begin in 0, the final planner call in the last). Query indexing
  // and the board's end summary count only in build_us. wall_us includes
  // waits between passes and ends when the build ends. The
  // boot-wide maxima of the sensor wake (TimingProbe) and of the control
  // step's wall (LoadProbe, DWT cycles) at the request [0] and at the end
  // [1]: a rise between them happened while this plan was building.
  uint32_t phase_us[kRunBoardPlanPhases];
  uint32_t wall_us;
  uint32_t sensor_wake_max_us[2];
  uint32_t control_wall_max_cycles[2];
} RunBoardPlanView;

typedef struct {
  float max_abs_delta_m;
  float goal_delta_m;
  uint32_t unavailable;
  uint32_t accel_samples;
  uint32_t goal_wait_periods;
  bool goal_valid;
  uint32_t step_failed;
  uint32_t wheel_rejected;
  uint32_t speed_delta_samples;
  double speed_delta_sum_m_s;
} RunBoardFusionEstimate;

typedef enum {
  kRunBoardFusionCalibrationSkipped,
  kRunBoardFusionCalibrationAccepted,
  kRunBoardFusionCalibrationRejected
} RunBoardFusionCalibration;

typedef struct {
  uint32_t generation;
  uint32_t samples;
  uint8_t second_slot;
  bool goal_seen;
  RunBoardFusionEstimate kalman, fixed;
  float peak_yaw_delta_rad_s;
  uint32_t yaw_samples;
  uint32_t wheel_reference_samples;
  float peak_wheel_delta_m_s[2];
  RunBoardFusionCalibration calibration;
  float initial_accel_m_s2[3];
  uint32_t accel_samples_seen;
  uint32_t accel_max_gap_us;
  uint32_t accel_after_wake;
  uint32_t accel_diagnostic[kAccelForwardHeldGyro + 1];
  uint32_t accel_step_failed;
  RunSpeedSource configured_source;
  SpeedSourceReason fallback_reason;
  uint32_t fallback_period;  // First 1-based control period, 0 if never.
} RunBoardFusionView;

/* The first run's settings. Arm forces the first run's shape: kind
   kRunPrimary, a course with markers, brake_input, the FOC first-run kind,
   and its own storage and clock (step.line, plan, record, exclusions,
   plan_query_index, clock are replaced). step.velocity.current_limit_a is
   the Iq limit RunPolicyArm checks. */
typedef struct {
  RunStepConfig step;
  SpeedProfileConfig profile;
  LineCal cal;  // The marker channels' calibration (RunInputMarkerReflection).
  bool black_line;
  float v_max_m_s, a_decel_m_s2;
} RunBoardConfig;

// how the run's Start alignment was
// made (route_start.h); all 0 when the run did not align.
typedef struct {
  float angle_rad, reference_heading_rad;
  float reference_residual_m, observation_residual_m;
  uint8_t fitted;
  bool reference_fitted;
} RunStartAlignRecord;
typedef struct {
  RunBoardState state;
  RunStopState stop_state;
  RunStopReason request_reason, fault_reason, off_reason;
  bool normal;  // RunStop's verdict at Off.
  // a normal Goal stop reached full stillness (Holding,
  // still braked) or completed. The UI sounds the stop signal once on it.
  bool goal_stopped;
  bool inhibit_output;     // Accepted external request's physical inhibition.
  FaultRecord step_fault;  // RunStep's own (0x3103 may sit on a normal Goal).
  RunBoardArmResult last_arm;
  // Current record generation's admission and T0, independent of prior results.
  RunBoardArmResult record_arm;
  bool record_started;
  uint32_t motor_end;  // MotorBoardExternalEnd once the external run stopped.
  uint32_t periods, late_periods, publish_refused, record_pushes_refused;
  uint32_t period_max_us, control_max_us;
  // Periods whose IMU read met the sensor task mid-write and kept the last
  // whole sample; not a stop by itself.
  uint32_t imu_read_misses;
  uint32_t start_imu_wait_count, start_imu_wait_max_us;
  // this run's unusable optical pairs dropped
  // with the last output carried, and Velocity's held periods; not stops.
  uint32_t line_dropped_frames, velocity_held_steps;
  // periods whose wheel count step was above the rate
  // and carried the last step instead of stopping (record only).
  uint32_t count_jumps_held;
  // second-run periods whose wheel distance went back
  // more than 1 mm and kept the last output instead of ending the route
  // match (record only).
  uint32_t route_backs_held;
  // (record only): periods whose yaw had some wheel-speed weight
  // (w > 0) and the run's largest w, as n/1000.
  uint32_t imu_weight_periods, imu_weight_max_permille;
  // Marker evidence for a run without a Start:
  // RunMarkers' counters and its latest event's evidence (copied each
  // period), and the run's peak line strength of the four dedicated channels
  // (CI, CO, GI, GO) and of min(GI, GO) in one pair, as n/200 (the test
  // screen's scale). Zero from each arm.
  uint32_t marker_rejected, marker_crosses, marker_corners;
  // crossing-shaped candidates rejected before Start (display only).
  uint32_t marker_crosses_before_start;
  float marker_last_width_m;
  uint8_t marker_last_sides, marker_last_left_pairs, marker_last_right_pairs;
  bool marker_last_lost_line, marker_last_post_straight, marker_last_wide,
      marker_last_pre_straight;
  uint8_t peak_marker[4];  // CI, CO, GI, GO.
  uint8_t peak_gi_go_both;
  // Why a seen marker made no event, from each
  // arm: optical-context discards, candidates dropped without an event,
  // entries into blocked, and the marker distance (mm, -1 if none) at the
  // first frame, the first unblock, the peak_gi_go_both sample and the
  // latest step. peak_both_state: bit0 blocked, bit1 pending, bit2 always 0
  // (the resume, gone in).
  uint32_t marker_context_discards, marker_dropped_pending,
      marker_block_entries;
  int32_t marker_first_frame_mm, marker_first_unblock_mm, marker_peak_both_mm,
      marker_end_mm;
  uint8_t marker_peak_both_state;
  // The line pairs' timing, from each arm. Why
  // RunStep discarded the optical context: a disordered pair (of them, one
  // with the last accepted pair's ID at another time), an accepted pair more
  // than kLineMaxPairGapUs after the last, the first pair accepted after the
  // run drove without one. The gap between accepted pairs' capture times
  // (<= 1100, <= 2000, <= 4000, > 4000 us; the largest), and the largest age
  // of a pair at its use (accepted or repeated).
  uint32_t line_discard_disordered, line_discard_same_id, line_discard_gap,
      line_discard_first;
  uint32_t pair_gap_le_1100, pair_gap_le_2000, pair_gap_le_4000,
      pair_gap_over_4000, pair_gap_max_us, pair_age_max_us;
  uint32_t pair_repeats, pair_skips, queue_high;
  // One count per accepted pair, reset at arm and retained after Off.
  uint32_t line_saturated_pairs;
  uint32_t line_saturated[HUIYA_LINE_CHANNELS];
  uint16_t line_on_max[HUIYA_LINE_CHANNELS];
  uint32_t points, events, intervals, record_id, record_fault;
  // the record's length, Goal minus Start event (as Flash saves it);
  // 0 when the record is not complete. Display only: a missed Start shows
  // as a record much shorter than the course.
  float record_start_goal_m;
  // what that first run drove without a marker observation
  // (RouteExclusionGaps): gaps, their distance together, the longest.
  uint32_t record_gaps;
  float record_gap_m, record_gap_max_m;
  // The id of the record named by `record` (its generation), whichever run
  // this view shows: a run without a record leaves the earlier generation
  // readable. 0 when that generation published no result.
  uint32_t readable_record_id;
  bool record_complete, exclusions_complete;
  // The run drove without a record: the storage was not free at the arm.
  // Nothing of this run is recorded.
  bool no_record;
  // the basic second run (kRunBasic). It never records, so
  // no_record is also set; the first run's record stays readable.
  bool second;
  // Copied at Off; gates indicates which distances were adopted.
  RunGateDistances second_gate_distances;
  // (record only): a coordinate second run (kRunPath). Periods
  // after the Start mark and before braking (counted), those with path
  // following valid, valid -> not valid changes before braking (back to line
  // following), and the Start alignment: done, and the progress (mm from the
  // Start plane, at least 0) at its first aligned period.
  bool second_path, second_advanced;
  // the marker points this run goes without (bit
  // 0..3 = CI, CO, GI, GO), from its calibration. 0 = all four are used.
  uint8_t marker_missing;
  // Both points of a side were low: read with the other points' span.
  uint8_t marker_typical;
  // the accepted second run's menu slot, 1 through 5
  // (0 for a first run). Its method letter follows second_path/advanced.
  uint8_t second_slot;
  RunSteeringRecord steering_record;  // Coordinate second run, copied at Off.
  uint32_t path_counted_periods, path_valid_periods, path_fallbacks;
  bool start_aligned;
  uint32_t start_aligned_mm;
  RunStartAlignRecord start_align;  // Taken with start_aligned.
  // (record only): the coordinate pose's latched fault, else the
  // kind of its last skipped sample (OdometryFault, 0 = none), and its
  // skipped samples (not integrated; the pose held over them).
  uint32_t path_pose_fault, path_pose_skips;
  float distance_m;
  // The run's heat sums: taken at Off and once more
  // before the next request (MotorBoardExternalHeatTake), added here.
  float heat_sum_sq_a2[2];
  uint32_t heat_count[2];
  float heat_max[2];
  bool heat_warning;
  RunRecordStateView record;
} RunBoardView;

// Any task while Idle or Done. false: refused (bad values), config kept.
bool RunBoardConfigure(const RunBoardConfig* config);
// kRunBoardArmOk: posted (the outcome is view.last_arm after the next
// control period); NoConfig or Busy: not posted.
RunBoardArmResult RunBoardArm(bool inhibit_output);
// defaultTask: take the menu calibration and UART parameters once, then arm.
RunBoardArmResult RunBoardArmFromUi(bool inhibit_output);
// defaultTask: plans the selected Second 1..5 from the readable RAM record.
// A coordinate slot also builds the path and checks its density.
// A Ready plan of the same slot, record and plan values is kept as it is;
// anything else starts a new build. Returns the plan's state after the
// request (InUse: a run drives, not requested).
RunBoardPlanState RunBoardPlanRequest(uint8_t slot);
// defaultTask: a plan still building is abandoned (Idle); others are kept.
void RunBoardPlanCancel(void);
void RunBoardPlanRead(RunBoardPlanView* view);
// defaultTask: arms the selected slot with its Ready plan and captured values.
RunBoardArmResult RunBoardArmSecondFromUi(bool inhibit_output, uint8_t slot);
// Armed or Running; UI must leave its drive alone.
bool RunBoardOwnsMotor(void);
// The button or the operator: brake a running board. Its second button
// request cuts output; holding the switch must not repeat requests.
void RunBoardRequestStop(void);
// doctorTask: latches a brakeable supervisor stop (battery low). true while
// an armed or running board takes it; false means the caller must cut.
bool RunBoardSupervisorBrake(void);
// doctorTask: Off + 3 s without the record's return (until power-off).
bool RunBoardRecordFatal(void);
void RunBoardRead(RunBoardView* view);
// STATUS ANCHOR, record only: the last second run's
// progress corrections at markers and why the others were not used. Read
// straight from the run's state (a torn read is a display matter). Zero
// until the first arm; each arm starts it again.
// The corrections, the reasons and the chosen numbers are all in log, of the
// run's own match: chosen at its start, counted while it ran.
typedef struct {
  bool on;  // second.marker_anchor of that run.
  RouteMatchAnchorLog log;
  uint32_t accepted;
  // The marker classifier: crossings, those whose four pulses fit (only
  // these may correct), and the rejected candidates by MarkerReason.
  uint32_t crosses, cross_anchors;
  uint16_t marker_rejected_by_reason[kMarkerReasonCount];
  // the half-width the speed table was last read over, m.
  float speed_window_m;
  RunCrossPose pose; // the coordinate corrections, second.cross_pose.
} RunBoardAnchorView;
void RunBoardReadAnchor(RunBoardAnchorView* view);
typedef struct {
  uint16_t chosen, skipped[kRouteCornerReasonCount];
  bool have_position;
  float position_m;
} RunBoardCornerView;
bool RunBoardReadCorners(bool advanced, uint32_t index,
                         RunBoardCornerView* view);
typedef struct {
  char mode;
  uint32_t run_us, accepted, accepted_cross, count, omitted;
  float target_m, applied_m;
  bool have_entry;
  RouteEventKind kind;
  RouteCrossMatch entry;
} RunBoardCorrectionView;
bool RunBoardReadCorrection(uint32_t index, RunBoardCorrectionView* view);
uint32_t RunBoardRecordCalibration(LineCalSummary* summary);
bool RunBoardReadSecondCalibration(LineCalSummary* summary);

typedef struct {
  uint32_t primary_fit[kAnchorFitCount], second_fit[kAnchorFitCount];
  uint32_t slow_periods[kSlowCount];
  uint32_t slow_hold[kRunSlowHoldCount];  // RunStep.slow_hold.
  RunKind second_kind;
  bool have_primary, have_second;
  uint8_t primary_speed_source, second_speed_source;
} RunBoardReasonView;
bool RunBoardReadReasons(RunBoardReasonView* view);
typedef struct {
  uint32_t generation, record_id, count;
  bool overflow, have_start, have_goal;
  float start_m, goal_m, passed_m[kRunGoalSkipMax];
} RunBoardLapView;
// Copy the last started second run's evidence only once the drive is off.
bool RunBoardReadLaps(RunBoardLapView* out);
bool RunBoardReadFusion(RunBoardFusionView* out);
// Background owner (UI/UART), immutable RAM only; no Flash operations.
bool RunBoardRecordReading(void);
bool RunBoardRecordDiscard(void);
bool RunBoardRecordInfo(uint32_t* generation, uint32_t* size, uint32_t* crc);
bool RunBoardRecordHold(uint32_t generation);
void RunBoardRecordRelease(void);
bool RunBoardRecordData(uint32_t offset, uint8_t* data, size_t size);

// ---- The first-run record in Flash, defaultTask. ----
// The background checks Flash once after power-on, saves a complete first
// run's record after its return (and never during a run), and steps the
// store a few ms per pass. A save or load failure only shows here and on the
// screen: it never refuses a later run for long and never becomes a fault.
// While a save or load runs (and from the run's end until its save starts)
// an arm answers kRunBoardArmBusy and RunBoardRecordDiscard is refused: the
// store reads or writes the RAM record.
typedef struct {
  bool available;               // The Bank 2 service is set up.
  RecordFlashView flash;        // What Flash holds and the last op.
  bool ram_readable;            // A sealed record in RAM.
  uint32_t ram_record_id;       // Its fingerprint (0 when not readable).
  uint32_t ram_calibration_id;  // Its line calibration id.
  bool ram_in_flash;            // The RAM record is the one Flash holds.
  bool save_pending;            // A complete first run waits for its save.
} RunBoardRecordFlashView;
void RunBoardRecordFlashRead(RunBoardRecordFlashView* out);
// Busy: a Flash op runs or a save is pending (the arm and discard refusal).
bool RunBoardRecordFlashBusy(void);
typedef enum {
  kRunBoardRecordFlashStarted = 0,
  kRunBoardRecordFlashSame,      // RAM and Flash hold the same record.
  kRunBoardRecordFlashNoRecord,  // Load: none in Flash. Save: none in RAM.
  kRunBoardRecordFlashBusy,      // An arm, a run, a Flash op, a UART read.
  kRunBoardRecordFlashRefused,   // The store refused; view.flash.reason.
} RunBoardRecordFlashResult;
// The menu: replaces the RAM record (and drops its plan) with Flash's.
RunBoardRecordFlashResult RunBoardRecordLoad(void);
// The menu: saves the RAM record again (the automatic save failed, or Flash
// holds another one).
RunBoardRecordFlashResult RunBoardRecordSave(void);

void RunBoardInit(void);
void RunBoardControlStep(void);  // controlTask, every period.
void RunBoardBackground(void);   // defaultTask, every pass.
#if HUIYA_ANCHOR_BEEP
bool RunBoardTakeAnchorSound(void);  // Background UI takes one request.
#endif
#if HUIYA_SLOW_BEEP
bool RunBoardTakeSlowSound(void);
#endif

/* SWD mailbox (the robot owner's action 14): write action, then a new nonce
   last. Only action 14 arms, always with inhibit_output. seen receives the
   nonce taken; reject starts at kRunBoardSwdIdle, is kRunBoardArmPending
   until the control period decides, then the RunBoardArmResult (0 armed).
   Another arm seen while Pending is consumed as Busy, never queued. A later
   nonce supersedes the mailbox verdict; the first arm's outcome remains in
   view.last_arm. Action 15 requests braking (also while pending) and is
   consumed immediately; its acknowledgement is StopAccepted. Other
   actions are UnknownAction and never request an external run. */
enum { kRunBoardSwdActionArmInhibited = 14, kRunBoardSwdActionStop = 15 };
typedef struct {
  uint32_t nonce, action, seen, reject;
} RunBoardSwd;
extern volatile RunBoardSwd gRunBoardSwd;

#endif  // HUIYA_CORE_INC_RUN_BOARD_H_
