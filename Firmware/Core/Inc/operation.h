#ifndef HUIYA_CORE_INC_OPERATION_H_
#define HUIYA_CORE_INC_OPERATION_H_
#include <stdbool.h>
#include <stdint.h>

#include "sound_bank.h"

#ifndef HUIYA_TUNING_ENABLED
#define HUIYA_TUNING_ENABLED 0
#endif

typedef enum {
  kOperationBoot,
  kOperationLineWait,
  kOperationLineCollect,
  kOperationLineRetry,
  kOperationMotorWait,
  kOperationMotorDummy,
  kOperationMenu,
  kOperationPrepare,
  kOperationStartWait,
  kOperationRunDummy,
  kOperationStopDummy,
  kOperationSaveDummy,
  kOperationNoData,
  kOperationError,
  kOperationFunctionMenu,
  kOperationSensorTest,
  kOperationFanTest,
  kOperationCourseLogDummy,
  kOperationStartSettle,
  kOperationGyroCal,
  kOperationMotorBench,
  kOperationMotorMaintenance,
  kOperationSettingsMenu,
  kOperationUnsaved,
  kOperationRunArm,
  kOperationRun,
  kOperationRunStop,
  kOperationRunResult,
  // menu 6 "Record", the first-run record in Flash and RAM;
  // RecordConfirm asks before a load overwrites an unsaved RAM record.
  kOperationRecord,
  kOperationRecordConfirm,
  // the line calibration ended with a low point:
  // short = calibrate again, long = go on (LineCalAcceptLow).
  kOperationLineLow
#if HUIYA_TUNING_ENABLED
  ,
  kOperationTuningMenu,
  kOperationTuningArm,
  kOperationTuningMove,
  kOperationTuningResult
#endif
} OperationState;

#if HUIYA_TUNING_ENABLED
// Board view for the tuning menu, filled by the UI adapter each poll.
typedef struct {
  uint8_t runner_state;  // TuneRunnerState: 1 armed, 2 active, 3 done.
  uint8_t reject;        // TuneReject of the last start request.
  uint8_t reason;        // TuneEndReason of the last run.
  bool abnormal;
  uint32_t run_ms;
  int32_t final_speed_mm_s, max_error_mm_s;
  uint32_t distance_mm;       // Current tune.distance.
  uint32_t line_distance_mm;  // Current tune.line_distance ("T:Line").
  uint32_t log_generation, log_records;
  bool log_present, log_reading;
  uint32_t step_us, gap_us;  // Measured control step and period, last run.
  char param_name[17], param_value[11];
  bool param_valid;
} OperationTune;
#endif

typedef struct {
  uint32_t operation, command_nonce, phase, error, side, edges,
      flash_generation;
  bool busy, stored_available[2], restored_ready[2], dirty[2];
} OperationMaintenance;

// Background adapter snapshot. enabled selects the real normal-image flow;
// the portable simulator's demonstration remains separate.
typedef struct {
  bool enabled, armed, running, done, braking, normal, reading, blocked;
  bool start_ready, inhibit_output;
  bool goal_stopped; // the Goal stop is fully still (braked).
  bool returned, return_expired, readable, complete, exclusions_complete;
  bool no_record;  // The last run drove without a record.
  bool second;     // The last accepted arm was the second run's.
  uint8_t first_goal_skip;
  uint32_t phase, fail, generation, reject;
  uint32_t request_reason, fault_reason, off_reason, fault_code;
  uint32_t points, events, intervals, record_fault, record_id;
  uint32_t pair_repeats, pair_skips, queue_high, control_us;
  float heat[2];
  bool heat_warning;
  bool point_overflow, event_overflow;
  // the basic second run's plan (RunBoardPlanView). plan_state
  // takes the OperationPlanState values.
  uint32_t plan_state, plan_build_us, plan_passes;
  uint8_t plan_phase, plan_phases;  // Advanced planner progress.
  uint8_t plan_slot;                // Second 1..5.
  float plan_length_m, plan_predicted_s;
  // the plan holds the coordinate path and which
  // stage refused it (RunBoardPlanFail). second_path: the last run was the
  // coordinate run; its path-following periods (of the periods counted after
  // the Start mark and before braking), returns to line following, and the
  // Start alignment (progress mm, 0 if none).
  bool plan_path, second_path, start_aligned;
  uint32_t plan_fail, path_counted_periods, path_valid_periods, path_fallbacks;
  uint32_t start_aligned_mm;
  // each screen names the slot's method, N (basic),
  // C (coordinate) or X (advanced). The menu and Prepare/Ready read the
  // settings (bit n-1 = Second n); the plan and the run carry their own.
  uint8_t second_path_slots, second_advanced_slots;
  bool plan_advanced, second_advanced;
  uint8_t second_slot;  // The last accepted second run's slot, 0 if none.
  // the first-run record in Flash (RunBoardRecordFlashView).
  // flash_content and flash_op take the OperationFlashContent and
  // OperationFlashOp values. flash_busy: an op runs; save_pending: the save
  // after a first run waits for the outputs off. flash_answer: the answer to
  // the last menu request, flash_requests counts the requests.
  bool flash_available, flash_busy, ram_in_flash, save_pending;
  uint8_t flash_content, flash_op, flash_answer;
  uint32_t flash_content_reason, flash_reason, flash_sector;
  uint32_t flash_points, flash_record_id;  // Valid content only.
  float flash_start_goal_m;
  uint32_t flash_ended;  // Counts Flash ops that ended.
  uint32_t flash_requests;
  // The last save and load alone (record_flash.h): a startup check after a
  // failed save does not hide it. save_record_id against ram_record_id: the
  // save was for the record in RAM.
  uint32_t ram_record_id;
  uint32_t save_ended, save_reason, save_record_id;
  uint32_t load_ended, load_reason;
  // display only: the RAM record's length Start to Goal (0 = no
  // complete record) and the candidates of a crossing's shape rejected
  // before Start, so a missed Start can be noticed on the result screen.
  float record_start_goal_m;
  uint32_t crosses_before_start;
  // display only: the marker points the shown run
  // went without (bit 0..3 = CI, CO, GI, GO), and those it read with the
  // other points' span.
  uint8_t marker_missing, marker_typical;
} OperationPrimary;

// The same values as RecordFlashContent and RecordFlashOp (checked in
// ui_board.c).
typedef enum {
  kOperationFlashUnknown = 0,
  kOperationFlashNone,
  kOperationFlashValid
} OperationFlashContent;
typedef enum {
  kOperationFlashOpNone = 0,
  kOperationFlashOpInspect,
  kOperationFlashOpSave,
  kOperationFlashOpLoad
} OperationFlashOp;
// RunBoardRecordFlashResult + 1 (checked in ui_board.c); None before any.
typedef enum {
  kOperationFlashAnswerNone = 0,
  kOperationFlashAnswerStarted,
  kOperationFlashAnswerSame,
  kOperationFlashAnswerNoRecord,
  kOperationFlashAnswerBusy,
  kOperationFlashAnswerRefused
} OperationFlashAnswer;
// The same values as kRouteStoreOk, kRouteStoreNone and
// kRouteStoreInterrupted (checked in ui_board.c).
enum {
  kOperationFlashReasonOk = 0,
  kOperationFlashReasonNone = 1,
  kOperationFlashReasonInterrupted = 2
};

// The same values as RunBoardPlanFail (checked in ui_board.c).
typedef enum {
  kOperationPlanFailNone = 0,
  kOperationPlanFailSpeed,
  kOperationPlanFailPath,
  kOperationPlanFailDensity
} OperationPlanFail;

// The same value as kRunBoardArmOptics (checked in ui_board.c).
enum { kOperationRejectOptics = 14 };

// The same values as RunBoardPlanState (checked in ui_board.c).
typedef enum {
  kOperationPlanIdle = 0,
  kOperationPlanBuilding,
  kOperationPlanReady,
  kOperationPlanInUse,
  kOperationPlanNoRecord,
  kOperationPlanParams,
  kOperationPlanRefused
} OperationPlanState;

typedef struct {
  OperationMaintenance maintenance;
  OperationPrimary primary;
  bool motor_active, motor_calibrated, motor_foc;
  bool motor_calibration_available[2];
  float motor_speed_rad_s, motor_iq_a;
  float motor_speed_lr[2], motor_iq_lr[2];
  uint32_t motor_requested_mask;
  int8_t motor_forward_sign[2];
  bool motor_calibration_only, motor_angle_done, motor_angle_passed;
  uint32_t motor_angle_completed, motor_angle_quality;
  uint32_t motor_phase, motor_fault;
  bool raw_pressed;
  bool run_active;
  // marker.mirror now, for the Settings "Mirror".
  bool marker_mirror;
  // The last period's ordinary sound lost to a motor or battery warning.
  bool sound_dropped;
  bool line_ready;
  uint8_t line_valid_count;
  uint32_t line_samples;  // Accepted complete OFF/ON pairs in this capture.
  // the 16 line points alone can be used now, and
  // the low channels (LineCalLowMask, bit 0..19).
  bool line_usable;
  uint32_t line_low_mask;
  // Of its marker points (bit 0..3), those a long press keeps in use with the
  // other points' span (LineCalTypicalMask); the rest are left out.
  uint8_t line_typical_mask;
  bool gyro_ready;
  bool gyro_failed;
  bool peripheral_ready;
  bool peripheral_fault;
  bool optical_valid;          // A fresh pair; which of its channels can be
  uint32_t optical_saturated;  // shown is per channel (bit 0..19: cannot).
  int32_t
      optical_delta[20];  // Complete latest ON-OFF pair, channel order fixed.
  bool optical_normalized;
  uint16_t optical_level[20];  // Selected line strength 0..200 after completed
                               // calibration.
#if HUIYA_TUNING_ENABLED
  OperationTune tune;
#endif
} OperationInput;

typedef struct {
  char rows[2][17];
  uint8_t led_bits;
  bool beep;
  bool line_begin, line_finish, line_cancel;
  // one-step: take the calibration just ended
  // (LineCalAcceptLow).
  bool line_accept;
  // one-step events of the Settings "Line cal". Backup keeps
  // the held calibration on entry; restore puts it back on abort or fault.
  bool line_backup, line_restore;
  // one-step: the Settings "Mirror" flips
  // marker.mirror (UartRuntimeSetMarkerMirror).
  bool mirror_toggle;
  bool gyro_restart;
  bool calibration_capture;
  bool motor_dummy;
  bool drive_enabled;  // Actual bench output status only; dummy runs never
                       // drive.
  bool motor_request, motor_request_foc, motor_run, motor_stop;
  bool run_stop;  // One-step brakeable stop; never a bench motor_stop.
  bool run_request, record_discard;
  // one-step events: plan the basic second run from the RAM
  // record, cancel a build in progress, arm the second run.
  bool plan_request, plan_cancel, second_request;
  // one-step request to load the Flash record into RAM.
  bool record_load;
  bool motor_save, motor_restore;
  uint8_t motor_maintenance_action;
  bool motor_warning_start;  // One-step audible pre-motion notice event.
  uint8_t motor_side;        // 0=left, 1=right, 2=both FOC only.
  bool black_line;           // RAM-only; false=white line, true=black line.
  uint8_t mode;
  OperationState state;
  bool dummy_record_available;  // Volatile RAM demonstration only, never Flash.
  bool optical_test;
  bool suction_test;  // Explicit hold-only request; adapter applies 3% maximum.
  uint8_t sensor_channel;
  SoundId sound_request;  // One-step event; None does not restart playback.
#if HUIYA_TUNING_ENABLED
  // One-step events to the board adapter, except the selections they describe.
  bool tune_request, tune_stop, tune_discard;
  uint8_t tune_kind;         // TuneRunKind.
  uint8_t tune_scale;        // Multiplies tune.distance.
  uint8_t tune_mode;         // TuneRunMode.
  uint8_t tune_param_index;  // Which body.*/tune.* value to show.
#endif
} OperationResult;

typedef struct {
  OperationResult result;
  uint32_t entered_ms, raw_changed_ms, pressed_ms;
  bool raw_pressed, stable_pressed, armed, long_consumed;
  bool line_calibrated;
  // in the line calibration entered from Settings "Line cal";
  // line_recal_held is line_calibrated before it, restored on abort.
  bool line_recal, line_recal_held;
  bool gyro_seen_not_ready;
  uint8_t function_index, settings_index;
  bool settings_context, startup_restore, maintenance_seen;
  // the hand restore was skipped by a long press on its screen.
  bool hand_skipped;
  uint32_t maintenance_before_nonce, maintenance_nonce;
  bool motor_armed, motor_started, motor_stopped;
  bool fan_armed, fan_started, fan_interrupted;
  bool primary_pending;
  // a "Second 1" start is pending; second_run: the run (or arm
  // refusal) on the result screen is the second run's.
  bool second_pending, second_run;
  bool second_path;     // The selected plan uses coordinate following.
  bool goal_sounded;    // This run's Goal stop signal was requested.
  bool goal_requested;  // Requested in the last period; watch for a drop.
  // The Record screen shows the answer and completion for its Load request.
  bool record_back;  // Back if true, Load otherwise.
  bool record_asked;
  uint32_t record_ended;     // load_ended when the request was made.
  uint32_t record_requests;  // flash_requests when the request was made.
#if HUIYA_TUNING_ENABLED
  uint8_t tune_index, tune_result_page;
  bool tune_pending, tune_params;
  bool tune_line_cal;  // In the line calibration entered from "T:Line cal".
  bool tune_press_latched;  // Move: this press already counted.
#endif
} Operation;

void OperationInit(Operation* operation, uint32_t now_ms, bool initial_button);
const OperationResult* OperationStep(Operation* operation,
                                     const OperationInput* input,
                                     uint32_t now_ms);
#endif  // HUIYA_CORE_INC_OPERATION_H_
