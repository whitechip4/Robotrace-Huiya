#ifndef HUIYA_CORE_INC_MOTOR_BOARD_H_
#define HUIYA_CORE_INC_MOTOR_BOARD_H_
#include "foc_run.h"
#include "ground_move.h"
#include "motor_bench.h"
#include "param_board.h"
#ifndef HUIYA_TUNING_ENABLED
#define HUIYA_TUNING_ENABLED 0
#endif
#if HUIYA_TUNING_ENABLED
#include "tune_log.h"
#endif
// Explicit requests only. UI and SWD write side/action first, nonce last.
// No persistent or automatic boot authorization; one request is finite.
// Action 3 calibrates; action 4 explicitly runs FOC from this boot/side cache.
// Action 5 is explicit both/1..5m/s braking, <=1G, <=3000ms decel.
// Action 6: ground-only both100or300mm/s,300mm maximum,brake_ms=0.
// Action9: lifted both100..1000mm/s inspection,brake0,1s/60s/1s thenOFF.
// Actions 11/12 (tuning image) and 13/14 (normal image) are external Iq runs,
// 12 and 14 with the physical output inhibited. They start only through
// MotorBoardRequestTune / MotorBoardRequestExternal, whose request record must
// match every field of the command.
// Action 1 (former automatic run) is refused.
// FOC speed_mm_s is vehicle-forward magnitude; side2 means both.
// Electrical calibration/encoder_sign and all speed/current telemetry remain
// motor-axis coordinates. Multiply by forward_sign only for vehicle display.
typedef struct {
  uint32_t nonce, action, side, speed_mm_s, brake_ms;
} MotorBoardCommand;
extern volatile MotorBoardCommand gMotorBoardCommand;
typedef enum {
  kMotorMaintenanceIdle,
  kMotorMaintenanceBootLoad,
  kMotorMaintenanceQuiesce,
  kMotorMaintenanceSaving,
  kMotorMaintenanceManualTurn,
  kMotorMaintenanceReady,
  kMotorMaintenanceFailed,
  kMotorMaintenanceCanceled
} MotorBoardMaintenancePhase;
typedef struct {
  uint32_t operation, command_nonce, phase, error, side, edges,
      flash_generation;
  bool busy, stored_available[2], restored_ready[2], dirty[2];
} MotorBoardMaintenanceStatus;

typedef struct {
  uint32_t phase, fault;  // MotorBenchPhase and MotorBenchFault numbering.
  uint32_t frames, elapsed_us;
  float id_a, iq_a, vd_v, vq_v, id_ref_a, iq_ref_a;
  float speed_rad_s, speed_ref_rad_s;
  bool enabled, saturated, terminal_latched, external_iq_clamped;
} MotorBoardRunView;
typedef struct {
  uint32_t sequence, phase, fault, frames, max_isr_cycles, max_interval_us;
  uint32_t backend_fault, command_nonce, warning_nonce;
  uint32_t deadline_source, deadline_side, deadline_age_cycles,
      deadline_work_cycles, deadline_gap_cycles;
  uint32_t analysis_state, analysis_cycles, analysis_copy_cycles;
  uint32_t speed_mm_s, foc_frames, saturated_frames;
  uint32_t requested_mask, brake_ms;
  bool post_capture_active;
  // The active motor command belongs to a bench test or calibration.
  bool bench_active;
  float speed_lr[2],
      iq_lr[2];  // Motor-axis values, including signed q current.
  int8_t forward_sign[2];
  int32_t travel, forward_travel, settle_travel;
  uint32_t offset_samples;
  uint16_t raw[3], encoder_count;
  uint8_t side;
  bool active, calibrated, foc, calibration_only;
  bool calibration_available[2];
  uint32_t calibration_generation[2];
  float phase_a[3], speed_ref_rad_s;
  // The calibration and open-loop sequence. During a closed-loop run its
  // phase, fault, enabled and calibration mirror the run.
  MotorBenchOutput bench;
  // The closed-loop run (foc_run.c), motor-axis values.
  MotorBoardRunView run;
  GroundMoveOutput ground;
  bool ground_mode;
  MotorBoardMaintenanceStatus maintenance;
} MotorBoardStatus;
extern volatile MotorBoardStatus gMotorBoardStatus;
// Full point table is analyzed and published by background AFTER inhibition.
// Frozen until the next completed/failed/stopped calibration. nonce identifies
// its original action-3 request even if a later stop command has another nonce.
typedef struct {
  uint32_t sequence, nonce, side, backend_fault;
  bool valid;
  MotorAngleCalReport report;
} MotorBoardCalibration;
extern volatile MotorBoardCalibration gMotorBoardCalibration;
enum {
  kMotorBoardDeadlineNone,
  kMotorBoardDeadlineSampleGap,
  kMotorBoardDeadlineTimerSetup,
  kMotorBoardDeadlineServiceSetup,
  kMotorBoardDeadlinePreload
};
enum { kMotorBoardRunTraceRows = 512 };
enum {
  kMotorBoardTraceEncoderValid = 1,
  kMotorBoardTraceCurrentValid = 2,
  kMotorBoardTraceSpeedValid = 4,
  kMotorBoardTraceOutputEnabled = 8,
  kMotorBoardTraceBraking = 16,
  kMotorBoardTraceAfterOff = 32,
  kMotorBoardTraceBusValid = 64
};
typedef struct {
  uint32_t elapsed_us;
  uint16_t encoder_count, flags;
  float speed_rad_s, iq_ref_a, iq_a, id_a, speed_ref_rad_s;
  float bus_v;
  uint32_t bus_age_us;
} MotorBoardRunTraceRow;
typedef struct {
  uint32_t sequence, nonce, side, count, calibration_generation;
  uint32_t speed_mm_s, foc_frames, saturated_frames;
  float speed_ref_rad_s;  // Signed motor-axis peak, not vehicle speed.
  int32_t forward_sign;   // Frozen with this run; never infer for old logs.
  uint32_t deadline_source, deadline_side, deadline_age_cycles,
      deadline_work_cycles, deadline_gap_cycles;
  uint32_t action, brake_ms, brake_start_us, output_off_us,
      output_off_encoder_count;
  uint32_t post_observed_us, dropped_rows, counts_per_rev;
  uint32_t dense_start_us, dense_end_us, dense_period_us;
  int32_t encoder_sign;
  // BODY counts: raw delta * electrical encoder_sign * physical forward_sign.
  int32_t post_net_counts;
  uint32_t post_reverse_counts, post_max_backtrack_counts;
  float bus_min_v, bus_max_v;
  uint32_t max_bus_age_us;
  uint32_t ground_mode, ground_start_encoder_count, ground_stop_reason;
  float ground_goal_m, ground_end_position_m, ground_end_difference_m;
  bool complete;
  MotorBoardRunTraceRow rows[kMotorBoardRunTraceRows];
} MotorBoardRunTrace;
extern volatile MotorBoardRunTrace gMotorBoardRunTraces[2];
// Read-only SWD telemetry handshake, independent of motor authorization.
// Write a new request value; wait for matching ack, then status stays frozen
// until another request. No halt, stop, arm, or live publisher throttling.
typedef struct {
  uint32_t request, ack;
  MotorBoardStatus status;
} MotorBoardCapture;
extern volatile MotorBoardCapture gMotorBoardCapture;
typedef struct {
  uint32_t request, ack, command_nonce, active_mask;
  MotorBoardStatus side[2];
} MotorBoardDualCapture;
extern volatile MotorBoardDualCapture gMotorBoardDualCapture;
// MotorBoardStatus.backend_fault: why the backend stopped the outputs.
enum {
  kBackendDriver = 1,
  kBackendCurrent,
  kBackendDeadline,
  kBackendWindow,
  kBackendDuration,
  kBackendConfig,
  kBackendBattery,
  kBackendWarning,
  kBackendCommand,
  kBackendCalibration,
  kBackendSpeed,
  kBackendGround,
  kBackendTune,
  kBackendSensor,
  kBackendSupervisor,  // The supervisor stopped renewing its lease.
  // A first or second run reached FocRun's deadline or the supervisor's time
  // limit: RunStep and D_off both failed, so the stop is abnormal (F3 S1).
  kBackendRunDeadline,
  // Everything else healthy, but the last gyro receipt is 5 ms old or older:
  // the tuning run reports it as input_stale.
  kBackendSensorStale
};
// MotorBoardService's sensor state. Lost = 0 and Ready = 1 keep a bool
// argument meaning what it meant before.
enum {
  kMotorSensorsLost = 0,
  kMotorSensorsReady = 1,
  kMotorSensorsImuStale = 2,  // Only the gyro receipt is too old.
};
void MotorBoardInit(void);
bool MotorBoardRequest(uint8_t side);
bool MotorBoardRequestFoc(uint8_t side);
bool MotorBoardRequestSave(void);
bool MotorBoardRequestRestore(uint8_t side);
void MotorBoardStop(void);
// Mutual exclusion between the tasks that call MotorBoardStop, provided by
// the RTOS layer (runtime_board.c: taskENTER_CRITICAL, which does not stop
// the FOC interrupts). Host tests stub them.
void MotorBoardTaskLockEnter(void);
void MotorBoardTaskLockExit(void);
bool MotorBoardActive(void);
// Watchdog only, caller holds PRIMASK. No locks, waits or publication copy.
// Requested wheels while PWM interrupts run (same active contract as doctor).
uint32_t MotorBoardWatchdogRead(uint32_t frames[2]);
bool MotorBoardExclusive(void);
bool MotorBoardMaintenanceRequested(void);
void MotorBoardMaintenanceReady(bool ready);
bool MotorBoardBrakeMonitoring(void);
bool MotorBoardFastVmMonitoring(void);
// Sensor task: a first-run or second-run image is driving, so a fault of the
// optical sensor alone does not cut its bridges: the line
// loss stops the run. Start, bench, tuning and calibration still need it.
bool MotorBoardOpticsFaultTolerated(void);
// Sensor task: the same floor run takes an IMU outage at the stall check,
// failed or hung reads included, as IMU-stale: the bounded window, then
// the input_stale stop. Before the start it stays Lost.
bool MotorBoardImuStallTolerated(void);
void MotorBoardBackground(void);
// Background sound owner only: acknowledge after programming a nonzero tone.
// Only the currently pending warning nonce is accepted; stale acks do nothing.
void MotorBoardWarningAcknowledge(uint32_t nonce);
// Whether this service call may do anything MotorBoardService must not delay:
// true while a command, driver transfer, run start, calibration or maintenance
// is in progress, and otherwise once per millisecond.
bool MotorBoardServiceDue(uint64_t now_us);
bool MotorBoardServiceSettled(void);
void MotorBoardRead(MotorBoardStatus* output);
// What the supervisor reads, without masking anything: the published status's
// sequence guards a copy of these fields. False if the writer stayed busy, and
// the output then keeps its old values.
typedef struct {
  uint32_t phase, backend_fault, fault;
  bool active;
} MotorBoardPeekView;
bool MotorBoardPeek(MotorBoardPeekView* output);
// The supervisor's view of the run: the limits
// FOC no longer judges. The copy masks interrupts for well under a microsecond.
typedef struct {
  bool active;          // A run with its PWM interrupts running.
  bool battery_judged;  // Output stage live in a mode with a battery limit.
  bool floor_run;       // First or second, both wheels in Run: no range.
  bool ground_stale;    // The ground command stopped updating.
  uint32_t run_elapsed_us, run_limit_us;
  // The battery as FOC uses it, its age on the same clock as the run time.
  bool bus_valid;
  float bus_v;
  uint32_t bus_age_us;
  // a floor run carried over a reading that was read but not a
  // positive finite voltage (latched for the run): the supervisor brakes.
  bool bus_invalid;
} MotorBoardSupervisorView;
void MotorBoardSupervisorRead(MotorBoardSupervisorView* output);
// records of the last run per wheel, for
// STATUS CURRENT: FocRun's stats (reset by the next start) and the battery's
// range in the run trace. Record only. The copy masks interrupts briefly.
typedef struct {
  // FocRunKind of the last FOC start (speed, tune, first, second); 0 and
  // zeros when the last start was not one, or a wheel did not start with it.
  uint32_t kind;
  bool floor_run;    // That run was a first or second run.
  float iq_limit_a;  // The Iq limit that run started with.
  bool two_phase;    // That run started in two-phase mode.
  uint32_t frames[2], elapsed_us[2];
  FocRunStats stats[2];
  float bus_min_v[2], bus_max_v[2];
  // Conversions dropped outside their window.
  uint32_t window_held[2];
} MotorBoardCurrentView;
void MotorBoardCurrentRead(MotorBoardCurrentView* output);
// Stops the outputs at once with this kBackend reason, if a run is active.
void MotorBoardSupervisorStop(uint32_t reason);
// FOC disables the outputs when this was not called for 10 ms.
void MotorBoardSupervisorRenew(void);
// Sensor owner. acquisition_paused confirms safe calibration quiesce;
// battery, OLED, current/encoder/Hall and stop service remain scheduled.
// sensors is one of kMotorSensors*.
void MotorBoardService(uint64_t now_us, uint8_t sensors, float battery_v,
                       bool battery_valid, bool acquisition_paused,
                       uint32_t battery_age_us);
void MotorBoardAdcIrq(void);
void MotorBoardTimerIrq(uint8_t side);
// Load meter window: per side, the longest FOC work in the ADC
// interrupt and the oldest sample at its entry, in cycles, since Reset.
void MotorBoardLoadReset(void);
void MotorBoardLoadRead(uint32_t isr_max[2], uint32_t entry_age_max[2]);
// Background UART task reserves stopped ownership before parsing mutations.
// The gate excludes sensor-owner command acceptance, including calibration.
bool MotorBoardUartAcquire(void);
void MotorBoardUartRelease(void);
void MotorBoardUartFlash(bool requested);
void MotorBoardUartWriteWindow(bool requested);
bool MotorBoardUartPausesTransport(void);
bool MotorBoardUartFlashReady(void);
ParamBoard* MotorBoardUartParameters(void);
// External Iq runs, both images. Iq arrives from controlTask as one generation-stamped pair;
// the ADC interrupt accepts each new generation once, holds it until its
// deadline (3 ms after its publish) and latches a stop on expiry, a generation
// going backwards or a non-finite value, or no acceptance within 50 ms of both
// wheels entering Run. Zero Iq until the first acceptance.
typedef enum {
  kMotorBoardExternalEndPermitLost = 0,  // Stopped from outside, no fault.
  kMotorBoardExternalEndInputStale,      // kBackendTune.
  kMotorBoardExternalEndTimeLimit,       // kBackendDuration.
  kMotorBoardExternalEndRunDeadline,     // kBackendRunDeadline: abnormal.
  kMotorBoardExternalEndCurrentTrip,
  kMotorBoardExternalEndBodyFault,  // Timing, window, battery, speed, config.
  kMotorBoardExternalEndImuStale,   // kBackendSensorStale.
} MotorBoardExternalEnd;
typedef struct {
  FocRunKind kind;  // kFocRunKindFirst or kFocRunKindSecond.
  uint32_t run_us;  // Each wheel's FocRun deadline (RunPolicyFocLimits).
  uint32_t trip_wheel_mm_s; // The speed trip.
  float current_override_a;  // Second-run limit for FOC and Iq; zero uses
                             // motor.*.
  bool inhibit_output;       // Action 14: INL_EN held low.
} MotorBoardExternalRequest;
typedef struct {
  float speed_rad_s[2];  // Vehicle forward +, FocRun's 10 ms LPF.
  float iq_a[2];         // Vehicle frame, FOC's measured Iq.
  float bus_v;           // Latest battery sample FOC divides by.
  uint16_t encoder_count[2];
  int8_t body_sign[2];        // Raw count direction to vehicle forward.
  uint32_t wheel_age_cycles;  // Older of the two wheels' last ADC sample.
  uint32_t read_cycles;  // DWT in the masked read, when the counts were taken.
  uint32_t mask_cycles_max, accept_cycles_max;  // Kept until the next run.
  uint32_t run_elapsed_us[2];  // Each wheel's FocRun time since Run (T0 check).
  uint32_t publish_refused;    // Refused publishes since the run was accepted.
  uint32_t start_imu_wait_count,
      start_imu_wait_max_us;   // Stage 0 observations.
  FocRunKind kind;             // Of the accepted run.
  FocRunConfigError config_error;  // Why the last start's FocRunInit refused.
  MotorBoardExternalEnd end;  // Why output stopped; meaningful when !active.
  bool pending;  // A request is not yet consumed by the sensor owner.
  bool active;   // An external run owns the bridges (any setup stage).
  bool run;      // Both wheels in Run.
  bool limited;  // FOC saturated or Iq clamped since the previous read.
} MotorBoardExternalSample;
// The heat sums of one first or second run: sum of id^2 + iq^2 (A^2)
// and the number of current-regulated samples of each wheel.
typedef struct {
  float sum_sq_a2[2];
  uint32_t count[2];
} MotorBoardHeatWindow;
// Normal image, run_board only: a first or second run request. Returns the
// nonzero request ID that is the publish token, or 0 when refused (busy, a
// kind this image does not run, run_us or the trip speed out of range, the
// previous run's heat not taken, or the IDs exhausted).
uint32_t MotorBoardRequestExternal(const MotorBoardExternalRequest* request);
// controlTask. Each holds IRQs for a few register reads or field copies.
void MotorBoardExternalRead(MotorBoardExternalSample* sample);
// False and nothing written unless id is the active run's, stage 4 with both
// wheels in Run, and the generation nonzero.
bool MotorBoardExternalPublish(uint32_t id, uint32_t generation,
                               float left_iq_a, float right_iq_a);
// The one reader of the heat sums: copies and clears them for the run id while
// it is active or is the last run and no new run was accepted. False and
// nothing cleared otherwise.
bool MotorBoardExternalHeatTake(uint32_t id, MotorBoardHeatWindow* window);
#if HUIYA_TUNING_ENABLED
// Tuning run, actions 11 (drive) and 12 (same path, physical output inhibited
// by holding INL_EN low). Both wheels; speed_mm_s is the peak wheel speed for
// the trip and brake_ms carries the total Deadline in ms. The wrappers below
// keep the tuning run's interface on the common external Iq path.
bool MotorBoardRequestTune(uint32_t peak_wheel_mm_s, uint32_t deadline_ms,
                           bool inhibit_output);
typedef struct {
  float speed_rad_s[2];  // Vehicle forward +, mechanical, MotorBench's 10 ms LPF.
  float iq_a[2];         // Vehicle frame, FOC's measured Iq.
  float bus_v;           // Latest battery sample FOC divides by.
  uint16_t encoder_count[2];
  int8_t body_sign[2];        // Raw count direction to vehicle forward.
  uint32_t wheel_age_cycles;  // Older of the two wheels' last ADC sample.
  uint32_t mask_cycles_max, accept_cycles_max;
  TuneEndReason end;  // Why output stopped; meaningful when !active.
  bool pending;       // A request is not yet consumed by the sensor owner.
  bool active;        // A tuning run owns the bridges (any setup stage).
  bool run;           // Both wheels in MotorBench Run.
  bool limited;       // FOC saturated or Iq clamped since the previous read.
} MotorBoardTuneSample;
// controlTask. Each holds IRQs for a few register reads or field copies.
void MotorBoardTuneRead(MotorBoardTuneSample* sample);
// The refusal of the common publish is not returned: tune_run
// publishes only after a read with both wheels in Run (stage 4), with the
// ID of its own request and a generation from 1. A refusal can then only
// mean the run already stopped between the read and the publish; nothing
// drives, the next read shows !active with the end reason, and the refusal
// is counted in MotorBoardExternalSample.publish_refused.
void MotorBoardTunePublish(uint32_t generation, float left_iq_a,
                           float right_iq_a);
#endif
#endif
