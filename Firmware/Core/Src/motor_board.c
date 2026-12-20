#include "motor_board.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "device_board.h"
#include "drv8316_protocol.h"
#include "fast_code.h"
#include "foc_run.h"
#include "foc_timeline.h"
#include "main.h"
#include "run_stop.h"
#include "load_probe.h"
#include "motor_cal.h"
#include "param_board.h"
#include "param_flash_board.h"
#include "adc_trigger.h"
#include "pwm_window.h"
#include "run_policy.h"
#include "uart_runtime.h"

// TIM1/TIM8 CH1..3 drive INHA..C of the left/right DRV8316C (3x PWM); their
// CH5 TRGO2 starts the injected U/V/W current conversion on ADC1/ADC2.
typedef struct {
  TIM_TypeDef* tim;
  ADC_TypeDef* adc;
  GPIO_TypeDef* ports[3];
  uint32_t pins[3];
} MotorBridge;

static const MotorBridge kMotorBridges[2] HUIYA_FAST_RODATA = {
    {TIM1,
     ADC1,
     {MOTOR_L_PWM_U_GPIO_Port, MOTOR_L_PWM_V_GPIO_Port,
      MOTOR_L_PWM_W_GPIO_Port},
     {MOTOR_L_PWM_U_Pin, MOTOR_L_PWM_V_Pin, MOTOR_L_PWM_W_Pin}},
    {TIM8,
     ADC2,
     {MOTOR_R_PWM_U_GPIO_Port, MOTOR_R_PWM_V_GPIO_Port,
      MOTOR_R_PWM_W_GPIO_Port},
     {MOTOR_R_PWM_U_Pin, MOTOR_R_PWM_V_Pin, MOTOR_R_PWM_W_Pin}}};

static const uint32_t kCyclesPerUs = kPwmTicksPerUs;
// The injected trigger, its window and the preload deadline are in
// pwm_window.h: CCR5 6580, falling edge at phase 7420, or
// later in a trigger-sweep tuning image; PreparePwm refuses another CCR5.
// TIM1/TIM8 CCR4: TIM1 OC4 starts TIM8, so TIM8 lags TIM1 by these ticks
// (20 us). Moving it moved the right samples next to the left switching and
// skewed the right current (section 2.12), so it stays apart from the trigger.
enum { kSideSpacingTicks = 5600U };
// Physical wheel installation: vehicle forward is left-axis -, right-axis +.
// This is independent of the electrical encoder sign learned by calibration.
static const int8_t kForwardSigns[2] HUIYA_FAST_RODATA = {-1, 1};
// External Iq runs, both images: the tuning image runs the tuning kind (actions 11/12),
// the normal image the first and second kinds (actions 13/14).
static const uint32_t kExternalIqLifeCycles = 3000U * 280U;
static const uint32_t kExternalIqFirstCycles = 50000U * 280U;
typedef struct {
  uint32_t generation, deadline_cycles;
  float iq[2];  // Vehicle frame: left, right.
} ExternalIqCommand;
// One authority slot. A request writes an immutable record (Pending); the
// next consumption of a command always takes it out, and only a full match at
// acceptance makes it Active. Inhibit, every consumption and every new request
// revoke it; a publish needs the Active ID.
enum { kExternalAuthEmpty, kExternalAuthPending, kExternalAuthActive };
typedef struct {
  uint32_t id;  // Nonzero, never reused.
  FocRunKind kind;
  uint32_t run_us, trip_wheel_mm_s;
  float current_override_a;
  bool inhibit_output;
  MotorBoardCommand command;  // Every field the command must carry.
} ExternalRecord;
static uint32_t external_auth, external_last_id, external_active_id;
static bool external_ids_exhausted;
static ExternalRecord external_pending;  // Valid while Pending.
static ExternalRecord external_run;      // The accepted run's copy.
// Authority and drive state: revoked on every stop and consumption.
static bool external_mode, external_inhibit_output, external_accepted,
    external_both_run;
static uint32_t external_run_cycles, external_publish_cycles;
static volatile ExternalIqCommand external_published;
static ExternalIqCommand external_held;
// Diagnostics of the last run: kept until the next run-action command,
// as the tuning run always kept them.
static uint32_t external_mask_max, external_accept_max,
    external_publish_refused;
static volatile bool external_limited;
static FocRunConfigError external_config_error;
// STATUS CURRENT (B6, and C5): each consumed start request counts
// current_seq and drops the last run's binding; a wheel whose FocRunStart
// took that start holds the same number. current_iq_limit_a is the Iq limit
// FocRunInit took for that start. A normal stop keeps the binding.
static uint32_t current_seq, current_side_seq[2];
static FocRunKind current_kind;
static float current_iq_limit_a;
static bool current_two_phase;  // The same start's two-phase mode.
// The motor speed kinds' ceiling: the former defaults.
static const float kSpeedCurrentLimitMaxA = .5f, kSpeedIqLimitMaxA = .45f;
static void CapAt(float* value, float cap) {
  if (*value > cap) {
    *value = cap;
  }
}
// Heat sums of a first or second run, owned by its ID.
static float external_heat_sum[2];
static uint32_t external_heat_count[2], external_heat_id;
static bool external_heat_untaken;
#if HUIYA_TUNING_ENABLED
static uint32_t tune_request_id;  // The tuning wrapper's publish token.
#define TUNE_ACTION(action) ((action) == 11U || (action) == 12U)
#define PRODUCTION_ACTION(action) false
#define PRODUCTION_MODE false
#else
#define TUNE_ACTION(action) false
#define PRODUCTION_ACTION(action) ((action) == 13U || (action) == 14U)
#define PRODUCTION_MODE                                       \
  (external_mode && (external_run.kind == kFocRunKindFirst || \
                     external_run.kind == kFocRunKindSecond))
#endif
#define EXTERNAL_ACTION(action) \
  (TUNE_ACTION(action) || PRODUCTION_ACTION(action))
// Every command that starts or owns a run (the six lists of in one).
#define RUN_ACTION(action)                                                 \
  ((action) == 3U || (action) == 4U || (action) == 5U || (action) == 6U || \
   (action) == 9U || (action) == 10U || EXTERNAL_ACTION(action))
#define TUNE_MODE (external_mode && external_run.kind == kFocRunKindTune)
#define TUNE_LIMIT_US ((uint64_t)external_run.command.brake_ms * 1000U)
enum { kModeNone, kModeCalibration, kModeFoc };
static uint32_t mode, requested_speed_mm_s, requested_brake_ms;
static bool ground_mode, ground_started, ground_end_latched;
static bool inspection_mode, open_loop_mode;
// The closed-loop run path (FocRun) owns the bridges: FOC mode except the
// open-loop inspection. The bench owns calibration and open loop.
static bool run_mode;
static GroundMove ground;
static GroundMoveOutput ground_output;
static uint64_t ground_last_us;
static uint32_t ground_last_cycles;
static uint32_t ground_generation;
static const float kGroundRadiusM = .014f;
static const float kGroundTargetRadS = .1f / .014f;
static const float kGroundTripRadS = .2f / .014f;
static volatile bool post_active;
static bool post_first;
static uint64_t post_started_us, post_next_us;
static uint16_t post_previous[2];
static int32_t post_peak[2];
static void PostObserve(bool finish);
typedef struct {
  MotorSampleConfig angle;
  uint32_t generation;
  bool valid;
} AngleCache;
static AngleCache angle_cache[2];
static ParamBoard parameters __attribute__((section(".axisram"), aligned(32)));
static MotorCalRecord learned[2] HUIYA_SLOW_BSS,
    analyzed_record HUIYA_SLOW_BSS;
static bool learned_valid[2], analyzed_record_valid;
static MotorCalRestore restore HUIYA_SLOW_BSS;
static MotorCalRestoreOutput restore_output HUIYA_SLOW_BSS;
static MotorBoardMaintenanceStatus maintenance;
static volatile bool maintenance_ready, maintenance_cancel;
static bool parameters_decoded;
static volatile bool uart_gate, uart_flash, uart_write_window;
static uint32_t restore_generation;
static uint64_t maintenance_started_us;
// CRC32 of canonical electrical hardware identity, independent of PI tuning.
static const uint32_t kHardwareProfileCrc = UINT32_C(0x93308622);
static MotorCalIdentity CalIdentity(unsigned side) {
  return (MotorCalIdentity){.side = side,
                            .counts_per_rev = 4096,
                            .pole_pairs = 6,
                            .wiring_revision = 1,
                            .profile_crc = kHardwareProfileCrc};
}
bool MotorBoardMaintenanceRequested(void) {
  return (maintenance.busy && maintenance.operation == 7U) || uart_flash;
}
void MotorBoardMaintenanceReady(bool ready) { maintenance_ready = ready; }

typedef struct {
  MotorBench bench_state;  // Calibration (action 3) and open loop (10).
  FocRun run_state;        // Closed-loop runs.
  uint64_t trace_started_us_state;    // Clock at the first run sample.
  uint32_t trace_next_elapsed_state;  // Run time of the next trace row.
  uint32_t last_cycles_state, update_generation_state, sample_update_state;
  uint32_t active_compare_state[3], loaded_compare_state[3],
      requested_compare_state[3];
  uint32_t frames_state, max_interval_us_state, max_isr_cycles_state;
  float phase_currents_state[3];
  uint16_t raw_codes_state[3], encoder_count_state;
  /* in a run, a conversion outside its window (a gap
     above 55 us, a skipped PWM update, JQOVF) is dropped once: run, the
     dropped ones in a row; held, the run's total; skip_cycles, the time since
     the last sample taken, added to the next one's FOC gap. */
  uint32_t window_run_state, window_held_state, window_skip_cycles_state;
} MotorSideState;
// Window misses in a row that stop a run.
enum { kMotorWindowStop = 3 };
static MotorSideState sides[2];
// Load meter window: written by the ADC interrupt, cleared by
// the window owner; both images carry it.
static uint32_t load_isr_max[2], load_age_max[2];
// The selected context is stable during each IRQ (same priority) or task lock.
static uint8_t observe_side;
static uint32_t requested_mask;
static volatile bool active, pwm_active;
static volatile uint32_t backend_fault;
static uint32_t deadline_source, deadline_side, deadline_age_cycles,
    deadline_work_cycles, deadline_gap_cycles;
static uint32_t core_fault;
static uint64_t started_us;
// Calibration analysis only, never read during a run: AXI SRAM, not DTCM.
static MotorBench analysis_bench __attribute__((section(".axisram"), aligned(32)));
enum { kAnalysisIdle, kAnalysisQueued, kAnalysisRunning, kAnalysisDone };
static volatile uint32_t analysis_state;
static uint32_t analysis_nonce, analysis_side, analysis_fault;
static uint32_t analysis_cycles, analysis_copy_cycles;
// The selected side's state. The FOC interrupt rebinds CTX_SIDE to a local
// pointer: observe_side is a byte that every store may alias, so indexing
// through it reloads and recomputes the address after each write.
#define CTX_SIDE (sides[observe_side])
#define ctx_bench (CTX_SIDE.bench_state)
#define ctx_bench_output (CTX_SIDE.bench_state.output)
#define ctx_run (CTX_SIDE.run_state)
#define ctx_run_output (CTX_SIDE.run_state.output)
#define ctx_trace_started_us (CTX_SIDE.trace_started_us_state)
#define ctx_trace_next_elapsed (CTX_SIDE.trace_next_elapsed_state)
#define ctx_last_cycles (CTX_SIDE.last_cycles_state)
#define ctx_update_generation (CTX_SIDE.update_generation_state)
#define ctx_sample_update (CTX_SIDE.sample_update_state)
#define ctx_active_compare (CTX_SIDE.active_compare_state)
#define ctx_loaded_compare (CTX_SIDE.loaded_compare_state)
#define ctx_requested_compare (CTX_SIDE.requested_compare_state)
#define ctx_frames (CTX_SIDE.frames_state)
#define ctx_max_interval_us (CTX_SIDE.max_interval_us_state)
#define ctx_max_isr_cycles (CTX_SIDE.max_isr_cycles_state)
#define ctx_phase_currents (CTX_SIDE.phase_currents_state)
#define ctx_raw_codes (CTX_SIDE.raw_codes_state)
#define ctx_encoder_count (CTX_SIDE.encoder_count_state)
#define ctx_window_run (CTX_SIDE.window_run_state)
#define ctx_window_held (CTX_SIDE.window_held_state)
#define ctx_window_skip_cycles (CTX_SIDE.window_skip_cycles_state)
static uint32_t command_consumed, service_started, stage, config_frame;
static bool driver_pending, verify_retry, verify_fault;
// the driver ICs stay awake after the
// first setup. driver_configured says the setup frames were written and read
// back with nSLEEP held high since, for the bridge layout driver_layout (the
// requested_mask of that setup, which fixes CTRL4 per bridge). A start with
// the same layout skips the wake and the writes but still reads every setup
// register back (verify_only) before PWM starts; a mismatch there writes the
// whole setup in the same start. Stage 3 still reads both status registers.
// Inhibit drops it (and sleeps) on a driver, config or battery stop, so the
// next start takes the original wake-and-write path.
static bool driver_configured, verify_only;
static uint32_t driver_layout;
static uint32_t verify_frame, verify_mark, publish_cycles;
static volatile uint32_t warning_ack, warning_ack_cycles;
static bool calibration_pending;
static uint32_t calibration_nonce;
static float bus_v;
static bool bus_valid;
// What the run path reads: the battery judged when it was received (valid,
// finite, positive, not older than 300 ms), whether it is inside the FOC range
// 6.5 to 8.6 V, its reciprocal, and the cycle count it was sampled at for the
// freshness check in the interrupt. A floor run does not look at the range
// once it drives: the range is
// recorded (the run trace's bus_min_v and bus_max_v), not judged, then.
static bool bus_ok, bus_in_range;
static float bus_inverse;
// what the FOC interrupt divides by, whether a
// floor run carries the last good reading, and whether a reading it carries
// over was read but not a positive finite voltage.
static float bus_drive_v;
static bool bus_carried, bus_invalid;
static uint32_t bus_cycles;
enum { kBusFreshCycles = 300000U * 280U };
static uint64_t bus_received_us, clock_us;
static uint32_t clock_cycles, clock_remainder;
volatile MotorBoardCommand gMotorBoardCommand;
volatile MotorBoardStatus gMotorBoardStatus;
volatile MotorBoardCalibration gMotorBoardCalibration;
volatile MotorBoardCapture gMotorBoardCapture;
volatile MotorBoardRunTrace gMotorBoardRunTraces[2]
    __attribute__((section(".axisram"), aligned(32)));
volatile MotorBoardDualCapture gMotorBoardDualCapture;
#define gMotorBoardRunTrace (gMotorBoardRunTraces[observe_side])
static volatile bool trace_pending;
_Static_assert(sizeof(MotorBoardCommand) == 20, "stopped speed command ABI");
_Static_assert(offsetof(MotorBoardCommand, brake_ms) == 16,
               "explicit brake ABI");
_Static_assert(offsetof(MotorBoardCommand, speed_mm_s) == 12,
               "speed command offset");
_Static_assert(sizeof(MotorBoardRunTraceRow) == 36,
               "bounded FOC trace row ABI");
_Static_assert(offsetof(MotorBoardCapture, request) == 0,
               "capture request ABI");
_Static_assert(offsetof(MotorBoardCapture, ack) == 4,
               "capture acknowledgement ABI");
_Static_assert(offsetof(MotorBoardCapture, status) == 8, "capture status ABI");
// All limits are the deliberately restricted, wheels-lifted ctx_bench envelope.
static const MotorBenchConfig kBenchConfig HUIYA_FAST_RODATA = {
    .foc = {50, 100, 40, 0.3f, 300.0f, 0.2f, 0.5f, 6.5f, 8.6f, 0.02f,
            PWM_BENCH_MAX_DUTY},
    .counts_per_rev = 4096,
    .amps_per_code = {3.3f / 4095.0f / 0.6f, 3.3f / 4095.0f / 0.6f,
                      3.3f / 4095.0f / 0.6f},
    .offset_min = 1800,
    .offset_max = 2300,
    .offset_spread = 32,
    .offset_samples = 64,
    .align_us = 400000,
    .sweep_us = 1500000,
    .run_us = 5000000,
    .speed_ramp_us = 1000000,
    .timeout_us = 30000000,
    .angle_hold_us = 1000000,
    .angle_collect_us = 200000,
    .calibration_only = true,
    .align_v = 0.40f,
    .target_rad_s = 71.42857f,
    .trip_rad_s = 100.0f,
    .speed_kp = 0.01f,
    .speed_ki = 0.013333333f,
    .iq_limit_a = 0.15f,
    .min_pole_pairs = 6,
    .max_pole_pairs = 6,
    .pole_tolerance = 0.08f,
    .settle_counts = 8};
static inline uint64_t RunLimitUs(void) {
  // A first or second run: the copy taken at acceptance, run_us + 0.1 s, at
  // most 180 s, after each wheel's FocRun deadline (section 4.5.2).
  return inspection_mode    ? 64000000U
         : ground_mode      ? 5000000U
         : TUNE_MODE        ? TUNE_LIMIT_US
         : PRODUCTION_MODE  ? RunPolicySupervisorLimitUs(external_run.run_us)
         : mode == kModeFoc ? 6000000U
                            : 30000000U;
}
// The status keeps one numbering for both owners (MotorBenchPhase and
// MotorBenchFault); the run's phases and faults map onto it.
HUIYA_FAST_CODE static uint32_t RunPhaseCode(FocRunPhase phase) {
  switch (phase) {
    case kFocRunOffsets:
      return (uint32_t)kMotorBenchOffsets;
    case kFocRunRun:
      return (uint32_t)kMotorBenchRun;
    case kFocRunDone:
      return (uint32_t)kMotorBenchDone;
    case kFocRunFault:
      return (uint32_t)kMotorBenchFault;
    case kFocRunIdle:
    default:
      return (uint32_t)kMotorBenchIdle;
  }
}
// Whether this side's owner is in its run phase.
HUIYA_FAST_CODE static bool SideRunning(unsigned side) {
  return run_mode ? sides[side].run_state.output.phase == kFocRunRun
                  : sides[side].bench_state.output.phase == kMotorBenchRun;
}
HUIYA_FAST_CODE static float SideSpeed(unsigned side) {
  return run_mode ? sides[side].run_state.output.speed_rad_s
                  : sides[side].bench_state.output.speed_rad_s;
}
// a first or second run drives, both wheels
// in the run phase after their offsets. Only then do the service, the FOC
// input, the supervisor view and the run trace skip the battery range; the
// acceptance, the preparation and the offsets still judge it.: the IMU outage and the carried battery share this one
// condition; a run with its output inhibited is not a floor run.
HUIYA_FAST_CODE static bool FloorDriving(void) {
  return PRODUCTION_MODE && active && stage == 4U && !external_inhibit_output &&
         sides[0].run_state.output.phase == kFocRunRun &&
         sides[1].run_state.output.phase == kFocRunRun;
}
// The board's motor configuration as the run path takes it. Task context.
static FocRunConfig RunConfigFrom(const MotorBenchConfig* c, FocRunKind kind) {
  FocRunConfig r = {.kind = kind,
                    .kp_v_per_a = c->foc.kp_v_per_a,
                    .ki_v_per_as = c->foc.ki_v_per_as,
                    .current_limit_a = c->foc.current_limit_a,
                    .trip_current_a = c->foc.trip_current_a,
                    .min_bus_v = c->foc.min_bus_v,
                    .max_bus_v = c->foc.max_bus_v,
                    .min_duty = c->foc.min_duty,
                    // The run path's own ceiling, raised in
                    // two-phase mode; MotorBench keeps
                    // c->foc.max_duty (0.50).
                    .max_duty = c->run_two_phase ? PWM_RUN_TWO_PHASE_MAX_DUTY
                                                 : PWM_RUN_MAX_DUTY,
                    .two_phase = c->run_two_phase,
                    .counts_per_rev = c->counts_per_rev,
                    .offset_min = c->offset_min,
                    .offset_max = c->offset_max,
                    .offset_spread = c->offset_spread,
                    .offset_samples = c->offset_samples,
                    .settle_counts = c->settle_counts,
                    .cycles_per_us = kCyclesPerUs,
                    .pwm_period_ticks = 7000U,
                    .run_us = c->run_us,
                    .speed_ramp_us = c->speed_ramp_us,
                    .speed_decel_us = c->speed_decel_us,
                    .speed_zero_hold_us = c->speed_zero_hold_us,
                    .target_rad_s = c->target_rad_s,
                    .trip_rad_s = c->trip_rad_s,
                    .speed_kp = c->speed_kp,
                    .speed_ki = c->speed_ki,
                    .iq_limit_a = c->iq_limit_a,
                    .external_iq = c->external_iq,
                    .ff_resistance_ohm = c->ff_resistance_ohm,
                    .ff_bemf_v_s_per_rad = c->ff_bemf_v_s_per_rad};
  for (unsigned p = 0; p < 3; ++p) {
    r.amps_per_code[p] = c->amps_per_code[p];
  }
  return r;
}
// How long FOC keeps driving without hearing from the supervisor, which renews
// every 2 ms. One late renewal is not a stop: 1 s, the order
// of seconds. A stopped supervisor is caught first by the software
// watchdog (no progress for 250 ms), then by the IWDG (about 1 s). The int32
// DWT comparison in Deadline keeps this under about 7.6 s.
enum { kSupervisorLeaseCycles = 1000000 * 280 };
static volatile uint32_t supervisor_lease_until;
// when only the gyro receipt is too old, an external run that
// already drives (stage 4) keeps its bridges for this long from the gap's
// first stale call, so the upper layer can brake both wheels to 0 on wheel
// speed alone. It equals the shortest Off deadline of the upper layers
// (tune_move's D_off with a zero ramp: delay, margin, the 200 ms hold, the
// Off delay and margin), so it never outlasts their own Off. Sensor-task
// only; cleared at each start and when the gyro is back. Every other loss still inhibits at
// once.
// on a first or second run that drives
// (FloorDriving) the control task brakes at kRunStopImuGraceUs of the same gap
// (run_stop.h) and reaches Off within its brake budget B; this side does not
// cut while it brakes, only as the backstop after the grace and B's ceiling
// of Ready missing in a row. Other runs (tuning, offsets, output inhibited)
// keep the 1.3 s window above. Every run closes the gap on one Ready.
enum {
  kImuStaleGraceUs = kRunStopImuGraceUs,
  kImuGapBackstopUs = kRunStopImuGraceUs + kRunPolicyBrakeMaxUs,
};
static uint64_t imu_stale_since_us;
static bool imu_stale_grace;
static uint32_t start_imu_wait_count, start_imu_wait_max_us;
HUIYA_FAST_CODE static uint64_t ClockUs(void) {
  const uint32_t cycles = DWT->CYCCNT;
  const uint32_t delta = cycles - clock_cycles;
  clock_cycles = cycles;
  clock_us += delta / kCyclesPerUs;
  const uint32_t remainder = clock_remainder + delta % kCyclesPerUs;
  clock_us += remainder / kCyclesPerUs;
  clock_remainder = remainder % kCyclesPerUs;
  return clock_us;
}
HUIYA_FAST_CODE static bool SelectedFaultHigh(void) {
  // The inactive bridge is verified DRV_OFF over SPI before release. Its
  // generic fault is not a rotating-motor interlock; selected-side nFAULT is.
  return observe_side == 0U ? LL_GPIO_IsInputPinSet(DRV_L_nFAULT_GPIO_Port,
                                                    DRV_L_nFAULT_Pin) != 0U
                            : LL_GPIO_IsInputPinSet(DRV_R_nFAULT_GPIO_Port,
                                                    DRV_R_nFAULT_Pin) != 0U;
}
HUIYA_FAST_CODE static bool FaultHigh(void) {
  const uint8_t saved = observe_side;
  bool okay = true;
  for (uint8_t i = 0; i < 2; ++i) {
    if (requested_mask & (1U << i)) {
      observe_side = i;
      okay = okay && SelectedFaultHigh();
    }
  }
  observe_side = saved;
  return okay;
}
static uint16_t ReadEncoder(uint8_t side) {
  return (uint16_t)(side == 0U ? TIM3->CNT : TIM4->CNT);
}
// Revokes the active authority and the drive commands of an external Iq run
// (section 4.5.3). The pending record and the diagnostics stay: only the next
// consumption takes the record, and the diagnostics live until the next
// run-action command. Callers mask interrupts.
HUIYA_FAST_CODE static void ExternalRevokeDrive(void) {
  if (external_auth == kExternalAuthActive) {
    external_auth = kExternalAuthEmpty;
  }
  external_active_id = 0;
  external_published.generation = 0;
  external_published.deadline_cycles = 0;
  external_published.iq[0] = external_published.iq[1] = 0;
  external_held = (ExternalIqCommand){0};
  external_accepted = external_both_run = false;
  external_run_cycles = external_publish_cycles = 0;
}
HUIYA_FAST_CODE static void Inhibit(uint32_t reason) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(1U);
  const bool was_active = active;
  const bool stopping_ground = ground_mode && was_active && !ground_end_latched;
  const bool drove = active && pwm_active && stage == 4U;
  // External inhibit first. No SPI/RTOS or waits in this IRQ-safe path.
  LL_GPIO_SetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_ResetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  // DRVOFF and INL_EN above hold the bridges off; nSLEEP stays
  // high so the next start needs no setup frames. A stop that may mean lost
  // or wrong registers (nFAULT, SPI, read-back, NPOR, the bus) sleeps the ICs
  // as before, and the next start wakes them and writes everything again.
  if (reason == kBackendDriver || reason == kBackendConfig ||
      reason == kBackendBattery) {
    LL_GPIO_ResetOutputPin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin);
    driver_configured = false;
  }
  for (unsigned side = 0; side < 2; ++side) {
    const MotorBridge* b = &kMotorBridges[side];
    LL_TIM_DisableAllOutputs(b->tim);
    LL_TIM_DisableCounter(b->tim);
    b->tim->SMCR = 0;
    b->tim->DIER &= ~TIM_DIER_UIE;
    b->adc->IER &= ~ADC_IER_JEOSIE;
    if (LL_ADC_INJ_IsConversionOngoing(b->adc)) {
      LL_ADC_INJ_StopConversion(b->adc);
    }
    for (unsigned i = 0; i < 3; ++i) {
      LL_GPIO_ResetOutputPin(b->ports[i], b->pins[i]);
      LL_GPIO_SetPinMode(b->ports[i], b->pins[i], LL_GPIO_MODE_OUTPUT);
    }
  }
  if (!backend_fault) {
    backend_fault = reason;
  }
  active = pwm_active = false;
  if (stopping_ground) {
    ground_end_latched = true;
    if (ground_started) {
      for (uint8_t side = 0; side < 2; ++side) {
        const uint16_t difference =
            (uint16_t)(ReadEncoder(side) - ground.previous_count[side]);
        const int32_t delta = difference < 32768U ? (int32_t)difference
                                                  : (int32_t)difference - 65536;
        ground_output.distance_m[side] =
            (float)(ground.counts[side] +
                    delta * ground.config.encoder_sign[side]) *
            (6.283185307179586f * kGroundRadiusM /
             (float)ground.config.counts_per_rev);
      }
    }
    if (ground_output.reason == kGroundMoveNoReason) {
      ground_output.phase = reason == 0U ? kGroundMoveDone : kGroundMoveFault;
      ground_output.reason = reason == kBackendDuration ? kGroundMoveTiming
                             : reason == 0U             ? kGroundMovePermit
                                            : kGroundMoveInvalidInput;
      ground_output.off = true;
    }
    for (uint8_t side = 0; side < 2; ++side) {
      if (requested_mask & (1U << side)) {
        gMotorBoardRunTraces[side].ground_end_position_m =
            .5f * (ground_output.distance_m[0] + ground_output.distance_m[1]);
        gMotorBoardRunTraces[side].ground_end_difference_m =
            ground_output.distance_m[0] - ground_output.distance_m[1];
        gMotorBoardRunTraces[side].ground_stop_reason =
            (uint32_t)ground_output.reason;
      }
    }
  }
  if (drove && inspection_mode) {
    const uint64_t off_us = ClockUs();
    for (unsigned i = 0; i < 2U; ++i) {
      if ((requested_mask & (1U << i)) != 0U) {
        gMotorBoardRunTraces[i].output_off_us =
            sides[i].trace_started_us_state
                ? (uint32_t)(off_us - sides[i].trace_started_us_state)
                : 0U;
        gMotorBoardRunTraces[i].output_off_encoder_count =
            ReadEncoder((uint8_t)i);
      }
    }
  }
  if (drove && (requested_brake_ms != 0U || ground_mode) && !post_active) {
    post_started_us = ClockUs();
    post_next_us = post_started_us;
    post_active = true;
    post_first = true;
    for (uint8_t i = 0; i < 2; ++i) {
      if (requested_mask & (1U << i)) {
        post_previous[i] = ReadEncoder(i);
        post_peak[i] = 0;
        if (!sides[i].trace_started_us_state) {
          sides[i].trace_started_us_state = post_started_us;
        }
        gMotorBoardRunTraces[i].output_off_us =
            (uint32_t)(post_started_us - sides[i].trace_started_us_state);
        gMotorBoardRunTraces[i].output_off_encoder_count = post_previous[i];
        gMotorBoardRunTraces[i].post_net_counts = 0;
        gMotorBoardRunTraces[i].post_reverse_counts = 0;
        gMotorBoardRunTraces[i].post_max_backtrack_counts = 0;
      }
    }
  }
  if (mode == kModeFoc && was_active) {
    trace_pending = true;
  }
  for (unsigned i = 0; i < 2; ++i) {
    sides[i].bench_state.output.enabled = false;
    // Done unless already Fault: the compares and the commands are cleared.
    FocRunStop(&sides[i].run_state);
  }
  ExternalRevokeDrive();
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
}
// The one place that consumes a command (section 4.5.3): every consumption
// takes the pending record out and revokes the active authority and the drive
// state, so no branch, accepted or refused, leaves a run that can drive or
// publish. Only the run-start acceptance may use the record it returns. The
// diagnostics stay, and so does external_mode: like
// tune_mode it is written only where a run command is taken;
// without the Active authority it drives nothing.
static bool ConsumeCommand(uint32_t nonce, ExternalRecord* taken) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  command_consumed = nonce;
  const bool pending = external_auth == kExternalAuthPending;
  if (pending && taken != NULL) {
    *taken = external_pending;
  }
  external_auth = kExternalAuthEmpty;
  ExternalRevokeDrive();
  __set_PRIMASK(mask);
  return pending && taken != NULL;
}
// The acceptance's full match (section 4.5.3): a record was taken, every
// command field is the one it expected, the action is in this image's set and
// matches the kind, and the inhibit flag matches the action.
static bool ExternalRecordMatches(bool recorded, const ExternalRecord* record,
                                  const MotorBoardCommand* command) {
  if (!recorded || record->id == 0U || !EXTERNAL_ACTION(command->action) ||
      record->command.nonce != command->nonce ||
      record->command.action != command->action ||
      record->command.side != command->side ||
      record->command.speed_mm_s != command->speed_mm_s ||
      record->command.brake_ms != command->brake_ms) {
    return false;
  }
  const bool tune = command->action == 11U || command->action == 12U;
  const bool kind_ok = tune ? record->kind == kFocRunKindTune
                            : record->kind == kFocRunKindFirst ||
                                  record->kind == kFocRunKindSecond;
  return kind_ok && record->inhibit_output ==
                        (command->action == 12U || command->action == 14U);
}
// The next request ID: nonzero, increasing, never reused. Masked callers.
static uint32_t ExternalNextId(void) {
  if (external_ids_exhausted) {
    return 0;
  }
  const uint32_t id = external_last_id + 1U;
  if (id == 0U) {
    external_ids_exhausted = true;  // Until power is cycled.
    return 0;
  }
  external_last_id = id;
  return id;
}
// The command nonce a request will write: the next nonzero value.
static uint32_t NextNonce(void) {
  const uint32_t nonce = gMotorBoardCommand.nonce + 1U;
  return nonce != 0U ? nonce : 1U;
}
HUIYA_FAST_CODE static void StopDeadline(uint32_t source, uint32_t age, uint32_t work,
                         uint32_t gap) {
  const uint8_t side = observe_side;
  const bool first = deadline_source == kMotorBoardDeadlineNone;
  // Disable hardware before publishing any diagnostic metadata.
  Inhibit(kBackendDeadline);
  if (first) {
    deadline_source = source;
    deadline_side = side;
    deadline_age_cycles = age;
    deadline_work_cycles = work;
    deadline_gap_cycles = gap;
    for (unsigned i = 0; i < 2; ++i) {
      if (requested_mask & (1U << i)) {
        gMotorBoardRunTraces[i].deadline_source = source;
        gMotorBoardRunTraces[i].deadline_side = side;
        gMotorBoardRunTraces[i].deadline_age_cycles = age;
        gMotorBoardRunTraces[i].deadline_work_cycles = work;
        gMotorBoardRunTraces[i].deadline_gap_cycles = gap;
      }
    }
  }
}
bool MotorBoardActive(void) { return active; }
uint32_t MotorBoardWatchdogRead(uint32_t frames[2]) {
  frames[0] = sides[0].frames_state;
  frames[1] = sides[1].frames_state;
  return active && pwm_active ? requested_mask : 0U;
}
bool MotorBoardBrakeMonitoring(void) {
  return requested_brake_ms != 0U && (active || post_active);
}
bool MotorBoardFastVmMonitoring(void) {
  return (requested_brake_ms != 0U || ground_mode || external_mode) &&
         (active || post_active);
}
bool MotorBoardOpticsFaultTolerated(void) {
  return PRODUCTION_MODE && active && stage == 4U;
}
bool MotorBoardImuStallTolerated(void) { return FloorDriving(); }
bool MotorBoardExclusive(void) {
  return mode == kModeCalibration &&
         (active || calibration_pending || analysis_state != kAnalysisIdle);
}
void MotorBoardWarningAcknowledge(uint32_t nonce) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(2U);
  if (active && stage == 0U && nonce != 0U && nonce == command_consumed &&
      warning_ack != nonce) {
    warning_ack_cycles = DWT->CYCCNT;
    __DMB();
    warning_ack = nonce;
  }
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
}
// Task context (sensor, control and background tasks call this). The whole
// stop excludes the other tasks under the RTOS critical section; only the
// output inhibit masks all interrupts, because after it no FOC or PWM
// interrupt runs and the bench state is free to clean up.
void MotorBoardStop(void) {
  MotorBoardTaskLockEnter();
  const FocTimelineCriticalMark critical_begin = FocTimelineCriticalBegin();
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(3U);
  if (maintenance.busy) {
    maintenance_cancel = true;
  }
  Inhibit(0);
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  PostObserve(true);
  for (unsigned i = 0; i < 2; ++i) {
    MotorBenchStop(&sides[i].bench_state);
    FocRunStop(&sides[i].run_state);
  }
  // Consume any queued authorization: stop cannot be followed by a stale arm.
  (void)ConsumeCommand(gMotorBoardCommand.nonce, NULL);
  FocTimelineCriticalEnd(critical_begin);
  MotorBoardTaskLockExit();
}
void MotorBoardInit(void) {
  Inhibit(0);
  mode = kModeNone;
  inspection_mode = open_loop_mode = run_mode = false;
  bus_ok = bus_in_range = bus_carried = bus_invalid = false;
  bus_inverse = bus_drive_v = 0;
  bus_cycles = 0;
  maintenance =
      (MotorBoardMaintenanceStatus){.phase = kMotorMaintenanceBootLoad};
  maintenance_ready = maintenance_cancel = parameters_decoded = false;
  memset(learned_valid, 0, sizeof(learned_valid));
  const ParamFlashIo parameter_io = ParamFlashBoardIo();
  ParamFlashBoardSetMaintenance(false);
  (void)ParamBoardInit(&parameters, &parameter_io, 0);

  ground_mode = ground_started = ground_end_latched = false;
  ground_generation = 0;
  ground_output = (GroundMoveOutput){0};
  requested_brake_ms = 0;
  post_active = false;
  post_first = false;
  memset(angle_cache, 0, sizeof(angle_cache));
  memset((void*)gMotorBoardRunTraces, 0, sizeof(gMotorBoardRunTraces));
  SCB_CleanDCache_by_Addr((uint32_t*)gMotorBoardRunTraces,
                          (int32_t)sizeof(gMotorBoardRunTraces));
  __DSB();
  memset(sides, 0, sizeof(sides));
  observe_side = 0;
  requested_mask = 0;
  trace_pending = false;
  gMotorBoardDualCapture = (MotorBoardDualCapture){0};
  gMotorBoardCommand = (MotorBoardCommand){0};
  gMotorBoardStatus = (MotorBoardStatus){.calibration_only = true};
  gMotorBoardCalibration = (MotorBoardCalibration){0};
  calibration_pending = false;
  calibration_nonce = 0;
  analysis_state = kAnalysisIdle;
  analysis_cycles = analysis_copy_cycles = 0;
  gMotorBoardCapture = (MotorBoardCapture){0};
  (void)ConsumeCommand(0, NULL);
  external_mode = external_inhibit_output = false;
  external_last_id = 0;
  external_ids_exhausted = false;
  external_run = (ExternalRecord){0};
  external_mask_max = external_accept_max = external_publish_refused = 0;
  external_limited = false;
  external_config_error = kFocRunConfigOk;
  external_heat_sum[0] = external_heat_sum[1] = 0;
  external_heat_count[0] = external_heat_count[1] = 0;
  external_heat_id = 0;
  external_heat_untaken = false;
  warning_ack = warning_ack_cycles = 0;
  stage = 0;
  // Inhibit no longer sleeps the ICs, so Init does it here.
  LL_GPIO_ResetOutputPin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin);
  driver_configured = false;
  driver_layout = 0;
  backend_fault = 0;
  deadline_source = deadline_age_cycles = deadline_work_cycles =
      deadline_gap_cycles = 0;
  deadline_side = UINT32_MAX;
  core_fault = 0;
  driver_pending = false;
  ctx_frames = ctx_max_interval_us = ctx_max_isr_cycles = 0;
  ctx_window_run = ctx_window_skip_cycles = 0;
  memset(ctx_phase_currents, 0, sizeof(ctx_phase_currents));
  clock_cycles = DWT->CYCCNT;
  clock_us = 0;
  clock_remainder = 0;
  for (unsigned i = 0; i < 2; ++i) {
    (void)MotorBenchInit(&sides[i].bench_state, &kBenchConfig);
  }
}
static bool Request(uint8_t side, uint32_t action) {
  if (side > 2U || (side == 2U && action != 4U && action != 7U)) {
    return false;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(4U);
  if (active || post_active || maintenance.busy) {
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    return false;
  }
  // A new command replaces any pending external Iq request. The authority
  // is never Active here: it becomes Active only in the acceptance that also
  // sets active, and every Inhibit (the only place active falls) revokes it
  // (checked by motor_board_test's ExpectAuthorityInvariant).
  external_auth = kExternalAuthEmpty;
  gMotorBoardCommand.side = side;
  gMotorBoardCommand.action = action;
  gMotorBoardCommand.brake_ms = 0;
  gMotorBoardCommand.speed_mm_s = action == 4U ? 1000U : 0U;
  __DMB();
  ++gMotorBoardCommand.nonce;
  if (!gMotorBoardCommand.nonce) {
    ++gMotorBoardCommand.nonce;
  }
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  return true;
}
bool MotorBoardRequest(uint8_t side) { return Request(side, 3); }
bool MotorBoardRequestFoc(uint8_t side) { return Request(side, 4); }
bool MotorBoardRequestSave(void) { return Request(2, 7); }
bool MotorBoardRequestRestore(uint8_t side) {
  return side < 2U && Request(side, 8);
}
// Writes the immutable record of an external Iq request, then the command
// with its nonce last. Interrupts masked by the caller; id nonzero.
static void ExternalWriteRequest(const ExternalRecord* record) {
  external_pending = *record;
  external_auth = kExternalAuthPending;
  gMotorBoardCommand.side = record->command.side;
  gMotorBoardCommand.action = record->command.action;
  gMotorBoardCommand.brake_ms = record->command.brake_ms;
  gMotorBoardCommand.speed_mm_s = record->command.speed_mm_s;
  __DMB();
  gMotorBoardCommand.nonce = record->command.nonce;
}
#if HUIYA_TUNING_ENABLED
bool MotorBoardRequestTune(uint32_t peak_wheel_mm_s, uint32_t deadline_ms,
                           bool inhibit_output) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(5U);
  if (active || post_active || maintenance.busy) {
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    return false;
  }
  const uint32_t id = ExternalNextId();
  if (id == 0U) {
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    return false;
  }
  // The values are checked where they always were, at acceptance.
  const ExternalRecord record = {
      .id = id,
      .kind = kFocRunKindTune,
      .run_us = deadline_ms * 1000U,
      .trip_wheel_mm_s = peak_wheel_mm_s,
      .inhibit_output = inhibit_output,
      .command = {.nonce = NextNonce(),
                  .action = inhibit_output ? 12U : 11U,
                  .side = 2,
                  .speed_mm_s = peak_wheel_mm_s,
                  .brake_ms = deadline_ms}};
  ExternalWriteRequest(&record);
  tune_request_id = id;
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  return true;
}
#endif
uint32_t MotorBoardRequestExternal(const MotorBoardExternalRequest* request) {
  if (request == NULL || !PRODUCTION_ACTION(13U) ||
      (request->kind != kFocRunKindFirst &&
       request->kind != kFocRunKindSecond) ||
      request->run_us < (uint32_t)kFocRunMinimumUs ||
      request->run_us > FocRunKindCapUs(request->kind) ||
      request->trip_wheel_mm_s < (uint32_t)kRunPolicyTripMinMmS ||
      request->trip_wheel_mm_s > (uint32_t)kRunPolicyTripMaxMmS) {
    return 0;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(22U);
  uint32_t id = 0;
  // The previous run's heat must be taken before a new run can clear it.
  if (!active && !post_active && !maintenance.busy && !external_heat_untaken) {
    id = ExternalNextId();
  }
  if (id != 0U) {
    const ExternalRecord record = {
        .id = id,
        .kind = request->kind,
        .run_us = request->run_us,
        .trip_wheel_mm_s = request->trip_wheel_mm_s,
        .current_override_a = request->current_override_a,
        .inhibit_output = request->inhibit_output,
        .command = {.nonce = NextNonce(),
                    .action = request->inhibit_output ? 14U : 13U,
                    .side = 2,
                    .speed_mm_s = 0,
                    .brake_ms = 0}};
    ExternalWriteRequest(&record);
  }
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  return id;
}
bool MotorBoardPeek(MotorBoardPeekView* output) {
  for (unsigned attempt = 0; attempt < 3U; ++attempt) {
    const uint32_t before = gMotorBoardStatus.sequence;
    if (before & 1U) {
      continue;
    }
    __DMB();
    const MotorBoardPeekView view = {.phase = gMotorBoardStatus.phase,
                                     .backend_fault =
                                         gMotorBoardStatus.backend_fault,
                                     .fault = gMotorBoardStatus.fault,
                                     .active = gMotorBoardStatus.active};
    __DMB();
    if (gMotorBoardStatus.sequence == before) {
      *output = view;
      return true;
    }
  }
  return false;
}
void MotorBoardSupervisorRead(MotorBoardSupervisorView* output) {
  if (output == NULL) {
    return;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(21U);
  const uint64_t now = ClockUs();
  const uint64_t elapsed = now >= started_us ? now - started_us : UINT32_MAX;
  const uint64_t limit = RunLimitUs();
  const uint64_t bus_age = now >= bus_received_us ? now - bus_received_us : UINT32_MAX;
  *output = (MotorBoardSupervisorView){
      // The limits apply from the moment the PWM interrupts run, as they did
      // when those interrupts judged them.
      .active = active && pwm_active,
      .battery_judged = active && stage == 4U &&
                        (requested_brake_ms || ground_mode || external_mode),
      .floor_run = FloorDriving(),
      .ground_stale =
          ground_mode && ground_started && now - ground_last_us > 2000U,
      .run_elapsed_us = elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed,
      .run_limit_us = limit > UINT32_MAX ? UINT32_MAX : (uint32_t)limit,
      .bus_valid = bus_valid,
      .bus_v = bus_v,
      .bus_age_us = bus_age > UINT32_MAX ? UINT32_MAX : (uint32_t)bus_age,
      .bus_invalid = bus_invalid};
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
}
void MotorBoardCurrentRead(MotorBoardCurrentView* output) {
  if (output == NULL) {
    return;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(24U);
  // One run for every field: the kind of the last FOC start and both wheels'
  // stats and battery records from that same start; otherwise "none".
  const bool bound = current_side_seq[0] == current_seq &&
                     current_side_seq[1] == current_seq &&
                     current_kind != kFocRunKindNone;
  *output = (MotorBoardCurrentView){0};
  if (!bound) {
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    return;
  }
  output->kind = (uint32_t)current_kind;
  output->floor_run =
      current_kind == kFocRunKindFirst || current_kind == kFocRunKindSecond;
  output->iq_limit_a = current_iq_limit_a;
  output->two_phase = current_two_phase;
  for (unsigned i = 0; i < 2; ++i) {
    const FocRunOutput* run = &sides[i].run_state.output;
    output->frames[i] = run->frames;
    output->elapsed_us[i] = run->elapsed_us;
    output->stats[i] = run->stats;
    output->bus_min_v[i] = gMotorBoardRunTraces[i].bus_min_v;
    output->bus_max_v[i] = gMotorBoardRunTraces[i].bus_max_v;
    output->window_held[i] = sides[i].window_held_state;
  }
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
}
void MotorBoardSupervisorStop(uint32_t reason) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  // A first or second run's time limit is the backstop after D_off and
  // FocRun's own deadline: abnormal (section 4.5.1, S1).
  if (reason == kBackendDuration && PRODUCTION_MODE) {
    reason = kBackendRunDeadline;
  }
  if (active) {
    if (reason == kBackendGround) {
      ground_output.phase = kGroundMoveFault;
      ground_output.reason = kGroundMoveStale;
      ground_output.off = true;
    }
    Inhibit(reason);
  }
  __set_PRIMASK(mask);
}
void MotorBoardSupervisorRenew(void) {
  supervisor_lease_until = DWT->CYCCNT + kSupervisorLeaseCycles;
}
void MotorBoardRead(MotorBoardStatus* output) {
  if (!output) {
    return;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(6U);
  *output = gMotorBoardStatus;
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
}
static bool PwmProfileMatches(void) {
  const MotorBridge* const bridge = &kMotorBridges[observe_side];
  if ((bridge->tim->CR1 & TIM_CR1_CMS) != LL_TIM_COUNTERMODE_CENTER_DOWN ||
      bridge->tim->RCR != 1U ||
      (bridge->tim->CR2 & TIM_CR2_MMS2) != LL_TIM_TRGO2_OC5 ||
      LL_TIM_OC_GetMode(bridge->tim, LL_TIM_CHANNEL_CH4) !=
          LL_TIM_OCMODE_PWM2 ||
      LL_TIM_OC_GetMode(bridge->tim, LL_TIM_CHANNEL_CH5) !=
          LL_TIM_OCMODE_PWM2 ||
      LL_ADC_GetResolution(bridge->adc) != LL_ADC_RESOLUTION_12B ||
      LL_ADC_INJ_GetSequencerLength(bridge->adc) !=
          LL_ADC_INJ_SEQ_SCAN_ENABLE_3RANKS) {
    return false;
  }
  const uint32_t ranks[3] = {LL_ADC_INJ_RANK_1, LL_ADC_INJ_RANK_2,
                             LL_ADC_INJ_RANK_3};
  const uint32_t channels[2][3] = {
      {LL_ADC_CHANNEL_18, LL_ADC_CHANNEL_19, LL_ADC_CHANNEL_3},
      {LL_ADC_CHANNEL_8, LL_ADC_CHANNEL_9, LL_ADC_CHANNEL_5}};
  for (size_t i = 0; i < 3; ++i) {
    if (LL_TIM_OC_GetMode(bridge->tim, i == 0   ? LL_TIM_CHANNEL_CH1
                                       : i == 1 ? LL_TIM_CHANNEL_CH2
                                                : LL_TIM_CHANNEL_CH3) !=
            LL_TIM_OCMODE_PWM1 ||
        __LL_ADC_CHANNEL_TO_DECIMAL_NB(
            LL_ADC_INJ_GetSequencerRanks(bridge->adc, ranks[i])) !=
            __LL_ADC_CHANNEL_TO_DECIMAL_NB(channels[observe_side][i]) ||
        LL_ADC_GetChannelSamplingTime(bridge->adc, channels[observe_side][i]) !=
            LL_ADC_SAMPLINGTIME_16CYCLES_5) {
      return false;
    }
  }
  return true;
}

// The sample gap that stops the bridges, one judgement for the ADC and PWM
// update paths. While this side's FocRun runs: more than
// 105 us since the last sample. Exactly one lost conversion (about 100 us)
// passes and is counted as a window miss (kMotorWindowStop in a row stop); two
// in a row (about 150 us) stop here. Everywhere else in stage 4 (the offsets,
// MotorBench's bench and calibration): 100 us or more, as before.
enum {
  kSampleGapStopCycles = 100U * 280U,
  kRunSampleGapStopCycles = 105U * 280U,
};
HUIYA_FAST_CODE static bool SampleGapExpired(uint32_t cycles) {
  if (stage != 4U) {
    return false;
  }
  const uint32_t gap = cycles - ctx_last_cycles;
  return run_mode && ctx_run_output.phase == kFocRunRun
             ? gap > kRunSampleGapStopCycles
             : gap >= kSampleGapStopCycles;
}

// What Deadline read from nFAULT in this interrupt, for the bench input.
static bool deadline_fault_high;
HUIYA_FAST_CODE static bool Deadline(uint32_t cycles) {
#ifndef HUIYA_TIMING_PROFILE
  // FOC's own protection only; the supervisor judges the run time, the ground
  // command and the battery.
  if (stage == 4U &&
      (int32_t)(cycles - supervisor_lease_until) >= 0) {
    Inhibit(kBackendSupervisor);
    return false;
  }
#else
  // This image runs no supervisor, so the limits stay here.
  const uint64_t now = ClockUs();
  if (now < started_us || now - started_us >= RunLimitUs()) {
    Inhibit(kBackendDuration);
    return false;
  }
  if (ground_mode && ground_started && now - ground_last_us > 2000U) {
    ground_output.phase = kGroundMoveFault;
    ground_output.reason = kGroundMoveStale;
    ground_output.off = true;
    Inhibit(kBackendGround);
    return false;
  }
  if (stage == 4U && (requested_brake_ms || ground_mode || external_mode) &&
      (!bus_valid || now < bus_received_us || now - bus_received_us >= 10000U ||
       bus_v > 8.6f || bus_v < 6.5f)) {
    Inhibit(kBackendBattery);
    return false;
  }
#endif
  deadline_fault_high = stage != 4U || FaultHigh();
  if (!deadline_fault_high) {
    Inhibit(kBackendDriver);
    return false;
  }
  if (SampleGapExpired(cycles)) {
    StopDeadline(kMotorBoardDeadlineSampleGap, 0, 0, cycles - ctx_last_cycles);
    return false;
  }
  return active;
}
static bool PreparePwm(void) {
  const MotorBridge* b = &kMotorBridges[observe_side];
  if (!PwmProfileMatches() || SystemCoreClock != 280000000U ||
      b->tim->PSC != 0 || b->tim->ARR != 7000 || b->tim->CCR4 != kSideSpacingTicks ||
      b->tim->CCR5 != kPwmTriggerCompare ||
      !LL_ADC_IsActiveFlag_ADRDY(b->adc) ||
      LL_ADC_INJ_IsConversionOngoing(b->adc)) {
    return false;
  }
  LL_GPIO_ResetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  // The source write also sets the default rising edge, so the falling edge
  // comes after it; both are read back before the ADC is armed.
  const uint32_t trigger = observe_side == 0U ? LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2
                                              : LL_ADC_INJ_TRIG_EXT_TIM8_TRGO2;
  LL_ADC_INJ_SetTriggerSource(b->adc, trigger);
  LL_ADC_INJ_SetTriggerEdge(b->adc, LL_ADC_INJ_TRIG_EXT_FALLING);
  // JSQR itself: the LL getter returns 0 for a falling edge (adc_trigger.h).
  if (!AdcInjTriggerIs(b->adc, trigger, LL_ADC_INJ_TRIG_EXT_FALLING)) {
    return false;  // INL_EN stays low: the bridge outputs stay off.
  }
  memset(ctx_active_compare, 0, sizeof(ctx_active_compare));
  memset(ctx_loaded_compare, 0, sizeof(ctx_loaded_compare));
  memset(ctx_requested_compare, 0, sizeof(ctx_requested_compare));
  LL_TIM_OC_SetCompareCH1(b->tim, 0);
  LL_TIM_OC_SetCompareCH2(b->tim, 0);
  LL_TIM_OC_SetCompareCH3(b->tim, 0);
  b->tim->SMCR = 0;
  b->tim->CR1 &= ~(TIM_CR1_CMS | TIM_CR1_DIR);
  b->tim->CR1 |= LL_TIM_COUNTERMODE_CENTER_DOWN;
  LL_TIM_SetCounter(b->tim, 0);
  LL_TIM_GenerateEvent_UPDATE(b->tim);
  LL_ADC_ClearFlag_JEOS(b->adc);
  LL_ADC_ClearFlag_JQOVF(b->adc);
  LL_ADC_INJ_StartConversion(b->adc);
  LL_TIM_CC_EnableChannel(
      b->tim, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH3);
  LL_TIM_EnableAllOutputs(b->tim);
  b->tim->SR &= ~TIM_SR_UIF;
  b->tim->DIER |= TIM_DIER_UIE;
  NVIC_SetPriority(observe_side == 0U ? TIM1_UP_IRQn : TIM8_UP_TIM13_IRQn, 4);
  NVIC_EnableIRQ(observe_side == 0U ? TIM1_UP_IRQn : TIM8_UP_TIM13_IRQn);
  // Counters are started together only after every selected bridge is ready.
  for (unsigned i = 0; i < 3; ++i) {
    LL_GPIO_SetPinMode(b->ports[i], b->pins[i], LL_GPIO_MODE_ALTERNATE);
  }
  return true;
}
static bool StartPwm(void) {
  const uint8_t saved = observe_side;
  bool okay = true;
  for (uint8_t i = 0; i < 2; ++i) {
    if (requested_mask & (1U << i)) {
      observe_side = i;
      if (!PreparePwm()) {
        okay = false;
        break;
      }
    }
  }
  observe_side = saved;
  if (!okay) {
    return false;
  }
  if (requested_mask == 3U) {
    // RM0455 TIM8 ITR0=TIM1_TRGO. Both start CNT0/up with OC4REF low.
    LL_TIM_SetTriggerOutput(TIM1, LL_TIM_TRGO_OC4REF);
    LL_TIM_SetTriggerInput(TIM8, LL_TIM_TS_ITR0);
    LL_TIM_SetSlaveMode(TIM8, LL_TIM_SLAVEMODE_TRIGGER);
    LL_TIM_EnableCounter(TIM1);  // TIM8 starts on first OC4 rising, 20us later.
  } else {
    LL_TIM_EnableCounter(kMotorBridges[observe_side].tim);
  }
  LL_GPIO_ResetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  if (!external_inhibit_output) {
    LL_GPIO_SetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  }
  pwm_active = true;
  return true;
}
HUIYA_FAST_CODE static void TimerSideIrq(uint8_t side) {
  if (side > 1U) {
    return;
  }
  TIM_TypeDef* tim = kMotorBridges[side].tim;
  if (!(tim->SR & TIM_SR_UIF)) {
    return;
  }
  tim->SR &= ~TIM_SR_UIF;
  if (!active || !(requested_mask & (1U << side))) {
    return;
  }
#ifdef HUIYA_TIMING_PROFILE
  if (!Deadline(DWT->CYCCNT)) {
    return;
  }
#else
  // The ADC interrupt checks everything else; this catches it having stopped.
  const uint32_t now = DWT->CYCCNT;
  if (SampleGapExpired(now)) {
    StopDeadline(kMotorBoardDeadlineSampleGap, 0, 0, now - ctx_last_cycles);
    return;
  }
#endif
  if (stage != 4U && DWT->CYCCNT - service_started >= 30000U * 280U) {
    StopDeadline(kMotorBoardDeadlineTimerSetup, 0, 0,
                 DWT->CYCCNT - service_started);
    return;
  }
  ++ctx_update_generation;
  for (unsigned i = 0; i < 3; ++i) {
    ctx_active_compare[i] = ctx_loaded_compare[i];
    ctx_loaded_compare[i] = ctx_requested_compare[i];
  }
  LL_TIM_OC_SetCompareCH1(tim, ctx_loaded_compare[0]);
  LL_TIM_OC_SetCompareCH2(tim, ctx_loaded_compare[1]);
  LL_TIM_OC_SetCompareCH3(tim, ctx_loaded_compare[2]);
  FocTimelineUpEnd(side);
}
static bool BrakeAllowed(uint32_t speed_mm_s, uint32_t brake_ms) {
  return speed_mm_s >= 1000U && speed_mm_s <= 5000U && brake_ms <= 3000U &&
         (uint64_t)speed_mm_s * 100000U <= (uint64_t)brake_ms * 980665U;
}
static void ConfigureTraceWindow(void) {
  if (!requested_brake_ms) {
    gMotorBoardRunTrace.dense_start_us = 0;
    gMotorBoardRunTrace.dense_end_us = 0;
    gMotorBoardRunTrace.dense_period_us = 0;
    return;
  }
  const uint32_t start = 3950000U - requested_brake_ms * 1000U;
  const uint32_t end = 4300000U;
  // At most400 dense points. Round the interval to the50us acquisition grid.
  uint32_t period = ((end - start + 399U) / 400U + 49U) / 50U * 50U;
  if (period < 2000U) {
    period = 2000U;
  }
  gMotorBoardRunTrace.dense_start_us = start;
  gMotorBoardRunTrace.dense_end_us = end;
  gMotorBoardRunTrace.dense_period_us = period;
}
HUIYA_FAST_CODE static uint32_t NextTraceElapsed(uint32_t elapsed) {
  if (!requested_brake_ms) {
    const uint32_t period = inspection_mode ? 150000U : 10000U;
    return (elapsed / period + 1U) * period;
  }
  const uint32_t start = gMotorBoardRunTrace.dense_start_us;
  const uint32_t end = gMotorBoardRunTrace.dense_end_us;
  if (elapsed < start) {
    const uint32_t next = (elapsed / 50000U + 1U) * 50000U;
    return next < start ? next : start;
  }
  if (elapsed < end) {
    const uint32_t next =
        start + ((elapsed - start) / gMotorBoardRunTrace.dense_period_us + 1U) *
                    gMotorBoardRunTrace.dense_period_us;
    return next < end ? next : end;
  }
  return (elapsed / 50000U + 1U) * 50000U;
}
HUIYA_FAST_CODE static void RecordTrace(uint32_t elapsed_us, uint16_t flags) {
  const uint32_t age32 =
      bus_valid ? (DWT->CYCCNT - bus_cycles) / kCyclesPerUs : UINT32_MAX;
  const bool fresh =
      bus_ok && (bus_in_range || FloorDriving()) &&
      age32 < ((requested_brake_ms || ground_mode || external_mode) ? 10000U
                                                                    : 300000U);
  if (fresh) {
    flags |= kMotorBoardTraceBusValid;
  }
  if (age32 > gMotorBoardRunTrace.max_bus_age_us) {
    gMotorBoardRunTrace.max_bus_age_us = age32;
  }
  if (fresh) {
    if (bus_v < gMotorBoardRunTrace.bus_min_v) {
      gMotorBoardRunTrace.bus_min_v = bus_v;
    }
    if (bus_v > gMotorBoardRunTrace.bus_max_v) {
      gMotorBoardRunTrace.bus_max_v = bus_v;
    }
  }
  if (gMotorBoardRunTrace.count >= kMotorBoardRunTraceRows) {
    ++gMotorBoardRunTrace.dropped_rows;
    return;
  }
  const bool current = (flags & kMotorBoardTraceCurrentValid) != 0U;
  const bool speed = (flags & kMotorBoardTraceSpeedValid) != 0U;
  const MotorBoardRunTraceRow row = {
      .elapsed_us = elapsed_us,
      .encoder_count = ctx_encoder_count,
      .flags = flags,
      .speed_rad_s = speed ? SideSpeed(observe_side) : 0.0f,
      .iq_ref_a = current ? ctx_run_output.iq_ref_a : 0.0f,
      .iq_a = current ? ctx_run_output.iq_a : 0.0f,
      .id_a = current ? ctx_run_output.id_a : 0.0f,
      .speed_ref_rad_s = speed ? (run_mode ? ctx_run_output.speed_ref_rad_s
                                           : ctx_bench_output.speed_ref_rad_s)
                               : 0.0f,
      .bus_v = fresh ? bus_v : 0.0f,
      .bus_age_us = age32};
  ++gMotorBoardRunTrace.sequence;
  gMotorBoardRunTrace.rows[gMotorBoardRunTrace.count] = row;
  __DMB();
  ++gMotorBoardRunTrace.count;
  ++gMotorBoardRunTrace.sequence;
}
static void PostObserve(bool finish) {
  if (!post_active) {
    return;
  }
  // post_active is only set after Inhibit stopped the FOC and PWM interrupts,
  // so this needs exclusion from the other tasks only.
  MotorBoardTaskLockEnter();
  const FocTimelineCriticalMark critical_begin = FocTimelineCriticalBegin();
  const uint64_t now = ClockUs();
  if (!finish && now < post_next_us) {
    FocTimelineCriticalEnd(critical_begin);
    MotorBoardTaskLockExit();
    return;
  }
  const uint8_t primary = observe_side;
  const bool done = finish || now - post_started_us >= 300000U;
  for (uint8_t side = 0; side < 2; ++side) {
    if (requested_mask & (1U << side)) {
      observe_side = side;
      const uint16_t count = ReadEncoder(side);
      const uint16_t difference = (uint16_t)(count - post_previous[side]);
      const int32_t raw_delta = difference <= 32767U
                                    ? (int32_t)difference
                                    : (int32_t)difference - 65536;
      const int32_t delta = raw_delta * gMotorBoardRunTrace.encoder_sign *
                            gMotorBoardRunTrace.forward_sign;
      post_previous[side] = count;
      ctx_encoder_count = count;
      gMotorBoardRunTrace.post_net_counts += delta;
      if (delta < 0) {
        gMotorBoardRunTrace.post_reverse_counts += (uint32_t)(-delta);
      }
      if (gMotorBoardRunTrace.post_net_counts > post_peak[side]) {
        post_peak[side] = gMotorBoardRunTrace.post_net_counts;
      }
      const uint32_t back =
          (uint32_t)(post_peak[side] - gMotorBoardRunTrace.post_net_counts);
      if (back > gMotorBoardRunTrace.post_max_backtrack_counts) {
        gMotorBoardRunTrace.post_max_backtrack_counts = back;
      }
      gMotorBoardRunTrace.post_observed_us = (uint32_t)(now - post_started_us);
      if (post_first || done) {
        RecordTrace((uint32_t)(now - ctx_trace_started_us),
                    kMotorBoardTraceEncoderValid | kMotorBoardTraceAfterOff);
      }
    }
  }
  observe_side = primary;
  post_first = false;
  post_next_us = now + 1000U;
  if (done) {
    post_active = false;
  }
  FocTimelineCriticalEnd(critical_begin);
  MotorBoardTaskLockExit();
}
HUIYA_FAST_CODE static bool GroundUpdate(uint32_t cycles) {
  if (!ground_mode || observe_side != 0U) {
    return true;
  }
  if (!SideRunning(0) || !SideRunning(1)) {
    return true;
  }
  if (ground_started && cycles - ground_last_cycles < 1000U * kCyclesPerUs) {
    return true;
  }
  const uint64_t now = ClockUs();
  GroundMoveInput input = {.sampled_us = now,
                           .generation = ++ground_generation,
                           .valid = true,
                           .permit = active};
  for (uint8_t side = 0; side < 2; ++side) {
    input.encoder_count[side] = ReadEncoder(side);
    input.speed_m_s[side] =
        SideSpeed(side) * (float)kForwardSigns[side] * kGroundRadiusM;
    if (!sides[side].frames_state ||
        DWT->CYCCNT - sides[side].last_cycles_state > 2000U * kCyclesPerUs) {
      input.valid = false;
    }
  }
  bool okay;
  if (!ground_started) {
    okay = GroundMoveStart(&ground, &input, now);
    ground_output = ground.output;
    if (okay) {
      ground_started = true;
      for (uint8_t side = 0; side < 2; ++side) {
        gMotorBoardRunTraces[side].ground_start_encoder_count =
            input.encoder_count[side];
      }
    }
  } else {
    okay = GroundMoveStep(&ground, &input, now, &ground_output);
  }
  ground_last_us = now;
  ground_last_cycles = cycles;
  if (!okay || ground_output.off) {
    Inhibit(!okay || ground_output.phase == kGroundMoveFault ? kBackendGround
                                                             : 0);
    return false;
  }
  return true;
}
// ADC interrupt, once per sample of either wheel, in both images (section
// 4.5.3). A new generation is accepted once and then held until its own
// deadline; the same pair serves both wheels.
HUIYA_FAST_CODE static bool ExternalIqUpdate(uint32_t cycles) {
  if (!external_mode || !SideRunning(0) || !SideRunning(1)) {
    return true;
  }
  if (!external_both_run) {
    external_both_run = true;
    external_run_cycles = cycles;
  }
  const ExternalIqCommand next = {
      .generation = external_published.generation,
      .deadline_cycles = external_published.deadline_cycles,
      .iq = {external_published.iq[0], external_published.iq[1]}};
  bool stop = false;
  if (next.generation != external_held.generation) {
    if ((int32_t)(next.generation - external_held.generation) < 0 ||
        (int32_t)(cycles - next.deadline_cycles) >= 0 ||
        !isfinite(next.iq[0]) || !isfinite(next.iq[1])) {
      stop = true;
    } else {
      external_held = next;
      external_accepted = true;
      const uint32_t latency = cycles - external_publish_cycles;
      if (latency > external_accept_max) {
        external_accept_max = latency;
      }
    }
  }
  stop = stop || (external_accepted
                      ? (int32_t)(cycles - external_held.deadline_cycles) >= 0
                      : cycles - external_run_cycles >= kExternalIqFirstCycles);
  if (stop) {
    Inhibit(kBackendTune);
    return false;
  }
  return true;
}
HUIYA_FAST_CODE static bool TimerPhase(TIM_TypeDef* tim, uint32_t* phase) {
  for (unsigned attempt = 0; attempt < 2; ++attempt) {
    const uint32_t before = tim->CR1 & TIM_CR1_DIR;
    const uint32_t count = tim->CNT;
    const uint32_t after = tim->CR1 & TIM_CR1_DIR;
    if (before == after && count <= 7000U) {
      *phase = before ? 14000U - count : count;
      return true;
    }
  }
  return false;
}
#undef CTX_SIDE
#define CTX_SIDE (*side_state)
// The run's compares before they reach the PWM: inside the window of
// pwm_window.h, and never a sliver below 0.02 except the offsets' zeros.
// A two-phase run goes up to kPwmRunTwoPhaseMaxCompare with at most
// one phase above the window, as the window check will see them.
HUIYA_FAST_CODE static bool RunComparesValid(const uint32_t compare[3],
                                             bool offsets, bool two_phase) {
  const uint32_t ceiling = two_phase ? (uint32_t)kPwmRunTwoPhaseMaxCompare
                                     : (uint32_t)kPwmRunMaxCompare;
  for (unsigned i = 0; i < 3; ++i) {
    if (compare[i] > ceiling ||
        (!offsets && compare[i] != 0U && compare[i] < kPwmRunMinCompare)) {
      return false;
    }
  }
  return !two_phase || PwmRunMeasured(compare, true) != kPwmNotMeasured;
}
#if HUIYA_LOAD_PROBE
static uint32_t probe_foc_entry, probe_foc_age;
static LoadProbeStamp probe_foc_stamp;
static bool probe_foc_done;
#endif
HUIYA_FAST_CODE static void AdcSideIrq(void) {
  MotorSideState* const side_state = &sides[observe_side];
  const MotorBridge* b = &kMotorBridges[observe_side];
  if (!active || !pwm_active || !(b->adc->ISR & ADC_ISR_JEOS)) {
    return;
  }
  const uint32_t cycles = DWT->CYCCNT;
#if HUIYA_LOAD_PROBE
  probe_foc_entry = cycles;
#endif
  uint32_t phase;
  if (!TimerPhase(b->tim, &phase)) {
    Inhibit(kBackendWindow);
    return;
  }
  // The other timer right after this one, with nothing in between: the read
  // gap enters the phase difference checked below, with opposite signs on the
  // two sides.
  uint32_t other = 0;
  const bool other_valid =
      requested_mask != 3U ||
      TimerPhase(observe_side == 0U ? TIM8 : TIM1, &other);
  const uint32_t age =
      phase >= kPwmTriggerPhase ? phase - kPwmTriggerPhase : UINT32_MAX;
#if HUIYA_LOAD_PROBE
  probe_foc_age = age;
#endif
  FocTimelineEntry(observe_side, ctx_frames + 1U, cycles, age);
  if (requested_mask == 3U) {
    if (!other_valid) {
      Inhibit(kBackendWindow);
      FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                       kFocTimelineStageEntry);
      return;
    }
    const uint32_t p0 = observe_side == 0U ? phase : other;
    const uint32_t p1 = observe_side == 0U ? other : phase;
    const uint32_t delta = (p0 + 14000U - p1) % 14000U;
    FocTimelineDelta(observe_side, delta);
    if (!(TIM1->CR1 & TIM_CR1_CEN) || !(TIM8->CR1 & TIM_CR1_CEN) ||
        delta < kSideSpacingTicks - 140U || delta > kSideSpacingTicks + 140U) {
      Inhibit(kBackendWindow);
      FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                       kFocTimelineStageEntry);
      return;
    }
  }

  uint32_t maximum = ctx_active_compare[0];
  for (unsigned i = 1; i < 3; ++i) {
    if (ctx_active_compare[i] > maximum) {
      maximum = ctx_active_compare[i];
    }
  }
  if (!Deadline(cycles)) {
    FocTimelineAbort(observe_side, kFocTimelineReasonDeadline,
                     kFocTimelineStageEntry);
    return;
  }
  FocTimelineDeadline(observe_side);
  // A JEOS sooner than one conversion is not ours. The samples are inside
  // the window of the active compares (front guard after the last low-side
  // turn-on, conversion end with latency and guard before the first turn-off);
  // the arrival time only has to leave the preload deadline (section 2.15).
  // A run started in two-phase mode may have its highest phase above
  // the window in FocRun's Run phase only (not while the offsets are taken);
  // the other two are measured and FocRun computes the third. There a
  // conversion the window rejects is one dropped window below; mode 0 stops on it.
  const bool two_phase_run = stage == 4U && run_mode &&
                             ctx_run.config.two_phase &&
                             ctx_run_output.phase == kFocRunRun;
  const uint8_t measured = PwmRunMeasured(ctx_active_compare, two_phase_run);
  if (age < kPwmAgeFloorTicks ||
      age + kPwmTicksPerUs >= kPwmPreloadDeadlineTicks ||
      (measured == kPwmNotMeasured && !two_phase_run)) {
    Inhibit(kBackendWindow);
    FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                     kFocTimelineStageDeadline);
    return;
  }
  // A late conversion, a skipped PWM update, a queue overflow or (two-phase
  // run only) compares the window cannot measure. In a run
  // one is dropped: the flags cleared,
  // the compares in force stay, and the interrupt counts as alive for the
  // 105 us expiry; its time goes to the next sample's FOC gap.
  // kMotorWindowStop in a row stop as before, and so does the
  // FOC_RUN_STALE_STOP-th conversion in a row that left the compares, held
  // sums included. Only FocRun's Run phase drops one; the offsets before it
  // and the other modes stop on the first.
  if ((ctx_frames && (cycles - ctx_last_cycles > 15400U ||
                      ctx_update_generation - ctx_sample_update != 1U)) ||
      (b->adc->ISR & ADC_ISR_JQOVF) || measured == kPwmNotMeasured) {
    if (!(stage == 4U && run_mode && ctx_run_output.phase == kFocRunRun) ||
        ++ctx_window_run >= kMotorWindowStop || !FocRunCompareKept(&ctx_run)) {
      Inhibit(kBackendWindow);
      FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                       kFocTimelineStageDeadline);
      return;
    }
    ++ctx_window_held;
    ctx_window_skip_cycles += cycles - ctx_last_cycles;
    ctx_last_cycles = cycles;
    ctx_sample_update = ctx_update_generation;
    LL_ADC_ClearFlag_JQOVF(b->adc);
    LL_ADC_ClearFlag_JEOS(b->adc);
    FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                     kFocTimelineStageDeadline);
    return;
  }
  if (age > load_age_max[observe_side]) {
    load_age_max[observe_side] = age;
  }
  MotorSampleInput raw = {
      .adc = {(uint16_t)LL_ADC_INJ_ReadConversionData12(b->adc,
                                                        LL_ADC_INJ_RANK_1),
              (uint16_t)LL_ADC_INJ_ReadConversionData12(b->adc,
                                                        LL_ADC_INJ_RANK_2),
              (uint16_t)LL_ADC_INJ_ReadConversionData12(b->adc,
                                                        LL_ADC_INJ_RANK_3)},
      .encoder_count = (uint16_t)(observe_side == 0U ? TIM3->CNT : TIM4->CNT),
      .generation = ctx_frames + 1U,
      .adc_valid = true,
      .encoder_valid = true};
  // The three JDR reads end before the deadline, long before the next
  // trigger (one cycle later) can overwrite them.
  if (DWT->CYCCNT - cycles + age + kPwmTicksPerUs >= kPwmPreloadDeadlineTicks) {
    Inhibit(kBackendWindow);
    FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                     kFocTimelineStageDeadline);
    return;
  }
  LL_ADC_ClearFlag_JEOS(b->adc);
  if (b->adc->ISR & (ADC_ISR_JEOS | ADC_ISR_JQOVF)) {
    Inhibit(kBackendWindow);
    FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                     kFocTimelineStageDeadline);
    return;
  }
  memcpy(ctx_raw_codes, raw.adc, sizeof(ctx_raw_codes));
  ctx_encoder_count = raw.encoder_count;
  FocTimelineRead(observe_side);
  // From the last sample taken, across any dropped one.
  const uint32_t sample_gap_cycles =
      cycles - ctx_last_cycles + ctx_window_skip_cycles;
  ctx_window_skip_cycles = 0;
  ctx_window_run = 0;
  const uint32_t interval = sample_gap_cycles / 280U;
  if (ctx_frames && interval > ctx_max_interval_us) {
    ctx_max_interval_us = interval;
  }
  ++ctx_frames;
  ctx_last_cycles = cycles;
  ctx_sample_update = ctx_update_generation;
  if (stage == 4U) {
    if (!GroundUpdate(cycles)) {
      FocTimelineAbort(observe_side, kFocTimelineReasonGround,
                       kFocTimelineStageRead);
      return;
    }
    if (!ExternalIqUpdate(cycles)) {
      FocTimelineAbort(observe_side, kFocTimelineReasonTune,
                       kFocTimelineStageRead);
      return;
    }
    if (run_mode) {
      // The closed-loop run: trusted inputs, one check layer in FocRunStep.
      // Field by field: no memset.
      FocRunInput input;
      input.adc[0] = raw.adc[0];
      input.adc[1] = raw.adc[1];
      input.adc[2] = raw.adc[2];
      input.encoder_count = raw.encoder_count;
      input.gap_cycles = sample_gap_cycles;
      input.bus_v = bus_drive_v;
      input.inverse_bus = bus_inverse;
      // a floor run that drives uses the carried reading at
      // any age; every other run keeps the 300 ms limit.
      input.bus_ok = bus_ok && (bus_in_range || FloorDriving()) &&
                     (FloorDriving() || cycles - bus_cycles < kBusFreshCycles);
      input.external_target_valid =
          ground_mode && ctx_run_output.phase == kFocRunRun;
      input.external_target_rad_s =
          ground_started ? ground_output.reference_m_s[observe_side] *
                               (float)kForwardSigns[observe_side] /
                               kGroundRadiusM
                         : 0.0f;
      input.terminal_stop_requested =
          ground_mode && ground_started && ground_output.terminal_stop;
      input.external_iq_valid = false;
      input.external_iq_a = 0;
      input.computed_phase = measured;
      if (external_mode && ctx_run_output.phase == kFocRunRun) {
        input.external_iq_valid = true;
        input.external_target_valid = false;
        input.external_iq_a =
            external_held.iq[observe_side] * (float)kForwardSigns[observe_side];
      }
      const bool run_ok = FocRunStep(&ctx_run, &input);
      FocTimelineBench(observe_side);
      if (!run_ok || !ctx_run_output.enabled) {
        if (ctx_run_output.fault != kFocRunOk) {
          core_fault = (uint32_t)ctx_run_output.fault;
        }
        // A first or second run that reaches FocRun's own deadline is an
        // abnormal stop (section 4.5.1, S1); the others keep their reason.
        const bool done = ctx_run_output.phase == kFocRunDone;
        const uint32_t reason = done && PRODUCTION_MODE ? kBackendRunDeadline
                                : done && (TUNE_MODE || ground_mode)
                                    ? kBackendDuration
                                    : 0;
        Inhibit(reason);
        FocTimelineAbort(observe_side, (uint8_t)reason,
                         kFocTimelineStageBench);
        return;
      }
      // Current readings against the duty that was active. The sample that ends the offsets is Run with zero frames and no
      // current conversion, so it is left out as in the run trace below.
      // A computed phase (two-phase mode) makes the sum zero: left out.
      if (ctx_run_output.phase == kFocRunRun && ctx_run_output.frames != 0U &&
          measured == kPwmAllMeasured) {
        FocTimelinePhaseSumAdd(observe_side, maximum, ctx_run_output.phase_a);
      }
      if (external_mode &&
          (ctx_run_output.saturated || ctx_run_output.external_iq_clamped)) {
        external_limited = true;
      }
      // Only samples the current loop regulated: the sample that ends the
      // offsets is Run with zero frames and no current conversion.
      if (ctx_run_output.phase == kFocRunRun && ctx_run_output.frames != 0U) {
        const uint32_t elapsed_us = ctx_run_output.elapsed_us;
        if (PRODUCTION_MODE) {
          // The heat sums: the dq magnitude squared,
          // proportional to the copper loss, Id included. Read only by
          // MotorBoardExternalHeatTake; nothing here limits the run.
          external_heat_sum[observe_side] +=
              ctx_run_output.id_a * ctx_run_output.id_a +
              ctx_run_output.iq_a * ctx_run_output.iq_a;
          ++external_heat_count[observe_side];
          external_heat_untaken = true;
        }
        ++gMotorBoardRunTrace.foc_frames;
        if (ctx_run_output.saturated) {
          ++gMotorBoardRunTrace.saturated_frames;
        }
        if (gMotorBoardRunTrace.count == 0U) {
          // The first run sample anchors the trace clock to the 64-bit time
          // that the stop and the post-off observation use.
          ctx_trace_started_us = ClockUs() - elapsed_us;
          ctx_trace_next_elapsed = elapsed_us;
        }
        if (requested_brake_ms &&
            gMotorBoardRunTrace.brake_start_us == UINT32_MAX &&
            elapsed_us >= ctx_run.config.run_us -
                              ctx_run.config.speed_zero_hold_us -
                              ctx_run.config.speed_decel_us &&
            fabsf(ctx_run_output.speed_ref_rad_s) <
                fabsf(ctx_run.config.target_rad_s)) {
          gMotorBoardRunTrace.brake_start_us = elapsed_us;
        }
        if (elapsed_us >= ctx_trace_next_elapsed) {
          uint16_t flags =
              kMotorBoardTraceEncoderValid | kMotorBoardTraceCurrentValid |
              kMotorBoardTraceSpeedValid | kMotorBoardTraceOutputEnabled;
          if (requested_brake_ms &&
              gMotorBoardRunTrace.brake_start_us != UINT32_MAX) {
            flags |= kMotorBoardTraceBraking;
          }
          RecordTrace(elapsed_us, flags);
          ctx_trace_next_elapsed = NextTraceElapsed(elapsed_us);
        }
      }
      // The last line before the PWM: the compares must be inside the
      // measured low-side window (0 while the offsets run).
      if (!RunComparesValid(
              ctx_run_output.compare, ctx_run_output.phase == kFocRunOffsets,
              ctx_run.config.two_phase && ctx_run_output.phase == kFocRunRun)) {
        Inhibit(kBackendWindow);
        FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                         kFocTimelineStageBench);
        return;
      }
      for (unsigned i = 0; i < 3; ++i) {
        ctx_requested_compare[i] = ctx_run_output.compare[i];
      }
    } else {
      // Calibration and the open-loop inspection: the bench state machine
      // with its own validation of the 64-bit sample time and the halls.
      const uint64_t now = ClockUs();
      raw.sampled_us = now - (age + DWT->CYCCNT - cycles + 279U) / 280U;
      const uint32_t halls = GPIOD->IDR;
      raw.hall_code =
          observe_side == 0U
              ? (uint8_t)(((halls & HALL_L_1_Pin) ? 1U : 0U) |
                          ((halls & HALL_L_2_Pin) ? 2U : 0U) |
                          ((halls & HALL_L_3_Pin) ? 4U : 0U))
              : (uint8_t)(((halls & HALL_R_1_Pin) ? 1U : 0U) |
                          ((halls & HALL_R_2_Pin) ? 2U : 0U) |
                          ((halls & HALL_R_3_Pin) ? 4U : 0U));
      raw.hall_valid = raw.hall_code > 0U && raw.hall_code < 7U;
      for (unsigned i = 0; i < 3; ++i) {
        const float offset = ctx_bench_output.calibration.current_calibrated
                                 ? ctx_bench_output.calibration.offset_code[i]
                                 : 2048.0f;
        if (raw.adc[i] > 4095U ||
            fabsf((float)raw.adc[i] - offset) >= 745.0f) {
          Inhibit(kBackendCurrent);
          FocTimelineAbort(observe_side, (uint8_t)kBackendCurrent,
                           kFocTimelineStageRead);
          return;
        }
        ctx_phase_currents[i] =
            ((float)raw.adc[i] - ctx_bench_output.calibration.offset_code[i]) *
            kBenchConfig.amps_per_code[i];
      }
      MotorBenchInput input = {
          .raw = raw,
          .bus_v = bus_v,
          .bus_valid = bus_valid && now >= bus_received_us &&
                       now - bus_received_us < 300000U,
          .driver_ready = true,
          .driver_fault = !deadline_fault_high,
          .permit = true};
      const bool bench_ok =
          MotorBenchStep(&ctx_bench, &input, now, &ctx_bench_output);
      FocTimelineBench(observe_side);
      if (!bench_ok || !ctx_bench_output.enabled) {
        if (ctx_bench_output.fault != kMotorBenchOk) {
          core_fault = (uint32_t)ctx_bench_output.fault;
        }
        Inhibit(0);
        FocTimelineAbort(observe_side, 0, kFocTimelineStageBench);
        return;
      }
      if (ctx_bench_output.phase == kMotorBenchRun && mode != kModeFoc) {
        Inhibit(kBackendConfig);
        FocTimelineAbort(observe_side, (uint8_t)kBackendConfig,
                         kFocTimelineStageBench);
        return;
      }
      if (mode == kModeFoc && ctx_bench_output.phase == kMotorBenchRun) {
        // The open-loop inspection records the speed at the inspection rate.
        if (gMotorBoardRunTrace.count == 0U) {
          ctx_trace_started_us = raw.sampled_us;
          ctx_trace_next_elapsed = 0;
        }
        const uint32_t elapsed_us =
            (uint32_t)(raw.sampled_us - ctx_trace_started_us);
        if (elapsed_us >= ctx_trace_next_elapsed) {
          RecordTrace(elapsed_us, kMotorBoardTraceEncoderValid |
                                      kMotorBoardTraceSpeedValid |
                                      kMotorBoardTraceOutputEnabled);
          ctx_trace_next_elapsed = NextTraceElapsed(elapsed_us);
        }
      }
      for (unsigned i = 0; i < 3; ++i) {
        const float duty = ctx_bench_output.duty[i];
        if (!isfinite(duty) || duty < 0.0f || duty > PWM_BENCH_MAX_DUTY ||
            (ctx_bench_output.phase != kMotorBenchOffsets && duty != 0 &&
             duty < 0.02f)) {
          Inhibit(kBackendWindow);
          FocTimelineAbort(observe_side, (uint8_t)kBackendWindow,
                           kFocTimelineStageBench);
          return;
        }
        ctx_requested_compare[i] = (uint32_t)(7000.0f * duty);
      }
    }
  }
  const uint32_t elapsed = DWT->CYCCNT - cycles;
  if (elapsed > ctx_max_isr_cycles) {
    ctx_max_isr_cycles = elapsed;
  }
  if (elapsed > load_isr_max[observe_side]) {
    load_isr_max[observe_side] = elapsed;
  }
  // FOC must finish before NEXT preload transfer, independently of sample
  // publication. Reject late output before it can become active. The
  // timeline hook's own time is charged here as well: it returns the
  // elapsed cycles of its exit stamp (elapsed itself without the timeline).
#if HUIYA_LOAD_PROBE
  (void)FocTimelineEnd(observe_side, elapsed);
  LoadProbeBegin(&gLoadProbeFoc[observe_side].sequence);
  ++gLoadProbeFoc[observe_side].samples;
  probe_foc_done = true;
  // Accumulate before the exit stamp and the existing preload safety check.
  // The small remaining IRQ tail stays in control own-time conservatively.
  LoadProbeIrqEnd(probe_foc_stamp, &DWT->CYCCNT);
  // Include the observation work in the exit stamp AND the existing safety
  // check. No new work is inserted after that check on the normal path.
  const uint32_t exit_elapsed = DWT->CYCCNT - cycles;
  LoadProbeMax(&gLoadProbeFoc[observe_side].age_exit_max, age + exit_elapsed);
  if (age + exit_elapsed >= kPwmPreloadDeadlineTicks) {
    ++gLoadProbeFoc[observe_side].late;
  }
  LoadProbeEnd(&gLoadProbeFoc[observe_side].sequence);
#else
  const uint32_t exit_elapsed = FocTimelineEnd(observe_side, elapsed);
#endif
#if HUIYA_LOAD_PROBE
  const uint32_t checked_elapsed = DWT->CYCCNT - cycles;
#else
  const uint32_t checked_elapsed = exit_elapsed;
#endif
  if (checked_elapsed + age >= kPwmPreloadDeadlineTicks) {
    StopDeadline(kMotorBoardDeadlinePreload, age, checked_elapsed,
                 sample_gap_cycles);
#if HUIYA_LOAD_PROBE
    // Output is already inhibited. If the observation's tail crossed the
    // deadline, do not let the earlier exit stamp report late == 0.
    LoadProbeBegin(&gLoadProbeFoc[observe_side].sequence);
    LoadProbeMax(&gLoadProbeFoc[observe_side].age_exit_max,
                  age + checked_elapsed);
    if (age + exit_elapsed < kPwmPreloadDeadlineTicks) {
      ++gLoadProbeFoc[observe_side].late;
    }
    LoadProbeEnd(&gLoadProbeFoc[observe_side].sequence);
#endif
  }
}
#undef CTX_SIDE
#define CTX_SIDE (sides[observe_side])

HUIYA_FAST_CODE void MotorBoardTimerIrq(uint8_t side) {
  if (side > 1U) {
    return;
  }
  const uint8_t saved = observe_side;
  observe_side = side;
  TimerSideIrq(side);
  observe_side = saved;
}
static MotorBoardExternalEnd ExternalEnd(void) {
  if (backend_fault == kBackendTune) {
    return kMotorBoardExternalEndInputStale;
  }
  if (backend_fault == kBackendDuration) {
    return kMotorBoardExternalEndTimeLimit;
  }
  if (backend_fault == kBackendRunDeadline) {
    return kMotorBoardExternalEndRunDeadline;
  }
  if (backend_fault == kBackendSensorStale && core_fault == 0U) {
    return kMotorBoardExternalEndImuStale;
  }
  if (backend_fault == kBackendDriver || backend_fault == kBackendCurrent ||
      core_fault == kMotorBenchCurrentFault ||
      core_fault == kMotorBenchDriverFault) {
    return kMotorBoardExternalEndCurrentTrip;
  }
  if (backend_fault != 0U || core_fault != 0U) {
    // Timing, window, battery, speed trip, config.
    return kMotorBoardExternalEndBodyFault;
  }
  return kMotorBoardExternalEndPermitLost;  // Stopped from outside, no fault.
}
void MotorBoardExternalRead(MotorBoardExternalSample* s) {
  if (s == NULL) {
    return;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(8U);
  const uint32_t begin = DWT->CYCCNT;
  uint32_t age = 0;
  for (uint8_t side = 0; side < 2; ++side) {
    s->speed_rad_s[side] =
        sides[side].run_state.output.speed_rad_s * (float)kForwardSigns[side];
    s->iq_a[side] =
        sides[side].run_state.output.iq_a * (float)kForwardSigns[side];
    s->encoder_count[side] = ReadEncoder(side);
    s->body_sign[side] = (int8_t)(angle_cache[side].angle.encoder_sign *
                                  kForwardSigns[side]);
    s->run_elapsed_us[side] = sides[side].run_state.output.elapsed_us;
    const uint32_t wheel_age = begin - sides[side].last_cycles_state;
    if (wheel_age > age) {
      age = wheel_age;
    }
  }
  s->wheel_age_cycles = age;
  s->read_cycles = begin;  // The counts above were read in this mask.
  s->bus_v = bus_v;
  s->end = ExternalEnd();
  s->pending = gMotorBoardCommand.nonce != command_consumed;
  s->active = active && external_mode;
  s->run = s->active && stage == 4U && SideRunning(0) && SideRunning(1);
  s->kind = external_run.kind;
  s->config_error = external_config_error;
  s->publish_refused = external_publish_refused;
  s->start_imu_wait_count = start_imu_wait_count;
  s->start_imu_wait_max_us = start_imu_wait_max_us;
  s->limited = external_limited;
  external_limited = false;
  s->accept_cycles_max = external_accept_max;
  const uint32_t held = DWT->CYCCNT - begin;
  if (held > external_mask_max) {
    external_mask_max = held;
  }
  s->mask_cycles_max = external_mask_max;
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
}
bool MotorBoardExternalPublish(uint32_t id, uint32_t generation,
                               float left_iq_a, float right_iq_a) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(9U);
  // Only the active run's own ID, once both wheels run (S2): a publish during
  // the setup would expire before its first acceptance.
  const bool allowed = id != 0U && external_auth == kExternalAuthActive &&
                       id == external_active_id && external_mode && active &&
                       stage == 4U && SideRunning(0) && SideRunning(1) &&
                       generation != 0U;
  if (allowed) {
    const uint32_t now = DWT->CYCCNT;
    external_published.iq[0] = left_iq_a;
    external_published.iq[1] = right_iq_a;
    external_published.deadline_cycles = now + kExternalIqLifeCycles;
    external_published.generation = generation;
    external_publish_cycles = now;
  } else {
    ++external_publish_refused;
  }
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  return allowed;
}
bool MotorBoardExternalHeatTake(uint32_t id, MotorBoardHeatWindow* window) {
  if (window == NULL) {
    return false;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(23U);
  // The sums belong to the accepted run's ID until the next acceptance.
  const bool owner = id != 0U && id == external_heat_id;
  if (owner) {
    for (unsigned side = 0; side < 2; ++side) {
      window->sum_sq_a2[side] = external_heat_sum[side];
      window->count[side] = external_heat_count[side];
      external_heat_sum[side] = 0;
      external_heat_count[side] = 0;
    }
    // Taken after the run, nothing more can arrive: a new request may follow.
    const bool running = active && external_auth == kExternalAuthActive &&
                         external_active_id == id;
    if (!running) {
      external_heat_untaken = false;
    }
  }
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  return owner;
}
#if HUIYA_TUNING_ENABLED
void MotorBoardTuneRead(MotorBoardTuneSample* s) {
  if (s == NULL) {
    return;
  }
  MotorBoardExternalSample e;
  MotorBoardExternalRead(&e);
  for (unsigned side = 0; side < 2; ++side) {
    s->speed_rad_s[side] = e.speed_rad_s[side];
    s->iq_a[side] = e.iq_a[side];
    s->encoder_count[side] = e.encoder_count[side];
    s->body_sign[side] = e.body_sign[side];
  }
  s->bus_v = e.bus_v;
  s->wheel_age_cycles = e.wheel_age_cycles;
  s->mask_cycles_max = e.mask_cycles_max;
  s->accept_cycles_max = e.accept_cycles_max;
  // RunDeadline never happens in this image; it would be abnormal.
  // A gyro too old for the motor side is the same input_stale as the
  // control step's own check, whichever sees it first.
  s->end = e.end == kMotorBoardExternalEndInputStale ||
                   e.end == kMotorBoardExternalEndImuStale
               ? kTuneEndInputStale
           : e.end == kMotorBoardExternalEndTimeLimit   ? kTuneEndTimeLimit
           : e.end == kMotorBoardExternalEndCurrentTrip ? kTuneEndCurrentTrip
           : e.end == kMotorBoardExternalEndPermitLost  ? kTuneEndPermitLost
                                                        : kTuneEndBodyFault;
  s->pending = e.pending;
  s->active = e.active;
  s->run = e.run;
  s->limited = e.limited;
}
void MotorBoardTunePublish(uint32_t generation, float left_iq_a,
                           float right_iq_a) {
  (void)MotorBoardExternalPublish(tune_request_id, generation, left_iq_a,
                                  right_iq_a);
}
#endif
void MotorBoardLoadReset(void) {
  load_isr_max[0] = load_isr_max[1] = 0;
  load_age_max[0] = load_age_max[1] = 0;
}
void MotorBoardLoadRead(uint32_t isr_max[2], uint32_t entry_age_max[2]) {
  for (unsigned side = 0; side < 2; ++side) {
    isr_max[side] = load_isr_max[side];
    entry_age_max[side] = load_age_max[side];
  }
}
HUIYA_FAST_CODE void MotorBoardAdcIrq(void) {
  const uint8_t saved = observe_side;
  for (uint8_t side = 0; side < 2; ++side) {
    if (requested_mask & (1U << side)) {
      observe_side = side;
#if HUIYA_LOAD_PROBE
      const bool probe_sample = active && pwm_active &&
          (kMotorBridges[side].adc->ISR & ADC_ISR_JEOS) != 0U;
      probe_foc_stamp = LoadProbeStampRead(&DWT->CYCCNT);
      probe_foc_entry = probe_foc_stamp.cycles;
      probe_foc_age = UINT32_MAX;
      probe_foc_done = false;
#endif
      AdcSideIrq();
#if HUIYA_LOAD_PROBE
      if (!probe_foc_done) {
        LoadProbeIrqEnd(probe_foc_stamp, &DWT->CYCCNT);
      }
      if (probe_sample && !probe_foc_done) {
        LoadProbeFocEnd(side, probe_foc_age, DWT->CYCCNT - probe_foc_entry,
                         kPwmPreloadDeadlineTicks, true);
      }
#endif
    }
  }
  observe_side = saved;
}
typedef struct {
  uint8_t other, address, data;
  bool write, exact;
} DriverFrame;
static const DriverFrame kSetupFrames[] = {
    {0, kDrv8316Ctrl1, kDrv8316Unlock, true, false},
    {0, kDrv8316Ctrl2, 0x65, true, false},
    {0, kDrv8316Ctrl4, 0x10, true, false},
    {0, kDrv8316Ctrl5, 0x02, true, false},
    {0, kDrv8316Ctrl6, 0x01, true, false},
    {1, kDrv8316Ctrl1, kDrv8316Unlock, true, false},
    {1, kDrv8316Ctrl4, 0x90, true, false},
    {1, kDrv8316Ctrl2, 0x65, true, false},
    {1, kDrv8316Ctrl5, 0x02, true, false},
    {1, kDrv8316Ctrl6, 0x01, true, false},
    {0, kDrv8316Ctrl2, 0x64, false, true},
    {0, kDrv8316Ctrl4, 0x10, false, true},
    {0, kDrv8316Ctrl5, 0x02, false, true},
    {0, kDrv8316Ctrl6, 0x01, false, true},
    {1, kDrv8316Ctrl2, 0x64, false, true},
    {1, kDrv8316Ctrl4, 0x90, false, true},
    {1, kDrv8316Ctrl5, 0x02, false, true},
    {1, kDrv8316Ctrl6, 0x01, false, true}};
// The first read-back frame: a start of an already set-up layout begins here.
#define kFirstReadFrame 10U
static bool Transfer(uint64_t now, uint8_t other, uint16_t command,
                     uint16_t* response) {
  if (!driver_pending) {
    driver_pending =
        DeviceBoardDriverStart(now, (uint8_t)(observe_side ^ other), command);
    return false;
  }
  DeviceBoardStatus result = DeviceBoardDriverPoll(now, response);
  if (result == kDeviceBoardBusy) {
    return false;
  }
  driver_pending = false;
  if (result != kDeviceBoardDone) {
    Inhibit(kBackendDriver);
    (void)DeviceBoardDriverRelease();  // Timeout or fault ends the sequence.
    return false;
  }
  return true;
}
// Task-owned fields of the status: no interrupt writes them, so this runs
// outside any mask. side selects the primary wheel of the status.
static void FillStatusTask(MotorBoardStatus* out, uint8_t side) {
  out->maintenance = maintenance;
  for (unsigned i = 0; i < 2U; ++i) {
    out->maintenance.restored_ready[i] = angle_cache[i].valid;
  }
  out->side = side;
  out->requested_mask = requested_mask;
  out->ground_mode = ground_mode;
  out->brake_ms = requested_brake_ms;
  for (unsigned i = 0; i < 2; ++i) {
    out->forward_sign[i] = kForwardSigns[i];
  }
  out->calibrated = angle_cache[side].valid;
  out->calibration_only = mode != kModeFoc;
  for (unsigned i = 0; i < 2; ++i) {
    out->calibration_available[i] = angle_cache[i].valid;
    out->calibration_generation[i] = angle_cache[i].generation;
  }
  out->command_nonce = command_consumed;
  out->speed_mm_s = requested_speed_mm_s;
  out->analysis_state = analysis_state;
  out->analysis_cycles = analysis_cycles;
  out->analysis_copy_cycles = analysis_copy_cycles;
}
// Interrupt-owned fields of the status, read under PRIMASK for the wheel in
// observe_side. In ITCM so the once-per-10 ms call does not pay Flash fetches
// inside the mask. The staged copy is plain memory, so the
// struct copies compile to memcpy. StoreStatus publishes it afterwards.
HUIYA_FAST_CODE static void FillStatusIsr(MotorBoardStatus* out) {
  out->ground = ground_output;
  out->post_capture_active = post_active;
  for (unsigned i = 0; i < 2; ++i) {
    out->speed_lr[i] = SideSpeed(i);
    out->iq_lr[i] = sides[i].run_state.output.iq_a;
  }
  out->active = active && (requested_mask & (1U << observe_side)) != 0U;
  out->bench_active = out->active && !external_mode;
  const FocRunOutput* run = &ctx_run_output;
  out->phase = run_mode ? RunPhaseCode(run->phase)
                        : (uint32_t)ctx_bench_output.phase;
  out->speed_ref_rad_s = run_mode                ? run->speed_ref_rad_s
                         : mode == kModeFoc ? ctx_bench_output.speed_ref_rad_s
                                                : 0.0f;
  out->foc = active && run_mode && run->phase == kFocRunRun;
  const uint32_t owner_fault =
      run_mode ? (uint32_t)run->fault : (uint32_t)ctx_bench_output.fault;
  out->fault = backend_fault ? 0x100U + backend_fault
                             : (core_fault ? core_fault : owner_fault);
  out->run = (MotorBoardRunView){.phase = RunPhaseCode(run->phase),
                                 .fault = (uint32_t)run->fault,
                                 .frames = run->frames,
                                 .elapsed_us = run->elapsed_us,
                                 .id_a = run->id_a,
                                 .iq_a = run->iq_a,
                                 .vd_v = run->vd_v,
                                 .vq_v = run->vq_v,
                                 .id_ref_a = run->id_ref_a,
                                 .iq_ref_a = run->iq_ref_a,
                                 .speed_rad_s = run->speed_rad_s,
                                 .speed_ref_rad_s = run->speed_ref_rad_s,
                                 .enabled = run->enabled,
                                 .saturated = run->saturated,
                                 .terminal_latched = run->terminal_latched,
                                 .external_iq_clamped =
                                     run->external_iq_clamped};
  out->backend_fault = backend_fault;
  out->deadline_source = deadline_source;
  out->deadline_side = deadline_side;
  out->deadline_age_cycles = deadline_age_cycles;
  out->deadline_work_cycles = deadline_work_cycles;
  out->deadline_gap_cycles = deadline_gap_cycles;
  out->foc_frames = mode == kModeFoc ? gMotorBoardRunTrace.foc_frames : 0;
  out->saturated_frames =
      mode == kModeFoc ? gMotorBoardRunTrace.saturated_frames : 0;
  out->warning_nonce = active && stage == 0U ? command_consumed : 0U;
  out->frames = ctx_frames;
  out->travel = ctx_bench.travel;
  out->forward_travel = 0;
  out->settle_travel = ctx_bench.settle_travel;
  out->offset_samples =
      run_mode ? ctx_run.offsets.count : ctx_bench.offsets.count;
  out->encoder_count = ctx_encoder_count;
  for (unsigned i = 0; i < 3; ++i) {
    out->raw[i] = ctx_raw_codes[i];
  }
  out->max_isr_cycles = ctx_max_isr_cycles;
  out->max_interval_us = ctx_max_interval_us;
  out->bench = ctx_bench_output;
  if (run_mode) {
    // The run's sequence and calibration under the bench's names, for the
    // readers that follow one sequence (UI, scripts/motor_bench.py).
    out->bench.phase = (MotorBenchPhase)RunPhaseCode(run->phase);
    out->bench.fault = (MotorBenchFault)run->fault;
    out->bench.enabled = run->enabled;
    out->bench.calibration = run->calibration;
  }
  for (unsigned i = 0; i < 3; ++i) {
    out->phase_a[i] = run_mode ? run->phase_a[i] : ctx_phase_currents[i];
  }
}
// Publishes a staged status into an SWD-visible volatile copy: the sequence
// is odd while the body is written and even afterwards. No mask: task
// readers copy the status under their own IRQ mask, which keeps this task
// from preempting them, and the interrupts never read it.
static void StoreStatus(volatile MotorBoardStatus* out,
                        const MotorBoardStatus* staged) {
  _Static_assert(offsetof(MotorBoardStatus, sequence) == 0,
                 "sequence leads the status");
  const uint32_t sequence = out->sequence + 1U;
  out->sequence = sequence;
  __DMB();
  memcpy((void*)((volatile uint8_t*)out + sizeof(uint32_t)),
         (const uint8_t*)staged + sizeof(uint32_t),
         sizeof(*staged) - sizeof(uint32_t));
  __DMB();
  out->sequence = sequence + 1U;
}
static MotorBoardStatus publish_staged[2];
static void Publish(void) {
  // AXI is write-back cached. Only task-context after output inhibition may
  // expose complete; clean payload and final header before external SWD read.
  if (!active && !post_active && trace_pending) {
    for (unsigned i = 0; i < 2; ++i) {
      if (requested_mask & (1U << i)) {
        gMotorBoardRunTraces[i].sequence |= 1U;
        gMotorBoardRunTraces[i].complete = false;
      }
    }
    // Payload must reach SRAM before ANY externally visible complete header.
    SCB_CleanDCache_by_Addr((uint32_t*)gMotorBoardRunTraces,
                            (int32_t)sizeof(gMotorBoardRunTraces));
    __DSB();
    for (unsigned i = 0; i < 2; ++i) {
      if (requested_mask & (1U << i)) {
        gMotorBoardRunTraces[i].complete = true;
        ++gMotorBoardRunTraces[i].sequence;
      }
    }
    SCB_CleanDCache_by_Addr((uint32_t*)gMotorBoardRunTraces,
                            (int32_t)sizeof(gMotorBoardRunTraces));
    __DSB();
    trace_pending = false;
  }

  const uint32_t capture_request = gMotorBoardCapture.request;
  static bool last_active;
  static uint32_t last_fault, last_nonce;
  if (DWT->CYCCNT - publish_cycles < 10000U * 280U && last_active == active &&
      last_fault == backend_fault && last_nonce == command_consumed &&
      capture_request == gMotorBoardCapture.ack &&
      gMotorBoardDualCapture.request == gMotorBoardDualCapture.ack) {
    return;
  }
  last_active = active;
  last_fault = backend_fault;
  last_nonce = command_consumed;
  publish_cycles = DWT->CYCCNT;
  // Only the reads of interrupt-owned state are masked; the 392-byte copies
  // into the volatile, SWD-visible structures happen outside the mask.
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(10U);
  FillStatusIsr(&publish_staged[0]);
  const uint8_t primary_side = observe_side;
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  FillStatusTask(&publish_staged[0], primary_side);
  StoreStatus(&gMotorBoardStatus, &publish_staged[0]);
  if (capture_request != gMotorBoardCapture.ack) {
    StoreStatus(&gMotorBoardCapture.status, &publish_staged[0]);
    __DMB();
    gMotorBoardCapture.ack = capture_request;
  }
  if (gMotorBoardDualCapture.request != gMotorBoardDualCapture.ack) {
    mask = __get_PRIMASK();
    __disable_irq();
    FocTimelineMaskBegin(10U);
    const uint8_t primary = observe_side;
    for (uint8_t side = 0; side < 2; ++side) {
      observe_side = side;
      FillStatusIsr(&publish_staged[side]);
    }
    observe_side = primary;
    const uint32_t nonce = command_consumed;
    const uint32_t active_mask = active ? requested_mask : 0U;
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    for (uint8_t side = 0; side < 2; ++side) {
      FillStatusTask(&publish_staged[side], side);
      StoreStatus(&gMotorBoardDualCapture.side[side], &publish_staged[side]);
    }
    gMotorBoardDualCapture.command_nonce = nonce;
    gMotorBoardDualCapture.active_mask = active_mask;
    __DMB();
    gMotorBoardDualCapture.ack = gMotorBoardDualCapture.request;
  }
}
static void FinalizeCalibration(void) {
  if (!calibration_pending || active || analysis_state != kAnalysisIdle) {
    return;
  }
  const uint32_t began = DWT->CYCCNT;
  MotorBenchStop(&ctx_bench);
  analysis_bench = ctx_bench;
  analysis_nonce = calibration_nonce;
  analysis_side = observe_side;
  analysis_fault = backend_fault;
  analysis_copy_cycles = DWT->CYCCNT - began;
  calibration_pending = false;
  __DMB();
  analysis_state = kAnalysisQueued;
}
void MotorBoardBackground(void) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(11U);
  if (analysis_state != kAnalysisQueued) {
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    return;
  }
  analysis_state = kAnalysisRunning;
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  const uint32_t began = DWT->CYCCNT;
  (void)MotorBenchAnalyzeCalibration(&analysis_bench);
  const MotorAngleCalReport* report = MotorBenchCalibration(&analysis_bench);
  const MotorCalIdentity identity = CalIdentity(analysis_side);
  analyzed_record_valid =
      analysis_fault == 0U && report &&
      MotorCalBuild(&analyzed_record, report, &identity, analysis_nonce);
  ++gMotorBoardCalibration.sequence;
  if (report) {
    gMotorBoardCalibration.report = *report;
  } else {
    volatile uint8_t* bytes = (volatile uint8_t*)&gMotorBoardCalibration.report;
    for (size_t i = 0; i < sizeof(gMotorBoardCalibration.report); ++i) {
      bytes[i] = 0;
    }
  }
  gMotorBoardCalibration.side = analysis_side;
  gMotorBoardCalibration.backend_fault = analysis_fault;
  gMotorBoardCalibration.valid = report && report->count != 0U;
  gMotorBoardCalibration.nonce = analysis_nonce;
  __DMB();
  ++gMotorBoardCalibration.sequence;
  analysis_cycles = DWT->CYCCNT - began;
  __DMB();
  analysis_state = kAnalysisDone;
}

static MotorCalRestoreInput RestoreInput(uint64_t now, unsigned side) {
  const uint32_t pins = GPIOD->IDR;
  const uint32_t a = side == 0U ? HALL_L_1_Pin : HALL_R_1_Pin;
  const uint32_t b = side == 0U ? HALL_L_2_Pin : HALL_R_2_Pin;
  const uint32_t c = side == 0U ? HALL_L_3_Pin : HALL_R_3_Pin;
  return (MotorCalRestoreInput){
      .sampled_us = now,
      .generation = ++restore_generation,
      .encoder_count = (uint16_t)(side == 0U ? TIM3->CNT : TIM4->CNT),
      .hall_code = (uint8_t)(((pins & a) ? 1U : 0U) | ((pins & b) ? 2U : 0U) |
                             ((pins & c) ? 4U : 0U)),
      .valid = true};
}
static void MaintenanceFinish(uint32_t phase, uint32_t error) {
  ParamFlashBoardSetMaintenance(false);
  maintenance.phase = phase;
  maintenance.error = error;
  maintenance.busy = false;
  maintenance_ready = false;
  maintenance_cancel = false;
}
static bool MaintenanceService(uint64_t now, bool healthy) {
  const uint32_t now_ms = (uint32_t)(now / 1000U);
  if (!parameters_decoded) {
    (void)ParamBoardStep(&parameters, now_ms, false);
    if (parameters.phase == kParamBoardReady ||
        parameters.phase == kParamBoardFailed) {
      for (unsigned i = 0; i < 2U; ++i) {
        uint32_t words[32];
        const MotorCalIdentity identity = CalIdentity(i);
        if (ParamBoardWords(&parameters, i, words) &&
            MotorCalDecode(&learned[i], words, &identity)) {
          learned_valid[i] = true;
          maintenance.stored_available[i] = true;
        }
      }
      parameters_decoded = true;
      maintenance.flash_generation = parameters.journal.generation;
      maintenance.phase = parameters.phase == kParamBoardReady
                              ? kMotorMaintenanceIdle
                              : kMotorMaintenanceFailed;
      maintenance.error = parameters.error;
    }
    Publish();
    return true;  // Never overlap boot Flash preflight and a drive.
  }
  const MotorBoardCommand command = gMotorBoardCommand;
  const bool fresh = command.nonce != 0U && command.nonce != command_consumed;
  if (maintenance.busy) {
    if (fresh) {
      (void)ConsumeCommand(command.nonce, NULL);
      maintenance_cancel = true;
    }
    if (maintenance.operation == 7U) {
      // A completed durable commit wins over a later cancel request.
      if (parameters.phase == kParamBoardSaving ||
          ParamJournalLocked(&parameters.journal)) {
        ParamFlashBoardSetMaintenance(maintenance_ready && !maintenance_cancel);
        if (maintenance_cancel) {
          ParamBoardCancel(&parameters);
        }
        (void)ParamBoardStep(&parameters, now_ms, maintenance_ready);
        if (ParamJournalLocked(&parameters.journal)) {
          Publish();
          return true;
        }
        if (parameters.phase == kParamBoardReady) {
          for (unsigned i = 0; i < 2U; ++i) {
            if (learned_valid[i]) {
              maintenance.stored_available[i] = true;
              maintenance.dirty[i] = false;
            }
          }
          maintenance.flash_generation = parameters.journal.generation;
          MaintenanceFinish(kMotorMaintenanceReady, 0);
        } else {
          MaintenanceFinish(maintenance_cancel && !parameters.commit_started
                                ? kMotorMaintenanceCanceled
                                : kMotorMaintenanceFailed,
                            parameters.error);
        }
      } else if (maintenance_cancel) {
        MaintenanceFinish(kMotorMaintenanceCanceled, 0);
      } else if (now - maintenance_started_us > 5000000U) {
        MaintenanceFinish(kMotorMaintenanceFailed, kParamTimeout);
      } else if (maintenance_ready) {
        uint32_t words[2][32] = {{0}};
        uint8_t selected = 0;
        for (unsigned i = 0; i < 2U; ++i) {
          if (learned_valid[i] && MotorCalEncode(&learned[i], words[i])) {
            selected |= (uint8_t)(1U << i);
          }
        }
        ParamFlashBoardSetMaintenance(true);
        UartRuntimeStorageChanged();
        const ParamError error =
            ParamBoardSave(&parameters, words, selected, now_ms, true);
        if (error != kParamOk) {
          MaintenanceFinish(kMotorMaintenanceFailed, error);
        } else {
          maintenance.phase = kMotorMaintenanceSaving;
        }
      }
    } else if (maintenance_cancel) {
      MaintenanceFinish(kMotorMaintenanceCanceled, 0);
    } else {
      const MotorCalRestoreInput input = RestoreInput(now, maintenance.side);
      (void)MotorCalRestoreStep(&restore, &input, now, &restore_output);
      maintenance.edges = 0;
      for (unsigned code = 1; code <= 6U; ++code) {
        if ((restore_output.distinct_edges & (1U << code)) != 0U) {
          ++maintenance.edges;
        }
      }
      if (restore_output.phase == kMotorCalRestoreReady) {
        angle_cache[maintenance.side] =
            (AngleCache){.angle = restore_output.calibration,
                         .generation = maintenance.command_nonce,
                         .valid = true};
        MaintenanceFinish(kMotorMaintenanceReady, 0);
      } else if (restore_output.phase == kMotorCalRestoreFault) {
        MaintenanceFinish(kMotorMaintenanceFailed,
                          0x100U + (uint32_t)restore_output.reason);
      }
    }
    Publish();
    return true;
  }
  if (!fresh || (command.action != 7U && command.action != 8U)) {
    return false;
  }
  const uint32_t command_mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(12U);
  // a save or restore never matches an external request record,
  // so a pending record rewritten into one ends here like at the run gate.
  ExternalRecord record;
  const bool recorded = ConsumeCommand(command.nonce, &record);
  const bool occupied = recorded || active || post_active ||
                        calibration_pending || analysis_state != kAnalysisIdle;
  Inhibit(occupied ? kBackendCommand : 0);
  FocTimelineMaskEnd();
  __set_PRIMASK(command_mask);
  (void)DeviceBoardDriverRelease();
  driver_pending = false;
  if (occupied) {
    Publish();
    return true;
  }
  maintenance.operation = command.action;
  maintenance.command_nonce = command.nonce;
  maintenance.side = command.side;
  maintenance.error = 0;
  maintenance.edges = 0;
  maintenance_cancel = maintenance_ready = false;
  maintenance_started_us = now;
  if (command.speed_mm_s != 0U || command.brake_ms != 0U ||
      (command.action == 7U ? command.side != 2U : command.side > 1U)) {
    MaintenanceFinish(kMotorMaintenanceFailed, kParamRange);
  } else if (command.action == 7U) {
    if (!healthy || !parameters.save_allowed ||
        (!learned_valid[0] && !learned_valid[1])) {
      MaintenanceFinish(kMotorMaintenanceFailed, kParamState);
    } else {
      maintenance.busy = true;
      maintenance.phase = kMotorMaintenanceQuiesce;
    }
  } else {
    const unsigned side = command.side;
    const MotorCalIdentity identity = CalIdentity(side);
    const MotorCalRestoreInput input = RestoreInput(now, side);
    // Restoring invalidates any prior current-boot reference before collecting.
    angle_cache[side].valid = false;
    if (!learned_valid[side] || !MotorCalRestoreInit(&restore, &learned[side],
                                                     &identity, &input, now)) {
      MaintenanceFinish(kMotorMaintenanceFailed, kParamValidation);
    } else {
      maintenance.busy = true;
      maintenance.phase = kMotorMaintenanceManualTurn;
    }
  }
  Publish();
  return true;
}
bool MotorBoardUartAcquire(void) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(13U);
  const bool okay =
      uart_gate ||
      (parameters_decoded && !active && !post_active && !maintenance.busy &&
       analysis_state == kAnalysisIdle && !driver_pending &&
       gMotorBoardCommand.nonce == command_consumed &&
       parameters.phase == kParamBoardReady && !(TIM1->BDTR & TIM_BDTR_MOE) &&
       !(TIM8->BDTR & TIM_BDTR_MOE));
  if (okay) {
    uart_gate = true;
  }
  __DMB();
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  return okay;
}
void MotorBoardUartRelease(void) {
  uart_write_window = false;
  uart_flash = false;
  __DMB();
  uart_gate = false;
}
void MotorBoardUartFlash(bool requested) {
  uart_flash = requested;
  __DMB();
}
void MotorBoardUartWriteWindow(bool requested) {
  uart_write_window = requested;
  __DMB();
}
bool MotorBoardUartPausesTransport(void) {
  return (maintenance.busy && maintenance.operation == 7U) || uart_write_window;
}
bool MotorBoardUartFlashReady(void) {
  __DMB();
  return uart_gate && uart_flash && maintenance_ready;
}
ParamBoard* MotorBoardUartParameters(void) {
  return uart_gate ? &parameters : NULL;
}
bool MotorBoardServiceSettled(void) {
  return parameters_decoded && !maintenance.busy && !driver_pending &&
         gMotorBoardCommand.nonce == command_consumed && !uart_gate &&
         !uart_flash && !uart_write_window && !calibration_pending &&
         analysis_state == kAnalysisIdle && !post_active &&
         (!active || stage == 4U);
}
bool MotorBoardServiceDue(uint64_t now_us) {
  static uint64_t service_last_us;
  if (MotorBoardServiceSettled() && now_us >= service_last_us &&
      now_us - service_last_us < 1000U) {
    return false;
  }
  service_last_us = now_us;
  return true;
}
static void ServiceBody(uint64_t now_us, uint8_t sensors, float battery_v,
                        bool battery_valid, bool acquisition_paused,
                        uint32_t battery_age_us) {
  const bool sensors_ready = sensors == kMotorSensorsReady;
  const uint32_t sensor_fault =
      sensors == kMotorSensorsImuStale ? kBackendSensorStale : kBackendSensor;
  const uint32_t service_entered = DWT->CYCCNT;
  if (maintenance.busy || !parameters_decoded) {
    const uint32_t maintenance_clock_mask = __get_PRIMASK();
    __disable_irq();
    FocTimelineMaskBegin(14U);
    (void)ClockUs();
    FocTimelineMaskEnd();
    __set_PRIMASK(maintenance_clock_mask);
  }
  PostObserve(false);
  if (uart_gate) {
    return;  // UART stopped ownership excludes every local start.
  }
  if (MaintenanceService(now_us, sensors_ready)) {
    return;
  }
  if ((active || post_active) && gMotorBoardCommand.nonce != command_consumed &&
      RUN_ACTION(gMotorBoardCommand.action)) {
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    FocTimelineMaskBegin(15U);
    (void)ConsumeCommand(gMotorBoardCommand.nonce, NULL);
    Inhibit(kBackendCommand);
    PostObserve(true);
    MotorBenchStop(&ctx_bench);
    FocRunStop(&ctx_run);
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    (void)DeviceBoardDriverRelease();
    driver_pending = false;
    FinalizeCalibration();
    Publish();
    return;  // New starts while active only stop.
  }
  if (analysis_state == kAnalysisDone) {
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    FocTimelineMaskBegin(16U);
    ctx_bench.output = analysis_bench.output;
    if (analysis_side < 2U && analysis_fault == 0U &&
        analysis_bench.angle_cal.report.passed &&
        ctx_bench_output.calibration.angle_calibrated) {
      angle_cache[analysis_side] =
          (AngleCache){.angle = ctx_bench_output.calibration,
                       .generation = analysis_nonce,
                       .valid = true};
    }
    if (analyzed_record_valid && analysis_side < 2U) {
      learned[analysis_side] = analyzed_record;
      learned_valid[analysis_side] = true;
      maintenance.dirty[analysis_side] = true;
    }
    analysis_state = kAnalysisIdle;
    FocTimelineMaskEnd();
    __set_PRIMASK(mask);
    Publish();
    return;  // Allow runtime to resume before any queued next start.
  }
  if (analysis_state != kAnalysisIdle &&
      gMotorBoardCommand.nonce != command_consumed &&
      RUN_ACTION(gMotorBoardCommand.action)) {
    Publish();
    return;  // Keep new calibration queued; never wait in sensorTask.
  }
  if (gMotorBoardCommand.nonce != command_consumed) {
    (void)DeviceBoardDriverRelease();
    driver_pending = false;
    // Preserve a replaced or explicitly stopped request before reinitializing
    // the pure state. Hardware is inhibited before this large task-only copy.
    if (calibration_pending) {
      Inhibit(0);
      FinalizeCalibration();
      if (RUN_ACTION(gMotorBoardCommand.action)) {
        Publish();
        return;
      }
    }
  }
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  FocTimelineMaskBegin(17U);
  (void)ClockUs();
  // The age was true on entry: time spent getting here must not make the
  // battery look newer.
  const uint64_t bus_age =
      (uint64_t)battery_age_us + (DWT->CYCCNT - service_entered) / kCyclesPerUs;
  const bool reading_ok = battery_valid && clock_us >= bus_age &&
                          isfinite(battery_v) && battery_v > 0 &&
                          battery_age_us < 300000U;
  // a floor run that drives
  // keeps the last good reading while the battery is missing or old, and the
  // line-loss brake ends the run if the sensors stay away. A reading that is
  // read but not a positive finite voltage is carried over the same
  // way, so the interrupt can still brake, and marks bus_invalid: the
  // supervisor brakes on it (doctor_board.c). Every other run takes the
  // reading as it is. The longest age is the run trace's max_bus_age_us
  // (below and RecordTrace).
  const bool reading_bad = battery_valid && clock_us >= bus_age &&
                           battery_age_us < 300000U &&
                           !(isfinite(battery_v) && battery_v > 0);
  bus_carried = bus_ok && !reading_ok && FloorDriving();
  if (bus_carried) {
    bus_invalid = bus_invalid || reading_bad;
    // divide by the FOC range's top, never less than the carried
    // value, so the applied voltage is not above the command while the real
    // battery may have recovered.
    bus_drive_v = fmaxf(bus_v, kBenchConfig.foc.max_bus_v);
    bus_inverse = 1.0f / bus_drive_v;
  } else {
    bus_v = battery_v;
    bus_valid = battery_valid && clock_us >= bus_age;
    bus_received_us = clock_us >= bus_age ? clock_us - bus_age : 0;
    // The run path reads these three and the cycle count only.
    bus_ok = reading_ok;
    bus_in_range = bus_v >= kBenchConfig.foc.min_bus_v &&
                   bus_v <= kBenchConfig.foc.max_bus_v;
    bus_drive_v = bus_v;
    bus_inverse = bus_ok ? 1.0f / bus_v : 0.0f;
    bus_cycles = bus_ok ? service_entered - battery_age_us * kCyclesPerUs
                        : service_entered;
  }
  if ((requested_brake_ms || ground_mode || external_mode) &&
      (active || post_active)) {
    for (unsigned i = 0; i < 2; ++i) {
      if (requested_mask & (1U << i)) {
        volatile MotorBoardRunTrace* t = &gMotorBoardRunTraces[i];
        if (battery_age_us > t->max_bus_age_us) {
          t->max_bus_age_us = battery_age_us;
        }
        if (bus_valid && isfinite(bus_v)) {
          if (bus_v < t->bus_min_v) {
            t->bus_min_v = bus_v;
          }
          if (bus_v > t->bus_max_v) {
            t->bus_max_v = bus_v;
          }
        }
      }
    }
  }
  const MotorBoardCommand command = gMotorBoardCommand;
  if (command.nonce != 0U && command.nonce != command_consumed) {
    // Recheck under the same IRQ lock as the command snapshot: an SWD nonce
    // can arrive after the early task-context active check.
    if ((active || post_active) && RUN_ACTION(command.action)) {
      (void)ConsumeCommand(command.nonce, NULL);
      Inhibit(kBackendCommand);
      PostObserve(true);
      MotorBenchStop(&ctx_bench);
      FocRunStop(&ctx_run);
      FocTimelineMaskEnd();
      __set_PRIMASK(mask);
      (void)DeviceBoardDriverRelease();
      driver_pending = false;
      FinalizeCalibration();
      Publish();
      return;
    }
    ExternalRecord record = {0};
    const bool recorded = ConsumeCommand(command.nonce, &record);
    Inhibit(0);  // A new command always terminates any previous ownership.
    if (RUN_ACTION(command.action)) {
      // a consumed start drops the last run's STATUS CURRENT, also
      // when it is refused below; it binds again when both wheels started.
      ++current_seq;
      current_kind = kFocRunKindNone;
    }
    if (command.action == 2U) {
      PostObserve(true);
    }
    backend_fault = 0;
    start_imu_wait_count = start_imu_wait_max_us = 0;
    deadline_source = deadline_age_cycles = deadline_work_cycles =
        deadline_gap_cycles = 0;
    deadline_side = UINT32_MAX;
    core_fault = 0;
    MotorBenchStop(&ctx_bench);
    FocRunStop(&ctx_run);
    // every command that took a request record out, or carries
    // an external Iq action, must match that record in every field before
    // anything looks at its kind. A record rewritten into any other command
    // (a speed run, a calibration, another external action) ends here,
    // consumed and revoked, without driving.
    const bool gated = recorded || EXTERNAL_ACTION(command.action);
    // After authorization, a course start can wait at stage 0 for a fresh
    // gyro receipt. The warning and the bridge inhibit still precede setup.
    const bool wait_course_imu = PRODUCTION_ACTION(command.action) &&
                                 !record.inhibit_output &&
                                 sensors == kMotorSensorsImuStale;
    if (gated && !ExternalRecordMatches(recorded, &record, &command)) {
      backend_fault = kBackendCommand;
    } else if (RUN_ACTION(command.action) &&
               (command.side <= 1U ||
                (command.side == 2U &&
                 (command.action == 4U || command.action == 5U ||
                  command.action == 6U || command.action == 9U ||
                  command.action == 10U || EXTERNAL_ACTION(command.action)))) &&
               (sensors_ready || wait_course_imu) && battery_valid &&
               isfinite(battery_v) && battery_v >= kBenchConfig.foc.min_bus_v &&
               battery_v <= kBenchConfig.foc.max_bus_v) {
      observe_side = command.side == 2U ? 0U : (uint8_t)command.side;
      requested_mask = command.side == 2U ? 3U : 1U << observe_side;
      mode = command.action == 3U ? kModeCalibration : kModeFoc;
      requested_brake_ms = command.action == 5U ? command.brake_ms : 0;
      ground_mode = command.action == 6U;
      // The drive state was revoked by ConsumeCommand and Inhibit; the last
      // run's diagnostics end here, for every run-action command
      // (the same place as).
      const bool external = EXTERNAL_ACTION(command.action);
      // Where wrote tune_mode and tune_inhibit_output.
      external_mode = external;
      external_inhibit_output = external && record.inhibit_output;
      external_limited = false;
      external_mask_max = external_accept_max = 0;
      external_publish_refused = 0;
      external_config_error = kFocRunConfigOk;
      open_loop_mode = command.action == 10U;
      inspection_mode = command.action == 9U || open_loop_mode;
      run_mode = mode == kModeFoc && !open_loop_mode;
      ground_started = false;
      ground_end_latched = false;
      ground_generation = 0;
      ground_output = (GroundMoveOutput){.remaining_m = .30f};
      if (ground_mode &&
          (command.side != 2U ||
           (command.speed_mm_s != 100U && command.speed_mm_s != 300U) ||
           command.brake_ms != 0U)) {
        backend_fault = kBackendCommand;
      } else if (inspection_mode &&
                 (command.side != 2U || command.speed_mm_s < 100U ||
                  command.speed_mm_s > 1000U || command.brake_ms != 0U)) {
        backend_fault = kBackendCommand;
      } else if (command.action == 5U &&
                 (command.side != 2U ||
                  !BrakeAllowed(command.speed_mm_s, command.brake_ms))) {
        backend_fault = kBackendCommand;
      } else if (TUNE_ACTION(command.action) &&
                 (command.side != 2U || command.speed_mm_s < 50U ||
                  command.speed_mm_s > 3000U || command.brake_ms < 2000U ||
                  command.brake_ms > 9000U)) {
        backend_fault = kBackendCommand;
      } else if (PRODUCTION_ACTION(command.action) &&
                 (command.side != 2U || command.speed_mm_s != 0U ||
                  command.brake_ms != 0U)) {
        backend_fault = kBackendCommand;
      } else if (mode == kModeFoc && !ground_mode && !inspection_mode &&
                 !external &&
                 (command.speed_mm_s < 1000U || command.speed_mm_s > 5000U)) {
        backend_fault = kBackendSpeed;
      } else if (mode == kModeFoc && !open_loop_mode &&
                 (!angle_cache[observe_side].valid ||
                  (requested_mask == 3U && !angle_cache[1].valid))) {
        backend_fault = kBackendCalibration;
      } else {
        if (external) {
          // Active (the record matched at the gate above): from here only the
          // accepted copy is read.
          external_run = record;
          external_active_id = record.id;
          external_auth = kExternalAuthActive;
          if (PRODUCTION_MODE) {
            // The sums now belong to this run; they are owed to the reader
            // only once a sample arrives, so a start refused or
            // cancelled before Run blocks no later request.
            external_heat_sum[0] = external_heat_sum[1] = 0;
            external_heat_count[0] = external_heat_count[1] = 0;
            external_heat_id = record.id;
          }
        }
        MotorBenchConfig selected = kBenchConfig;
        if (mode == kModeFoc && !inspection_mode) {
          UartRuntimeMotorConfig(&selected);
          if (!external) {
            // the motor speed kinds (actions 4 to 6) keep
            // the former defaults as their ceiling, at their 0.5 A trip;
            // a lower setting is used as it is.
            CapAt(&selected.foc.current_limit_a, kSpeedCurrentLimitMaxA);
            CapAt(&selected.iq_limit_a, kSpeedIqLimitMaxA);
          }
        }
        requested_speed_mm_s = mode == kModeFoc ? command.speed_mm_s : 0U;
        if (mode == kModeFoc) {
          selected.target_rad_s = (float)requested_speed_mm_s / 14.0f;
          selected.trip_rad_s = 1.2f * selected.target_rad_s + 20.0f;
          selected.speed_decel_us = requested_brake_ms * 1000U;
          selected.speed_zero_hold_us = requested_brake_ms ? 1000000U : 0U;
        }
        if (inspection_mode) {
          selected.open_loop_inspection = open_loop_mode;
          selected.inspection_only = true;
          selected.calibration_only = false;
          selected.run_us = 62000000U;
          selected.timeout_us = 65000000U;
          selected.speed_ramp_us = 1000000U;
          const float trip_mm_s = 1.2f * (float)requested_speed_mm_s + 50.0f;
          selected.trip_rad_s =
              (trip_mm_s > 300.0f ? trip_mm_s : 300.0f) / 14.0f;
        }
        if (ground_mode) {
          selected.target_rad_s = command.speed_mm_s == 300U
                                      ? .3f / kGroundRadiusM
                                      : kGroundTargetRadS;
          selected.trip_rad_s = command.speed_mm_s == 300U
                                    ? .5f / kGroundRadiusM
                                    : kGroundTripRadS;
          selected.speed_ramp_us = 0;
          GroundMoveConfig config = kGroundMoveDefaultConfig;
          if (command.speed_mm_s == 300U) {
            config.max_speed_m_s = .3f;
            config.accel_m_s2 = config.decel_m_s2 = 1.0f;
          }
          for (uint8_t side = 0; side < 2; ++side) {
            config.encoder_sign[side] =
                (int8_t)(angle_cache[side].angle.encoder_sign *
                         kForwardSigns[side]);
          }
          if (!GroundMoveInit(&ground, &config)) {
            backend_fault = kBackendGround;
          }
        }
        if (TUNE_MODE) {
          selected.external_iq = true;
          selected.run_us = external_run.run_us;  // brake_ms * 1000.
          selected.speed_ramp_us = 0;
          // T:Line, T:Fwd and T:Yaw keep the 1.5 A trip and the former
          // range: current_limit above 1.4 A or iq_limit above 1.2 A is
          // refused at the start with the reason. The 745-count ADC guard in AdcSideIrq belongs to the
          // calibration and bench path only.
          selected.foc.trip_current_a = FOC_RUN_TUNE_TRIP_MAX_A;
        }
        if (PRODUCTION_MODE) {
          // A first or second run (section 4.5.2, S3): only FocRunInit checks
          // it. The target only satisfies |target| < trip; Iq is external.
          selected.external_iq = true;
          selected.run_us = external_run.run_us;
          selected.speed_ramp_us = 0;
          selected.speed_decel_us = 0;
          selected.speed_zero_hold_us = 0;
          if (external_run.kind == kFocRunKindSecond &&
              external_run.current_override_a != 0.0f) {
            selected.foc.current_limit_a = external_run.current_override_a;
            selected.iq_limit_a = external_run.current_override_a;
          }
          // No amplitude trip: the floor run does not look
          // at trip_current_a; its sum limit is foc_run's 0.30 A.
          selected.trip_rad_s = (float)external_run.trip_wheel_mm_s / 14.0f;
          selected.target_rad_s = selected.trip_rad_s / 1.2f;
        }
        calibration_pending = mode == kModeCalibration;
        if (calibration_pending) {
          calibration_nonce = command.nonce;
        }
        const uint8_t primary = observe_side;
        active = backend_fault == 0U;
        stage = 0;
        imu_stale_grace = false;
        warning_ack = warning_ack_cycles = 0;
        service_started = DWT->CYCCNT;
        started_us = clock_us;
        current_kind = mode == kModeFoc && run_mode
                           ? (external ? external_run.kind : kFocRunKindSpeed)
                           : kFocRunKindNone;
        supervisor_lease_until = DWT->CYCCNT + kSupervisorLeaseCycles;
        config_frame = verify_frame = 0;
        verify_retry = verify_fault = verify_only = false;
        for (uint8_t side = 0; side < 2; ++side) {
          if (requested_mask & (1U << side)) {
            observe_side = side;
            if (mode == kModeFoc) {
              // Only the target is signed. The absolute speed-trip envelope
              // was computed above from positive vehicle speed magnitude.
              selected.target_rad_s =
                  (float)kForwardSigns[side] *
                  (ground_mode ? ground.config.max_speed_m_s / kGroundRadiusM
                   : PRODUCTION_MODE
                       ? (float)external_run.trip_wheel_mm_s / 14.0f / 1.2f
                       : (float)requested_speed_mm_s / 14.0f);
              ++gMotorBoardRunTrace.sequence;
              gMotorBoardRunTrace.forward_sign = kForwardSigns[side];
              gMotorBoardRunTrace.deadline_source = 0;
              gMotorBoardRunTrace.deadline_side = UINT32_MAX;
              gMotorBoardRunTrace.deadline_age_cycles = 0;
              gMotorBoardRunTrace.deadline_work_cycles = 0;
              gMotorBoardRunTrace.deadline_gap_cycles = 0;
              gMotorBoardRunTrace.action = command.action;
              gMotorBoardRunTrace.brake_ms = requested_brake_ms;
              gMotorBoardRunTrace.ground_mode = ground_mode ? 1U : 0U;
              gMotorBoardRunTrace.ground_start_encoder_count =
                  ground_mode ? UINT32_MAX : 0U;
              gMotorBoardRunTrace.ground_goal_m = ground_mode ? .30f : 0.0f;
              gMotorBoardRunTrace.ground_end_position_m = 0;
              gMotorBoardRunTrace.ground_end_difference_m = 0;
              gMotorBoardRunTrace.ground_stop_reason = 0;
              ConfigureTraceWindow();
              gMotorBoardRunTrace.brake_start_us = UINT32_MAX;
              gMotorBoardRunTrace.output_off_us = UINT32_MAX;
              gMotorBoardRunTrace.output_off_encoder_count = 0;
              gMotorBoardRunTrace.post_observed_us = 0;
              gMotorBoardRunTrace.dropped_rows = 0;
              gMotorBoardRunTrace.encoder_sign =
                  open_loop_mode ? 0 : angle_cache[side].angle.encoder_sign;
              gMotorBoardRunTrace.counts_per_rev =
                  open_loop_mode ? 4096U
                                 : angle_cache[side].angle.counts_per_rev;
              gMotorBoardRunTrace.post_net_counts = 0;
              gMotorBoardRunTrace.post_reverse_counts = 0;
              gMotorBoardRunTrace.post_max_backtrack_counts = 0;
              gMotorBoardRunTrace.bus_min_v = bus_v;
              gMotorBoardRunTrace.bus_max_v = bus_v;
              gMotorBoardRunTrace.max_bus_age_us = 0;

              gMotorBoardRunTrace.nonce = command.nonce;
              gMotorBoardRunTrace.side = observe_side;
              gMotorBoardRunTrace.count = 0;
              gMotorBoardRunTrace.complete = false;
              gMotorBoardRunTrace.speed_mm_s = requested_speed_mm_s;
              gMotorBoardRunTrace.foc_frames =
                  gMotorBoardRunTrace.saturated_frames = 0;
              gMotorBoardRunTrace.calibration_generation =
                  open_loop_mode ? 0 : angle_cache[observe_side].generation;
              gMotorBoardRunTrace.speed_ref_rad_s = selected.target_rad_s;
              ctx_trace_started_us = 0;
              ctx_trace_next_elapsed = 0;
              __DMB();
              ++gMotorBoardRunTrace.sequence;
            }
            ctx_frames = ctx_max_interval_us = ctx_max_isr_cycles =
                ctx_update_generation = ctx_sample_update = 0;
            ctx_window_run = ctx_window_held = ctx_window_skip_cycles = 0;
            // A first or second run never passes the bench's checks: the
            // bench only returns to its idle state (section 4.5.1).
            const FocRunConfig run_config = RunConfigFrom(
                &selected, external ? external_run.kind : kFocRunKindSpeed);
            if (!MotorBenchInit(&ctx_bench,
                                PRODUCTION_MODE ? &kBenchConfig : &selected)) {
              if (run_mode && external) {
                // The reason the run path gives for the same values, e.g. a
                // T:Fwd current_limit above its 1.5 A trip.
                external_config_error = FocRunConfigCheck(&run_config);
              }
              Inhibit(kBackendConfig);
              break;
            }
            if (run_mode) {
              if (!FocRunInit(&ctx_run, &run_config)) {
                external_config_error = FocRunConfigCheck(&run_config);
                Inhibit(kBackendConfig);
                break;
              }
              current_iq_limit_a = run_config.iq_limit_a;
              current_two_phase = run_config.two_phase;
              FocTimelineRunCeiling(run_config.two_phase
                                        ? (uint32_t)kPwmRunTwoPhaseMaxCompare
                                        : (uint32_t)kPwmRunMaxCompare);
            }
          }
        }
        observe_side = primary;
      }
    } else if (command.action != 2U) {
      backend_fault = RUN_ACTION(command.action)
                          ? (sensors_ready ? kBackendBattery : sensor_fault)
                          : kBackendCommand;
    }
  }
  const bool running = active;
  FocTimelineMaskEnd();
  __set_PRIMASK(mask);
  // Driver ownership is sensor-task-only; cancel after the IRQ-safe inhibit.
  if (!running) {
    FinalizeCalibration();
    (void)DeviceBoardDriverRelease();
    driver_pending = false;
    Publish();
    return;
  }
  // Stages 1-3 drive no wheel and hold SPI3 for the driver IC, so
  // an IMU-age gap there is expected: no stop, and stage 3 enables output
  // only after a new IMU value (above). The stop came from uniform
  // check at every stage, not from a decision about setup.
  const bool setup_imu_gap =
      sensors == kMotorSensorsImuStale && stage >= 1U && stage <= 3U;
  // the window counts continuous stale time. A gyro receipt back
  // within the 5 ms rule closes it, and the next gap counts it again in full.
  // a first or second run that drives cuts only
  // after kImuGapBackstopUs without Ready; every other run keeps the 1.3 s
  // window. Both close on one Ready: counting broken-up gaps into a brake is
  // the control task's job alone (one place decides, -01).
  const bool floor_gap = FloorDriving();
  const bool waiting_course_imu =
      PRODUCTION_MODE && !external_inhibit_output && stage == 0U;
  if (waiting_course_imu) {
    if (!imu_stale_grace && sensors == kMotorSensorsImuStale) {
      ++start_imu_wait_count;
    } else if (imu_stale_grace && now_us >= imu_stale_since_us) {
      const uint64_t waited = now_us - imu_stale_since_us;
      if (waited > start_imu_wait_max_us) {
        start_imu_wait_max_us =
            waited > UINT32_MAX ? UINT32_MAX : (uint32_t)waited;
      }
      // Judge the existing deadline before a Ready observation clears it.
      if (sensors_ready && waited >= (uint64_t)kImuStaleGraceUs) {
        Inhibit(kBackendSensorStale);
        Publish();
        return;
      }
    }
  }
  if (sensors_ready) {
    imu_stale_grace = false;
  }
  if (!sensors_ready && !setup_imu_gap) {
    // Before course setup, wait with the bridges inhibited. During drive the
    // upper layer has the same window to recover or to brake on wheel speed.
    const bool eligible =
        sensors == kMotorSensorsImuStale &&
        (waiting_course_imu || (external_mode && stage == 4U));
    if (eligible && !imu_stale_grace) {
      imu_stale_grace = true;
      imu_stale_since_us = now_us;
    }
    const uint64_t window_us = floor_gap ? (uint64_t)kImuGapBackstopUs
                                         : (uint64_t)kImuStaleGraceUs;
    if (!eligible || now_us < imu_stale_since_us ||
        now_us - imu_stale_since_us >= window_us) {
      Inhibit(sensor_fault);
      Publish();
      return;
    }
  }
  // A floor run keeps driving outside 6.5 to 8.6 V once both wheels drive;
  // the start, the preparation, the offsets
  // and every other run still judge the range.
  const bool battery_unread = !battery_valid || !isfinite(battery_v);
  if (battery_unread || battery_v < kBenchConfig.foc.min_bus_v ||
      battery_v > kBenchConfig.foc.max_bus_v) {
    // judge FloorDriving and stop in one section. The FOC interrupt
    // may have stopped the run (a three-phase sum, say) since `running` above;
    // that stop keeps its own reason and no battery reason is added.
    const uint32_t battery_mask = __get_PRIMASK();
    __disable_irq();
    FocTimelineMaskBegin(25U);
    // a floor run that drives carries the last good reading
    // (bus_ok above) through an unread battery; with no good reading yet it
    // still stops.
    const bool stop = active && (!FloorDriving() || (battery_unread && !bus_ok));
    if (stop) {
      Inhibit(kBackendBattery);
    }
    const bool still = active;
    FocTimelineMaskEnd();
    __set_PRIMASK(battery_mask);
    if (!still) {
      Publish();
      return;
    }
  }
  if (stage == 0U) {
    // UI and SWD share this gate. Keep PWM inhibited (DRVOFF high, INL_EN
    // low) and the drivers untouched until the sole background sound owner
    // has actually applied a tone.
    if (DWT->CYCCNT - service_started >= 2000000U * 280U) {
      Inhibit(kBackendWarning);
    } else if (sensors_ready &&
               (mode == kModeCalibration ? acquisition_paused
                                         : !acquisition_paused) &&
               (!(requested_brake_ms || ground_mode || external_mode) ||
                (bus_valid && clock_us >= bus_received_us &&
                 clock_us - bus_received_us < 10000U)) &&
               warning_ack == command_consumed &&
               DWT->CYCCNT - warning_ack_cycles >= 300000U * 280U) {
      const uint32_t start_mask = __get_PRIMASK();
      __disable_irq();
      FocTimelineMaskBegin(18U);
      started_us = ClockUs();
      supervisor_lease_until = DWT->CYCCNT + kSupervisorLeaseCycles;
      service_started = DWT->CYCCNT;
      stage = 1;
      // A new run gets its own IMU-stale window and its own battery marks.
      imu_stale_grace = bus_invalid = false;
      if (mode == kModeCalibration) {
        angle_cache[observe_side].valid = false;
      }
      // another owner of the pin (LED test, diagnostics) may
      // have slept the ICs; then their registers are back at reset.
      if (!LL_GPIO_IsOutputPinSet(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin)) {
        driver_configured = false;
      }
      if (driver_configured && driver_layout == requested_mask) {
        // Awake and written for this layout: no wake and no writes. Stage 2
        // still reads every setup register back before PWM starts (an IC
        // reset while awake leaves them at their reset values); stage 3 then
        // reads the status of both ICs as after a fresh setup.
        stage = 2;
        config_frame = kFirstReadFrame;
        verify_only = true;
      } else {
        LL_GPIO_SetOutputPin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin);
      }
      FocTimelineMaskEnd();
      __set_PRIMASK(start_mask);
    }
    Publish();
    return;
  }
  if (stage != 4U && DWT->CYCCNT - service_started >= 30000U * 280U) {
    StopDeadline(kMotorBoardDeadlineServiceSetup, 0, 0,
                 DWT->CYCCNT - service_started);
    Publish();
    return;
  }
  if (stage == 1U && DWT->CYCCNT - service_started >= 2000U * 280U) {
    stage = 2;
    driver_configured = false;  // The writes below change the registers.
  }
  if (stage == 2U) {
    const DriverFrame* frame = &kSetupFrames[config_frame];
    uint16_t response = 0;
    const uint8_t data =
        (requested_mask == 3U && frame->address == kDrv8316Ctrl4) ? 0x10U
                                                                  : frame->data;
    const uint16_t command_word = frame->write
                                      ? Drv8316MakeWrite(frame->address, data)
                                      : Drv8316MakeRead(frame->address);
    if (Transfer(now_us, frame->other, command_word, &response)) {
      if (frame->exact && (uint8_t)response != data) {
        if (verify_only) {
          // The registers changed while awake: write the whole setup now,
          // in this start, and read it back again as on the first start.
          verify_only = false;
          driver_configured = false;
          config_frame = 0;
        } else {
          Inhibit(kBackendConfig);
        }
      } else if (++config_frame ==
                 sizeof(kSetupFrames) / sizeof(kSetupFrames[0])) {
        mask = __get_PRIMASK();
        __disable_irq();
        FocTimelineMaskBegin(19U);
        if (!active || stage != 2U) {
          // A stop from an interrupt during the setup frames: start nothing
          // and keep driver_configured as the stop left it. SPI3 is returned
          // by MotorBoardService for the stopped state.
          FocTimelineMaskEnd();
          __set_PRIMASK(mask);
          Publish();
          return;
        }
        stage = 3;
        // Every frame written and read back exact for this layout.
        driver_configured = true;
        driver_layout = requested_mask;
        if (!StartPwm()) {
          Inhibit(kBackendConfig);
        }
        verify_mark = DWT->CYCCNT;
        FocTimelineMaskEnd();
        __set_PRIMASK(mask);
        // The write sequence ends: SPI3 back to the IMU for the 1 ms settle;
        // the fault reads take it again (each hold stays near 4 ms).
        (void)DeviceBoardDriverRelease();
      }
    }
  } else if (stage == 3U && DWT->CYCCNT - verify_mark >= 1000U * 280U) {
    uint16_t response = 0;
    // Read all defined fault registers on BOTH sides; generic FAULT after
    // releasing external DRVOFF can be cleared once, with all phases low.
    const uint8_t other = (uint8_t)(verify_frame / 3U);
    const uint8_t address = (uint8_t)(verify_frame % 3U);
    if (verify_frame < 6U) {
      if (Transfer(now_us, other, Drv8316MakeRead(address), &response)) {
        const uint8_t ic = (uint8_t)(response >> 8), data = (uint8_t)response;
        if (!(ic & kDrv8316NoPowerOnReset) || (ic & kDrv8316SpiFault) ||
            (address == 0U &&
             (data & ~(kDrv8316NoPowerOnReset | kDrv8316Fault)) != 0U) ||
            (address == 1U && data != 0U) ||
            (address == 2U && (data & kDrv8316Status2FaultMask) != 0U)) {
          Inhibit(kBackendDriver);
        } else {
          verify_fault =
              verify_fault || ((other == 0U || requested_mask == 3U) &&
                               (ic & kDrv8316Fault) != 0U);
          ++verify_frame;
        }
      }
    } else if (verify_fault) {
      if (verify_retry) {
        Inhibit(kBackendDriver);
      } else if (Transfer(now_us, (uint8_t)(verify_frame - 6U),
                          Drv8316MakeWrite(kDrv8316Ctrl2, 0x65), &response)) {
        if (!((uint8_t)(response >> 8) & kDrv8316NoPowerOnReset)) {
          // The same NPOR rule as the reads above: a reset just before this
          // CLR_FLT would otherwise be cleared unseen by it.
          Inhibit(kBackendDriver);
        } else if (++verify_frame == 8U) {
          verify_retry = true;
          verify_fault = false;
          verify_frame = 0;
          verify_mark = DWT->CYCCNT;
        }
      }
    } else if (!FaultHigh()) {
      Inhibit(kBackendDriver);
    } else if (!DeviceBoardDriverRelease() || !sensors_ready) {
      // Output waits for the restarted IMU stream's first new sample and a
      // fresh IMU age, within the 30 ms setup deadline above.
    } else {
      mask = __get_PRIMASK();
      __disable_irq();
      FocTimelineMaskBegin(20U);
      if (!active || stage != 3U) {
        // A stop from an interrupt after the checks above: leave it stopped.
        FocTimelineMaskEnd();
        __set_PRIMASK(mask);
        Publish();
        return;
      }
      // Discard all preauthorization ADC data, then begin with actual all-low
      // PWM samples. DWT clock is shared only under this IRQ exclusion.
      const uint64_t now = ClockUs();
      // Fresh-current initialization occurs in Hi-Z, then all-low is released
      // last for actual offset observations. The other bridge stays DRV_OFF.
      LL_GPIO_ResetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
      const uint8_t primary = observe_side;
      bool began = true;
      for (uint8_t side = 0; side < 2; ++side) {
        if (requested_mask & (1U << side)) {
          observe_side = side;
          const AngleCache* saved = &angle_cache[side];
          const bool okay =
              run_mode ? FocRunStart(&ctx_run, &saved->angle,
                                     saved->generation,
                                     (uint16_t)(side == 0U ? TIM3->CNT
                                                           : TIM4->CNT))
              : open_loop_mode ? MotorBenchStartOpenLoop(&ctx_bench, now)
                               : MotorBenchStart(&ctx_bench, now);
          if (!okay) {
            began = false;
            break;
          }
          ctx_last_cycles = DWT->CYCCNT;
          ctx_frames = 0;
          ctx_window_run = ctx_window_skip_cycles = 0;
          ctx_sample_update = ctx_update_generation;
        }
      }
      observe_side = primary;
      if (!began) {
        Inhibit(kBackendConfig);
      } else {
        for (uint8_t side = 0; side < 2; ++side) {
          if (requested_mask & (1U << side)) {
            LL_ADC_ClearFlag_JEOS(kMotorBridges[side].adc);
            kMotorBridges[side].adc->IER |= ADC_IER_JEOSIE;
            if (run_mode) {
              current_side_seq[side] = current_seq; // it started.
            }
          }
        }
        stage = 4;
        if (!external_inhibit_output) {
          LL_GPIO_SetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
        }
      }
      FocTimelineMaskEnd();
      __set_PRIMASK(mask);
    }
  }
  Publish();
}
void MotorBoardService(uint64_t now_us, uint8_t sensors, float battery_v,
                       bool battery_valid, bool acquisition_paused,
                       uint32_t battery_age_us) {
  ServiceBody(now_us, sensors, battery_v, battery_valid, acquisition_paused,
              battery_age_us);
  // SPI3 is the driver IC's only inside an active setup stage 2 or
  // 3. Every other exit (done, stop, cancel, fault, deadline, UART gate,
  // stage 4) returns it here; a failed stream restart retries next pass.
  if (!active || (stage != 2U && stage != 3U)) {
    (void)DeviceBoardDriverRelease();
  }
}
