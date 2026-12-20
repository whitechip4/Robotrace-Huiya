#ifndef HUIYA_CORE_INC_FOC_RUN_H_
#define HUIYA_CORE_INC_FOC_RUN_H_

// The closed-loop run of one wheel: the current
// offsets, then the run with the current loop at every sample and the speed
// estimate, the speed profile and the speed PI (or an external Iq) once per
// millisecond. One check layer on trusted inputs: the adapter has already
// checked the sample timing, the driver, the PWM window and the battery, and
// the supervisor judges the run time. No I/O, HAL, RTOS, 64-bit time or
// memset; time is the DWT cycle count between samples.

#include <stdbool.h>
#include <stdint.h>

#include "current_offset.h"
#include "foc_core.h"
#include "motor_sample.h"

typedef enum {
  kFocRunIdle,
  kFocRunOffsets,
  kFocRunRun,
  kFocRunDone,
  kFocRunFault
} FocRunPhase;

// Numbered like MotorBenchFault, so that the motor board's status keeps one
// code space for the bench and the run.
typedef enum {
  kFocRunOk = 0,
  kFocRunInputFault = 1,        // Battery, external command.
  kFocRunCurrentFault = 4,      // Phase current, sum, offsets.
  kFocRunCalibrationFault = 5,  // Encoder jump, motion during the offsets.
  kFocRunSpeedFault = 6,
  kFocRunFocFault = 7  // dq overcurrent or a non-finite intermediate.
} FocRunFault;

// The kind of a run.
// Zero and every other value are refused, so a zeroed configuration never runs.
typedef enum {
  kFocRunKindNone = 0,
  kFocRunKindSpeed = 1,   // The speed PI runs (actions 4, 5, 6 and 9).
  kFocRunKindTune = 2,    // External Iq, the tuning image only.
  kFocRunKindFirst = 3,   // External Iq, the first run of the normal image.
  kFocRunKindSecond = 4,  // External Iq, the second run of the normal image.
} FocRunKind;

// Why FocRunConfigCheck refused, the first check that failed in this order.
typedef enum {
  kFocRunConfigOk = 0,
  kFocRunConfigNull,
  kFocRunConfigRunAbsolute,  // run_us above 180 s, whatever the kind.
  kFocRunConfigKind,         // Unknown kind, or external_iq does not match.
  kFocRunConfigRunKind,      // run_us below 0.1 s or above the kind's cap.
  kFocRunConfigTrip,         // trip_current_a above the kind's ceiling.
  kFocRunConfigIq,     // A floor run's iq_limit_a above 1.8 A, or a tune run's
                       // limits above 1.4 A / Iq 1.2 A.
  kFocRunConfigValue,  // Any other unusable value.
} FocRunConfigError;

// Every kind ends by 180 s.
enum {
  kFocRunAbsoluteUs = 180000000,
  kFocRunMinimumUs = 100000,
  kFocRunSpeedCapUs = 62000000,
  kFocRunTuneCapUs = 9000000,
  kFocRunFirstCapUs = 157000000,   // T_run 150 s + B (<= 6.6 s) + 0.1 s.
  kFocRunSecondCapUs = 157000000,  // T_run 150 s + B (<= 6.6 s) + 0.1 s.
};
// Trip ceilings of the runs that keep the amplitude trip (the speed kind and
// the lifted tuning runs T:Fwd and T:Yaw).
#define FOC_RUN_SPEED_TRIP_MAX_A 0.6f
#define FOC_RUN_TUNE_TRIP_MAX_A 1.5f
#define FOC_RUN_ANY_TRIP_MAX_A 1.5f
// the tune kind (T:Line, T:Fwd, T:Yaw) takes the settings only within
// the former registry range, current_limit 1.4 A and iq_limit 1.2 A. Above it
// the start is refused with the reason (kFocRunConfigIq), not capped: a tuning
// run runs with the value set or not at all.
#define FOC_RUN_TUNE_CURRENT_MAX_A 1.4f
#define FOC_RUN_TUNE_IQ_MAX_A 1.2f
// a floor run (the first and second kinds only;
// T:Line keeps the tuning trip) has no amplitude trip (no phase or dq magnitude
// check) and takes Iq up to FOC_RUN_FLOOR_IQ_MAX_A, the candidate the floor
// steps reach (1.0, 1.2, 1.5, 1.8 A). What is left without the amplitude trip:
// the driver's own overcurrent latch (10 A or more), nFAULT, the three-phase
// sum check below and the stop when the robot does not advance. Without them a
// short or overload under 10 A would heat the windings and the wiring with
// nothing cutting it.
#define FOC_RUN_FLOOR_IQ_MAX_A 1.8f
// The first and second runs' three-phase sum limit: today's 0.25 x 1.2 A, now
// its own constant (a broken measurement, not an amplitude). Its value is to
// be decided from the floor distribution.
// The other kinds keep 0.25 x trip_current_a, as before.
#define FOC_RUN_PRODUCTION_SUM_A 0.30f
// The former production trip, kept as a record threshold only: the samples
// whose phase current exceeds it are counted (FocRunStats), nothing stops.
#define FOC_RUN_RECORD_PHASE_A 1.2f

// All values are caller supplied; FocRunInit refuses unusable ones.
typedef struct {
  FocRunKind kind;
  // Current loop.
  float kp_v_per_a, ki_v_per_as, current_limit_a, trip_current_a;
  float min_bus_v, max_bus_v;  // The adapter's bus_ok uses the same range.
  float min_duty, max_duty;
  // Measurement.
  float amps_per_code[3];   // Signed gain, includes the sensor polarity.
  uint32_t counts_per_rev;  // Quadrature counts; a power of two, 64..65536.
  uint16_t offset_min, offset_max, offset_spread, offset_samples;
  uint16_t settle_counts;     // Most encoder motion allowed during the offsets.
  uint32_t cycles_per_us;     // DWT cycles per microsecond, 1..1000.
  uint32_t pwm_period_ticks;  // compare = duty * ticks (7000 on the robot).
  // Run profile. run_us ends the run; the ramps shape the speed reference.
  uint32_t run_us, speed_ramp_us, speed_decel_us, speed_zero_hold_us;
  float target_rad_s;  // Signed motor-axis speed.
  float trip_rad_s, speed_kp, speed_ki, iq_limit_a;
  // External Iq runs (the tune, first and second kinds; the kind decides):
  // the speed PI is bypassed and a known q
  // voltage, ff_resistance_ohm * Iq + ff_bemf_v_s_per_rad * speed, is added
  // ahead of the current PI. Zero disables the feedforward.
  bool external_iq;
  float ff_resistance_ohm, ff_bemf_v_s_per_rad;
  // Two-phase mode: the adapter may mark one phase of a
  // run sample as not measured (FocRunInput.computed_phase). False (the
  // default) ignores the mark and keeps three measured phases.
  bool two_phase;
} FocRunConfig;

typedef struct {
  uint16_t adc[3];
  uint16_t encoder_count;
  uint32_t gap_cycles;  // Since the previous sample; the adapter bounds it.
  float bus_v, inverse_bus;  // As the adapter computed them when received.
  // Valid, finite and fresh; inside the range too, except once both wheels of
  // a first or second run are in the run phase.
  bool bus_ok;
  bool external_target_valid;
  float external_target_rad_s;   // Ground run: the adapter's reference.
  bool terminal_stop_requested;  // Ground run: zero-current latch near rest.
  bool external_iq_valid;
  float external_iq_a;  // Signed motor-axis Iq; config.external_iq runs only.
  // Two-phase mode only: 0 when all three phases were measured, else 1 + the
  // phase above the window (PwmRunMeasured). Its current is computed as
  // minus the sum of the other two, and the three-phase sum is not checked.
  uint8_t computed_phase;
} FocRunInput;

// records of the run phase, every sample, reset by
// FocRunInit. Record only: nothing here limits or stops the run.
typedef struct {
  float iq_abs_max_a;            // Largest measured |Iq|.
  float phase_abs_max_a;         // Largest phase |I|.
  float sum_abs_max_a;           // Largest |ia + ib + ic|.
  uint32_t over_record_samples;  // A phase above FOC_RUN_RECORD_PHASE_A.
  // The external Iq above iq_limit_a (clamped): all samples, the longest run.
  uint32_t clamp_samples, clamp_run, clamp_run_max;
  uint32_t saturated_samples;  // Voltage or current limit active.
  // run samples carried instead of stopping
  // on a single bad read. A count step that is a half turn or above 256
  // (the last step stands in), a three-phase sum above its check (the last
  // compares stand), and millisecond speeds above trip_rad_s (the last speed
  // and command stand). Each stops only when it repeats
  // FOC_RUN_COUNT_JUMP_STOP, FOC_RUN_SUM_STOP or FOC_RUN_SPEED_STOP times in
  // a row, as one bad read always did before.
  uint32_t count_jumps_held, sums_held, speeds_held;
  // Two-phase mode: run samples with each phase computed, and the
  // longest run of computed samples in a row. Record only.
  uint32_t computed_samples[3], computed_run, computed_run_max;
} FocRunStats;

#define FOC_RUN_COUNT_JUMP_STOP 3U  // Conversions in a row.
#define FOC_RUN_SUM_STOP 3U         // Conversions in a row.
#define FOC_RUN_SPEED_STOP 3U       // Millisecond speeds in a row (~3 ms).
// Conversions in a row that left the compares as they were, a held sum here
// and a dropped window in the adapter alike: the
// third stops with its own reason. A conversion that updates them resets it.
#define FOC_RUN_STALE_STOP 3U

typedef struct {
  FocRunPhase phase;
  FocRunFault fault;
  bool enabled;    // False MUST make the adapter inhibit the drive.
  bool saturated;  // Voltage or current limit active this sample.
  bool terminal_latched;
  bool external_iq_clamped;  // This sample's external Iq exceeded iq_limit_a.
  uint32_t compare[3];       // PWM compare ticks; 0 while the offsets run.
  float phase_a[3];
  float id_a, iq_a, vd_v, vq_v, id_ref_a, iq_ref_a;
  float speed_rad_s, speed_ref_rad_s;
  uint32_t elapsed_us;  // Since the run began, updated once per millisecond.
  uint32_t frames;      // Run samples.
  FocRunStats stats;
  uint32_t calibration_generation;
  MotorSampleConfig calibration;  // The angle calibration with the offsets.
} FocRunOutput;

typedef struct {
  FocRunConfig config;
  FocRunOutput output;
  FocCoreConfig core;
  FocCoreState pi;
  CurrentOffset offsets;
  uint32_t theta;            // Electrical angle, one turn is 2^32.
  uint32_t theta_per_count;  // Signed advance per count, two's complement.
  uint16_t previous_count;
  int32_t travel;  // Encoder motion during the offsets.
  // the last accepted run count step, the counts carried
  // in its place since previous_count (the last accepted count), and the runs
  // in a row of bad count steps, three-phase sums and millisecond speeds.
  int32_t last_delta, carried_counts;
  uint32_t count_jump_run, sum_run, speed_run;
  uint32_t stale_run;  // Conversions in a row without a compare update.
  int32_t speed_count;
  uint32_t speed_cycles, elapsed_remainder_cycles, ms_cycles;
  float cycles_to_seconds, tau_over_cpr, encoder_sign;
  float speed_integral, iq_ref;
  // The external command of the latest sample, for the millisecond block.
  bool external_target_valid, terminal_stop_requested;
  float external_target_rad_s;
  bool terminal_latched, initialized;
} FocRun;

// The kind's cap on run_us (0 for an unknown kind), never above 180 s.
uint32_t FocRunKindCapUs(FocRunKind kind);
// The whole configuration check of FocRunInit, with its reason.
FocRunConfigError FocRunConfigCheck(const FocRunConfig* config);
bool FocRunInit(FocRun* state, const FocRunConfig* config);
// Begins the offsets with the passed angle calibration of this boot and side;
// the adapter proves the provenance and supplies the generation. The drive
// must be inhibited. The initial angle comes from the calibration reference
// count and the current encoder count, as MotorBenchStartFoc computed it.
bool FocRunStart(FocRun* state, const MotorSampleConfig* angle,
                 uint32_t calibration_generation, uint16_t encoder_count);
// One sample. The result is in state->output; false means a fault, and the
// terminal phases return true with enabled false.
bool FocRunStep(FocRun* state, const FocRunInput* input);
void FocRunStop(FocRun* state);
// One more run conversion that leaves the compares in force:
// false on the FOC_RUN_STALE_STOP-th in a row, where the caller stops.
static inline bool FocRunCompareKept(FocRun* state) {
  return ++state->stale_run < FOC_RUN_STALE_STOP;
}

#endif  // HUIYA_CORE_INC_FOC_RUN_H_
