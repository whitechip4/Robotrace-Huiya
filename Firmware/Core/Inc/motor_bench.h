#ifndef HUIYA_CORE_INC_MOTOR_BENCH_H_
#define HUIYA_CORE_INC_MOTOR_BENCH_H_
#include "current_offset.h"
#include "foc.h"
#include "motor_angle_cal.h"
#include "motor_sample.h"

// One independent instance per wheels-lifted motor, for the sequences that
// do not close the current loop: the phase calibration (current offsets, the
// d-axis alignment, then the Hall-assisted angle collection) and the open-loop
// voltage inspection. The closed-loop run is foc_run.c. The adapter owns the common stop of all active motors, the
// DRV initialization, the coherent PWM-window ADC acquisition and an
// independent hardware stop timer.
typedef enum {
  kMotorBenchIdle,
  kMotorBenchOffsets,
  kMotorBenchAlign,
  kMotorBenchForward,  // Angle collection (calibration_only).
  kMotorBenchReverse,  // Unused since the pole sweep was removed; kept for the
  kMotorBenchZero,     // numbering of the status.
  kMotorBenchRun,      // Open-loop inspection only.
  kMotorBenchDone,
  kMotorBenchFault
} MotorBenchPhase;
typedef enum {
  kMotorBenchOk,
  kMotorBenchInputFault,
  kMotorBenchTimingFault,
  kMotorBenchDriverFault,
  kMotorBenchCurrentFault,
  kMotorBenchCalibrationFault,
  kMotorBenchSpeedFault,
  kMotorBenchFocFault
} MotorBenchFault;
// The motor configuration of the board: the current-loop gains and limits
// (foc), the measurement and the run profile. The closed-loop run reads the
// same structure through the adapter's conversion to FocRunConfig; the bench
// uses the calibration and inspection fields.
typedef struct {
  FocConfig foc;
  uint32_t angle_hold_us,
      angle_collect_us;  // Zero retains160/50ms host fixtures.
  bool
      inspection_only;  // Explicit saved-angle low-speed shaft inspection only.
  bool open_loop_inspection;  // Explicit voltage rotation, no angle/FOC claim.
  bool calibration_only;      // Phase calibration (Hall angle collection).
  // The check of the tuning run's external Iq configuration: Run takes Iq from
  // the input and bypasses only the wheel-speed PI. Clamp, speed trip,
  // current/bus/driver checks and the finite run window stay; run_us may reach
  // 9 s. Every Run sample must supply Iq. The first and second runs' external
  // Iq never passes here; FocRunInit alone checks it (F3, section 4.5.1).
  bool external_iq;
  // External Iq runs only: q voltage known ahead of the current PI, as
  // ff_resistance_ohm * Iq + ff_bemf_v_s_per_rad * shaft speed. Zero disables.
  float ff_resistance_ohm, ff_bemf_v_s_per_rad;
  // The run path only: two-phase mode from the RAM-only
  // setting pwm.two_phase, taken at the start. MotorBench ignores it.
  bool run_two_phase;
  uint32_t counts_per_rev;    // Verified physical quadrature resolution.
  float amps_per_code[3];     // Verified signed DRV gain, never guessed.
  uint16_t offset_min, offset_max, offset_spread;
  uint16_t offset_samples;
  uint32_t align_us, sweep_us, run_us, timeout_us;
  uint32_t
      speed_ramp_us;  // Explicit run: ramp up/down within the finite window.
  uint32_t speed_decel_us;  // Zero uses speed_ramp_us (legacy symmetric ramp).
  uint32_t speed_zero_hold_us;  // Zero retains the legacy immediate final OFF.
  float align_v;  // d-axis voltage; current and bus checked throughout.
  float
      target_rad_s;  // Signed motor-axis speed; calibration signs are separate.
  float trip_rad_s, speed_kp, speed_ki,
      iq_limit_a;  // Trip is a positive magnitude.
  uint16_t min_pole_pairs, max_pole_pairs;
  float pole_tolerance;    // Fractional error, <=0.1.
  uint16_t settle_counts;  // Maximum encoder motion in final align quarter.
} MotorBenchConfig;
typedef struct {
  MotorSampleInput raw;
  float bus_v;
  bool bus_valid, driver_ready, driver_fault;
  bool permit;  // Explicit live bench authorization; false stops immediately.
} MotorBenchInput;
typedef struct {
  MotorAngleCalProgress angle;
  MotorBenchPhase phase;
  MotorBenchFault fault;
  bool enabled;
  float duty[3];
  float speed_rad_s, speed_ref_rad_s;  // Open-loop inspection only.
  MotorSampleConfig calibration;
} MotorBenchOutput;
typedef struct {
  MotorBenchConfig config;
  MotorBenchOutput output;
  MotorAngleCal angle_cal;
  CurrentOffset offsets;
  uint64_t started_us, entered_us, last_us, speed_us, sampled_us;
  uint32_t generation, offset_count;
  uint16_t previous_count;
  int32_t travel, speed_count, settle_travel, settle_min, settle_max;
  float settle_current[3];
  float open_loop_angle_rad;
  uint64_t open_loop_last_us;
  bool initialized, have_sample;
} MotorBench;
bool MotorBenchInit(MotorBench* state, const MotorBenchConfig* config);
// Start only with adapter confirmed inhibited. No automatic restart.
bool MotorBenchStart(MotorBench* state, uint64_t now_us);
bool MotorBenchStartOpenLoop(MotorBench* state, uint64_t now_us);
void MotorBenchStop(MotorBench* state);
// Call for every actual complete ADC sample. No HAL, SPI, RTOS or waits.
// Offsets phase requests enabled=true, duty=0 (all low side conducting).
// Every terminal/failure path returns enabled=false; adapter MUST inhibit.
bool MotorBenchStep(MotorBench* state, const MotorBenchInput* input,
                    uint64_t now_us, MotorBenchOutput* output);
const MotorAngleCalReport* MotorBenchCalibration(const MotorBench* state);
// Task context only; adapter must already have inhibited output.
bool MotorBenchAnalyzeCalibration(MotorBench* state);
#endif
