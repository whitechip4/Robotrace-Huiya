#ifndef HUIYA_CORE_INC_SLIP_LIMIT_H_
#define HUIYA_CORE_INC_SLIP_LIMIT_H_

#include <stdbool.h>
#include <stdint.h>

enum { kSlipLeft = 0, kSlipRight = 1, kSlipWheels = 2 };
typedef enum {
  kSlipReasonDisabled = 1u << 0,
  kSlipReasonTraction = 1u << 1,
  kSlipReasonBraking = 1u << 2,
  kSlipReasonSuspect = 1u << 3,
  kSlipReasonActive = 1u << 4,
  kSlipReasonUnavailable = 1u << 5,
  kSlipReasonHold = 1u << 6,
  kSlipReasonFallback = 1u << 7,
  kSlipReasonLimited = 1u << 8,
  kSlipReasonTime = 1u << 9,
  kSlipReasonNumeric = 1u << 10,
  kSlipReasonRepeated = 1u << 11
} SlipLimitReason;

typedef struct {
  bool enabled;  // Explicit bypass; change only while stopped in the adapter.
  float track_m;
  float enter_m_s, exit_m_s;  // enter > exit >= 0; no slip-ratio division.
  float direction_min_m_s;    // Classification only; detection works at zero.
  float max_torque_nm, min_cap_nm;
  float attack_nm_s, recovery_nm_s;
  // Explicit degraded policy, not an inferred friction limit. After a bounded
  // hold, slew toward this cap using the same attack/recovery rates. Choosing
  // max_torque_nm deliberately restores ordinary control without slip evidence.
  // A lower fallback trades available acceleration/braking for conservatism.
  float fallback_cap_nm;
  uint32_t confirm_us, clear_us, dropout_hold_us;
  uint32_t max_age_us, max_skew_us, max_step_us;
} SlipLimitConfig;

typedef struct {
  uint32_t now_us, body_us, gyro_us, wheel_us[kSlipWheels];
  float body_vx_m_s, gyro_rad_s;
  float wheel_m_s[kSlipWheels];     // R*omega, positive rolling forward.
  float requested_nm[kSlipWheels];  // Positive drives forward.
  bool body_valid, gyro_valid, wheel_valid[kSlipWheels];
  // Caller certifies a fresh, short-horizon prediction independent of the
  // wheel samples being checked, with acceptable IMU bias/tilt/uncertainty.
  // A wheel-following fused velocity is NOT independent evidence.
  bool independent_prediction;
} SlipLimitInput;

typedef struct {
  float cap_nm;
  uint32_t suspect_us, clear_us, missing_us, events;
  uint32_t body_us, wheel_us;
  bool active, have_observation;
} SlipLimitWheelState;
typedef struct {
  SlipLimitWheelState wheel[kSlipWheels];
  uint32_t last_us;
  bool initialized, have_time;
} SlipLimitState;

typedef struct {
  float requested_nm, limited_nm, cap_nm;
  float predicted_m_s, residual_m_s, directed_error_m_s;
  uint32_t reason, events;
  bool evidence_valid, observation_used, limited;
} SlipLimitWheelOutput;
typedef struct {
  SlipLimitWheelOutput wheel[kSlipWheels];
} SlipLimitOutput;

// Deterministic fixed memory, no HAL/allocation/Fault. No friction estimate or
// optimal-slip claim. Caps never increase |request| or reverse its sign. Return
// limited_nm to the upstream PI anti-windup in consistent torque units.
// min_cap_nm > 0 prevents the policy itself demanding a zero cap, but does not
// guarantee braking force, contact or stopping distance.
//
// All periods are microseconds < 2^31. Call with modulo-uint32 monotonic time,
// at intervals <= max_step_us. First call has zero elapsed time. Duplicate or
// backward time / excessive gaps reset confirmation and hold the cap for that
// call (no catch-up slew). Next valid interval resumes the documented dropout
// policy. Sensor ages and pairwise alignment are checked per wheel. Bad quality
// resets confirmation, holds for dropout_hold_us of accepted scheduler time,
// then slews toward fallback_cap_nm; stale slip cannot latch indefinitely.
// Repeated fresh body/wheel samples hold the cap and dwell timers. Only a new
// pair contributes observation time (the smaller timestamp increment). Reversed
// source timestamps invalidate evidence. Gyro may repeat within max_age/skew.
// A cap persists across request sign changes: this can reduce counter-torque or
// braking until clear dwell and recovery; the caller must assess stopping
// distance. Reinitialize only while stopped after changing configuration.
//
// Invalid config/state or nonfinite requests returns false, zeros *output and
// leaves state unchanged; caller must reject, never interpret as measured stop.
// Invalid sensor numbers use the explicit unavailable policy, independently
// per wheel. Explicit disabled mode passes finite requests unchanged and resets
// caps; this deliberate bypass differs from missing evidence.
bool SlipLimitInit(const SlipLimitConfig* config, SlipLimitState* state);
bool SlipLimitStep(const SlipLimitConfig* config, SlipLimitState* state,
                   const SlipLimitInput* input, SlipLimitOutput* output);

#endif  // HUIYA_CORE_INC_SLIP_LIMIT_H_
