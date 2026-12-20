#ifndef HUIYA_CORE_INC_ACCEL_FORWARD_H_
#define HUIYA_CORE_INC_ACCEL_FORWARD_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  float lever_arm_m[3];  // Body origin -> IMU, body coordinates.
  float gravity_m_s2;
  float calibration_tolerance_m_s2;
  float max_accel_m_s2;
  float max_gyro_rad_s;
  float max_rotation_rad;  // Per step; bounded small-angle propagation.
  float max_jerk_m_s3;
  float max_angular_accel_rad_s2;
  uint32_t max_step_us;
  uint32_t max_age_us;
  uint32_t max_skew_us;
} AccelForwardConfig;

typedef struct {
  uint32_t timestamp_us;
  uint32_t accel_timestamp_us;
  uint32_t gyro_timestamp_us;
  float accel_m_s2[3];  // Body axes; stationary value equals gravity vector.
  float gyro_rad_s[3];  // Startup calibrated body angular velocity.
  bool accel_valid;
  bool gyro_valid;
} AccelForwardInput;

typedef enum {
  kAccelForwardGood,
  kAccelForwardMissingAccel,
  kAccelForwardMissingGyro,
  kAccelForwardMisaligned,
  kAccelForwardMotionRejected,
  kAccelForwardNeedsCalibration,
  kAccelForwardHeldGyro
} AccelForwardDiagnostic;

typedef struct {
  float forward_m_s2;
  float corrected_m_s2[3];
  float gravity_m_s2[3];
  AccelForwardDiagnostic diagnostic;
  bool valid;
} AccelForwardOutput;

typedef struct {
  AccelForwardConfig config;
  float gravity_m_s2[3];
  float previous_gyro_rad_s[3];
  float previous_accel_m_s2[3];
  uint32_t timestamp_us;
  uint32_t accel_timestamp_us;
  uint32_t gyro_timestamp_us;
  bool has_accel;
  bool has_gyro;
  bool gravity_valid;
  bool initialized;
} AccelForward;

AccelForwardConfig AccelForwardDefaultConfig(void);
// Explicit pre-run calibration only. Caller must independently verify stillness
// and average acceleration in body axes. Norm checks cannot establish
// stillness. Body forward is +X. Accel sign must yield +gravity at rest in body
// coordinates. Calibration resets history; gravity direction is never corrected
// with moving acceleration. Gyro startup bias remains owned and held by the
// caller.
bool AccelForwardCalibrate(AccelForward* state,
                           const AccelForwardConfig* config,
                           uint32_t timestamp_us, const float gravity_m_s2[3]);
// Inputs share a uint32 us clock (<2^31 us intervals, wraps supported), already
// transformed into body axes. Gyro represents the preceding interval; accel is
// aligned to its endpoint. Gravity uses normalized 2nd-order gyro propagation.
// Lever-arm correction removes alpha x r + omega x (omega x r).
// High jerk/rate rejects acceleration but never tilts gravity toward it.
// An identical repeated gyro sample or a missing sample with a previous rate
// no older than max_age_us may propagate gravity at the held rate. Such steps
// report HeldGyro with valid=false and cannot feed acceleration/bias learning.
// The next fresh sample can resume output without recalibration. A changed
// value at a repeated timestamp is rejected. Duplicate gyro samples never
// advance gyro/alpha sample history.
// Missing gyro beyond that age or excessive interval rotation invalidates
// gravity until recalibration. First lever-arm sample lacks alpha history and
// cannot yield valid acceleration. false clears output, leaves state unchanged
// (bad time/uninitialized/arithmetic). After a time gap >max_step_us, explicit
// recalibration is required.
bool AccelForwardStep(AccelForward* state, const AccelForwardInput* input,
                      AccelForwardOutput* output);

#endif  // HUIYA_CORE_INC_ACCEL_FORWARD_H_
