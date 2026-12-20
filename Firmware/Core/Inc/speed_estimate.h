#ifndef HUIYA_CORE_INC_SPEED_ESTIMATE_H_
#define HUIYA_CORE_INC_SPEED_ESTIMATE_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum { kSpeedEstimateKalman, kSpeedEstimateFixed } SpeedEstimateMode;
typedef enum {
  kSpeedEstimateUnavailable,
  kSpeedEstimateDegraded,
  kSpeedEstimateGood
} SpeedEstimateQuality;
typedef enum {
  kSpeedEstimateNoSlip,
  kSpeedEstimateSuspect,
  kSpeedEstimateSlip
} SpeedEstimateSlip;

enum { kSpeedEstimateAccelHoldUs = 10000 };

typedef struct {
  SpeedEstimateMode mode;
  float accel_variance;      // Per-sample acceleration noise, (m/s^2)^2.
  float bias_walk_variance;  // Bias random-walk density, (m/s^2)^2/s.
  float encoder_variance;    // (m/s)^2, strictly positive.
  float initial_speed_variance;
  float initial_bias_variance;
  float missing_accel_variance;  // Added velocity variance per second.
  float gate_sigma;              // Enter normalized residual threshold.
  float release_sigma;           // Lower recovery threshold.
  float gate_m_s;                // Absolute noise floor for enter threshold.
  float release_m_s;             // Absolute floor for recovery threshold.
  float fixed_speed_gain;        // Fixed-mode correction per accepted sample.
  float fixed_bias_gain;         // Fixed-mode bias correction, 1/s.
  float consistency_gain;        // Slow inertial-reference correction, <=0.1.
  float max_speed_m_s;
  float max_accel_m_s2;
  float max_bias_m_s2;
  uint32_t max_step_us;
  uint32_t max_age_us;
  uint32_t max_skew_us;
  uint16_t slip_samples;
  uint16_t recovery_samples;
} SpeedEstimateConfig;

typedef struct {
  uint32_t timestamp_us;
  uint32_t accel_timestamp_us;
  uint32_t encoder_timestamp_us;
  float accel_m_s2;
  float encoder_m_s;
  bool accel_valid;
  bool encoder_valid;
} SpeedEstimateInput;

typedef struct {
  float speed_m_s;
  float accel_bias_m_s2;
  double distance_m;  // Signed trapezoidal integral of published speed.
  float speed_variance;
  float residual_m_s;
  float residual_variance;
  float consistency_residual_m_s;  // Encoder minus independent inertial
                                   // reference.
  float inertial_speed_m_s;
  SpeedEstimateQuality quality;
  SpeedEstimateSlip slip;
  bool accel_used;
  bool encoder_used;
  bool bias_updated;
  bool inertial_fallback;  // Rejected encoder: restored independent prediction.
  bool valid;
} SpeedEstimateOutput;

typedef struct {
  SpeedEstimateConfig config;
  double distance_m;
  float speed_m_s;
  float accel_bias_m_s2;
  float inertial_speed_m_s;  // Not corrected by untrusted encoder observations.
  float p00, p01, p11;       // Symmetric covariance of [speed, accel bias].
  float last_accel_m_s2;
  uint32_t timestamp_us;
  uint32_t accel_timestamp_us;
  uint32_t encoder_timestamp_us;
  uint16_t bad_samples;
  uint16_t good_samples;
  SpeedEstimateSlip slip;
  bool has_accel;
  bool has_encoder;
  bool initialized;
} SpeedEstimate;

// Evaluation defaults, requiring physical tuning before enabling on hardware.
SpeedEstimateConfig SpeedEstimateDefaultConfig(void);
// Call at each run start with an independently known speed and drive inhibited.
// No gyro/yaw input: startup gyro calibration remains owned by the caller.
bool SpeedEstimateInit(SpeedEstimate* state, const SpeedEstimateConfig* config,
                       uint32_t timestamp_us, float initial_speed_m_s);
// One bounded, allocation-free update, intended for the 1 ms task. Acceleration
// must already be body-forward, gravity/lever-arm compensated, and represent
// the preceding interval. This module does not infer gravity from moving IMU
// data. Clocks share a uint32 microsecond domain; wrap is supported, intervals
// <2^31. Stale/future/repeated/nonfinite samples are ignored. Between
// measurements the last accepted acceleration can predict for at most
// kSpeedEstimateAccelHoldUs; a held sample never updates the bias.
// Misaligned encoder is ignored. Suspected slip rejects encoder immediately;
// recovery requires consecutive fresh observations below a lower gate. Neither
// missing samples nor speed alone clear slip. This detects inconsistency, not
// proven physical wheel slip. Screening uses an independent inertial reference,
// not the potentially encoder-contaminated KF mean/covariance. This reference
// accepts slow encoder correction only with valid acceleration and residual
// below the lower gate. Bias learning also requires that lower consistency.
// Rejection restores the inertial prediction and adds its squared difference to
// velocity variance. Recovery requires healthy acceleration; a held wheel speed
// or timeout cannot alone establish agreement. Long missing acceleration versus
// actual body acceleration is not distinguishable from wheel inconsistency.
// false clears output and leaves state unchanged
// (bad time/config/arithmetic). true with unavailable/degraded quality still
// requires caller quality handling. A gap >max_step_us requires explicit
// reinitialization; gaps are not integrated.
bool SpeedEstimateStep(SpeedEstimate* state, const SpeedEstimateInput* input,
                       SpeedEstimateOutput* output);

#endif  // HUIYA_CORE_INC_SPEED_ESTIMATE_H_
