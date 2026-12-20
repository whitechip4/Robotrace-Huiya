#ifndef HUIYA_CORE_INC_SPEED_SOURCE_H_
#define HUIYA_CORE_INC_SPEED_SOURCE_H_

#include <stdbool.h>
#include <stdint.h>

#include "speed_estimate.h"

typedef enum { kSpeedSourceRaw, kSpeedSourceFused } SpeedSourceMode;
typedef enum {
  kSpeedSourceNone,
  kSpeedSourceEncoder,
  kSpeedSourceEstimate
} SpeedSourceSelected;
typedef enum {
  kSpeedSourceRawSelected,
  kSpeedSourceFusionSelected,
  kSpeedSourceAccelGrace,
  kSpeedSourceEncoderUnavailable,
  kSpeedSourceEstimateUnavailable,
  kSpeedSourceEstimateInvalid,
  kSpeedSourceEstimateStale,
  kSpeedSourceAccelExpired,
  kSpeedSourceWheelDisagreement,
  kSpeedSourceImuBrake
} SpeedSourceReason;

typedef struct {
  SpeedSourceMode mode;
  uint32_t max_age_us;
  uint32_t accel_grace_us;
  uint32_t max_step_us;
  float max_speed_m_s;
  bool use_encoder_distance;
} SpeedSourceConfig;

typedef struct {
  uint32_t timestamp_us;
  uint32_t encoder_timestamp_us;
  uint32_t accel_timestamp_us;
  uint32_t estimate_timestamp_us;
  float encoder_m_s;
  double encoder_distance_m;  // Cumulative count; NaN if unavailable.
  bool encoder_valid;
  bool accel_valid;      // Compensated acceleration pipeline's validity.
  bool imu_wheel_brake;  // Existing caller brake, held through Off.
  SpeedEstimateOutput estimate;
} SpeedSourceInput;

typedef struct {
  float speed_m_s;
  double distance_m;
  double distance_delta_m;
  float inertial_reference_m_s;
  SpeedSourceSelected source;
  SpeedSourceReason reason;
  SpeedSourceReason fallback_reason;
  SpeedEstimateQuality quality;
  bool valid;
  bool estimate_numeric_valid;
  bool fallback_latched;
  bool inertial_reference_valid;
} SpeedSourceOutput;

typedef struct {
  SpeedSourceConfig config;
  double distance_m;
  float previous_speed_m_s;
  double last_encoder_distance_m;
  double encoder_offset_m;
  uint32_t timestamp_us;
  uint32_t last_accel_us;
  uint32_t disagreement_since_us;
  SpeedSourceReason fallback_reason;
  bool has_accel;
  bool disagreeing;
  bool has_encoder_distance;
  bool encoder_offset_valid;
  bool previous_valid;
  bool fallback_latched;
  bool initialized;
  bool last_encoder_count_finite;  // Finite at the last fused period.
} SpeedSource;

// Raw baseline by default. Age/grace are caller policy evaluation values,
// separate from and never changing the SpeedEstimate noise/gating defaults.
SpeedSourceConfig SpeedSourceDefaultConfig(void);
// Explicit run/reset boundary, independently known initial speed and distance.
// Do not initialize in pre-calibration loops and expect auto-recovery later.
bool SpeedSourceInit(SpeedSource* state, const SpeedSourceConfig* config,
                     uint32_t timestamp_us, float initial_speed_m_s,
                     double initial_distance_m);
// Allocation-free 1 ms caller policy. No truth, motor commands, automatic stop,
// estimator reset, or wheel-based confirmation of inertial recovery.
// Numeric estimator validity and available quality are distinct. Unavailable,
// stale/nonfinite estimates or acceleration gaps beyond grace latch degraded
// wheel-only fallback until explicit Init. A short accel gap can retain an
// available estimate; its inertial reference is invalid during that gap.
// Latest encoder values may be held only while age-valid. When wheel-only and
// encoder is stale/future/nonfinite, output is unavailable, distance is held,
// and integration restarts with the next available sample (no gap invented).
// Fused->wheel fallback keeps the integrated distance origin and uses wheel
// counts when configured, including counts across a late control period.
// Otherwise it integrates selected speed. The estimate's absolute distance is
// never selected. Wheel-only is never an independent body
// reference for a slip limiter. Inertial reference validity means freshness and
// numerical/quality checks only, not proof of physical slip or absolute truth.
// All timestamps share wrapping uint32 microseconds. Bad step/config/arithmetic
// returns false, clears output and leaves state unchanged. true with !valid
// requires original caller sensor-loss/safety handling; it is not a stop
// request.
bool SpeedSourceStep(SpeedSource* state, const SpeedSourceInput* input,
                     SpeedSourceOutput* output);

#endif  // HUIYA_CORE_INC_SPEED_SOURCE_H_
