#ifndef HUIYA_CORE_INC_GYRO_CAL_H_
#define HUIYA_CORE_INC_GYRO_CAL_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kGyroCalIdle,
  kGyroCalSettling,
  kGyroCalCollecting,
  kGyroCalReady,
  kGyroCalFailed
} GyroCalState;

typedef enum {
  kGyroCalNoFault,
  kGyroCalBadConfig,
  kGyroCalClockFault,
  kGyroCalTimeout
} GyroCalFault;

// Why collecting started over, counted per calibration for diagnosis.
typedef enum {
  kGyroCalCauseInput = 0,  // No input, or a capture time out of order or old.
  kGyroCalCauseInvalid,    // The IMU view is not valid.
  kGyroCalCauseMoving,     // Drive enabled or a wheel turning.
  kGyroCalCauseRate,       // Gyro above the stationary limit.
  kGyroCalCauseAccel,      // Acceleration norm away from gravity.
  kGyroCalCauseSequence,   // Generation and capture time disagree.
  kGyroCalCauseGap,        // Samples further apart than allowed.
  kGyroCalCauseQuality,    // Collected data too noisy or biased.
  kGyroCalCauseCount
} GyroCalCause;

typedef struct {
  uint64_t settle_us, collect_us, timeout_us, max_gap_us;
  uint32_t min_samples;
  // Time constant of the averaged acceleration norm that the tolerance applies to;
  // 0 checks every sample. At most settle_us. Single samples of floor vibration or
  // sensor noise then cannot restart the window; a sustained push or a carry can.
  uint32_t accel_average_us;
  // Short rotations: the collect window is cut into gyro_block_us blocks, and the
  // means of the blocks may differ by at most max_block_range_rad_s per axis (0 =
  // that axis unchecked; gyro_block_us 0 = off). A brief real rotation that the
  // averaged acceleration lets through would otherwise end up in the bias.
  uint32_t gyro_block_us;
  float max_block_range_rad_s[3];
  float max_wheel_speed_m_s, gravity_m_s2, accel_tolerance_m_s2;
  float max_rate_rad_s, max_stddev_rad_s, max_bias_rad_s;
} GyroCalConfig;

// Initial tuning values, not a guarantee of hardware calibration accuracy.
extern const GyroCalConfig kGyroCalDefaultConfig;

typedef struct {
  float gyro_rad_s[3], accel_m_s2[3];
  float left_speed_m_s, right_speed_m_s;
  uint64_t captured_us;
  uint32_t generation;
  bool valid, drive_disabled;
} GyroCalInput;

// Single owner. No drivers, RTOS calls, heap, delays or Flash writes.
typedef struct {
  GyroCalConfig config;
  GyroCalState state;
  GyroCalFault fault;
  uint64_t started_us, last_now_us, last_sample_us;
  uint64_t quiet_since_us, collect_since_us;
  uint32_t last_generation, samples, restarts;
  uint32_t causes[kGyroCalCauseCount];
  float mean_rad_s[3], m2[3], bias_rad_s[3];
  float accel_mean_m_s2[3];  // Sensor frame; usable when calibration is Ready.
  // Averaged acceleration norm. Kept across window restarts, reset by GyroCalStart;
  // checked once it has averaged for accel_average_us.
  uint64_t accel_since_us, accel_at_us;
  float accel_norm_m_s2;
  // The current gyro block and the extremes of the finished block means.
  uint64_t block_since_us;
  uint32_t block_samples;
  float block_sum[3], block_min[3], block_max[3];
  bool configured, have_sample, quiet, accel_started, have_block;
} GyroCal;

bool GyroCalInit(GyroCal* cal, const GyroCalConfig* config);
// Every new run discards the previous zero; caller keeps motor output disabled.
bool GyroCalStart(GyroCal* cal, uint64_t now_us);
// Call periodically even without a new sample so the deadline is enforced.
// Motion, invalid data, gaps or excessive variance restart the quiet window.
// A repeated latest sample never increases the count or calibration duration.
GyroCalState GyroCalStep(GyroCal* cal, const GyroCalInput* input,
                         uint64_t now_us);
// Returns false and zero output until ready, or for non-finite raw data.
// Units/axes must match the calibration input. Subtract exactly once.
bool GyroCalCorrect(const GyroCal* cal, const float raw_rad_s[3],
                    float corrected_rad_s[3]);

#endif  // HUIYA_CORE_INC_GYRO_CAL_H_
