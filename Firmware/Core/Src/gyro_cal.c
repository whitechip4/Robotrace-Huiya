#include "gyro_cal.h"

#include <math.h>
#include <stddef.h>

const GyroCalConfig kGyroCalDefaultConfig = {.settle_us = 200000,
                                             .collect_us = 1000000,
                                             .timeout_us = 5000000,
                                             .max_gap_us = 2000,
                                             .min_samples = 1000,
                                             .accel_average_us = 50000,
                                             // Yaw only: floor and building sway
                                             // tilt the robot (x, y) but hardly
                                             // turn it, and yaw is what a run uses.
                                             .gyro_block_us = 10000,
                                             .max_block_range_rad_s = {0, 0, .02f},
                                             .max_wheel_speed_m_s = .005f,
                                             .gravity_m_s2 = 9.80665f,
                                             .accel_tolerance_m_s2 = .3f,
                                             .max_rate_rad_s = .2f,
                                             .max_stddev_rad_s = .02f,
                                             .max_bias_rad_s = .1f};

static bool Positive(float value) { return isfinite(value) && value > 0; }

bool GyroCalInit(GyroCal* cal, const GyroCalConfig* config) {
  if (cal == NULL) {
    return false;
  }
  *cal = (GyroCal){.state = kGyroCalFailed, .fault = kGyroCalBadConfig};
  if (config == NULL || config->collect_us == 0 || config->min_samples < 2 ||
      config->max_gap_us == 0 || config->settle_us >= config->timeout_us ||
      config->collect_us >= config->timeout_us - config->settle_us ||
      config->accel_average_us > config->settle_us ||
      config->gyro_block_us >= config->collect_us ||
      !(config->max_block_range_rad_s[0] >= 0) ||
      !(config->max_block_range_rad_s[1] >= 0) ||
      !(config->max_block_range_rad_s[2] >= 0) ||
      !isfinite(config->max_block_range_rad_s[0]) ||
      !isfinite(config->max_block_range_rad_s[1]) ||
      !isfinite(config->max_block_range_rad_s[2]) ||
      !Positive(config->max_wheel_speed_m_s) ||
      !Positive(config->gravity_m_s2) ||
      !Positive(config->accel_tolerance_m_s2) ||
      config->accel_tolerance_m_s2 >= config->gravity_m_s2 ||
      !Positive(config->max_rate_rad_s) ||
      !Positive(config->max_stddev_rad_s) ||
      !Positive(config->max_bias_rad_s) ||
      config->max_bias_rad_s > config->max_rate_rad_s) {
    return false;
  }
  *cal = (GyroCal){.config = *config, .configured = true};
  return true;
}

bool GyroCalStart(GyroCal* cal, uint64_t now_us) {
  if (cal == NULL || !cal->configured) {
    return false;
  }
  const GyroCalConfig config = cal->config;
  *cal = (GyroCal){.config = config,
                   .configured = true,
                   .state = kGyroCalSettling,
                   .started_us = now_us,
                   .last_now_us = now_us};
  return true;
}

static void Restart(GyroCal* cal, GyroCalCause cause) {
  ++cal->causes[cause];
  if (cal->quiet) {
    ++cal->restarts;
  }
  cal->quiet = false;
  cal->samples = 0;
  cal->state = kGyroCalSettling;
  for (int axis = 0; axis < 3; ++axis) {
    cal->mean_rad_s[axis] = cal->m2[axis] = 0;
    cal->accel_mean_m_s2[axis] = 0;
  }
  cal->block_samples = 0;
  cal->have_block = false;
}

// Adds a collected sample to the current block. When the block spans gyro_block_us,
// folds its mean into the extremes; false when they differ by more than allowed.
static bool BlocksSteady(GyroCal* cal, const GyroCalInput* input) {
  const GyroCalConfig* cfg = &cal->config;
  if (cfg->gyro_block_us == 0) {
    return true;
  }
  if (cal->block_samples == 0) {
    cal->block_since_us = input->captured_us;
    cal->block_sum[0] = cal->block_sum[1] = cal->block_sum[2] = 0;
  }
  ++cal->block_samples;
  for (int axis = 0; axis < 3; ++axis) {
    cal->block_sum[axis] += input->gyro_rad_s[axis];
  }
  if (input->captured_us - cal->block_since_us < cfg->gyro_block_us) {
    return true;
  }
  bool steady = true;
  for (int axis = 0; axis < 3; ++axis) {
    const float mean = cal->block_sum[axis] / (float)cal->block_samples;
    if (!cal->have_block || mean < cal->block_min[axis]) {
      cal->block_min[axis] = mean;
    }
    if (!cal->have_block || mean > cal->block_max[axis]) {
      cal->block_max[axis] = mean;
    }
    if (cfg->max_block_range_rad_s[axis] > 0 &&
        cal->block_max[axis] - cal->block_min[axis] >
            cfg->max_block_range_rad_s[axis]) {
      steady = false;
    }
  }
  cal->have_block = true;
  cal->block_samples = 0;
  return steady;
}

// Returns kGyroCalCauseCount when stationary. *norm receives the acceleration norm;
// with averaging on, its tolerance is checked later on the averaged value.
static GyroCalCause NotStationary(const GyroCal* cal, const GyroCalInput* input,
                                  float* norm) {
  const GyroCalConfig* cfg = &cal->config;
  if (!input->valid) {
    return kGyroCalCauseInvalid;
  }
  if (!input->drive_disabled || !isfinite(input->left_speed_m_s) ||
      !isfinite(input->right_speed_m_s) ||
      fabsf(input->left_speed_m_s) > cfg->max_wheel_speed_m_s ||
      fabsf(input->right_speed_m_s) > cfg->max_wheel_speed_m_s) {
    return kGyroCalCauseMoving;
  }
  float norm_squared = 0;
  for (int axis = 0; axis < 3; ++axis) {
    if (!isfinite(input->gyro_rad_s[axis]) ||
        fabsf(input->gyro_rad_s[axis]) > cfg->max_rate_rad_s) {
      return kGyroCalCauseRate;
    }
    if (!isfinite(input->accel_m_s2[axis])) {
      return kGyroCalCauseAccel;
    }
    norm_squared += input->accel_m_s2[axis] * input->accel_m_s2[axis];
  }
  if (!isfinite(norm_squared)) {
    return kGyroCalCauseAccel;
  }
  *norm = sqrtf(norm_squared);
  return cfg->accel_average_us > 0 ||
                 fabsf(*norm - cfg->gravity_m_s2) <= cfg->accel_tolerance_m_s2
             ? kGyroCalCauseCount
             : kGyroCalCauseAccel;
}

// First-order average of the norm over accel_average_us, one update per new sample.
// True while the average is within the tolerance or still warming up.
static bool AccelAverageQuiet(GyroCal* cal, float norm, uint64_t captured_us) {
  const GyroCalConfig* cfg = &cal->config;
  if (!cal->accel_started) {
    cal->accel_started = true;
    cal->accel_since_us = captured_us;
    cal->accel_norm_m_s2 = norm;
  } else {
    // A plain running mean until accel_average_us has passed, so the first sample
    // does not dominate; then a first-order average with that time constant.
    const float dt = (float)(captured_us - cal->accel_at_us);
    // Weight dt / (dt + elapsed): 1/2, 1/3, ... for evenly spaced samples.
    const uint64_t elapsed = captured_us - cal->accel_since_us;
    const float span = (float)(elapsed < cfg->accel_average_us
                                   ? elapsed
                                   : (uint64_t)cfg->accel_average_us);
    cal->accel_norm_m_s2 += dt / (dt + span) * (norm - cal->accel_norm_m_s2);
  }
  cal->accel_at_us = captured_us;
  return captured_us - cal->accel_since_us < cfg->accel_average_us ||
         fabsf(cal->accel_norm_m_s2 - cfg->gravity_m_s2) <=
             cfg->accel_tolerance_m_s2;
}

GyroCalState GyroCalStep(GyroCal* cal, const GyroCalInput* input,
                         uint64_t now_us) {
  if (cal == NULL) {
    return kGyroCalFailed;
  }
  if (cal->state == kGyroCalIdle || cal->state == kGyroCalReady ||
      cal->state == kGyroCalFailed) {
    return cal->state;
  }
  if (now_us < cal->last_now_us) {
    cal->state = kGyroCalFailed;
    cal->fault = kGyroCalClockFault;
    return cal->state;
  }
  cal->last_now_us = now_us;
  if (now_us - cal->started_us >= cal->config.timeout_us) {
    cal->state = kGyroCalFailed;
    cal->fault = kGyroCalTimeout;
    return cal->state;
  }
  if (input == NULL) {
    Restart(cal, kGyroCalCauseInput);
    return cal->state;
  }
  float norm = 0;
  const GyroCalCause cause = NotStationary(cal, input, &norm);
  if (cause != kGyroCalCauseCount) {
    Restart(cal, cause);
    return cal->state;
  }
  if (input->captured_us > now_us || input->captured_us < cal->started_us ||
      now_us - input->captured_us > cal->config.max_gap_us) {
    Restart(cal, kGyroCalCauseInput);
    return cal->state;
  }
  if (cal->have_sample) {
    if (input->generation == cal->last_generation &&
        input->captured_us == cal->last_sample_us) {
      return cal->state;
    }
    if (input->generation == cal->last_generation ||
        input->captured_us <= cal->last_sample_us) {
      Restart(cal, kGyroCalCauseSequence);
      return cal->state;
    }
    if (input->captured_us - cal->last_sample_us > cal->config.max_gap_us) {
      Restart(cal, kGyroCalCauseGap);
    }
  }
  cal->have_sample = true;
  cal->last_sample_us = input->captured_us;
  cal->last_generation = input->generation;
  if (cal->config.accel_average_us > 0 &&
      !AccelAverageQuiet(cal, norm, input->captured_us)) {
    Restart(cal, kGyroCalCauseAccel);
    return cal->state;
  }
  if (!cal->quiet) {
    cal->quiet = true;
    cal->quiet_since_us = input->captured_us;
  }
  if (input->captured_us - cal->quiet_since_us < cal->config.settle_us) {
    return cal->state;
  }
  cal->state = kGyroCalCollecting;
  if (cal->samples == 0) {
    cal->collect_since_us = input->captured_us;
  }
  ++cal->samples;
  for (int axis = 0; axis < 3; ++axis) {
    const float delta = input->gyro_rad_s[axis] - cal->mean_rad_s[axis];
    cal->mean_rad_s[axis] += delta / (float)cal->samples;
    cal->m2[axis] += delta * (input->gyro_rad_s[axis] - cal->mean_rad_s[axis]);
    cal->accel_mean_m_s2[axis] +=
        (input->accel_m_s2[axis] - cal->accel_mean_m_s2[axis]) /
        (float)cal->samples;
  }
  if (!BlocksSteady(cal, input)) {
    Restart(cal, kGyroCalCauseQuality);
    return cal->state;
  }
  // A partial last block is never left unchecked: collecting runs on until the
  // current block closes, at most gyro_block_us longer.
  if (cal->samples < cal->config.min_samples ||
      input->captured_us - cal->collect_since_us < cal->config.collect_us ||
      (cal->config.gyro_block_us > 0 && cal->block_samples != 0)) {
    return cal->state;
  }
  for (int axis = 0; axis < 3; ++axis) {
    const float variance = cal->m2[axis] / (float)(cal->samples - 1);
    if (variance >
            cal->config.max_stddev_rad_s * cal->config.max_stddev_rad_s ||
        fabsf(cal->mean_rad_s[axis]) > cal->config.max_bias_rad_s) {
      Restart(cal, kGyroCalCauseQuality);
      return cal->state;
    }
  }
  for (int axis = 0; axis < 3; ++axis) {
    cal->bias_rad_s[axis] = cal->mean_rad_s[axis];
  }
  cal->state = kGyroCalReady;
  return cal->state;
}

bool GyroCalCorrect(const GyroCal* cal, const float raw_rad_s[3],
                    float corrected_rad_s[3]) {
  if (corrected_rad_s == NULL) {
    return false;
  }
  const bool valid = cal != NULL && cal->state == kGyroCalReady &&
                     raw_rad_s != NULL && isfinite(raw_rad_s[0]) &&
                     isfinite(raw_rad_s[1]) && isfinite(raw_rad_s[2]);
  for (int axis = 0; axis < 3; ++axis) {
    corrected_rad_s[axis] = valid ? raw_rad_s[axis] - cal->bias_rad_s[axis] : 0;
  }
  return valid;
}
