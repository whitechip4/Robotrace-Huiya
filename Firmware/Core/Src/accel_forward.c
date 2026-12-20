#include "accel_forward.h"

#include <math.h>
#include <stddef.h>

static const float kUsToSeconds = 1.0e-6f;

static bool InRange(float value, float low, float high) {
  return isfinite(value) && value >= low && value <= high;
}

static bool VectorFinite(const float v[3]) {
  return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static float NormSquared(const float v[3]) {
  return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

static void Cross(const float a[3], const float b[3], float result[3]) {
  result[0] = a[1] * b[2] - a[2] * b[1];
  result[1] = a[2] * b[0] - a[0] * b[2];
  result[2] = a[0] * b[1] - a[1] * b[0];
}

static bool ConfigValid(const AccelForwardConfig* c) {
  if (c == NULL) {
    return false;
  }
  for (unsigned i = 0; i < 3U; ++i) {
    if (!InRange(c->lever_arm_m[i], -1, 1)) {
      return false;
    }
  }
  return InRange(c->gravity_m_s2, 9, 11) &&
         InRange(c->calibration_tolerance_m_s2, .001f, 1) &&
         InRange(c->max_accel_m_s2, 11, 1000) &&
         InRange(c->max_gyro_rad_s, .1f, 1000) &&
         InRange(c->max_rotation_rad, .0001f, .1f) &&
         InRange(c->max_jerk_m_s3, 1, 1.0e6f) &&
         InRange(c->max_angular_accel_rad_s2, 1, 1.0e6f) &&
         c->max_step_us > 0U && c->max_step_us <= 20000U &&
         c->max_age_us <= 20000U && c->max_skew_us <= c->max_age_us;
}

AccelForwardConfig AccelForwardDefaultConfig(void) {
  const AccelForwardConfig config = {.lever_arm_m = {0, 0, 0},
                                     .gravity_m_s2 = 9.80665f,
                                     .calibration_tolerance_m_s2 = .5f,
                                     .max_accel_m_s2 = 60,
                                     .max_gyro_rad_s = 50,
                                     .max_rotation_rad = .05f,
                                     .max_jerk_m_s3 = 1000,
                                     .max_angular_accel_rad_s2 = 5000,
                                     .max_step_us = 10000U,
                                     .max_age_us = 3000U,
                                     .max_skew_us = 1000U};
  return config;
}

bool AccelForwardCalibrate(AccelForward* state,
                           const AccelForwardConfig* config,
                           uint32_t timestamp_us, const float gravity_m_s2[3]) {
  if (state == NULL || !ConfigValid(config) || gravity_m_s2 == NULL ||
      !VectorFinite(gravity_m_s2)) {
    return false;
  }
  const float norm = sqrtf(NormSquared(gravity_m_s2));
  if (!InRange(norm, config->gravity_m_s2 - config->calibration_tolerance_m_s2,
               config->gravity_m_s2 + config->calibration_tolerance_m_s2)) {
    return false;
  }
  AccelForward initial = {.config = *config,
                          .timestamp_us = timestamp_us,
                          .gravity_valid = true,
                          .initialized = true};
  const float scale = config->gravity_m_s2 / norm;
  for (unsigned i = 0; i < 3U; ++i) {
    initial.gravity_m_s2[i] = gravity_m_s2[i] * scale;
  }
  *state = initial;
  return true;
}

static bool Fresh(uint32_t now, uint32_t sample, uint32_t previous,
                  bool has_previous, uint32_t max_age) {
  const uint32_t advance = sample - previous;
  return now - sample <= max_age &&
         (!has_previous || (advance > 0U && advance < UINT32_C(0x80000000)));
}

static bool Aligned(uint32_t a, uint32_t b, uint32_t max_skew) {
  return a - b <= max_skew || b - a <= max_skew;
}

static bool PropagateGravity(AccelForward* state, const float omega[3],
                             float dt) {
  float first[3], second[3];
  Cross(omega, state->gravity_m_s2, first);
  Cross(omega, first, second);
  for (unsigned i = 0; i < 3U; ++i) {
    state->gravity_m_s2[i] += -dt * first[i] + .5f * dt * dt * second[i];
  }
  const float norm_squared = NormSquared(state->gravity_m_s2);
  if (!InRange(norm_squared, 1, 1000)) {
    return false;
  }
  const float scale = state->config.gravity_m_s2 / sqrtf(norm_squared);
  for (unsigned i = 0; i < 3U; ++i) {
    state->gravity_m_s2[i] *= scale;
  }
  return true;
}

bool AccelForwardStep(AccelForward* state, const AccelForwardInput* input,
                      AccelForwardOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (AccelForwardOutput){0};
  if (state == NULL || input == NULL || !state->initialized) {
    return false;
  }
  const AccelForwardConfig* c = &state->config;
  const uint32_t elapsed_us = input->timestamp_us - state->timestamp_us;
  if (elapsed_us == 0U || elapsed_us > c->max_step_us) {
    return false;
  }
  const float dt = (float)elapsed_us * kUsToSeconds;
  AccelForward next = *state;
  const bool gyro_sample_valid =
      input->gyro_valid && VectorFinite(input->gyro_rad_s) &&
      NormSquared(input->gyro_rad_s) <= c->max_gyro_rad_s * c->max_gyro_rad_s;
  const bool gyro_fresh =
      gyro_sample_valid &&
      Fresh(input->timestamp_us, input->gyro_timestamp_us,
            state->gyro_timestamp_us, state->has_gyro, c->max_age_us);
  const bool gyro_held =
      gyro_sample_valid && state->has_gyro &&
      input->timestamp_us - input->gyro_timestamp_us <= c->max_age_us &&
      input->gyro_timestamp_us == state->gyro_timestamp_us &&
      input->gyro_rad_s[0] == state->previous_gyro_rad_s[0] &&
      input->gyro_rad_s[1] == state->previous_gyro_rad_s[1] &&
      input->gyro_rad_s[2] == state->previous_gyro_rad_s[2];
  const bool gyro_missing_held =
      !input->gyro_valid && state->has_gyro &&
      input->timestamp_us - state->gyro_timestamp_us <= c->max_age_us;
  const bool gyro = gyro_fresh || gyro_held || gyro_missing_held;
  const float* omega =
      gyro_missing_held ? state->previous_gyro_rad_s : input->gyro_rad_s;
  const bool accel =
      input->accel_valid && VectorFinite(input->accel_m_s2) &&
      Fresh(input->timestamp_us, input->accel_timestamp_us,
            state->accel_timestamp_us, state->has_accel, c->max_age_us);
  bool valid = false;
  AccelForwardDiagnostic diagnostic = kAccelForwardGood;
  if (!state->gravity_valid) {
    diagnostic = kAccelForwardNeedsCalibration;
  } else if (!gyro) {
    diagnostic = kAccelForwardMissingGyro;
    next.gravity_valid = false;
  } else if (NormSquared(omega) * dt * dt >
             c->max_rotation_rad * c->max_rotation_rad) {
    diagnostic = kAccelForwardMotionRejected;
    next.gravity_valid = false;
  } else {
    if (!PropagateGravity(&next, omega, dt)) {
      return false;
    }
    if (gyro_held || gyro_missing_held) {
      // Keep attitude continuous across a short acquisition delay, but avoid
      // pretending the held rate supplies new angular-acceleration evidence.
      diagnostic = kAccelForwardHeldGyro;
    } else if (!accel) {
      diagnostic = kAccelForwardMissingAccel;
    } else if (!Aligned(input->accel_timestamp_us, input->gyro_timestamp_us,
                        c->max_skew_us)) {
      diagnostic = kAccelForwardMisaligned;
    } else {
      float alpha[3] = {0};
      float accel_change[3] = {0};
      bool has_lever = false;
      for (unsigned i = 0; i < 3U; ++i) {
        has_lever = has_lever || c->lever_arm_m[i] != 0;
        if (state->has_gyro) {
          const uint32_t gyro_dt_us =
              input->gyro_timestamp_us - state->gyro_timestamp_us;
          const float gyro_dt = (float)gyro_dt_us * kUsToSeconds;
          alpha[i] =
              (input->gyro_rad_s[i] - state->previous_gyro_rad_s[i]) / gyro_dt;
        }
        if (state->has_accel) {
          const uint32_t accel_dt_us =
              input->accel_timestamp_us - state->accel_timestamp_us;
          const float accel_dt = (float)accel_dt_us * kUsToSeconds;
          accel_change[i] =
              (input->accel_m_s2[i] - state->previous_accel_m_s2[i]) / accel_dt;
        }
      }
      if (NormSquared(input->accel_m_s2) >
              c->max_accel_m_s2 * c->max_accel_m_s2 ||
          NormSquared(accel_change) > c->max_jerk_m_s3 * c->max_jerk_m_s3 ||
          NormSquared(alpha) >
              c->max_angular_accel_rad_s2 * c->max_angular_accel_rad_s2 ||
          (has_lever && !state->has_gyro)) {
        diagnostic = kAccelForwardMotionRejected;
      } else {
        float tangential[3], omega_cross_r[3], centripetal[3];
        Cross(alpha, c->lever_arm_m, tangential);
        Cross(input->gyro_rad_s, c->lever_arm_m, omega_cross_r);
        Cross(input->gyro_rad_s, omega_cross_r, centripetal);
        for (unsigned i = 0; i < 3U; ++i) {
          output->corrected_m_s2[i] = input->accel_m_s2[i] -
                                      next.gravity_m_s2[i] - tangential[i] -
                                      centripetal[i];
        }
        if (!VectorFinite(output->corrected_m_s2)) {
          *output = (AccelForwardOutput){0};
          return false;
        }
        output->forward_m_s2 = output->corrected_m_s2[0];
        valid = true;
      }
    }
  }
  if (gyro_fresh) {
    for (unsigned i = 0; i < 3U; ++i) {
      next.previous_gyro_rad_s[i] = input->gyro_rad_s[i];
    }
    next.gyro_timestamp_us = input->gyro_timestamp_us;
    next.has_gyro = true;
  }
  if (accel) {
    for (unsigned i = 0; i < 3U; ++i) {
      next.previous_accel_m_s2[i] = input->accel_m_s2[i];
    }
    next.accel_timestamp_us = input->accel_timestamp_us;
    next.has_accel = true;
  }
  next.timestamp_us = input->timestamp_us;
  for (unsigned i = 0; i < 3U; ++i) {
    output->gravity_m_s2[i] = next.gravity_m_s2[i];
  }
  output->valid = valid;
  output->diagnostic = diagnostic;
  *state = next;
  return true;
}
