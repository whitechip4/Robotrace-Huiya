#include "speed_estimate.h"

#include <math.h>
#include <stddef.h>

static const float kMinVariance = 1.0e-12f;
static const float kMaxVariance = 1.0e6f;
static const float kUsToSeconds = 1.0e-6f;

static bool InRange(float value, float low, float high) {
  return isfinite(value) && value >= low && value <= high;
}

static bool ConfigValid(const SpeedEstimateConfig* c) {
  return c != NULL &&
         (c->mode == kSpeedEstimateKalman || c->mode == kSpeedEstimateFixed) &&
         InRange(c->accel_variance, 0, 10000) &&
         InRange(c->bias_walk_variance, 0, 100) &&
         InRange(c->encoder_variance, kMinVariance, 100) &&
         InRange(c->initial_speed_variance, kMinVariance, 100) &&
         InRange(c->initial_bias_variance, kMinVariance, 100) &&
         InRange(c->missing_accel_variance, 0, 10000) &&
         InRange(c->gate_sigma, 1, 20) &&
         InRange(c->release_sigma, .1f, c->gate_sigma) &&
         c->release_sigma < c->gate_sigma && InRange(c->gate_m_s, .001f, 10) &&
         InRange(c->release_m_s, .001f, c->gate_m_s) &&
         c->release_m_s < c->gate_m_s &&
         InRange(c->fixed_speed_gain, .0001f, 1) &&
         InRange(c->fixed_bias_gain, 0, 10) &&
         InRange(c->consistency_gain, .0001f, .1f) &&
         InRange(c->max_speed_m_s, .1f, 100) &&
         InRange(c->max_accel_m_s2, .1f, 1000) &&
         InRange(c->max_bias_m_s2, .001f, 100) && c->max_step_us > 0U &&
         c->max_step_us <= 100000U && c->max_age_us <= 100000U &&
         c->max_skew_us <= c->max_age_us && c->slip_samples > 0U &&
         c->recovery_samples > 0U;
}

SpeedEstimateConfig SpeedEstimateDefaultConfig(void) {
  const SpeedEstimateConfig config = {.mode = kSpeedEstimateKalman,
                                      .accel_variance = .25f,
                                      .bias_walk_variance = .0001f,
                                      .encoder_variance = .0004f,
                                      .initial_speed_variance = .01f,
                                      .initial_bias_variance = .04f,
                                      .missing_accel_variance = 4,
                                      .gate_sigma = 4,
                                      .release_sigma = 2,
                                      .gate_m_s = .18f,
                                      .release_m_s = .08f,
                                      .fixed_speed_gain = .05f,
                                      .fixed_bias_gain = .08f,
                                      .consistency_gain = .05f,
                                      .max_speed_m_s = 20,
                                      .max_accel_m_s2 = 100,
                                      .max_bias_m_s2 = 2,
                                      .max_step_us = 20000U,
                                      .max_age_us = 3000U,
                                      .max_skew_us = 1000U,
                                      .slip_samples = 3U,
                                      .recovery_samples = 10U};
  return config;
}

bool SpeedEstimateInit(SpeedEstimate* state, const SpeedEstimateConfig* config,
                       uint32_t timestamp_us, float initial_speed_m_s) {
  if (state == NULL || !ConfigValid(config) ||
      !InRange(initial_speed_m_s, -config->max_speed_m_s,
               config->max_speed_m_s)) {
    return false;
  }
  const SpeedEstimate initial = {.config = *config,
                                 .speed_m_s = initial_speed_m_s,
                                 .inertial_speed_m_s = initial_speed_m_s,
                                 .p00 = config->initial_speed_variance,
                                 .p11 = config->initial_bias_variance,
                                 .timestamp_us = timestamp_us,
                                 .initialized = true};
  *state = initial;
  return true;
}

static bool Fresh(uint32_t now, uint32_t sample, uint32_t previous,
                  bool has_previous, uint32_t max_age) {
  const uint32_t age = now - sample;
  const uint32_t advance = sample - previous;
  return age <= max_age &&
         (!has_previous || (advance > 0U && advance < UINT32_C(0x80000000)));
}

static bool Aligned(uint32_t a, uint32_t b, uint32_t max_skew) {
  return a - b <= max_skew || b - a <= max_skew;
}

static bool CovarianceValid(const SpeedEstimate* state) {
  return InRange(state->p00, kMinVariance, kMaxVariance) &&
         InRange(state->p11, kMinVariance, kMaxVariance) &&
         InRange(state->p01, -kMaxVariance, kMaxVariance) &&
         state->p01 * state->p01 <= state->p00 * state->p11;
}

static bool ResidualWithin(float residual, float variance, float sigma,
                           float floor_m_s) {
  const float squared = residual * residual;
  return squared <= fmaxf(sigma * sigma * variance, floor_m_s * floor_m_s);
}

static bool ObserveAllowed(SpeedEstimate* state, float residual, float variance,
                           bool healthy_accel) {
  const SpeedEstimateConfig* c = &state->config;
  if (state->slip == kSpeedEstimateNoSlip &&
      ResidualWithin(residual, variance, c->gate_sigma, c->gate_m_s)) {
    return true;
  }
  if (state->slip != kSpeedEstimateNoSlip &&
      ResidualWithin(residual, variance, c->release_sigma, c->release_m_s)) {
    state->bad_samples = 0U;
    if (healthy_accel && state->good_samples < c->recovery_samples) {
      ++state->good_samples;
    }
    if (state->good_samples >= c->recovery_samples) {
      state->slip = kSpeedEstimateNoSlip;
      state->good_samples = 0U;
      return true;
    }
    return false;
  }
  state->good_samples = 0U;
  if (state->bad_samples < c->slip_samples) {
    ++state->bad_samples;
  }
  state->slip =
      state->slip == kSpeedEstimateSlip || state->bad_samples >= c->slip_samples
          ? kSpeedEstimateSlip
          : kSpeedEstimateSuspect;
  return false;
}

static void Observe(SpeedEstimate* state, float residual, float variance,
                    bool learn_bias) {
  const SpeedEstimateConfig* c = &state->config;
  const bool fixed = c->mode == kSpeedEstimateFixed;
  const float kv = fixed ? c->fixed_speed_gain : state->p00 / variance;
  const float kb =
      !learn_bias ? 0 : (fixed ? -c->fixed_bias_gain : state->p01 / variance);
  const float p00 = state->p00;
  const float p01 = state->p01;
  const float p11 = state->p11;
  const float remaining = 1 - kv;
  state->speed_m_s += kv * residual;
  state->accel_bias_m_s2 =
      fmaxf(-c->max_bias_m_s2,
            fminf(c->max_bias_m_s2, state->accel_bias_m_s2 + kb * residual));
  // Joseph form, H=[1,0]. Valid also when bias gain is deliberately zero.
  state->p00 = remaining * remaining * p00 + kv * kv * c->encoder_variance;
  state->p01 = remaining * (p01 - kb * p00) + kv * kb * c->encoder_variance;
  state->p11 = p11 - 2 * kb * p01 + kb * kb * (p00 + c->encoder_variance);
  state->p00 = fmaxf(state->p00, kMinVariance);
  state->p11 = fmaxf(state->p11, kMinVariance);
}

bool SpeedEstimateStep(SpeedEstimate* state, const SpeedEstimateInput* input,
                       SpeedEstimateOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (SpeedEstimateOutput){0};
  if (state == NULL || input == NULL || !state->initialized ||
      !CovarianceValid(state)) {
    return false;
  }
  const SpeedEstimateConfig* c = &state->config;
  const uint32_t elapsed_us = input->timestamp_us - state->timestamp_us;
  if (elapsed_us == 0U || elapsed_us > c->max_step_us) {
    return false;
  }
  const float dt = (float)elapsed_us * kUsToSeconds;
  SpeedEstimate next = *state;
  const bool accel =
      input->accel_valid &&
      InRange(input->accel_m_s2, -c->max_accel_m_s2, c->max_accel_m_s2) &&
      Fresh(input->timestamp_us, input->accel_timestamp_us,
            state->accel_timestamp_us, state->has_accel, c->max_age_us);
  const bool encoder =
      input->encoder_valid &&
      InRange(input->encoder_m_s, -c->max_speed_m_s, c->max_speed_m_s) &&
      Fresh(input->timestamp_us, input->encoder_timestamp_us,
            state->encoder_timestamp_us, state->has_encoder, c->max_age_us) &&
      (!accel || Aligned(input->accel_timestamp_us, input->encoder_timestamp_us,
                         c->max_skew_us));
  const bool held_accel = !input->accel_valid && state->has_accel &&
                          input->timestamp_us - state->accel_timestamp_us <=
                              kSpeedEstimateAccelHoldUs;
  const float q_bias = c->bias_walk_variance * dt;
  if (accel || held_accel) {
    const float forward = accel ? input->accel_m_s2 : state->last_accel_m_s2;
    const float dv = (forward - next.accel_bias_m_s2) * dt;
    next.speed_m_s += dv;
    next.inertial_speed_m_s += dv;
    next.p00 += dt * (dt * state->p11 - 2 * state->p01) +
                c->accel_variance * dt * dt + q_bias * dt * dt / 3;
    next.p01 -= dt * state->p11 + q_bias * dt * .5f;
  }
  if (!accel) {
    next.p00 += c->missing_accel_variance * dt;
  }
  if (accel) {
    next.last_accel_m_s2 = input->accel_m_s2;
    next.accel_timestamp_us = input->accel_timestamp_us;
    next.has_accel = true;
  } else if (!held_accel) {
    next.good_samples = 0U;
  }
  next.p11 += q_bias;
  float residual = 0;
  float variance = 0;
  float consistency_residual = 0;
  bool encoder_used = false;
  bool learn_bias = false;
  bool consistent = false;
  bool inertial_fallback = false;
  if (encoder) {
    next.encoder_timestamp_us = input->encoder_timestamp_us;
    next.has_encoder = true;
    residual = input->encoder_m_s - next.speed_m_s;
    variance = next.p00 + c->encoder_variance;
    consistency_residual = input->encoder_m_s - next.inertial_speed_m_s;
    // This is a separate robust consistency screen, not a second KF covariance.
    // Missing-accel P growth must not license an encoder to validate the mean
    // it just pulled away from body motion. The noise scale describes the
    // sensors; absolute gate floors cover quantization and small
    // alignment/model errors.
    const float consistency_variance =
        c->encoder_variance + c->accel_variance * dt * dt;
    consistent = ResidualWithin(consistency_residual, consistency_variance,
                                c->release_sigma, c->release_m_s);
    if (ObserveAllowed(&next, consistency_residual, consistency_variance,
                       accel)) {
      // Freeze learning throughout suspicion, including the release sample.
      // Freeze earlier than suspicion if the lower consistency gate is lost;
      // otherwise a gradual wheel error can become an acceleration bias.
      learn_bias = accel && consistent && state->slip == kSpeedEstimateNoSlip;
      Observe(&next, residual, variance, learn_bias);
      encoder_used = true;
      if (learn_bias) {
        next.inertial_speed_m_s += c->consistency_gain * consistency_residual;
      }
    } else {
      // Discard velocity contamination accepted before inconsistency became
      // detectable. Restoring the independent prediction also prevents a return
      // to normal wheel speed from being rejected against a polluted KF mean.
      // Adding only to P00 preserves PSD and admits uncertainty in this rebase.
      const float difference = next.speed_m_s - next.inertial_speed_m_s;
      next.p00 += difference * difference;
      next.speed_m_s = next.inertial_speed_m_s;
      inertial_fallback = true;
    }
  }
  next.distance_m +=
      .5 * (double)dt * ((double)state->speed_m_s + (double)next.speed_m_s);
  next.timestamp_us = input->timestamp_us;
  if (!CovarianceValid(&next) || !isfinite(next.distance_m) ||
      !InRange(next.speed_m_s, -c->max_speed_m_s, c->max_speed_m_s) ||
      !InRange(next.inertial_speed_m_s, -c->max_speed_m_s, c->max_speed_m_s) ||
      !InRange(next.accel_bias_m_s2, -c->max_bias_m_s2, c->max_bias_m_s2)) {
    return false;
  }
  const SpeedEstimateQuality quality =
      accel && encoder_used && consistent && next.slip == kSpeedEstimateNoSlip
          ? kSpeedEstimateGood
          : (accel || held_accel || encoder_used ? kSpeedEstimateDegraded
                                                 : kSpeedEstimateUnavailable);
  *output =
      (SpeedEstimateOutput){.speed_m_s = next.speed_m_s,
                            .accel_bias_m_s2 = next.accel_bias_m_s2,
                            .distance_m = next.distance_m,
                            .speed_variance = next.p00,
                            .residual_m_s = residual,
                            .residual_variance = variance,
                            .consistency_residual_m_s = consistency_residual,
                            .inertial_speed_m_s = next.inertial_speed_m_s,
                            .quality = quality,
                            .slip = next.slip,
                            .accel_used = accel,
                            .encoder_used = encoder_used,
                            .bias_updated = learn_bias,
                            .inertial_fallback = inertial_fallback,
                            .valid = true};
  *state = next;
  return true;
}
