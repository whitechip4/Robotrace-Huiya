#include "motor_sample.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fast_code.h"

static const double kTau = 6.28318530717958647692;
static const float kTauFloat = 6.28318530717958647692f;
// Exact modular addition for the full uint32 CPR range without signed overflow
// or 64-bit division. Magnitude is <=32767*65535, so negation is safe.
static uint32_t Advance(uint32_t count, int32_t delta, uint32_t modulus) {
  const uint32_t magnitude = (uint32_t)(delta < 0 ? -delta : delta) % modulus;
  if (delta < 0) {
    return count < magnitude ? modulus - (magnitude - count)
                             : count - magnitude;
  }
  const uint32_t remaining = modulus - count;
  return magnitude >= remaining ? magnitude - remaining : count + magnitude;
}
bool MotorSampleInit(MotorSampleState* state, const MotorSampleConfig* config) {
  if (state == NULL || config == NULL || config->counts_per_rev == 0U ||
      config->pole_pairs == 0U ||
      (config->encoder_sign != 1 && config->encoder_sign != -1) ||
      config->max_age_us == 0U || config->max_encoder_gap_us == 0U ||
      !isfinite(config->electrical_offset_rad)) {
    return false;
  }
  for (size_t i = 0; i < 3U; ++i) {
    if (!isfinite(config->offset_code[i]) ||
        !isfinite(config->amps_per_code[i]) ||
        config->amps_per_code[i] == 0.0f) {
      return false;
    }
  }
  *state = (MotorSampleState){.config = *config,
                              .previous_count = config->reference_count,
                              .tracking_valid = true,
                              .initialized = true};
  double offset = fmod((double)config->electrical_offset_rad, kTau);
  if (offset < 0.0) {
    offset += kTau;
  }
  state->normalized_offset_rad = (float)offset;
  if (state->normalized_offset_rad >= kTauFloat) {
    state->normalized_offset_rad = 0;
  }
  state->radians_per_count = (float)(kTau / config->counts_per_rev);
  return true;
}
HUIYA_FAST_CODE bool MotorSampleStep(MotorSampleState* state,
                                     const MotorSampleInput* raw,
                                     uint64_t now_us,
                                     MotorSampleOutput* output) {
  if (output == NULL) {
    return false;
  }
  // Field by field: a whole-struct clear is a memset call in Flash.
  output->electrical_angle_rad = 0;
  output->encoder_delta = 0;
  output->hall_code = 0;
  output->fresh = output->current_valid = output->angle_valid = false;
  output->delta_valid = output->hall_valid = false;
  for (size_t i = 0; i < 3U; ++i) {
    output->phase_a[i] = 0;
  }
  output->sampled_us = 0;
  output->generation = 0;
  if (state == NULL || raw == NULL || !state->initialized) {
    return false;
  }
  output->sampled_us = raw->sampled_us;
  output->generation = raw->generation;
  if (raw->sampled_us > now_us ||
      now_us - raw->sampled_us > state->config.max_age_us ||
      (state->has_sample &&
       (raw->generation == state->last_generation ||
        (uint32_t)(raw->generation - state->last_generation) >= 0x80000000U ||
        raw->sampled_us <= state->last_us))) {
    return false;
  }
  output->fresh = true;
  output->hall_code = raw->hall_code;
  output->hall_valid =
      raw->hall_valid && raw->hall_code > 0U && raw->hall_code < 7U;
  output->current_valid = raw->adc_valid && state->config.current_calibrated;
  for (size_t i = 0; i < 3U; ++i) {
    output->phase_a[i] = ((float)raw->adc[i] - state->config.offset_code[i]) *
                         state->config.amps_per_code[i];
    if (!isfinite(output->phase_a[i])) {
      output->current_valid = false;
    }
  }
  if (!output->current_valid) {
    memset(output->phase_a, 0, sizeof(output->phase_a));
  }
  uint16_t difference = (uint16_t)(raw->encoder_count - state->previous_count);
  if (!raw->encoder_valid || difference == 32768U ||
      (state->has_sample &&
       raw->sampled_us - state->last_us > state->config.max_encoder_gap_us)) {
    state->tracking_valid = false;
  }
  if (state->tracking_valid) {
    int32_t delta =
        difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536;
    delta *= state->config.encoder_sign;
    output->encoder_delta = delta;
    output->delta_valid = true;
    state->mechanical_count =
        Advance(state->mechanical_count, delta, state->config.counts_per_rev);
    state->electrical_count = Advance(state->electrical_count,
                                      delta * (int32_t)state->config.pole_pairs,
                                      state->config.counts_per_rev);
    float angle = (float)state->electrical_count * state->radians_per_count +
                  state->normalized_offset_rad;
    if (angle >= kTauFloat) {
      angle -= kTauFloat;
    }
    // Rounding can reach tau at the upper boundary even after subtraction.
    if (angle >= kTauFloat) {
      angle = 0;
    }
    output->electrical_angle_rad = angle;
    output->angle_valid = state->config.angle_calibrated;
  }
  state->previous_count = raw->encoder_count;
  state->last_us = raw->sampled_us;
  state->last_generation = raw->generation;
  state->has_sample = true;
  return true;
}
