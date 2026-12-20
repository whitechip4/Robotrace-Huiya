#include "foc.h"

#include <math.h>
#include <stddef.h>

#include "fast_code.h"
#include "foc_core.h"

#ifndef HUIYA_FOC_LUT
#define HUIYA_FOC_LUT 1
#endif
#if HUIYA_FOC_LUT
#include "foc_trig.h"
#endif

// FocStep validates its inputs and then computes with the current loop of
// foc_core.h, which the robot's run path (foc_run.c) shares. This entry stays
// for the diagnostics probe, the timing images, the Motor Lab simulator and
// the tests of the loop itself.

static bool Positive(float value) { return isfinite(value) && value > 0; }

bool FocInit(Foc* state, const FocConfig* config) {
  if (state == NULL || config == NULL || config->period_us == 0 ||
      config->period_us > 1000000 || config->max_step_us < config->period_us ||
      config->max_step_us > 1000000 || config->max_sample_age_us == 0 ||
      config->max_sample_age_us > config->max_step_us ||
      !Positive(config->kp_v_per_a) || !isfinite(config->ki_v_per_as) ||
      config->ki_v_per_as < 0 || !Positive(config->current_limit_a) ||
      !Positive(config->trip_current_a) ||
      config->trip_current_a < config->current_limit_a ||
      !Positive(config->min_bus_v) || !Positive(config->max_bus_v) ||
      config->max_bus_v <= config->min_bus_v || !isfinite(config->min_duty) ||
      !isfinite(config->max_duty) || config->min_duty < 0 ||
      config->max_duty > 1 || config->min_duty >= config->max_duty) {
    return false;
  }
  *state = (Foc){.config = *config, .initialized = true};
  return true;
}

static bool Fail(Foc* state, FocOutput* output, FocFault fault) {
  state->fault = fault;
  state->integral_d_v = 0;
  state->integral_q_v = 0;
  *output = (FocOutput){.fault = fault};
  return false;
}

static inline __attribute__((always_inline)) void ExactSinCos(float angle,
                                                              float* sine,
                                                              float* cosine) {
#if defined(__GNUC__) && !defined(__clang__)
  // GCC/newlib combines the two exact libm operations and shares argument
  // reduction. Retain full-domain libm behavior, including very large angles.
  __builtin_sincosf(angle, sine, cosine);
#else
  *sine = sinf(angle);
  *cosine = cosf(angle);
#endif
}

HUIYA_FAST_CODE bool FocStep(Foc* state, const FocInput* input, uint64_t now_us,
                             FocOutput* output) {
  if (output == NULL) {
    return false;
  }
  // No zero fill on the normal path: it is a memset call in Flash, and that
  // path writes every field below. The early exits clear the output.
  if (state == NULL || !state->initialized) {
    *output = (FocOutput){.fault = kFocInvalidInput};
    return false;
  }
  if (input == NULL) {
    return Fail(state, output, kFocInvalidInput);
  }
  if (state->fault != kFocNoFault) {
    return Fail(state, output, state->fault);
  }
  if (!input->enable) {
    state->integral_d_v = 0;
    state->integral_q_v = 0;
    state->has_sample = false;
    *output = (FocOutput){0};
    return true;
  }
  const FocConfig* config = &state->config;
  if (!input->calibrated) {
    return Fail(state, output, kFocNotCalibrated);
  }
  if (input->driver_fault) {
    return Fail(state, output, kFocDriverFault);
  }
  if (!input->sample_valid || input->generation == 0 ||
      (state->has_sample && input->generation == state->last_generation) ||
      input->sampled_us > now_us ||
      now_us - input->sampled_us > config->max_sample_age_us) {
    return Fail(state, output, kFocInvalidSample);
  }
  if (state->has_sample && (now_us <= state->last_us ||
                            now_us - state->last_us > config->max_step_us)) {
    return Fail(state, output, kFocTimingFault);
  }
  if (!isfinite(input->electrical_angle_rad) || !isfinite(input->id_ref_a) ||
      !isfinite(input->iq_ref_a) || !isfinite(input->bus_v) ||
      !isfinite(input->vq_ff_v)) {
    return Fail(state, output, kFocInvalidInput);
  }
  if (input->bus_v < config->min_bus_v || input->bus_v > config->max_bus_v) {
    return Fail(state, output, kFocBusFault);
  }
  for (size_t i = 0; i < 3; ++i) {
    if (!isfinite(input->phase_a[i])) {
      return Fail(state, output, kFocInvalidSample);
    }
    if (fabsf(input->phase_a[i]) > config->trip_current_a) {
      return Fail(state, output, kFocOvercurrent);
    }
  }
  FocCoreInput core;
#if HUIYA_FOC_LUT
  FocTrigSinCos(input->electrical_angle_rad, &core.sine, &core.cosine);
#else
  ExactSinCos(input->electrical_angle_rad, &core.sine, &core.cosine);
#endif
  FocCoreMeasure(input->phase_a, core.sine, core.cosine, &output->id_a,
                 &output->iq_a);
  switch (FocCoreTripCheck(output->id_a, output->iq_a,
                           config->trip_current_a)) {
    case kFocCoreInside:
      break;
    case kFocCoreNearTrip:
      // Interpolation must not hide an overcurrent close to the trip
      // threshold. Recompute the exact rotation within the error band.
      ExactSinCos(input->electrical_angle_rad, &core.sine, &core.cosine);
      FocCoreMeasure(input->phase_a, core.sine, core.cosine, &output->id_a,
                     &output->iq_a);
      if (FocCoreNorm(output->id_a, output->iq_a, config->trip_current_a) >
          config->trip_current_a) {
        return Fail(state, output, kFocOvercurrent);
      }
      break;
    case kFocCoreOverTrip:
    default:
      return Fail(state, output, kFocOvercurrent);
  }
  core.id_a = output->id_a;
  core.iq_a = output->iq_a;
  core.id_ref_a = input->id_ref_a;
  core.iq_ref_a = input->iq_ref_a;
  core.vq_ff_v = input->vq_ff_v;
  core.bus_v = input->bus_v;
  core.inverse_bus = 1.0f / input->bus_v;
  // Timing validation above bounds either branch to <=1,000,000 us. Convert
  // the bounded interval directly with the FPU instead of a uint64 helper.
  const uint32_t step_us = state->has_sample
                               ? (uint32_t)(now_us - state->last_us)
                               : config->period_us;
  core.dt_s = (float)step_us * 0.000001f;
  const FocCoreConfig gains = {.kp_v_per_a = config->kp_v_per_a,
                               .ki_v_per_as = config->ki_v_per_as,
                               .current_limit_a = config->current_limit_a,
                               .trip_current_a = config->trip_current_a,
                               .min_duty = config->min_duty,
                               .max_duty = config->max_duty};
  FocCoreState pi = {.integral_d_v = state->integral_d_v,
                     .integral_q_v = state->integral_q_v};
  FocCoreOutput result;
  if (!FocCoreRegulate(&gains, &pi, &core, &result)) {
    return Fail(state, output, kFocInvalidInput);
  }
  state->integral_d_v = pi.integral_d_v;
  state->integral_q_v = pi.integral_q_v;
  for (size_t i = 0; i < 3; ++i) {
    output->duty[i] = result.duty[i];
  }
  output->vd_v = result.vd_v;
  output->vq_v = result.vq_v;
  output->id_ref_a = result.id_ref_a;
  output->iq_ref_a = result.iq_ref_a;
  output->saturated = result.saturated;
  output->enabled = true;
  output->fault = kFocNoFault;
  state->last_us = now_us;
  state->last_generation = input->generation;
  state->has_sample = true;
  return true;
}
