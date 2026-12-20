#include "odometry.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

static const double kSecondsPerUs = 0.000001;
static const float kSmallAngleRad = 0.000001f;

static bool Fail(Odometry* state, OdometryFault fault, OdometryOutput* output) {
  if (state != NULL && state->initialized) {
    if (state->fault == kOdometryNoFault) {
      state->fault = fault;
    }
    state->output.valid = false;
    state->output.fault = state->fault;
    if (output != NULL) {
      *output = state->output;
    }
  } else if (output != NULL) {
    *output = (OdometryOutput){.fault = fault};
  }
  return false;
}

// with skip_bad_samples, this call is not integrated and does not
// latch; the pose is held (output not valid this call) and the next good
// sample continues from the last good one. Without it, Fail.
static bool Skip(Odometry* state, OdometryFault fault, OdometryOutput* output,
                 bool allowed) {
  if (!allowed) {
    return Fail(state, fault, output);
  }
  if (state->skipped_samples != UINT32_MAX) {
    ++state->skipped_samples;
  }
  state->last_skip = fault;
  if (state->have_sample) {
    ++state->gap_calls;
  }
  *output = state->output;
  output->valid = false;
  output->fault = fault;
  return false;
}

static bool SameSnapshot(const OdometryInput* a, const OdometryInput* b) {
  return a->encoder_distance_m == b->encoder_distance_m &&
         a->gyro_rad_s == b->gyro_rad_s && a->captured_us == b->captured_us &&
         a->encoder_us == b->encoder_us && a->gyro_us == b->gyro_us &&
         a->generation == b->generation &&
         a->encoder_valid == b->encoder_valid && a->gyro_valid == b->gyro_valid;
}

static bool FloatFits(double value) {
  return isfinite(value) && fabs(value) <= (double)FLT_MAX;
}

bool OdometryInit(Odometry* state, const OdometryConfig* config) {
  if (state == NULL || config == NULL || !isfinite(config->gyro_bias_rad_s) ||
      config->max_step_us == 0 || config->max_sample_age_us == 0) {
    return false;
  }
  *state = (Odometry){.config = *config, .initialized = true};
  return true;
}

static bool Step(Odometry* state, const OdometryInput* input, uint64_t now_us,
                 OdometryOutput* output, bool recording) {
  if (state == NULL || !state->initialized || input == NULL || output == NULL) {
    return Fail(state, kOdometryInvalidInput, output);
  }
  if (state->fault != kOdometryNoFault) {
    return Fail(state, state->fault, output);
  }
  const bool permissive = state->config.skip_bad_samples && !recording;
  if (!isfinite(input->encoder_distance_m) || !isfinite(input->gyro_rad_s)) {
    return Skip(state, kOdometryInvalidInput, output, permissive);
  }
  const bool missing = !input->encoder_valid || !input->gyro_valid;
  if (missing && !recording) {
    return Skip(state, kOdometryInvalidSample, output, permissive);
  }
  if ((state->have_call && now_us < state->last_call_us) ||
      input->captured_us > now_us || input->encoder_us > input->captured_us ||
      input->gyro_us > input->captured_us) {
    return Fail(state, kOdometryTimingFault, output);
  }
  const uint32_t max_age = state->config.max_sample_age_us;
  const bool stale = now_us - input->captured_us > max_age ||
                     now_us - input->encoder_us > max_age ||
                     now_us - input->gyro_us > max_age;
  if (stale && !recording) {
    return Skip(state, kOdometryTimingFault, output, permissive);
  }
  const double gyro =
      (double)input->gyro_rad_s - (double)state->config.gyro_bias_rad_s;
  if (!FloatFits(gyro)) {
    return Skip(state, kOdometryNumericFault, output, permissive);
  }
  state->last_call_us = now_us;
  state->have_call = true;
  if (state->have_sample) {
    const OdometryInput* previous = &state->previous;
    if (input->captured_us < previous->captured_us ||
        (input->encoder_valid && input->encoder_us < previous->encoder_us) ||
        (input->gyro_valid && input->gyro_us < previous->gyro_us)) {
      return Fail(state, kOdometryTimingFault, output);
    }
    if (input->generation == previous->generation ||
        input->captured_us == previous->captured_us) {
      if (!SameSnapshot(input, previous)) {
        return Fail(state, kOdometrySequenceFault, output);
      }
      *output = state->output;
      return true;
    }
    // One more per call; the skipped calls since the last good sample (0
    // without skip_bad_samples) took their own generations.
    const uint32_t generation_delta = input->generation - previous->generation;
    if (generation_delta != state->gap_calls + 1u ||
        (input->encoder_valid && input->encoder_us == previous->encoder_us &&
         input->encoder_distance_m != previous->encoder_distance_m) ||
        (input->gyro_valid && input->gyro_us == previous->gyro_us &&
         input->gyro_rad_s != previous->gyro_rad_s)) {
      return Fail(state, kOdometrySequenceFault, output);
    }
  }
  if (recording && (missing || stale)) {
    return Skip(state, missing ? kOdometryInvalidSample : kOdometryStaleSample,
                output, true);
  }
  if (state->have_sample) {
    const OdometryInput* previous = &state->previous;
    const uint64_t elapsed_us = input->captured_us - previous->captured_us;
    // The recorder omits a late period, then integrates the actual span
    // between the last and next good samples. No pose is fabricated.
    if (!permissive && elapsed_us > state->config.max_step_us &&
        (!recording || state->gap_calls == 0U)) {
      return recording ? Skip(state, kOdometryStaleSample, output, true)
                       : Fail(state, kOdometryTimingFault, output);
    }
    const double previous_gyro =
        (double)previous->gyro_rad_s - (double)state->config.gyro_bias_rad_s;
    const double yaw_delta =
        0.5 * (previous_gyro + gyro) * (double)elapsed_us * kSecondsPerUs;
    const double distance_delta = (double)input->encoder_distance_m -
                                  (double)previous->encoder_distance_m;
    const double half_yaw = 0.5 * yaw_delta;
    // Single precision for the trigonometry only;
    // the deltas and the pose sums stay double. The float heading (ulp
    // 2e-6 rad at 30 rad) turns each step by at most that, about 0.1 mm over
    // 60 m.
    const float half = (float)half_yaw;
    // Continuous as yaw approaches zero, without losing straight displacement.
    const float sinc =
        fabsf(half) < kSmallAngleRad ? 1 - half * half / 6 : sinf(half) / half;
    const double middle_heading = state->heading_rad + half_yaw;
    const float middle = (float)middle_heading;
    const double step = distance_delta * (double)sinc;
    const double x_m = state->x_m + step * (double)cosf(middle);
    const double y_m = state->y_m + step * (double)sinf(middle);
    const double heading_rad = state->heading_rad + yaw_delta;
    if (!FloatFits(x_m) || !FloatFits(y_m) || !FloatFits(heading_rad)) {
      return Fail(state, kOdometryNumericFault, output);
    }
    state->x_m = x_m;
    state->y_m = y_m;
    state->heading_rad = heading_rad;
  }
  state->previous = *input;
  state->have_sample = true;
  state->gap_calls = 0;
  state->output = (OdometryOutput){.distance_m = input->encoder_distance_m,
                                   .x_m = (float)state->x_m,
                                   .y_m = (float)state->y_m,
                                   .heading_rad = (float)state->heading_rad,
                                   .gyro_rad_s = (float)gyro,
                                   .captured_us = input->captured_us,
                                   .generation = input->generation,
                                   .valid = true};
  *output = state->output;
  return true;
}

bool OdometryStep(Odometry* state, const OdometryInput* input, uint64_t now_us,
                  OdometryOutput* output) {
  return Step(state, input, now_us, output, false);
}

bool OdometryRecordStep(Odometry* state, const OdometryInput* input,
                        uint64_t now_us, OdometryOutput* output) {
  return Step(state, input, now_us, output, true);
}
