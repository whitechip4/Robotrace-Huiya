#include "yaw_reference.h"

#include <math.h>
#include <stddef.h>
static bool Nonnegative(float value) { return isfinite(value) && value >= 0; }
static float Clamp(float value, float limit) {
  return fminf(limit, fmaxf(-limit, value));
}
bool YawReferenceInit(YawReference* state, const YawReferenceConfig* config) {
  if (state == NULL || config == NULL || !Nonnegative(config->line_gain) ||
      !Nonnegative(config->line_limit_rad_s) ||
      !Nonnegative(config->line_slew_rad_s2) || config->line_slew_rad_s2 == 0 ||
      !Nonnegative(config->max_yaw_rad_s) || config->max_yaw_rad_s == 0 ||
      !Nonnegative(config->max_step_s) || config->max_step_s == 0 ||
      config->max_step_s > 1 ||
      !isfinite(config->line_slew_rad_s2 * config->max_step_s)) {
    return false;
  }
  *state = (YawReference){.config = *config, .initialized = true};
  return true;
}
bool YawReferenceStep(YawReference* state, const YawReferenceInput* input,
                      float dt_s, YawReferenceOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (YawReferenceOutput){0};
  if (state == NULL || !state->initialized) {
    return false;
  }
  if (input == NULL || !isfinite(dt_s) || dt_s <= 0 ||
      dt_s > state->config.max_step_s) {
    state->correction_rad_s = 0;
    return false;
  }
  if (!input->enable) {
    state->correction_rad_s = 0;
    return true;
  }
  if ((input->mode == kYawPrimary && !input->line_valid) ||
      !isfinite(input->speed_ref_m_s) || !isfinite(input->curvature_per_m) ||
      (input->line_valid && !isfinite(input->line_rad_s)) ||
      (input->mode != kYawPrimary && input->mode != kYawSecondary)) {
    state->correction_rad_s = 0;
    return false;
  }
  const YawReferenceConfig* cfg = &state->config;
  YawReferenceOutput result = {.valid = true};
  if (input->mode != state->mode) {
    state->correction_rad_s = 0;
  }
  state->mode = input->mode;
  if (input->mode == kYawPrimary) {
    state->correction_rad_s = 0;
    result.line_requested_rad_s = input->line_rad_s;
    result.line_rad_s = input->line_rad_s;
  } else {
    result.path_rad_s = input->speed_ref_m_s * input->curvature_per_m;
    result.line_requested_rad_s =
        input->line_valid ? cfg->line_gain * input->line_rad_s : 0;
    if (!input->line_valid) {
      state->correction_rad_s = 0;
    }
    if (!isfinite(result.path_rad_s) ||
        !isfinite(result.line_requested_rad_s)) {
      state->correction_rad_s = 0;
      return false;
    }
    const float target =
        Clamp(result.line_requested_rad_s, cfg->line_limit_rad_s);
    const float delta = target - state->correction_rad_s;
    if (!isfinite(delta)) {
      state->correction_rad_s = 0;
      return false;
    }
    state->correction_rad_s += Clamp(delta, cfg->line_slew_rad_s2 * dt_s);
    result.line_rad_s = Clamp(state->correction_rad_s, cfg->line_limit_rad_s);
    state->correction_rad_s = result.line_rad_s;
    result.limited = result.line_rad_s != result.line_requested_rad_s;
  }
  const float sum = result.path_rad_s + result.line_rad_s;
  if (!isfinite(sum)) {
    state->correction_rad_s = 0;
    return false;
  }
  result.yaw_rad_s = Clamp(sum, cfg->max_yaw_rad_s);
  result.limited = result.limited || result.yaw_rad_s != sum;
  *output = result;
  return true;
}
