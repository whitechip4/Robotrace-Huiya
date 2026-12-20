#include "speed_profile.h"

#include <math.h>
#include <stddef.h>

static bool Positive(float value) { return isfinite(value) && value > 0; }

bool SpeedProfileInit(SpeedProfile* state, const SpeedProfileConfig* config,
                      float initial_speed_m_s) {
  if (state == NULL || config == NULL || !Positive(config->accel_m_s2) ||
      !Positive(config->decel_m_s2) || !Positive(config->max_step_s) ||
      config->max_step_s > 1 || !isfinite(initial_speed_m_s)) {
    return false;
  }
  *state = (SpeedProfile){
      .config = *config, .speed_m_s = initial_speed_m_s, .initialized = true};
  return true;
}

bool SpeedProfileStep(SpeedProfile* state, float target_m_s, float dt_s,
                      SpeedProfileOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (SpeedProfileOutput){0};
  if (state == NULL || !state->initialized || !isfinite(target_m_s) ||
      !Positive(dt_s) || dt_s > state->config.max_step_s) {
    return false;
  }
  const double before = state->speed_m_s;
  const bool reversing =
      (before > 0 && target_m_s < 0) || (before < 0 && target_m_s > 0);
  const double goal = reversing ? 0 : (double)target_m_s;
  const double rate = reversing || fabs(goal) < fabs(before)
                          ? state->config.decel_m_s2
                          : state->config.accel_m_s2;
  // Single precision for the step and its division (M1); the speed itself
  // stays double so sub-float increments are kept.
  const float delta = (float)(goal - before);
  const float step = fminf(fabsf(delta), (float)rate * dt_s);
  const float change = copysignf(step, delta);
  const double next = step == fabsf(delta) ? goal : before + (double)change;
  const float acceleration = change / dt_s;
  if (!isfinite(next) || !isfinite(acceleration)) {
    return false;
  }
  state->speed_m_s = next;
  *output = (SpeedProfileOutput){.speed_m_s = (float)next,
                                 .acceleration_m_s2 = acceleration,
                                 .limited = next != (double)target_m_s,
                                 .reversing = reversing,
                                 .valid = true};
  return true;
}
