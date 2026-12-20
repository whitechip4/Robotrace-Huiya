#include "chassis.h"

#include <math.h>
#include <stddef.h>

static bool PositiveFinite(float value) {
  return isfinite(value) && value > 0.0f;
}

bool ChassisToWheels(const ChassisConfig* config, const ChassisCommand* command,
                     ChassisOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (ChassisOutput){0};
  if (config == NULL || command == NULL || !PositiveFinite(config->track_m) ||
      !PositiveFinite(config->left_radius_m) ||
      !PositiveFinite(config->right_radius_m) ||
      !PositiveFinite(config->max_wheel_rad_s) ||
      !isfinite(command->linear_m_s) || !isfinite(command->angular_rad_s)) {
    return false;
  }

  const float turn_m_s = (config->track_m * 0.5f) * command->angular_rad_s;
  const float left = (command->linear_m_s - turn_m_s) / config->left_radius_m;
  const float right = (command->linear_m_s + turn_m_s) / config->right_radius_m;
  if (!isfinite(left) || !isfinite(right)) {
    return false;
  }

  ChassisOutput result = {.left_rad_s = left,
                          .right_rad_s = right,
                          .linear_m_s = command->linear_m_s,
                          .angular_rad_s = command->angular_rad_s,
                          .valid = true};
  const float peak = fmaxf(fabsf(left), fabsf(right));
  if (peak > config->max_wheel_rad_s) {
    const float scale = config->max_wheel_rad_s / peak;
    if (!PositiveFinite(scale)) {
      return false;
    }
    // Divide first so rounding cannot push either wheel above the limit.
    result.left_rad_s = (left / peak) * config->max_wheel_rad_s;
    result.right_rad_s = (right / peak) * config->max_wheel_rad_s;
    result.linear_m_s *= scale;
    result.angular_rad_s *= scale;
    result.limited = true;
  }
  *output = result;
  return true;
}
