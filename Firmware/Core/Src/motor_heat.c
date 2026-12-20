#include "motor_heat.h"

#include <math.h>
#include <stddef.h>

void MotorHeatInit(MotorHeat* heat) {
  if (heat != NULL) {
    *heat = (MotorHeat){0};
  }
}

void MotorHeatResetMax(MotorHeat* heat) {
  if (heat == NULL) {
    return;
  }
  for (unsigned i = 0; i < 2U; ++i) {
    heat->h_max[i] = heat->h[i];
  }
  heat->missed_windows = 0;
}

void MotorHeatStep(MotorHeat* heat, const float sum_sq_a2[2],
                   const uint32_t count[2], uint32_t dt_us, bool running) {
  if (heat == NULL || sum_sq_a2 == NULL || count == NULL) {
    return;
  }
  const float rate = (float)dt_us * 1e-6f / MOTOR_HEAT_TAU_S;
  const float nominal_sq = MOTOR_HEAT_NOMINAL_A * MOTOR_HEAT_NOMINAL_A;
  bool missed = false;
  for (unsigned i = 0; i < 2U; ++i) {
    float load;
    if (count[i] != 0U && isfinite(sum_sq_a2[i]) && sum_sq_a2[i] >= 0) {
      load = sum_sq_a2[i] / (float)count[i] / nominal_sq;
    } else if (running) {
      missed = true;
      continue;  // Hold H: no sample this period.
    } else {
      load = 0;  // Cooling at zero current.
    }
    heat->h[i] += rate * (load - heat->h[i]);
    if (heat->h[i] > heat->h_max[i]) {
      heat->h_max[i] = heat->h[i];
    }
  }
  if (missed) {
    ++heat->missed_windows;
  }
}

bool MotorHeatWarning(const MotorHeat* heat) {
  return heat != NULL && (heat->h_max[0] > MOTOR_HEAT_WARNING ||
                          heat->h_max[1] > MOTOR_HEAT_WARNING);
}
