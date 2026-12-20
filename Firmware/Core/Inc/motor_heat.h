#ifndef HUIYA_CORE_INC_MOTOR_HEAT_H_
#define HUIYA_CORE_INC_MOTOR_HEAT_H_

// The winding heat state H of each wheel: H' = (|I|^2 / I_nom^2 - H) / tau
// from the mean of id^2 + iq^2 the motor board summed over each control
// period. A warning after the run only: nothing here reaches a limit, a
// command or a stop. Pure; no I/O.

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_HEAT_NOMINAL_A 1.120f
#define MOTOR_HEAT_TAU_S 6.47f
// Display only: nothing stops or limits on it. Provisional
// (U14), from the old 0.8 A cap, (0.8 / 1.12)^2 = 0.51 with a 1.2 margin; with
// motor.iq_limit above 0.8 A it shows often. H is an averaged current, not the
// winding temperature; no new number until the floor steps are measured.
#define MOTOR_HEAT_WARNING 0.61f

typedef struct {
  float h[2];               // Left, right.
  float h_max[2];           // Since MotorHeatResetMax.
  uint32_t missed_windows;  // Periods of a run without a FOC sample.
} MotorHeat;

void MotorHeatInit(MotorHeat* heat);
// At the start of a run: the maxima start from the present H.
void MotorHeatResetMax(MotorHeat* heat);
// One period of dt_us. count[i] samples summed sum_sq_a2[i] (A^2). With no
// sample, a running wheel holds H (no information, no division by zero) and a
// stopped one cools at zero current.
void MotorHeatStep(MotorHeat* heat, const float sum_sq_a2[2],
                   const uint32_t count[2], uint32_t dt_us, bool running);
// Either wheel's maximum above MOTOR_HEAT_WARNING.
bool MotorHeatWarning(const MotorHeat* heat);

#endif  // HUIYA_CORE_INC_MOTOR_HEAT_H_
