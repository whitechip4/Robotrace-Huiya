#ifndef HUIYA_CORE_INC_RUN_POLICY_H_
#define HUIYA_CORE_INC_RUN_POLICY_H_

// The FOC side of the run policy: the braking budget, the external-Iq deadline of
// each wheel's FocRun, the speed trip, the time limit, the start
// alignment at T0 and the supervisor's limit. Pure integer microseconds; no
// I/O. F4's stop state machine builds on these.

#include <stdbool.h>
#include <stdint.h>

#include "foc_run.h"

enum {
  kRunPolicyFirstRunMaxUs = 150000000,  // T_run of the first run.
  // T_run of the second run: the first run's backstop until the second run's
  // own time limit comes. 61 s would cut a 60 m course at 0.8 m/s.
  kRunPolicySecondRunMaxUs = 150000000,
  kRunPolicyBrakeFixedUs = 3100000,  // 0.05 + 0.5 + 2 (Goal) + 0.05 + 0.5 s.
  // B above 6.6 s refuses the start: 3.5 s of stop, the slowest slot of the
  // competition range.
  kRunPolicyBrakeMaxUs = 6600000,
  kRunPolicySkewUs = 100000,             // run_us = T_run + B + 0.1 s.
  kRunPolicyStartAlignUs = 50000,        // Both wheels' FocRun elapsed at T0.
  kRunPolicySupervisorSlackUs = 100000,  // Supervisor: run_us + 0.1 s.
  // The trip of a wheel: (0.5 + 1.1) x 1.2 m/s at the lowest, and the
  // 450 rad/s FocRunInit accepts at 14 mm at the highest.
  kRunPolicyTripMinMmS = 1920,
  kRunPolicyTripMaxMmS = 6300,
};

typedef struct {
  uint32_t brake_budget_us;  // B.
  uint32_t run_us;           // Each wheel's FocRun deadline.
  uint32_t trip_wheel_mm_s; // The speed trip of a wheel.
} RunPolicyFoc;

// False refuses the start: a kind other than first or second, a T_run of zero
// or above the kind's, a non-finite or non-positive speed or deceleration,
// B above 6.6 s, run_us above the kind's cap, or a trip speed FocRun cannot
// take.
bool RunPolicyFocLimits(FocRunKind kind, uint32_t t_run_us, float v_max_m_s,
                        float a_decel_m_s2, RunPolicyFoc* out);
// Whether the run clock (from T0) has reached T_run.
bool RunPolicyTimeLimitReached(uint64_t clock_us, uint32_t t_run_us);
// Both wheels' FocRun elapsed time read in the T0 period is under 50 ms.
bool RunPolicyStartAligned(const uint32_t run_elapsed_us[2]);
// The supervisor's limit from started_us: run_us + 0.1 s, at most 180 s.
uint32_t RunPolicySupervisorLimitUs(uint32_t run_us);

// The run policy RunBoardArm fixes at the start (F4, section 1.3) and keeps
// for the whole run. RunPolicyArm has the first run's row; the basic second
// run's row is RunPolicyArmSecond (it needs the plan's Start->Goal).
typedef struct {
  FocRunKind kind;
  uint32_t t_run_us;     // T_run on the run clock: braking starts here.
  float v_max_m_s;       // The run's highest speed.
  float a_decel_m_s2;    // The braking deceleration.
  float max_distance_m;  // Distance limit from Start (from T0 without one).
  RunPolicyFoc foc;      // B, run_us and the trip from RunPolicyFocLimits.
} RunPolicy;

// The first run's row: T_run 150 s, v_max at least 0.5 m/s, motor.iq_limit
// at most the floor cap 1.8 A, distance limit 66 m.
extern const float kRunPolicyFirstMinSpeedMS;
extern const float kRunPolicyFirstMaxIqA;
extern const float kRunPolicyFirstMaxDistanceM;

// False refuses the start (fail-closed) and writes nothing: a kind without a
// row (only the first run has one), a speed under the row's lowest, an
// iq_limit that is not finite, not positive or above the row's, or limits
// RunPolicyFocLimits refuses (B above 5 s among them).
bool RunPolicyArm(FocRunKind kind, float v_max_m_s, float a_decel_m_s2,
                  float iq_limit_a, RunPolicy* out);

// The basic second run's row: T_run 150 s, distance limit the plan's Start->Goal + 0.85 m
// approach + 0.85 m stop limit + 0.30 m. The iq_limit cap is the first
// row's (same motors). Not here (after the first floor): the
// 1.15 m Start search, the predicted x1.5 + 3 s limit and the refusal of a
// plan over 61 s, the (b) missed-Goal guard.
// False refuses the start and writes nothing: an iq_limit not finite, not
// positive or above 1.8 A, a Start->Goal not finite or not positive, or
// limits RunPolicyFocLimits refuses (B above 5 s among them).
extern const float kRunPolicySecondExtraDistanceM;
bool RunPolicyArmSecond(float v_max_m_s, float a_decel_m_s2, float iq_limit_a,
                        float plan_start_goal_m, RunPolicy* out);

#endif  // HUIYA_CORE_INC_RUN_POLICY_H_
