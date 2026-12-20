#include "run_policy.h"

#include <math.h>
#include <stddef.h>

// The longest B of each kind's T_run fits its FocRun cap: raising B's
// ceiling must raise the cap, not turn a slow slot's arm into a refusal.
_Static_assert((uint64_t)kRunPolicyFirstRunMaxUs + kRunPolicyBrakeMaxUs +
                       kRunPolicySkewUs <=
                   kFocRunFirstCapUs,
               "first run: T_run + B max + skew within FocRun's cap");
_Static_assert((uint64_t)kRunPolicySecondRunMaxUs + kRunPolicyBrakeMaxUs +
                       kRunPolicySkewUs <=
                   kFocRunSecondCapUs,
               "second run: T_run + B max + skew within FocRun's cap");

bool RunPolicyFocLimits(FocRunKind kind, uint32_t t_run_us, float v_max_m_s,
                        float a_decel_m_s2, RunPolicyFoc* out) {
  if (out == NULL) {
    return false;
  }
  const uint32_t t_run_max =
      kind == kFocRunKindFirst    ? (uint32_t)kRunPolicyFirstRunMaxUs
      : kind == kFocRunKindSecond ? (uint32_t)kRunPolicySecondRunMaxUs
                                  : 0U;
  if (t_run_max == 0U || t_run_us == 0U || t_run_us > t_run_max ||
      !isfinite(v_max_m_s) || !(v_max_m_s > 0) || !isfinite(a_decel_m_s2) ||
      !(a_decel_m_s2 > 0)) {
    return false;
  }
  // The speed as received, widened to double and never rounded down: the
  // budget is rounded up only into whole microseconds, so no
  // accepted B is shorter than the stop it must cover.
  const double v = (double)v_max_m_s;
  // B = ceil(v/a) + 3.1 s, refused above 6.6 s.
  const double stop_us = ceil(v * 1e6 / (double)a_decel_m_s2);
  if (!(stop_us <= (double)(kRunPolicyBrakeMaxUs - kRunPolicyBrakeFixedUs))) {
    return false;
  }
  const uint32_t brake = (uint32_t)stop_us + (uint32_t)kRunPolicyBrakeFixedUs;
  const uint64_t run = (uint64_t)t_run_us + brake + kRunPolicySkewUs;
  if (run > FocRunKindCapUs(kind)) {
    return false;
  }
  // (max(v, 0.5) + 0.055 m x 20 rad/s) x 1.2, rounded up into mm/s.
  const double trip = ceil(((v > .5 ? v : .5) * 1000.0 + 1100.0) * 6.0 / 5.0);
  if (!(trip <= (double)kRunPolicyTripMaxMmS)) {
    return false;
  }
  *out = (RunPolicyFoc){.brake_budget_us = brake,
                        .run_us = (uint32_t)run,
                        .trip_wheel_mm_s = (uint32_t)trip};
  return true;
}

bool RunPolicyTimeLimitReached(uint64_t clock_us, uint32_t t_run_us) {
  return clock_us >= t_run_us;
}

bool RunPolicyStartAligned(const uint32_t run_elapsed_us[2]) {
  return run_elapsed_us != NULL &&
         run_elapsed_us[0] < (uint32_t)kRunPolicyStartAlignUs &&
         run_elapsed_us[1] < (uint32_t)kRunPolicyStartAlignUs;
}

const float kRunPolicyFirstMinSpeedMS = .5f;
// The floor cap: no amplitude trip on a floor run.
const float kRunPolicyFirstMaxIqA = FOC_RUN_FLOOR_IQ_MAX_A;
// 60 m x 1.05 + the 0.85 m stop limit + 0.30 m + margin.
const float kRunPolicyFirstMaxDistanceM = 66;

bool RunPolicyArm(FocRunKind kind, float v_max_m_s, float a_decel_m_s2,
                  float iq_limit_a, RunPolicy* out) {
  RunPolicyFoc foc;
  if (out == NULL || kind != kFocRunKindFirst ||
      !(v_max_m_s >= kRunPolicyFirstMinSpeedMS) || !isfinite(iq_limit_a) ||
      !(iq_limit_a > 0) || !(iq_limit_a <= kRunPolicyFirstMaxIqA) ||
      !RunPolicyFocLimits(kind, (uint32_t)kRunPolicyFirstRunMaxUs, v_max_m_s,
                          a_decel_m_s2, &foc)) {
    return false;
  }
  *out = (RunPolicy){.kind = kind,
                     .t_run_us = (uint32_t)kRunPolicyFirstRunMaxUs,
                     .v_max_m_s = v_max_m_s,
                     .a_decel_m_s2 = a_decel_m_s2,
                     .max_distance_m = kRunPolicyFirstMaxDistanceM,
                     .foc = foc};
  return true;
}

// The 0.85 m approach, the 0.85 m stop limit and 0.30 m.
const float kRunPolicySecondExtraDistanceM = 2.0f;

bool RunPolicyArmSecond(float v_max_m_s, float a_decel_m_s2, float iq_limit_a,
                        float plan_start_goal_m, RunPolicy* out) {
  RunPolicyFoc foc;
  if (out == NULL || !isfinite(iq_limit_a) || !(iq_limit_a > 0) ||
      !(iq_limit_a <= kRunPolicyFirstMaxIqA) || !isfinite(plan_start_goal_m) ||
      !(plan_start_goal_m > 0) ||
      !RunPolicyFocLimits(kFocRunKindSecond, (uint32_t)kRunPolicySecondRunMaxUs,
                          v_max_m_s, a_decel_m_s2, &foc)) {
    return false;
  }
  *out = (RunPolicy){
      .kind = kFocRunKindSecond,
      .t_run_us = (uint32_t)kRunPolicySecondRunMaxUs,
      .v_max_m_s = v_max_m_s,
      .a_decel_m_s2 = a_decel_m_s2,
      .max_distance_m = plan_start_goal_m + kRunPolicySecondExtraDistanceM,
      .foc = foc};
  return true;
}

uint32_t RunPolicySupervisorLimitUs(uint32_t run_us) {
  const uint64_t limit = (uint64_t)run_us + kRunPolicySupervisorSlackUs;
  return limit > (uint64_t)kFocRunAbsoluteUs ? (uint32_t)kFocRunAbsoluteUs
                                             : (uint32_t)limit;
}
