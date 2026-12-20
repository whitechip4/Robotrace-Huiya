#include "run_stop.h"

#include <math.h>
#include <stddef.h>

const float kRunStopProgressM = .010f;
const float kRunStopProgressTargetMS = .2f;
// The stop condition of run_markers.c (both wheels, the low-passed yaw).
const float kRunStopStillWheelMS = .005f;
const float kRunStopStillYawRadS = .02f;

static const uint32_t kCutMask =
    RUN_STOP_BIT(kRunStopWheelStale) | RUN_STOP_BIT(kRunStopReverse) |
    RUN_STOP_BIT(kRunStopControlLate) | RUN_STOP_BIT(kRunStopSupervisorCut) |
    RUN_STOP_BIT(kRunStopFocProtection) | RUN_STOP_BIT(kRunStopFocDeadline) |
    RUN_STOP_BIT(kRunStopInvalidInput);
static const uint32_t kBrakeMask =
    RUN_STOP_BIT(kRunStopGoal) | RUN_STOP_BIT(kRunStopLineLost) |
    RUN_STOP_BIT(kRunStopOptics) | RUN_STOP_BIT(kRunStopNoProgress) |
    RUN_STOP_BIT(kRunStopDistanceLimit) | RUN_STOP_BIT(kRunStopTimeLimit) |
    RUN_STOP_BIT(kRunStopImuStale) | RUN_STOP_BIT(kRunStopButton) |
    RUN_STOP_BIT(kRunStopSupervisorBrake) | RUN_STOP_BIT(kRunStopMarkerLatch) |
    RUN_STOP_BIT(kRunStopGateFault);
// A stop causes these, so they are only counted once braking has started.
static const uint32_t kCountedMask = RUN_STOP_BIT(kRunStopLineLost) |
                                     RUN_STOP_BIT(kRunStopOptics) |
                                     RUN_STOP_BIT(kRunStopNoProgress);

bool RunStopInit(RunStop* s, const RunPolicy* p) {
  if (s == NULL || p == NULL || p->t_run_us == 0 || !isfinite(p->v_max_m_s) ||
      !(p->v_max_m_s > 0) || !isfinite(p->a_decel_m_s2) ||
      !(p->a_decel_m_s2 > 0) || !isfinite(p->max_distance_m) ||
      !(p->max_distance_m > 0)) {
    return false;
  }
  *s = (RunStop){.policy = *p, .initialized = true};
  return true;
}

static RunStopReason Lowest(uint32_t mask) {
  for (unsigned r = 0; r < (unsigned)kRunStopReasonCount; ++r) {
    if ((mask & RUN_STOP_BIT(r)) != 0U) {
      return (RunStopReason)r;
    }
  }
  return kRunStopNone;
}

static void Fault(RunStop* s, uint32_t reasons) {
  s->fault_reasons |= reasons;
  s->normal = false;
  if (s->fault_reason == kRunStopNone) {
    s->fault_reason = Lowest(reasons);
  }
}

static RunStopState Off(RunStop* s, RunStopReason reason) {
  if (reason != kRunStopHoldDone) {
    Fault(s, RUN_STOP_BIT(reason));
  }
  s->state = kRunStopOff;
  s->off_reason = reason;
  s->off_us = s->now_us;
  return s->state;
}

static bool Valid(const RunStop* s, const RunStopInput* in) {
  return in != NULL && isfinite(in->wheel_m_s[0]) &&
         isfinite(in->wheel_m_s[1]) && isfinite(in->yaw_rad_s) &&
         isfinite(in->distance_m) && isfinite(in->speed_target_m_s) &&
         (!in->start_seen || isfinite(in->start_m)) &&
         (!s->have_step || in->now_us >= s->now_us);
}

// The reasons this module finds itself: the time limit, the distance limit
// and (Running only) not advancing.: no Start is no stop;
// the run goes on, and the distance limit counts from T0 until Start is seen
// (the time limit always counts from T0).
static uint32_t Detect(RunStop* s, const RunStopInput* in) {
  const RunPolicy* p = &s->policy;
  uint32_t found = 0;
  if (RunPolicyTimeLimitReached(s->now_us, p->t_run_us)) {
    found |= RUN_STOP_BIT(kRunStopTimeLimit);
  }
  const float from_m = in->start_seen ? in->start_m : 0;
  if (in->distance_m - from_m > p->max_distance_m) {
    found |= RUN_STOP_BIT(kRunStopDistanceLimit);
  }
  // Not advancing: the anchor moves on each 10 mm of progress, so a trip is
  // 2 s with under 10 mm (never earlier than the 2 s window of the spec).
  if (s->state != kRunStopRunning ||
      s->now_us < (uint64_t)kRunStopCaptureWindowUs ||
      !(in->speed_target_m_s >= kRunStopProgressTargetMS)) {
    s->progress_armed = false;
  } else if (!s->progress_armed ||
             in->distance_m - s->progress_m >= kRunStopProgressM) {
    s->progress_armed = true;
    s->progress_us = s->now_us;
    s->progress_m = in->distance_m;
  } else if (s->now_us - s->progress_us >= (uint64_t)kRunStopProgressWindowUs) {
    found |= RUN_STOP_BIT(kRunStopNoProgress);
  }
  return found;
}

static uint64_t SlotBrakeTimeUs(const RunPolicy* policy, float speed_m_s) {
  const double speed = (double)fminf(speed_m_s, policy->v_max_m_s);
  return (uint64_t)ceil(speed * 1e6 / (double)policy->a_decel_m_s2);
}

static const uint64_t kExtraGoalTravelUs =
    kRunStopGoalHoldUs - kRunStopFaultHoldUs;

float RunStopGoalBrakeTimeLimit(const RunPolicy* policy, float entry_m_s) {
  return (
      float)((double)(SlotBrakeTimeUs(policy, entry_m_s) + kExtraGoalTravelUs) *
             1e-6);
}

// The first braking reason: t_req and v_req once, then D_still and D_off.
static void Request(RunStop* s, const RunStopInput* in, uint32_t brake) {
  const RunPolicy* p = &s->policy;
  s->state = kRunStopBraking;
  s->request_reason = Lowest(brake);
  s->normal = true;
  const uint32_t faults = brake & ~RUN_STOP_BIT(kRunStopGoal);
  if (faults != 0U) {
    Fault(s, faults);
  }
  s->t_req_us = s->now_us;
  s->v_req_m_s = fabsf((in->wheel_m_s[0] + in->wheel_m_s[1]) * .5f);
  // The same expression as B in RunPolicyFocLimits, so D_off - t_req <= B.
  const uint64_t stop_us = SlotBrakeTimeUs(p, s->v_req_m_s);
  s->still_deadline_us = s->t_req_us + stop_us +
                         (uint64_t)kRunStopBrakeDelayUs +
                         (uint64_t)kRunStopMarginUs;
  s->off_deadline_us = s->still_deadline_us + (uint64_t)kRunStopGoalHoldUs +
                       (uint64_t)kRunStopOffDelayUs +
                       (uint64_t)kRunStopMarginUs;
  if (s->normal && p->kind == kFocRunKindSecond &&
      isfinite(in->goal_brake_time_s) && in->goal_brake_time_s > 0) {
    // A slow centred stop can take longer than braking at the slot rate.
    // Use time left by the existing Goal hold budget. The actual hold,
    // Off deadline and FOC run budget remain unchanged.
    const double available =
        (double)(s->still_deadline_us - s->t_req_us + kExtraGoalTravelUs);
    const uint64_t expected =
        (uint64_t)fmin(available, ceil((double)in->goal_brake_time_s * 1e6) +
                                      kRunStopBrakeDelayUs + kRunStopMarginUs);
    if (s->t_req_us + expected > s->still_deadline_us) {
      s->still_deadline_us = s->t_req_us + expected;
    }
  }
}

RunStopState RunStopStep(RunStop* s, const RunStopInput* in) {
  if (s == NULL || !s->initialized) {
    return kRunStopOff;
  }
  if (s->state == kRunStopOff) {
    return s->state;
  }
  if (!Valid(s, in)) {
    // Off at the period's time when it moves forward; a clock going back
    // keeps the last good time.
    if (in != NULL && in->now_us > s->now_us) {
      s->now_us = in->now_us;
    }
    s->have_step = true;
    return Off(s, kRunStopInvalidInput);
  }
  s->now_us = in->now_us;
  s->have_step = true;
  // The first/Off reason still follows the stop priority below. Keep other
  // reasons from the same period for the record, even when a cut wins.
  const uint32_t observed =
      in->reasons & (kCutMask | kBrakeMask) & ~RUN_STOP_BIT(kRunStopGoal);
  s->fault_reasons |=
      s->state == kRunStopRunning ? observed : observed & ~kCountedMask;
  // (1) A reason that cannot brake.
  const uint32_t cut = in->reasons & kCutMask;
  if (cut != 0U) {
    return Off(s, Lowest(cut));
  }
  if (in->second_press && s->state != kRunStopRunning) {
    return Off(s, kRunStopButton);
  }
  // (2) The deadlines: before a completion in the same period.
  if (s->state == kRunStopBraking && s->now_us >= s->still_deadline_us) {
    return Off(s, kRunStopStillMissed);
  }
  if (s->state != kRunStopRunning && s->now_us >= s->off_deadline_us) {
    return Off(s, kRunStopHoldMissed);
  }
  // (3) New braking reasons.
  const uint32_t brake = (in->reasons | Detect(s, in)) & kBrakeMask;
  if (s->state == kRunStopRunning) {
    if (brake != 0U) {
      Request(s, in, brake);
    } else if (in->core_reason != kRunStopNone) {
      Request(s, in, RUN_STOP_BIT(in->core_reason));
      s->core_stop = true;
    }
  } else {
    if ((brake & kCountedMask) != 0U) {
      ++s->ignored;
    }
    const uint32_t faults = brake & ~kCountedMask & ~RUN_STOP_BIT(kRunStopGoal);
    if (faults != 0U) {
      Fault(s, faults);
      s->core_stop = false;
    }
  }
  if (s->state == kRunStopRunning) {
    return s->state;
  }
  if (s->core_stop && in->core_reason != kRunStopNone &&
      in->core_reason != kRunStopGoal) {
    Fault(s, RUN_STOP_BIT(in->core_reason));
  }
  if (s->core_stop && s->normal) {
    if (in->core_still) {
      s->state = kRunStopHolding;
    }
    return in->core_done ? Off(s, kRunStopHoldDone) : s->state;
  }
  // (4) The hold. A normal Goal: t_hold from the first stillness, braked,
  // whatever moves after it. Abnormal: continuous stillness.
  const bool still = fabsf(in->wheel_m_s[0]) < kRunStopStillWheelMS &&
                     fabsf(in->wheel_m_s[1]) < kRunStopStillWheelMS &&
                     fabsf(in->yaw_rad_s) < kRunStopStillYawRadS;
  if (still && !s->still) {
    s->still_since_us = s->now_us;
  }
  s->still = still;
  if (still) {
    s->state = kRunStopHolding;
    if (!s->have_first_still) {
      s->have_first_still = true;
      s->first_still_us = s->now_us;
    }
  }
  const uint64_t hold = (uint64_t)kRunStopFaultHoldUs;
  const bool held =
      s->state == kRunStopHolding &&
      (s->normal ? s->now_us - s->first_still_us >= hold
                 : still && s->now_us - s->still_since_us >= hold);
  if (held) {
    return Off(s, kRunStopHoldDone);
  }
  return s->state;
}
