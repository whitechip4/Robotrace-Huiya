#include "run_gate.h"

#include <math.h>
#include <stddef.h>

const float kRunGateStopYawTimeConstantS = .020f;

RunGateDistances RunGateDistancesMm(const RunGate* run) {
  return (RunGateDistances){.gates = run->gates,
                            .start_mm = (int32_t)lroundf(run->start_m * 1000.f),
                            .goal_mm = (int32_t)lroundf(run->goal_m * 1000.f)};
}

bool RunGateInit(RunGate* r, const RunGateConfig* c) {
  if (r == NULL || c == NULL || !isfinite(c->min_gate_spacing_m) ||
      c->min_gate_spacing_m <= 0 || !isfinite(c->clear_goal_m) ||
      c->clear_goal_m <= 0 || !isfinite(c->stop_limit_m) ||
      c->stop_limit_m <= c->clear_goal_m || !isfinite(c->stopped_speed_m_s) ||
      c->stopped_speed_m_s <= 0 || !isfinite(c->stopped_yaw_rad_s) ||
      c->stopped_yaw_rad_s <= 0 || !isfinite(c->distance_tolerance_m) ||
      c->distance_tolerance_m < 0 ||
      c->distance_tolerance_m >= c->clear_goal_m || c->hold_us == 0 ||
      c->max_step_us == 0 || c->max_event_age_us == 0) {
    return false;
  }
  *r = (RunGate){.config = *c, .initialized = true};
  return true;
}

static bool Fail(RunGate* r, RunGateFault fault) {
  if (r->fault == kGateNoFault) {
    r->fault = fault;
  }
  r->phase = kGateFault;
  r->stop_requested = true;
  return false;
}

static void ObserveStopYaw(RunGate* r, float yaw, uint64_t dt) {
  if (!r->have_stop_yaw) {
    r->stop_yaw_rad_s = yaw;
    r->have_stop_yaw = true;
  } else {
    const float dt_s = (float)dt / 1000000.0f;
    const float alpha = dt_s / (kRunGateStopYawTimeConstantS + dt_s);
    r->stop_yaw_rad_s = (1 - alpha) * r->stop_yaw_rad_s + alpha * yaw;
  }
}

bool RunGateCaptureLost(RunGate* r, uint32_t id) {
  if (r == NULL || !r->initialized || r->phase == kGateFault) {
    return false;
  }
  // a dropped group is counted, never a
  // stop, before the Goal as after it.
  if (r->phase < kGateClearing) {
    ++r->losses_before_goal;
  } else {
    ++r->losses_after_goal;
  }
  if (id > r->last_event_id) {
    r->last_event_id = id;
  }
  return true;
}

bool RunGateStep(RunGate* r, const MarkerEvent* e, float distance, float speed,
                 float yaw, uint64_t now, bool valid) {
  if (r == NULL || !r->initialized) {
    return false;
  }
  const bool motion = isfinite(distance) && isfinite(speed) && isfinite(yaw);
  if (r->phase == kGateFault) {
    // RunStop still brakes after an overrun and needs live yaw evidence.
    // The gate's phase, fault, geometry and hold stay latched.
    if (r->fault == kGateOverrun && motion && now > r->now_us) {
      ObserveStopYaw(r, yaw, now - r->now_us);
      r->now_us = now;
    }
    return false;
  }
  // data integrity is counted, never a stop.
  if (!valid || (e != NULL && !e->valid)) {
    ++r->invalid_steps;
  }
  if (!motion) {
    ++r->nonfinite_steps;
  }
  const bool in_order = !r->have_step || now > r->now_us;
  if (!in_order) {
    ++r->disordered_steps;
  } else if (r->have_step && now - r->now_us > r->config.max_step_us) {
    ++r->late_steps;
  }
  if (e != NULL && e->valid && e->kind != kMarkerNone &&
      e->id != r->last_event_id) {
    r->last_event_passed_gate = false;
    if (e->kind < kMarkerCorner || e->kind > kMarkerRejected ||
        !isfinite(e->position_m)) {
      ++r->malformed_events;  // Nothing usable in it; its ID is consumed.
      r->last_event_id = e->id;
    } else {
      if (e->confirmed_us > now || e->detected_us > e->confirmed_us) {
        ++r->malformed_events;  // Odd times only: the event is still used.
      }
      if (e->id != r->last_event_id + 1U) {
        ++r->sequence_gaps;
      }
      if (e->confirmed_us <= now &&
          now - e->confirmed_us > r->config.max_event_age_us) {
        ++r->expired_events;  // Late: counted, still used.
      }
      r->last_event_id = e->id;
      if (e->kind == kMarkerGate) {
        if (r->phase == kGateSeekingStart) {
          r->start_m = e->position_m;
          r->phase = kGateRunning;
          ++r->gates;
        } else if (r->phase == kGateRunning &&
                   e->position_m - r->start_m >= r->config.min_gate_spacing_m) {
          if (r->goal_skip_remaining != 0) {
            --r->goal_skip_remaining;
            r->last_event_passed_gate = true;
          } else {
            r->goal_m = e->position_m;
            r->phase = kGateClearing;
            ++r->gates;
          }
        }
      }
    }
  }
  if (!motion) {
    if (r->phase >= kGateClearing) {
      // After the Goal the stop is the planned move, not a new condition:
      // without a usable distance the stop request is kept.
      r->stop_requested = true;
    }
    return true;  // Nothing of this step's motion is used.
  }
  // A step whose time does not move forward is still used, with no time
  // passing: a clock that stays or goes back never holds the stop request or
  // the Overrun back. The base stays at the last forward time, so
  // the next step does not count the same span twice.
  if (r->have_step && r->phase < kGateBraking &&
      distance + r->config.distance_tolerance_m < r->previous_m) {
    ++r->reversals;  // The furthest distance is kept.
  }
  const uint64_t dt = r->have_step && in_order ? now - r->now_us : 0;
  if (in_order) {
    r->now_us = now;
  }
  r->previous_m = r->have_step ? fmaxf(distance, r->previous_m) : distance;
  r->have_step = true;
  ObserveStopYaw(r, yaw, dt);
  if (r->phase >= kGateClearing) {
    const float passed = distance - r->goal_m;
    if (passed > r->config.stop_limit_m) {
      return Fail(r, kGateOverrun);
    }
    // the distance going back a little after
    // the Goal (a stop, a lift) is counted, never a fault; the stop request
    // and the stop evidence go on.
    const bool rolled_back =
        r->phase >= kGateBraking &&
        passed < (r->brake_now ? 0.f : r->config.clear_goal_m);
    if (rolled_back) {
      ++r->rollbacks;
    }
    if (r->brake_now || rolled_back || passed >= r->config.clear_goal_m) {
      r->stop_requested = true;
      if (r->phase == kGateDone) {
        return true;
      }
      if ((r->hold_from_first_still && r->phase == kGateHolding) ||
          (fabsf(speed) < r->config.stopped_speed_m_s &&
           fabsf(r->stop_yaw_rad_s) < r->config.stopped_yaw_rad_s)) {
        // First stopped sample establishes the start and counts no prior dt.
        // Only the legacy continuous hold limits each step's time.
        const uint64_t held =
            r->hold_from_first_still || dt < r->config.max_step_us
                ? dt
                : r->config.max_step_us;
        r->hold_us = r->phase == kGateHolding ? r->hold_us + held : 0;
        r->phase = r->hold_us >= r->config.hold_us ? kGateDone : kGateHolding;
      } else {
        r->hold_us = 0;
        r->phase = kGateBraking;
      }
    }
  }
  return true;
}
