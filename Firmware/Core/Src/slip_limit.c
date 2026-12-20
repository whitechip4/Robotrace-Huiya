#include "slip_limit.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool Positive(float x) { return isfinite(x) && x > 0.0f; }
static bool Period(uint32_t t) { return t < UINT32_C(0x80000000); }
static bool ConfigValid(const SlipLimitConfig* c) {
  return c && Positive(c->track_m) && Positive(c->enter_m_s) &&
         isfinite(c->exit_m_s) && c->exit_m_s >= 0.0f &&
         c->enter_m_s > c->exit_m_s && Positive(c->direction_min_m_s) &&
         Positive(c->max_torque_nm) && Positive(c->min_cap_nm) &&
         c->min_cap_nm <= c->max_torque_nm && Positive(c->attack_nm_s) &&
         Positive(c->recovery_nm_s) && isfinite(c->fallback_cap_nm) &&
         c->fallback_cap_nm >= c->min_cap_nm &&
         c->fallback_cap_nm <= c->max_torque_nm && Period(c->confirm_us) &&
         Period(c->clear_us) && Period(c->dropout_hold_us) &&
         Period(c->max_age_us) && Period(c->max_skew_us) &&
         Period(c->max_step_us) && c->max_step_us > 0;
}

static uint32_t AddTo(uint32_t x, uint32_t dt, uint32_t ceiling) {
  return x >= ceiling || dt >= ceiling - x ? ceiling : x + dt;
}

static float Slew(float x, float target, float rate, uint32_t dt) {
  // Positive overflow saturates toward the finite target, never escapes it.
  const float amount = rate * ((float)dt * 0.000001f);
  if (x < target) {
    return fminf(target, x + amount);
  }
  return fmaxf(target, x - amount);
}

bool SlipLimitInit(const SlipLimitConfig* config, SlipLimitState* state) {
  if (!ConfigValid(config) || !state) {
    return false;
  }
  memset(state, 0, sizeof(*state));
  state->initialized = true;
  for (unsigned j = 0; j < kSlipWheels; ++j) {
    state->wheel[j].cap_nm = config->max_torque_nm;
  }
  return true;
}

static bool StateValid(const SlipLimitConfig* c, const SlipLimitState* s) {
  if (!s || !s->initialized) {
    return false;
  }
  for (unsigned j = 0; j < kSlipWheels; ++j) {
    const SlipLimitWheelState* w = &s->wheel[j];
    if (!isfinite(w->cap_nm) || w->cap_nm < c->min_cap_nm ||
        w->cap_nm > c->max_torque_nm || w->suspect_us > c->confirm_us ||
        w->clear_us > c->clear_us || w->missing_us > c->dropout_hold_us) {
      return false;
    }
  }
  return true;
}

bool SlipLimitStep(const SlipLimitConfig* c, SlipLimitState* s,
                   const SlipLimitInput* in, SlipLimitOutput* out) {
  if (out) {
    memset(out, 0, sizeof(*out));
  }
  if (!out || !in || !ConfigValid(c) || !StateValid(c, s)) {
    return false;
  }
  for (unsigned j = 0; j < kSlipWheels; ++j) {
    if (!isfinite(in->requested_nm[j])) {
      return false;
    }
  }

  const uint32_t elapsed = in->now_us - s->last_us;
  const bool bad_time =
      s->have_time && (elapsed == 0 || elapsed > c->max_step_us);
  const uint32_t dt = s->have_time && !bad_time ? elapsed : 0;
  s->last_us = in->now_us;
  s->have_time = true;
  const uint32_t body_age = in->now_us - in->body_us;
  const uint32_t gyro_age = in->now_us - in->gyro_us;
  for (unsigned j = 0; j < kSlipWheels; ++j) {
    SlipLimitWheelState* w = &s->wheel[j];
    SlipLimitWheelOutput* o = &out->wheel[j];
    const float request = in->requested_nm[j];
    o->requested_nm = request;
    if (!c->enabled) {
      *w = (SlipLimitWheelState){.cap_nm = c->max_torque_nm};
      o->limited_nm = request;
      o->cap_nm = c->max_torque_nm;
      o->reason = kSlipReasonDisabled;
      continue;
    }
    const uint32_t wheel_age = in->now_us - in->wheel_us[j];
    const uint32_t oldest = body_age > gyro_age ? body_age : gyro_age;
    const uint32_t newest = body_age < gyro_age ? body_age : gyro_age;
    const uint32_t max_age = wheel_age > oldest ? wheel_age : oldest;
    const uint32_t min_age = wheel_age < newest ? wheel_age : newest;
    const bool numeric = !isfinite(in->body_vx_m_s) ||
                         !isfinite(in->gyro_rad_s) ||
                         !isfinite(in->wheel_m_s[j]);
    const float prediction = in->body_vx_m_s + (j == kSlipLeft ? -0.5f : 0.5f) *
                                                   c->track_m * in->gyro_rad_s;
    const float residual = in->wheel_m_s[j] - prediction;
    // Avoid overflowing diagnostics even for finite but unrepresentable inputs.
    const bool representable = isfinite(prediction) && isfinite(residual);
    o->evidence_valid =
        !bad_time && !numeric && representable && in->body_valid &&
        in->gyro_valid && in->wheel_valid[j] && in->independent_prediction &&
        max_age <= c->max_age_us && max_age - min_age <= c->max_skew_us;
    const uint32_t body_dt = in->body_us - w->body_us;
    const uint32_t wheel_dt = in->wheel_us[j] - w->wheel_us;
    const bool backward_sample =
        w->have_observation && (!Period(body_dt) || !Period(wheel_dt));
    const bool repeated =
        w->have_observation && (body_dt == 0 || wheel_dt == 0);
    uint32_t observation_dt = 0;
    if (w->have_observation && !repeated && !backward_sample) {
      observation_dt = body_dt < wheel_dt ? body_dt : wheel_dt;
    }
    if (backward_sample) {
      o->evidence_valid = false;
      o->reason |= kSlipReasonTime;
    }
    if (bad_time) {
      o->reason |= kSlipReasonTime;
    }
    if (numeric || !representable) {
      o->reason |= kSlipReasonNumeric;
    }
    if (!o->evidence_valid) {
      o->reason |= kSlipReasonUnavailable;
      w->active = false;
      w->have_observation = false;
      w->suspect_us = 0;
      w->clear_us = 0;
      const uint32_t previous_missing = w->missing_us;
      w->missing_us = AddTo(w->missing_us, dt, c->dropout_hold_us);
      // Split a boundary-straddling interval: only time after hold may slew.
      const uint32_t hold_remaining = c->dropout_hold_us - previous_missing;
      const uint32_t fallback_dt =
          dt > hold_remaining ? dt - hold_remaining : 0;
      if (w->missing_us < c->dropout_hold_us || bad_time) {
        o->reason |= kSlipReasonHold;
      } else {
        o->reason |= kSlipReasonFallback;
        const float rate =
            w->cap_nm < c->fallback_cap_nm ? c->recovery_nm_s : c->attack_nm_s;
        w->cap_nm = Slew(w->cap_nm, c->fallback_cap_nm, rate, fallback_dt);
      }
    } else if (repeated) {
      o->reason |= kSlipReasonRepeated | kSlipReasonHold;
      if (w->active) {
        o->reason |= kSlipReasonActive;
      }
    } else {
      o->observation_used = true;
      w->have_observation = true;
      w->body_us = in->body_us;
      w->wheel_us = in->wheel_us[j];
      w->missing_us = 0;
      o->predicted_m_s = prediction;
      o->residual_m_s = residual;
      o->directed_error_m_s =
          request == 0.0f ? 0.0f : copysignf(1.0f, request) * o->residual_m_s;
      float motion = o->predicted_m_s;
      if (fabsf(motion) < c->direction_min_m_s) {
        motion = in->wheel_m_s[j];
      }
      if (request != 0.0f) {
        const bool braking = fabsf(motion) >= c->direction_min_m_s &&
                             signbit(request) != signbit(motion);
        o->reason |= braking ? kSlipReasonBraking : kSlipReasonTraction;
      }
      if (o->directed_error_m_s > c->enter_m_s) {
        w->suspect_us = AddTo(w->suspect_us, observation_dt, c->confirm_us);
        w->clear_us = 0;
        if (!w->active && w->suspect_us >= c->confirm_us) {
          w->active = true;
          if (w->events < UINT32_MAX) {
            ++w->events;
          }
        }
      } else {
        w->suspect_us = 0;
        if (o->directed_error_m_s <= c->exit_m_s) {
          w->clear_us = AddTo(w->clear_us, observation_dt, c->clear_us);
          if (w->clear_us >= c->clear_us) {
            w->active = false;
          }
        } else {
          w->clear_us = 0;
        }
      }
      if (w->active) {
        o->reason |= kSlipReasonActive;
        if (o->directed_error_m_s > c->exit_m_s) {
          w->cap_nm = Slew(w->cap_nm, c->min_cap_nm, c->attack_nm_s, dt);
        }
      } else if (o->directed_error_m_s <= c->exit_m_s) {
        w->cap_nm = Slew(w->cap_nm, c->max_torque_nm, c->recovery_nm_s, dt);
      }
      if (w->suspect_us != 0 || o->directed_error_m_s > c->enter_m_s) {
        o->reason |= kSlipReasonSuspect;
      }
    }
    o->cap_nm = w->cap_nm;
    o->limited_nm = copysignf(fminf(fabsf(request), w->cap_nm), request);
    o->limited = fabsf(o->limited_nm) < fabsf(request);
    if (o->limited) {
      o->reason |= kSlipReasonLimited;
    }
    o->events = w->events;
  }
  return true;
}
