#include "ground_move.h"

#include <math.h>
#include <stddef.h>

#include "fast_code.h"
static const float kTau = 6.283185307179586f;
const GroundMoveConfig kGroundMoveDefaultConfig = {
    .counts_per_rev = 4096,
    .radius_m = .014f,
    .max_speed_m_s = .1f,
    .accel_m_s2 = .3f,
    .decel_m_s2 = .3f,
    .limit_m = .30f,
    .brake_margin_m = .01f,
    .correction_gain_s = 2,
    .correction_limit_m_s = .02f,
    .difference_limit_m = .03f,
    .reverse_limit_m = .005f,
    .terminal_reference_m_s = .007f,
    .quiet_speed_m_s = .02f,
    .timeout_us = 5000000,
    .max_age_us = 2000,
    .quiet_us = 20000,
    .encoder_sign = {-1, 1}};
static inline __attribute__((always_inline)) bool Positive(float x) {
  return isfinite(x) && x > 0;
}
// Every caller is downstream of finite configuration/input validation.
// Avoid out-of-line libm NaN handling on this fixed-deadline path.
static inline __attribute__((always_inline)) float FiniteMin(float a, float b) {
  return a < b ? a : b;
}
static inline __attribute__((always_inline)) float FiniteMax(float a, float b) {
  return a > b ? a : b;
}
static inline __attribute__((always_inline)) float Clamp(float x, float lo,
                                                         float hi) {
  return FiniteMin(hi, FiniteMax(lo, x));
}
static inline __attribute__((always_inline)) bool Finish(
    GroundMove* s, GroundMoveReason reason, bool fault) {
  s->output.phase = fault ? kGroundMoveFault : kGroundMoveDone;
  s->output.reason = reason;
  s->output.off = true;
  s->output.reference_m_s[0] = s->output.reference_m_s[1] = 0;
  s->output.base_reference_m_s = s->output.correction_m_s = 0;
  return !fault;
}
static inline __attribute__((always_inline)) bool Valid(
    const GroundMoveConfig* c, const GroundMoveInput* in, uint64_t now) {
  return in && in->valid && in->generation && in->sampled_us <= now &&
         now - in->sampled_us <= c->max_age_us && isfinite(in->speed_m_s[0]) &&
         isfinite(in->speed_m_s[1]);
}
bool GroundMoveInit(GroundMove* s, const GroundMoveConfig* c) {
  if (!s || !c || c->counts_per_rev < 64 || c->counts_per_rev > 65536 ||
      !Positive(c->radius_m) || !Positive(c->max_speed_m_s) ||
      c->max_speed_m_s > .3f || !Positive(c->accel_m_s2) ||
      c->accel_m_s2 > 1.0f || !Positive(c->decel_m_s2) ||
      c->decel_m_s2 > 1.0f || !Positive(c->limit_m) || c->limit_m > .30f ||
      !Positive(c->brake_margin_m) || c->brake_margin_m >= c->limit_m ||
      !Positive(c->correction_gain_s) || !Positive(c->correction_limit_m_s) ||
      c->correction_limit_m_s > .02f || !Positive(c->difference_limit_m) ||
      c->difference_limit_m > .03f || !Positive(c->reverse_limit_m) ||
      c->reverse_limit_m > .005f || !Positive(c->terminal_reference_m_s) ||
      c->terminal_reference_m_s >= c->max_speed_m_s ||
      !Positive(c->quiet_speed_m_s) || !c->timeout_us ||
      c->timeout_us > 5000000 || !c->max_age_us || c->max_age_us > 2000 ||
      !c->quiet_us || (c->encoder_sign[0] != 1 && c->encoder_sign[0] != -1) ||
      (c->encoder_sign[1] != 1 && c->encoder_sign[1] != -1)) {
    return false;
  }
  const float meters_per_count = kTau * c->radius_m / (float)c->counts_per_rev;
  const float stop_distance_factor = 1.0f / (2 * c->decel_m_s2);
  if (!Positive(meters_per_count) || !Positive(stop_distance_factor)) {
    return false;
  }
  *s = (GroundMove){.config = *c,
                    .meters_per_count = meters_per_count,
                    .stop_distance_factor = stop_distance_factor,
                    .initialized = true};
  s->output.remaining_m = c->limit_m;
  s->output.off = true;
  return true;
}
HUIYA_FAST_CODE bool GroundMoveStart(GroundMove* s, const GroundMoveInput* in,
                                     uint64_t now) {
  if (!s || !s->initialized || s->output.phase != kGroundMoveIdle ||
      !Valid(&s->config, in, now) || !in->permit) {
    return false;
  }
  s->started_us = s->last_us = now;
  s->last_sample_us = in->sampled_us;
  s->generation = in->generation;
  for (unsigned side = 0; side < 2; ++side) {
    s->previous_count[side] = in->encoder_count[side];
  }
  s->output.phase = kGroundMoveDrive;
  s->output.off = false;
  return true;
}
HUIYA_FAST_CODE bool GroundMoveStep(GroundMove* s, const GroundMoveInput* in,
                                    uint64_t now, GroundMoveOutput* out) {
  if (!out) {
    return false;
  }
  *out = (GroundMoveOutput){.off = true};
  if (!s || !s->initialized) {
    return false;
  }
  if (s->output.phase == kGroundMoveDone ||
      s->output.phase == kGroundMoveFault) {
    *out = s->output;
    return s->output.phase != kGroundMoveFault;
  }
  if (s->output.phase == kGroundMoveIdle) {
    *out = s->output;
    return true;
  }
  const GroundMoveConfig* c = &s->config;
  bool ok = true;
  if (!in || !in->valid) {
    ok = Finish(s, kGroundMoveInvalidInput, true);
    goto done;
  }
  if (!in->permit) {
    ok = Finish(s, kGroundMovePermit, false);
    goto done;
  }
  if (!Valid(c, in, now) || in->sampled_us <= s->last_sample_us ||
      !in->generation ||
      (uint32_t)(in->generation - s->generation) >= 0x80000000U ||
      in->generation == s->generation) {
    ok = Finish(s, kGroundMoveStale, true);
    goto done;
  }
  if (now <= s->last_us || now - s->started_us >= c->timeout_us ||
      now - s->last_us > 10000U) {
    ok = Finish(s, kGroundMoveTiming, true);
    goto done;
  }
  const float dt = (float)(uint32_t)(now - s->last_us) * .000001f;
  s->last_us = now;
  s->last_sample_us = in->sampled_us;
  s->generation = in->generation;
  for (unsigned side = 0; side < 2; ++side) {
    const uint16_t raw =
        (uint16_t)(in->encoder_count[side] - s->previous_count[side]);
    const int32_t delta = raw < 32768 ? (int32_t)raw : (int32_t)raw - 65536;
    if (delta > 256 || delta < -256) {
      ok = Finish(s, kGroundMoveInvalidInput, true);
      goto done;
    }
    s->previous_count[side] = in->encoder_count[side];
    s->counts[side] += delta * c->encoder_sign[side];
    s->output.distance_m[side] = (float)s->counts[side] * s->meters_per_count;
  }
  s->output.remaining_m =
      c->limit_m - FiniteMax(s->output.distance_m[0], s->output.distance_m[1]);
  for (unsigned side = 0; side < 2; ++side) {
    if (s->output.distance_m[side] <= -c->reverse_limit_m) {
      ok = Finish(s, kGroundMoveReverse, true);
      goto done;
    }
    if (s->output.distance_m[side] >= c->limit_m) {
      ok = Finish(s, kGroundMoveDistanceLimit, false);
      goto done;
    }
  }
  const float difference = s->output.distance_m[0] - s->output.distance_m[1];
  if (fabsf(difference) > c->difference_limit_m) {
    ok = Finish(s, kGroundMoveMismatch, true);
    goto done;
  }

  const float speed = FiniteMax(s->output.base_reference_m_s,
                                FiniteMax(in->speed_m_s[0], in->speed_m_s[1]));
  if (s->output.remaining_m <=
      speed * speed * s->stop_distance_factor + c->brake_margin_m) {
    s->output.phase = kGroundMoveBrake;
  }
  if (s->output.phase == kGroundMoveBrake) {
    s->output.base_reference_m_s =
        FiniteMax(0, s->output.base_reference_m_s - c->decel_m_s2 * dt);
  } else {
    s->output.base_reference_m_s = FiniteMin(
        c->max_speed_m_s, s->output.base_reference_m_s + c->accel_m_s2 * dt);
  }
  const float bound =
      FiniteMin(c->correction_limit_m_s, s->output.base_reference_m_s);
  s->output.correction_m_s =
      Clamp(difference * c->correction_gain_s, -bound, bound);
  s->output.reference_m_s[0] =
      Clamp(s->output.base_reference_m_s - s->output.correction_m_s, 0,
            c->max_speed_m_s);
  s->output.reference_m_s[1] =
      Clamp(s->output.base_reference_m_s + s->output.correction_m_s, 0,
            c->max_speed_m_s);
  s->output.terminal_stop =
      s->output.phase == kGroundMoveBrake &&
      s->output.base_reference_m_s <= c->terminal_reference_m_s;
  if (s->output.terminal_stop &&
      fabsf(in->speed_m_s[0]) <= c->quiet_speed_m_s &&
      fabsf(in->speed_m_s[1]) <= c->quiet_speed_m_s) {
    if (!s->quiet) {
      s->quiet = true;
      s->quiet_since_us = now;
    }
    if (now - s->quiet_since_us >= c->quiet_us) {
      ok = Finish(s, kGroundMoveStopped, false);
    }
  } else {
    s->quiet = false;
  }
done:
  *out = s->output;
  return ok;
}
