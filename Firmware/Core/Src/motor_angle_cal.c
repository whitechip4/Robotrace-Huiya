#include "motor_angle_cal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
static const float kTau = 6.2831853071795864769f;
static float Target(unsigned index) {
  return (float)(index <= 12U ? index : 24U - index) * (kTau / 6.0f);
}
static float Wrap(float x) {
  x = fmodf(x + kTau / 2, kTau);
  if (x < 0) {
    x += kTau;
  }
  return x - kTau / 2;
}
bool MotorAngleCalInit(MotorAngleCal* s, const MotorAngleCalConfig* c,
                       uint64_t now, uint16_t count) {
  if (!s || !c || c->counts_per_rev < 64 || !c->expected_pole_pairs ||
      c->move_us < 10000 || c->hold_us < 10000 || c->collect_us > c->hold_us ||
      c->collect_us < 1000 || c->minimum_samples < 16 || !c->maximum_span ||
      !isfinite(c->slope_tolerance) || c->slope_tolerance <= 0 ||
      c->slope_tolerance > .1f || !isfinite(c->maximum_rms_rad) ||
      c->maximum_rms_rad <= 0 || !isfinite(c->maximum_residual_rad) ||
      c->maximum_residual_rad <= 0 || !isfinite(c->maximum_hysteresis_rad) ||
      c->maximum_hysteresis_rad <= 0) {
    return false;
  }
  *s = (MotorAngleCal){.config = *c,
                       .entered_us = now,
                       .previous_us = now,
                       .previous_count = count,
                       .started_us = now,
                       .initialized = true};
  s->report.reference_count = count;
  s->report.capture_revision = kMotorHallCaptureRevision;
  return true;
}
bool MotorAngleCalStart(MotorAngleCal* s, uint64_t now, uint16_t count) {
  if (!s || !s->initialized || s->report.count || s->progress.point_index ||
      s->sample_count) {
    return false;
  }
  s->entered_us = s->previous_us = s->started_us = now;
  s->previous_count = count;
  s->report.reference_count = count;
  return true;
}
static bool Adjacent(uint8_t mask) {
  unsigned n = 0;
  uint8_t first = 0, second = 0;
  for (uint8_t code = 1; code < 7; ++code) {
    if (mask & (1U << code)) {
      if (n++ == 0) {
        first = code;
      } else {
        second = code;
      }
    }
  }
  if (n <= 1) {
    return n == 1;
  }
  const uint8_t difference = (uint8_t)(first ^ second);
  return n == 2 && difference && !(difference & (difference - 1U));
}
bool MotorAngleCalAnalyze(MotorAngleCal* s) {
  if (!s || !s->initialized || !s->progress.done || s->report.count != 25U) {
    return false;
  }
  MotorAngleCalReport* r = &s->report;
  double mx = 0, my = 0, num = 0, den = 0;
  for (unsigned i = 0; i < 25; ++i) {
    mx += (double)r->points[i].encoder_mean;
    my += (double)r->points[i].target_rad;
  }
  mx /= 25;
  my /= 25;
  for (unsigned i = 0; i < 25; ++i) {
    const double x = (double)r->points[i].encoder_mean - mx,
                 y = (double)r->points[i].target_rad - my;
    num += x * y;
    den += x * x;
  }
  const double slope = den > 0 ? num / den : 0;
  r->encoder_sign = slope >= 0 ? 1 : -1;
  r->pole_pairs_estimate =
      (float)(fabs(slope) * (double)s->config.counts_per_rev / (double)kTau);
  if (!isfinite(r->pole_pairs_estimate) ||
      fabsf(r->pole_pairs_estimate - s->config.expected_pole_pairs) >
          s->config.expected_pole_pairs * s->config.slope_tolerance) {
    r->quality_flags |= kMotorAngleCalSlope;
  }
  const float scale = (float)r->encoder_sign *
                      (float)s->config.expected_pole_pairs * kTau /
                      (float)s->config.counts_per_rev;
  double sine = 0, cosine = 0;
  for (unsigned i = 0; i < 25; ++i) {
    const float offset =
        Wrap(r->points[i].target_rad - scale * r->points[i].encoder_mean);
    sine += sin(offset);
    cosine += cos(offset);
  }
  r->electrical_offset_rad = (float)atan2(sine, cosine);
  double squares = 0;
  for (unsigned i = 0; i < 25; ++i) {
    MotorAngleCalPoint* p = &r->points[i];
    const float alpha =
        (2 * p->phase_mean_a[0] - p->phase_mean_a[1] - p->phase_mean_a[2]) / 3;
    const float beta =
        (p->phase_mean_a[1] - p->phase_mean_a[2]) * .57735026919f;
    p->field_mean_rad = atan2f(beta, alpha);
    p->field_magnitude_a = hypotf(alpha, beta);
    p->field_angle_error_rad = Wrap(p->field_mean_rad - p->target_rad);
    p->residual_rad = Wrap(p->target_rad - scale * p->encoder_mean -
                           r->electrical_offset_rad);
    const float error = fabsf(p->residual_rad);
    squares += (double)error * (double)error;
    if (error > r->max_residual_rad) {
      r->max_residual_rad = error;
    }
    if (i < 12) {
      const float hysteresis = fabsf(
          Wrap(scale * (p->encoder_mean - r->points[24U - i].encoder_mean)));
      if (hysteresis > r->max_hysteresis_rad) {
        r->max_hysteresis_rad = hysteresis;
      }
    }
  }
  r->rms_rad = (float)sqrt(squares / 25);
  r->closure_rad = fabsf(
      Wrap(scale * (r->points[24].encoder_mean - r->points[0].encoder_mean)));
  if (r->rms_rad > s->config.maximum_rms_rad ||
      r->max_residual_rad > s->config.maximum_residual_rad) {
    r->quality_flags |= kMotorAngleCalResidual;
  }
  if (r->max_hysteresis_rad > s->config.maximum_hysteresis_rad) {
    r->quality_flags |= kMotorAngleCalHysteresis;
  }
  if (r->hall_mask != 0x7eU) {
    r->quality_flags |= kMotorAngleCalHall;
  }
  uint8_t next[8] = {0}, previous[8] = {0};
  float prior_encoder = r->points[0].encoder_mean;
  for (unsigned i = 0; i < r->transition_count; ++i) {
    MotorAngleCalTransition* t = &r->transitions[i];
    const float motion = ((float)t->encoder - prior_encoder) * r->encoder_sign;
    prior_encoder = (float)t->encoder;
    const uint8_t difference = (uint8_t)(t->from_code ^ t->to_code);
    if (!difference || (difference & (difference - 1U))) {
      ++r->hall_sequence_errors;
    }
    t->direction_uncertain = fabsf(motion) < 3;
    if (t->direction_uncertain) {
      continue;  // Same-boundary motion has uncertain direction.
    }
    const uint8_t from = motion > 0 ? t->from_code : t->to_code;
    const uint8_t to = motion > 0 ? t->to_code : t->from_code;
    if ((next[from] && next[from] != to) ||
        (previous[to] && previous[to] != from)) {
      ++r->hall_sequence_errors;
    }
    next[from] = to;
    previous[to] = from;
  }
  uint8_t code = 1;
  for (unsigned i = 0; i < 6; ++i) {
    if (!next[code] || !previous[code]) {
      ++r->hall_sequence_errors;
    }
    code = next[code];
    if (code == 1 && i < 5) {
      ++r->hall_sequence_errors;
    }
  }
  if (code != 1) {
    ++r->hall_sequence_errors;
  }
  if (r->hall_sequence_errors || r->transition_count < 12U) {
    r->quality_flags |= kMotorAngleCalHall;
  }
  for (unsigned i = 0; i < 25; ++i) {
    for (unsigned j = i + 1; j < 25; ++j) {
      if (fabsf(Wrap(r->points[i].target_rad - r->points[j].target_rad)) <
          .001f) {
        const uint8_t a = r->points[i].hall_mask, b = r->points[j].hall_mask;
        if (!(a & b) && !Adjacent((uint8_t)(a | b))) {
          ++r->hall_period_errors;
        }
      }
    }
  }
  if (r->hall_period_errors) {
    r->quality_flags |= kMotorAngleCalHall;
  }
  // For paired static angles allow boundary votes but require an overlap or
  // adjacent Gray codes. The wiring's cyclic permutation is learned, not fixed.
  for (unsigned i = 0; i < 12; ++i) {
    const uint8_t a = r->points[i].hall_mask, b = r->points[24U - i].hall_mask;
    if (!(a & b) && !Adjacent((uint8_t)(a | b))) {
      r->quality_flags |= kMotorAngleCalHall;
    }
  }
  r->passed = r->quality_flags == 0;
  s->progress.done = true;
  s->progress.passed = r->passed;
  s->progress.quality_flags = r->quality_flags;
  return true;
}
static void Record(MotorAngleCal* s) {
  MotorAngleCalReport* r = &s->report;
  const unsigned at = s->progress.point_index;
  MotorAngleCalPoint* p = &r->points[at];
  p->target_rad = Target(at);
  p->approach = at == 0 ? 0 : at <= 12 ? 1 : -1;
  p->samples = s->sample_count;
  p->encoder_mean = p->samples ? (float)s->encoder_sum / (float)p->samples
                               : (float)s->encoder;
  const int32_t span = s->maximum_encoder - s->minimum_encoder;
  p->encoder_span = (uint16_t)(span > 65535 ? 65535 : span);
  for (unsigned phase = 0; phase < 3; ++phase) {
    p->phase_mean_a[phase] =
        s->phase_samples ? s->phase_sum[phase] / (float)s->phase_samples : 0;
  }
  p->invalid_hall_samples = s->votes[0] + s->votes[7];
  p->persistent_invalid_hall = s->persistent_invalid;
  uint32_t maximum = 0;
  for (uint8_t code = 1; code < 7; ++code) {
    if (s->votes[code]) {
      p->hall_mask |= (uint8_t)(1U << code);
      if (s->votes[code] > maximum) {
        maximum = s->votes[code];
        p->hall_code = code;
      }
    }
  }
  p->hall_vote_fraction = p->samples ? (float)maximum / (float)p->samples : 0;
  r->hall_mask |= p->hall_mask;
  if (p->samples < s->config.minimum_samples) {
    r->quality_flags |= kMotorAngleCalSamples;
  }
  if (p->encoder_span > s->config.maximum_span) {
    r->quality_flags |= kMotorAngleCalMotion;
  }
  if (p->persistent_invalid_hall || !Adjacent(p->hall_mask)) {
    r->quality_flags |= kMotorAngleCalHall;
  }
  r->count = at + 1U;
}
static void HallTransition(MotorAngleCal* s, uint64_t now, uint8_t code) {
  MotorHallEdgeEvent edge;
  if (!MotorHallEdgeStep(&s->hall_edge, now, s->encoder, code, &edge)) {
    return;
  }
  int32_t travel = edge.encoder - s->last_hall_encoder;
  if (travel < 0) {
    travel = -travel;
  }
  if (travel < 3) {
    return;
  }
  s->last_hall_encoder = edge.encoder;
  if (s->progress.point_index == 0U) {
    return;
  }
  MotorAngleCalReport* r = &s->report;
  if (r->transition_count < 96U) {
    r->transitions[r->transition_count++] = (MotorAngleCalTransition){
        .encoder = edge.encoder,
        .elapsed_us = (uint32_t)(edge.sampled_us - s->started_us),
        .from_code = edge.from_code,
        .to_code = edge.to_code,
        .approach = s->progress.point_index <= 12U ? 1 : -1};
  } else {
    ++r->hall_sequence_errors;
  }
}
bool MotorAngleCalStep(MotorAngleCal* s, uint64_t now, uint16_t count,
                       uint8_t hall, const float phase_a[3],
                       MotorAngleCalProgress* out) {
  if (!s || !s->initialized || !out || now <= s->previous_us) {
    return false;
  }
  if (s->progress.done) {
    *out = s->progress;
    return true;
  }
  const uint16_t ud = (uint16_t)(count - s->previous_count);
  const int32_t delta = ud < 32768U ? (int32_t)ud : (int32_t)ud - 65536;
  if (delta > 256 || delta < -256) {
    return false;
  }
  s->encoder += delta;
  s->previous_count = count;
  s->previous_us = now;
  if (hall == 0 || hall >= 7) {
    if (!s->invalid_active) {
      s->invalid_active = true;
      s->invalid_since_us = now;
    }
    if (now - s->invalid_since_us >= 1000) {
      s->persistent_invalid = true;
    }
  } else {
    s->invalid_active = false;
  }
  HallTransition(s, now, hall);
  uint64_t elapsed = now - s->entered_us;
  if (s->moving) {
    float t = fminf(1, (float)elapsed / (float)s->config.move_us);
    t = t * t * (3 - 2 * t);
    const unsigned at = s->progress.point_index;
    s->progress.target_rad =
        Target(at - 1U) + (Target(at) - Target(at - 1U)) * t;
    if (elapsed >= s->config.move_us) {
      s->moving = false;
      s->entered_us = now;
    }
  } else {
    s->progress.target_rad = Target(s->progress.point_index);
    if (elapsed >= s->config.hold_us - s->config.collect_us) {
      if (!s->sample_count) {
        s->minimum_encoder = s->maximum_encoder = s->encoder;
      }
      if (s->encoder < s->minimum_encoder) {
        s->minimum_encoder = s->encoder;
      }
      if (s->encoder > s->maximum_encoder) {
        s->maximum_encoder = s->encoder;
      }
      s->encoder_sum += s->encoder;
      ++s->sample_count;
      if (phase_a) {
        for (unsigned phase = 0; phase < 3; ++phase) {
          s->phase_sum[phase] += phase_a[phase];
        }
        ++s->phase_samples;
      }
      ++s->votes[hall < 8 ? hall : 0];
    }
    if (elapsed >= s->config.hold_us) {
      Record(s);
      if (s->progress.point_index == 24U) {
        s->progress.done = true;
      } else {
        ++s->progress.point_index;
        s->sample_count = 0;
        s->moving = true;
        s->entered_us = now;
        s->encoder_sum = 0;
        memset(s->phase_sum, 0, sizeof(s->phase_sum));
        s->phase_samples = 0;
        s->persistent_invalid = false;
        memset(s->votes, 0, sizeof(s->votes));
      }
    }
  }
  s->progress.completed = s->report.count;
  s->progress.quality_flags = s->report.quality_flags;
  *out = s->progress;
  return true;
}
