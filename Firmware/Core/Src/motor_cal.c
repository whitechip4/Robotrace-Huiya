#include "motor_cal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
static const float kTau = 6.283185307179586f;
static const float kMaxSpan =
    .13962634016f;  // Initial validation gate8degrees.
static const float kMaxResidual =
    .10471975512f;  // 6degrees; provisional, not an accuracy claim.
static float Wrap(float x) {
  x = fmodf(x + kTau / 2, kTau);
  if (x < 0) {
    x += kTau;
  }
  return x - kTau / 2;
}
static float Angle(float x) {
  x = fmodf(x, kTau);
  if (x < 0) {
    x += kTau;
  }
  return x >= kTau ? 0 : x;
}
static bool Identity(const MotorCalIdentity* a, const MotorCalIdentity* b) {
  return a && b && a->side <= 1 && a->counts_per_rev == 4096 &&
         a->pole_pairs == 6 && a->wiring_revision && a->profile_crc &&
         a->side == b->side && a->counts_per_rev == b->counts_per_rev &&
         a->pole_pairs == b->pole_pairs &&
         a->wiring_revision == b->wiring_revision &&
         a->profile_crc == b->profile_crc;
}
static bool Gray(uint8_t a, uint8_t b) {
  const unsigned d = (unsigned)(a ^ b);
  return a > 0 && a < 7 && b > 0 && b < 7 && d && !(d & (d - 1U));
}
bool MotorCalValidate(const MotorCalRecord* r,
                      const MotorCalIdentity* expected) {
  if (!r || !Identity(&r->identity, expected) || !r->generation ||
      r->capture_revision != kMotorHallCaptureRevision ||
      (r->encoder_sign != 1 && r->encoder_sign != -1) ||
      !isfinite(r->rms_rad) || r->rms_rad < 0 || r->rms_rad > kTau / 36 ||
      !isfinite(r->max_residual_rad) || r->max_residual_rad < 0 ||
      r->max_residual_rad > kTau / 18 || !isfinite(r->hysteresis_rad) ||
      r->hysteresis_rad < 0 || r->hysteresis_rad > kTau / 18) {
    return false;
  }
  for (unsigned dir = 0; dir < 2; ++dir) {
    uint8_t code = 1, seen = 0;
    float total = 0;
    for (unsigned n = 0; n < 6; ++n) {
      if (code < 1 || code > 6 || (seen & (1U << code))) {
        return false;
      }
      seen |= (uint8_t)(1U << code);
      const MotorCalEdge* e = &r->edges[dir][code - 1U];
      if (!Gray(code, e->to_code) || e->samples < 2 ||
          !isfinite(e->angle_rad) || e->angle_rad < 0 || e->angle_rad >= kTau ||
          !isfinite(e->width_rad) || e->width_rad < 0 ||
          e->width_rad > kMaxSpan) {
        return false;
      }
      const MotorCalEdge* next = &r->edges[dir][e->to_code - 1U];
      if (!isfinite(next->angle_rad)) {
        return false;
      }
      const float spacing = Angle(dir ? e->angle_rad - next->angle_rad
                                      : next->angle_rad - e->angle_rad);
      if (spacing < kTau / 12 || spacing > kTau / 4) {
        return false;
      }
      total += spacing;
      code = e->to_code;
    }
    if (code != 1 || seen != 0x7eU || fabsf(total - kTau) > .001f) {
      return false;
    }
  }
  for (unsigned from = 1; from < 7; ++from) {
    const uint8_t to = r->edges[0][from - 1U].to_code;
    if (r->edges[1][to - 1U].to_code != from) {
      return false;
    }
  }
  return true;
}
typedef struct {
  double sine, cosine;
  float first, low, high;
  uint16_t count;
  uint8_t to;
} Accumulator;
bool MotorCalBuild(MotorCalRecord* out, const MotorAngleCalReport* report,
                   const MotorCalIdentity* id, uint32_t gen) {
  if (!out || !report || !Identity(id, id) || !gen || !report->passed ||
      report->quality_flags || report->count != 25 ||
      report->hall_mask != 0x7eU || report->hall_sequence_errors ||
      report->hall_period_errors ||
      report->capture_revision != kMotorHallCaptureRevision ||
      (report->encoder_sign != 1 && report->encoder_sign != -1) ||
      !isfinite(report->electrical_offset_rad) ||
      !isfinite(report->pole_pairs_estimate) ||
      fabsf(report->pole_pairs_estimate - 6) > .18f ||
      report->transition_count > 96) {
    return false;
  }
  MotorCalRecord result = {.identity = *id,
                           .generation = gen,
                           .capture_revision = kMotorHallCaptureRevision,
                           .encoder_sign = report->encoder_sign,
                           .rms_rad = report->rms_rad,
                           .max_residual_rad = report->max_residual_rad,
                           .hysteresis_rad = report->max_hysteresis_rad};
  Accumulator bins[2][6] = {0};
  float previous = report->points[0].encoder_mean;
  const float scale = (float)report->encoder_sign * 6 * kTau / 4096;
  for (unsigned i = 0; i < report->transition_count; ++i) {
    const MotorAngleCalTransition* t = &report->transitions[i];
    const float motion = ((float)t->encoder - previous) * report->encoder_sign;
    previous = (float)t->encoder;
    if (t->direction_uncertain || fabsf(motion) < 3) {
      continue;
    }
    if (!Gray(t->from_code, t->to_code)) {
      return false;
    }
    Accumulator* b = &bins[motion > 0 ? 0 : 1][t->from_code - 1U];
    if (b->count && b->to != t->to_code) {
      return false;
    }
    b->to = t->to_code;
    const float angle =
        Angle(scale * (float)t->encoder + report->electrical_offset_rad);
    if (!b->count) {
      b->first = angle;
    }
    const float relative = Wrap(angle - b->first);
    if (relative < b->low) {
      b->low = relative;
    }
    if (relative > b->high) {
      b->high = relative;
    }
    b->sine += sin(angle);
    b->cosine += cos(angle);
    ++b->count;
  }
  for (unsigned dir = 0; dir < 2; ++dir) {
    for (unsigned from = 0; from < 6; ++from) {
      const Accumulator* b = &bins[dir][from];
      if (b->count < 2) {
        return false;
      }
      result.edges[dir][from] =
          (MotorCalEdge){.to_code = b->to,
                         .samples = b->count,
                         .angle_rad = Angle((float)atan2(b->sine, b->cosine)),
                         .width_rad = b->high - b->low};
    }
  }
  if (!MotorCalValidate(&result, id)) {
    return false;
  }
  *out = result;
  return true;
}
static uint32_t Bits(float x) {
  uint32_t word;
  memcpy(&word, &x, sizeof(word));
  return word;
}
static float Float(uint32_t x) {
  float value;
  memcpy(&value, &x, sizeof(value));
  return value;
}
static uint32_t Quality(float x, uint32_t limit) {
  const uint32_t n = (uint32_t)ceilf(x * (1440.0f / kTau));
  return n > limit ? limit : n;
}
bool MotorCalEncode(const MotorCalRecord* r, uint32_t words[kMotorCalWords]) {
  if (!words || !r || !MotorCalValidate(r, &r->identity)) {
    return false;
  }
  uint32_t w[32] = {0};
  w[0] = 0x4d430200U | r->identity.side;
  w[1] = r->identity.counts_per_rev | (r->identity.pole_pairs << 16) |
         (r->encoder_sign < 0 ? 1U << 24 : 0);
  w[2] = r->identity.wiring_revision;
  w[3] = r->identity.profile_crc;
  w[4] = r->generation;
  w[5] = Quality(r->rms_rad, 40) | (Quality(r->max_residual_rad, 80) << 8) |
         (Quality(r->hysteresis_rad, 80) << 16) | 0x03000000U;
  uint16_t minimum = 63;
  for (unsigned dir = 0; dir < 2; ++dir) {
    for (unsigned from = 0; from < 6; ++from) {
      const MotorCalEdge* e = &r->edges[dir][from];
      const unsigned n = dir * 6 + from;
      w[6 + dir] |= (uint32_t)e->to_code << (from * 3);
      w[8 + n] = Bits(e->angle_rad);
      w[20 + n] = Bits(e->width_rad);
      if (e->samples < minimum) {
        minimum = e->samples;
      }
    }
  }
  w[5] |= (uint32_t)minimum << 26;
  memcpy(words, w, sizeof(w));
  return true;
}
bool MotorCalDecode(MotorCalRecord* out, const uint32_t w[kMotorCalWords],
                    const MotorCalIdentity* expected) {
  if (!out || !w || (w[0] & ~1U) != 0x4d430200U || (w[1] & 0xfe000000U) ||
      (w[5] & 0x03000000U) != 0x03000000U || (w[5] >> 26) < 2 ||
      (w[5] & 255U) > 40U || ((w[5] >> 8) & 255U) > 80U ||
      ((w[5] >> 16) & 255U) > 80U || (w[6] & ~0x3ffffU) || (w[7] & ~0x3ffffU)) {
    return false;
  }
  MotorCalRecord r = {
      .identity = {.side = w[0] & 1U,
                   .counts_per_rev = w[1] & 0xffffU,
                   .pole_pairs = (w[1] >> 16) & 0xffU,
                   .wiring_revision = w[2],
                   .profile_crc = w[3]},
      .generation = w[4],
      .capture_revision = kMotorHallCaptureRevision,
      .encoder_sign = (w[1] & (1U << 24)) ? -1 : 1,
      .rms_rad = (float)(w[5] & 255U) * (kTau / 1440.0f),
      .max_residual_rad = (float)((w[5] >> 8) & 255U) * (kTau / 1440.0f),
      .hysteresis_rad = (float)((w[5] >> 16) & 255U) * (kTau / 1440.0f)};
  r.rms_rad = fminf(r.rms_rad, kTau / 36);
  r.max_residual_rad = fminf(r.max_residual_rad, kTau / 18);
  r.hysteresis_rad = fminf(r.hysteresis_rad, kTau / 18);
  for (unsigned dir = 0; dir < 2; ++dir) {
    for (unsigned from = 0; from < 6; ++from) {
      const unsigned n = dir * 6 + from;
      r.edges[dir][from] =
          (MotorCalEdge){.to_code = (uint8_t)((w[6 + dir] >> (from * 3)) & 7U),
                         .samples = (uint16_t)(w[5] >> 26),
                         .angle_rad = Float(w[8 + n]),
                         .width_rad = Float(w[20 + n])};
    }
  }
  if (!MotorCalValidate(&r, expected)) {
    return false;
  }
  *out = r;
  return true;
}
static bool RestoreInput(const MotorCalRestoreInput* in, uint64_t now) {
  return in && in->valid && in->generation && in->sampled_us <= now &&
         now - in->sampled_us <= 2000;
}
static void Reset(MotorCalRestore* s, MotorCalRestoreReason why) {
  s->output.phase = kMotorCalRestoreCollecting;
  s->output.reason = why;
  s->output.accepted_edges = s->output.distinct_edges = 0;
  s->output.span_rad = s->output.residual_rad = 0;
  s->output.direction = 0;
  s->first_offset = s->min_offset = s->max_offset = 0;
  s->sine_sum = s->cosine_sum = 0;
  s->output.calibration = (MotorSampleConfig){0};
}
static bool Fault(MotorCalRestore* s, MotorCalRestoreReason why) {
  Reset(s, why);
  s->output.phase = kMotorCalRestoreFault;
  return false;
}
bool MotorCalRestoreInit(MotorCalRestore* s, const MotorCalRecord* r,
                         const MotorCalIdentity* expected,
                         const MotorCalRestoreInput* in, uint64_t now) {
  if (!s) {
    return false;
  }
  if (!MotorCalValidate(r, expected)) {
    *s = (MotorCalRestore){.output = {.phase = kMotorCalRestoreFault,
                                      .reason = kMotorCalRestoreInvalidRecord}};
    return false;
  }
  if (!RestoreInput(in, now)) {
    *s = (MotorCalRestore){.output = {.phase = kMotorCalRestoreFault,
                                      .reason = kMotorCalRestoreInput}};
    return false;
  }
  *s = (MotorCalRestore){.record = *r,
                         .started_us = now,
                         .last_us = now,
                         .last_sample_us = in->sampled_us,
                         .generation = in->generation,
                         .previous_count = in->encoder_count,
                         .initialized = true};
  Reset(s, kMotorCalRestoreOk);
  return true;
}
bool MotorCalRestoreStep(MotorCalRestore* s, const MotorCalRestoreInput* in,
                         uint64_t now, MotorCalRestoreOutput* out) {
  if (!s || !s->initialized || !out) {
    return false;
  }
  bool ok = true;
  if (s->output.phase == kMotorCalRestoreReady ||
      s->output.phase == kMotorCalRestoreFault) {
    *out = s->output;
    return s->output.phase == kMotorCalRestoreReady;
  }
  if (!in || !in->valid) {
    ok = Fault(s, kMotorCalRestoreInput);
    goto done;
  }
  if (!RestoreInput(in, now) || now <= s->last_us ||
      in->sampled_us <= s->last_sample_us || in->generation == s->generation ||
      (uint32_t)(in->generation - s->generation) >= 0x80000000U) {
    ok = Fault(s, kMotorCalRestoreStale);
    goto done;
  }
  if (now - s->started_us >= kMotorCalRestoreTimeoutUs) {
    ok = Fault(s, kMotorCalRestoreTimeout);
    goto done;
  }
  const uint16_t ud = (uint16_t)(in->encoder_count - s->previous_count);
  const int32_t delta = ud < 32768U ? (int32_t)ud : (int32_t)ud - 65536;
  if (delta > 256 || delta < -256) {
    ok = Fault(s, kMotorCalRestoreTracking);
    goto done;
  }
  s->encoder += delta;
  s->previous_count = in->encoder_count;
  s->last_us = now;
  s->last_sample_us = in->sampled_us;
  s->generation = in->generation;
  MotorHallEdgeEvent event;
  const bool edge = MotorHallEdgeStep(&s->hall, in->sampled_us, s->encoder,
                                      in->hall_code, &event);
  if (event.invalid_persistent) {
    Reset(s, kMotorCalRestoreInvalidHall);
    goto done;
  }
  if (!edge) {
    goto done;
  }
  const int32_t movement =
      (event.encoder - event.previous_encoder) * s->record.encoder_sign;
  if (movement > -3 && movement < 3) {
    Reset(s, kMotorCalRestoreUncertain);
    goto done;
  }
  const int8_t direction = movement > 0 ? 1 : -1;
  const unsigned dir = direction > 0 ? 0 : 1;
  if (s->output.direction && direction != s->output.direction) {
    Reset(s, kMotorCalRestoreReversed);
  }
  const MotorCalEdge* learned = &s->record.edges[dir][event.from_code - 1U];
  if (!Gray(event.from_code, event.to_code) ||
      learned->to_code != event.to_code) {
    Reset(s, kMotorCalRestoreWrongEdge);
    goto done;
  }
  const float scale = (float)s->record.encoder_sign * 6 * kTau / 4096;
  const float candidate =
      Wrap(learned->angle_rad - scale * (float)event.encoder);
  if (s->output.accepted_edges) {
    const float mean = (float)atan2(s->sine_sum, s->cosine_sum);
    s->output.residual_rad = fabsf(Wrap(candidate - mean));
    const float relative = Wrap(candidate - s->first_offset);
    const float low = fminf(s->min_offset, relative),
                high = fmaxf(s->max_offset, relative);
    if (s->output.residual_rad > kMaxResidual || high - low > kMaxSpan) {
      Reset(s, kMotorCalRestoreInconsistent);
    }
  }
  if (!s->output.accepted_edges) {
    s->first_offset = candidate;
  }
  const float relative = Wrap(candidate - s->first_offset);
  s->min_offset = fminf(s->min_offset, relative);
  s->max_offset = fmaxf(s->max_offset, relative);
  s->sine_sum += sin(candidate);
  s->cosine_sum += cos(candidate);
  s->output.direction = direction;
  ++s->output.accepted_edges;
  s->output.distinct_edges |= 1U << event.from_code;
  s->output.span_rad = s->max_offset - s->min_offset;
  unsigned distinct = 0;
  for (unsigned bit = 1; bit < 7; ++bit) {
    if (s->output.distinct_edges & (1U << bit)) {
      ++distinct;
    }
  }
  if (distinct >= 3) {
    const float boot_offset = (float)atan2(s->sine_sum, s->cosine_sum);
    s->output.calibration = (MotorSampleConfig){
        .counts_per_rev = 4096,
        .pole_pairs = 6,
        .encoder_sign = s->record.encoder_sign,
        .reference_count = in->encoder_count,
        .electrical_offset_rad = Angle(boot_offset + scale * (float)s->encoder),
        .max_age_us = 50,
        .max_encoder_gap_us = 100,
        .angle_calibrated = true,
        .current_calibrated = false};
    s->output.phase = kMotorCalRestoreReady;
    s->output.reason = kMotorCalRestoreOk;
  }
done:
  *out = s->output;
  return ok;
}
