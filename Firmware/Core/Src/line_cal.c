#include "line_cal.h"

#include <stddef.h>
#include <string.h>

enum { kAdcSaturation = 4095, kLineChannels = kSensorChannels - 4 };
static const uint32_t kHalfRange = UINT32_C(0x80000000);

static bool Missing(const LineCal* cal, unsigned channel) {
  return channel >= kLineChannels &&
         (cal->missing_mask & (1U << (channel - kLineChannels))) != 0;
}

static bool Saturated(const SensorPair* pair, unsigned channel) {
  return pair->on[channel] >= kAdcSaturation ||
         pair->off[channel] >= kAdcSaturation;
}

// A typical point without a known floor: it reads nothing while it stays
// saturated.
static bool Unseen(const LineCal* cal, unsigned channel) {
  return channel >= kLineChannels &&
         (cal->unseen_mask & (1U << (channel - kLineChannels))) != 0;
}

static bool Skipped(const LineCal* cal, const SensorPair* pair,
                    unsigned channel) {
  return Missing(cal, channel) ||
         (Unseen(cal, channel) && Saturated(pair, channel));
}

// The complete pairs make a calibration, as main's LineCalFinish asks.
static bool Complete(const LineCal* cal) {
  return cal->pair_count >= cal->config.min_pairs &&
         cal->valid_count == kSensorChannels;
}

static int32_t Span(const LineCal* cal, unsigned channel) {
  return cal->white_delta[channel] - cal->black_delta[channel];
}

// The span the notice looks at and a "go on" takes.
static int32_t ChoiceSpan(const LineCal* cal, const LineCalPartial* partial,
                          unsigned channel) {
  return Complete(cal) ? Span(cal, channel)
                       : (int32_t)partial->white_delta[channel] -
                             partial->black_delta[channel];
}

// partial: ChoiceSpan's; NULL for the calibration's own spans.
static uint32_t LineMedianX2(const LineCal* cal,
                             const LineCalPartial* partial) {
  uint32_t span[kLineChannels];
  for (unsigned i = 0; i < kLineChannels; ++i) {
    const uint32_t value =
        (uint32_t)(partial == NULL ? Span(cal, i)
                                   : ChoiceSpan(cal, partial, i));
    unsigned j = i;
    while (j > 0 && span[j - 1] > value) {
      span[j] = span[j - 1];
      --j;
    }
    span[j] = value;
  }
  return span[7] + span[8];
}

// The black and span Normalize reads channel i with (floor_white: see there).
static int32_t Scale(const LineCal* cal, unsigned i, bool floor_white,
                     int32_t* black) {
  int32_t span = Span(cal, i);
  *black = cal->black_delta[i];
  if (i >= kLineChannels &&
      (cal->typical_mask & (1U << (i - kLineChannels))) != 0) {
    span = cal->typical_span;
    if (floor_white && !Unseen(cal, i)) {
      *black = cal->white_delta[i] - span;
    }
  }
  return span;
}

// a dedicated point whose ON reading alone is
// at the rail is known to read at least its lower bound (ON - OFF taken at
// 4095). The run uses these four only as "reflection >= on_threshold"
// (marker.c), so a lower bound at or above that threshold settles the answer:
// the point is white (1). This is the line channels' rule (line_process.c:
// a saturated reading whose lower bound settles what its user needs has a
// value) applied to what the markers need. No new value: on_threshold is the
// marker's own (kRunMarkerConfig). Its OFF at the rail, or a lower bound
// below the threshold, has no value.
static bool ClippedWhite(const LineCal* cal, const SensorPair* pair, unsigned i,
                         bool floor_white, float on_threshold) {
  if (!(on_threshold > 0.0f) || pair->off[i] >= kAdcSaturation ||
      pair->on[i] < kAdcSaturation) {
    return false;
  }
  int32_t black;
  const int32_t span = Scale(cal, i, floor_white, &black);
  const int32_t delta = (int32_t)pair->on[i] - (int32_t)pair->off[i];
  return span > 0 && (float)(delta - black) >= on_threshold * (float)span;
}

// Channels first..19 (0: all 20; kLineChannels: the dedicated four alone).
// clip_white > 0 (the marker's on_threshold): a dedicated point at the rail on
// the white still has a value (ClippedWhite); 0 for every other read.
static bool RawValidFrom(const LineCal* cal, const SensorPair* pair,
                         unsigned first, float clip_white, bool floor_white) {
  if (pair == NULL) {
    return false;
  }
  for (unsigned i = first; i < kSensorChannels; ++i) {
    // A skipped point is not used, so it cannot spoil the rest.
    if (Saturated(pair, i) && !Skipped(cal, pair, i) &&
        !(i >= kLineChannels &&
          ClippedWhite(cal, pair, i, floor_white, clip_white))) {
      return false;
    }
  }
  return true;
}
static bool RawValid(const LineCal* cal, const SensorPair* pair) {
  return RawValidFrom(cal, pair, 0, 0.0f, false);
}

bool LineCalInit(LineCal* cal, const LineCalConfig* config) {
  if (cal == NULL) {
    return false;
  }
  memset(cal, 0, sizeof(*cal));
  if (config == NULL || config->min_span <= 0 || config->min_pairs == 0 ||
      config->max_age_us == 0 || config->max_age_us >= kHalfRange) {
    return false;
  }
  cal->config = *config;
  return true;
}

void LineCalBegin(LineCal* cal, LineCalPartial* partial, uint32_t now_us) {
  if (cal == NULL || partial == NULL) {
    return;
  }
  memset(partial, 0, sizeof(*partial));
  const LineCalConfig config = cal->config;
  if (LineCalInit(cal, &config)) {
    cal->active = true;
    cal->begun_us = now_us;
  }
}

static void Increment(uint32_t* count) {
  if (*count != UINT32_MAX) {
    ++*count;
  }
}

static void PushPartial(const LineCal* cal, LineCalPartial* p,
                        const SensorPair* pair, uint32_t now_us) {
  if (pair == NULL || now_us - pair->completed_us > cal->config.max_age_us ||
      pair->completed_us - cal->begun_us >= kHalfRange ||
      (p->have_generation &&
       (pair->generation - p->last_generation == 0 ||
        pair->generation - p->last_generation >= kHalfRange))) {
    return;
  }
  for (unsigned i = 0; i < kLineChannels; ++i) {
    if (Saturated(pair, i)) {
      return;
    }
  }
  p->valid_count = 0;
  for (unsigned i = 0; i < kSensorChannels; ++i) {
    bool first = p->pair_count == 0;
    bool take = true;
    if (i >= kLineChannels) {
      const unsigned marker = i - kLineChannels;
      first = p->marker_count[marker] == 0;
      take = !Saturated(pair, i);
      if (take) {
        p->marker_saturated[marker] = 0;
      }
      Increment(take ? &p->marker_count[marker] : &p->marker_saturated[marker]);
    }
    const int32_t delta = (int32_t)pair->on[i] - (int32_t)pair->off[i];
    if (take && (first || delta < p->black_delta[i])) {
      p->black_delta[i] = (int16_t)delta;
    }
    if (take && (first || delta > p->white_delta[i])) {
      p->white_delta[i] = (int16_t)delta;
    }
    if (p->white_delta[i] - p->black_delta[i] >= cal->config.min_span) {
      ++p->valid_count;
    }
  }
  p->last_generation = pair->generation;
  p->have_generation = true;
  p->last_us = pair->completed_us;
  Increment(&p->pair_count);
}

bool LineCalPush(LineCal* cal, LineCalPartial* partial, const SensorPair* pair,
                 uint32_t now_us) {
  if (cal == NULL || partial == NULL || !cal->active) {
    return false;
  }
  PushPartial(cal, partial, pair, now_us);
  if (!RawValid(cal, pair) ||
      now_us - pair->completed_us > cal->config.max_age_us ||
      pair->completed_us - cal->begun_us >= kHalfRange ||
      (cal->have_generation &&
       (pair->generation - cal->last_generation == 0 ||
        pair->generation - cal->last_generation >= kHalfRange))) {
    if (cal->rejected_count != UINT32_MAX) {
      ++cal->rejected_count;
    }
    return false;
  }
  cal->valid_count = 0;
  for (unsigned i = 0; i < kSensorChannels; ++i) {
    const int32_t delta = (int32_t)pair->on[i] - (int32_t)pair->off[i];
    if (cal->pair_count == 0 || delta < cal->black_delta[i]) {
      cal->black_delta[i] = delta;
    }
    if (cal->pair_count == 0 || delta > cal->white_delta[i]) {
      cal->white_delta[i] = delta;
    }
    if (cal->white_delta[i] - cal->black_delta[i] >= cal->config.min_span) {
      ++cal->valid_count;
    }
  }
  if (cal->pair_count != UINT32_MAX) {
    ++cal->pair_count;
  }
  cal->last_generation = pair->generation;
  cal->have_generation = true;
  return true;
}

// A marker point saturated just now, or (partial extrema) with too few
// unsaturated values to know its extrema.
static bool Sparse(const LineCal* cal, const LineCalPartial* partial,
                   unsigned channel) {
  if (channel < kLineChannels) {
    return false;
  }
  const unsigned marker = channel - kLineChannels;
  return partial->marker_saturated[marker] >= cal->config.min_pairs ||
         (!Complete(cal) &&
          partial->marker_count[marker] < cal->config.min_pairs);
}

bool LineCalFinish(LineCal* cal) {
  if (cal == NULL) {
    return false;
  }
  if (cal->active) {
    cal->active = false;
    cal->ready = Complete(cal);
  }
  return cal->ready;
}

uint32_t LineCalLowMask(const LineCal* cal, const LineCalPartial* partial) {
  if (cal == NULL || partial == NULL || partial->pair_count == 0) {
    return 0;
  }
  const uint32_t median_x2 = LineMedianX2(cal, partial);
  uint32_t low = 0;
  for (unsigned i = 0; i < kSensorChannels; ++i) {
    const int32_t span = ChoiceSpan(cal, partial, i);
    if (span < cal->config.min_span || 4U * (uint32_t)span < median_x2 ||
        Sparse(cal, partial, i)) {
      low |= UINT32_C(1) << i;
    }
  }
  if (low == 0 && !Complete(cal)) {
    // Some pairs were complete but too few of them, or without the swing:
    // what was saturated is named, so there is a choice besides a redo.
    for (unsigned i = 0; i < 4; ++i) {
      if (partial->marker_count[i] < partial->pair_count) {
        low |= UINT32_C(1) << (kLineChannels + i);
      }
    }
  }
  return low;
}

uint8_t LineCalTypicalMask(const LineCal* cal, const LineCalPartial* partial) {
  if (cal == NULL || partial == NULL) {
    return 0;
  }
  const uint32_t low = LineCalLowMask(cal, partial) >> kLineChannels;
  uint8_t typical = 0;
  for (unsigned side = 0; side < 4; side += 2) {
    if ((low >> side & 3U) != 3U) {
      continue;
    }
    const bool inner = partial->marker_count[side] != 0;
    const bool outer = partial->marker_count[side + 1] != 0;
    const unsigned points = inner == outer ? 3U : (inner ? 1U : 2U);
    typical |= (uint8_t)(points << side);
  }
  return typical;
}

bool LineCalLineUsable(const LineCal* cal, const LineCalPartial* partial) {
  if (cal == NULL || partial == NULL || partial->pair_count == 0 ||
      partial->pair_count < cal->config.min_pairs) {
    return false;
  }
  for (unsigned i = 0; i < kLineChannels; ++i) {
    if (ChoiceSpan(cal, partial, i) < cal->config.min_span) {
      return false;
    }
  }
  return true;
}

bool LineCalAcceptLow(LineCal* cal, const LineCalPartial* partial) {
  if (cal == NULL) {
    return false;
  }
  cal->active = false;
  cal->missing_mask = cal->typical_mask = cal->unseen_mask = 0;
  cal->ready = LineCalLineUsable(cal, partial);
  if (!cal->ready) {
    return false;
  }
  const uint8_t low = (uint8_t)(LineCalLowMask(cal, partial) >> kLineChannels);
  cal->typical_mask = LineCalTypicalMask(cal, partial);
  cal->missing_mask = (uint8_t)(low & ~(unsigned)cal->typical_mask);
  if (cal->typical_mask != 0) {
    // At most two points are good here, so their mean is their median.
    int32_t sum = 0, good = 0;
    for (unsigned i = 0; i < 4; ++i) {
      if (partial->marker_count[i] == 0) {
        cal->unseen_mask |= (uint8_t)(cal->typical_mask & (1U << i));
      }
      if ((low & (1U << i)) == 0) {
        sum += ChoiceSpan(cal, partial, kLineChannels + i);
        ++good;
      }
    }
    cal->typical_span =
        good != 0 ? sum / good : (int32_t)(LineMedianX2(cal, partial) / 2U);
  }
  if (!Complete(cal)) {
    for (unsigned i = 0; i < kSensorChannels; ++i) {
      cal->black_delta[i] = partial->black_delta[i];
      cal->white_delta[i] = partial->white_delta[i];
    }
    cal->pair_count = partial->pair_count;
    cal->valid_count = partial->valid_count;
  }
  return true;
}

void LineCalCancel(LineCal* cal) {
  if (cal != NULL) {
    cal->active = false;
    cal->ready = false;
  }
}

bool LineCalSummarize(const LineCal* cal, LineCalSummary* summary) {
  if (cal == NULL || summary == NULL || !cal->ready || cal->active) {
    return false;
  }
  summary->line_median_x2 = LineMedianX2(cal, NULL);
  for (unsigned i = 0; i < 4; ++i) {
    summary->marker_span[i] = (uint32_t)Span(cal, kLineChannels + i);
  }
  summary->missing_mask = cal->missing_mask;
  summary->typical_mask = cal->typical_mask;
  return true;
}

// floor_white: a typical point is measured from its white side, which is the
// floor of a black line; the line is the side it did not see.
// Channels first..19 only (see RawValidFrom); the others are left as they are.
// clip_white > 0 (the run's markers alone): a dedicated point at the rail on
// the white is white, 1 (ClippedWhite).
static bool Normalize(const LineCal* cal, const SensorPair* pair,
                      bool floor_white, unsigned first, float clip_white,
                      float output[kSensorChannels]) {
  if (cal == NULL || !cal->ready || cal->active || output == NULL ||
      !RawValidFrom(cal, pair, first, clip_white, floor_white)) {
    return false;
  }
  for (unsigned i = first; i < kSensorChannels; ++i) {
    if (Skipped(cal, pair, i)) {
      output[i] = 0;
      continue;
    }
    if (Saturated(pair, i)) {  // Valid at the rail: ClippedWhite.
      output[i] = 1.0f;
      continue;
    }
    const int32_t delta = (int32_t)pair->on[i] - (int32_t)pair->off[i];
    int32_t black;
    const int32_t span = Scale(cal, i, floor_white, &black);
    if (span <= 0) {
      return false;
    }
    float value = (float)(delta - black) / (float)span;
    output[i] = value < 0.0f ? 0.0f : (value > 1.0f ? 1.0f : value);
  }
  return true;
}

bool LineCalNormalize(const LineCal* cal, const SensorPair* pair,
                      float output[kSensorChannels]) {
  return Normalize(cal, pair, false, 0, 0.0f, output);
}

static bool Strength(const LineCal* cal, const SensorPair* pair,
                     bool black_line, unsigned first, float clip_white,
                     float output[kSensorChannels]) {
  float reflection[kSensorChannels];
  if (output == NULL ||
      !Normalize(cal, pair, black_line, first, clip_white, reflection)) {
    return false;
  }
  for (unsigned i = first; i < kSensorChannels; ++i) {
    output[i] = black_line && !Skipped(cal, pair, i) ? 1.0f - reflection[i]
                                                     : reflection[i];
  }
  return true;
}

bool LineCalLineStrength(const LineCal* cal, const SensorPair* pair,
                         bool black_line, float output[kSensorChannels]) {
  return Strength(cal, pair, black_line, 0, 0.0f, output);
}

bool LineCalMarkerStrength(const LineCal* cal, const SensorPair* pair,
                           bool black_line, float on_threshold,
                           float output[4]) {
  float strength[kSensorChannels];
  if (output == NULL ||
      !Strength(cal, pair, black_line, kLineChannels, on_threshold, strength)) {
    return false;
  }
  for (unsigned i = 0; i < 4U; ++i) {
    output[i] = strength[kLineChannels + i];
  }
  return true;
}
