#ifndef HUIYA_CORE_INC_CURRENT_OFFSET_H_
#define HUIYA_CORE_INC_CURRENT_OFFSET_H_

// Acquisition of the three current-sense offsets while every low side
// conducts: each code must stay inside [minimum, maximum] and the spread of
// each phase within `spread`; the mean of the accepted samples is the offset.
// Shared by the calibration bench and the run path.

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t sum[3];
  uint16_t low[3], high[3];
  uint32_t count;
} CurrentOffset;

static inline __attribute__((always_inline)) void CurrentOffsetBegin(
    CurrentOffset* s) {
  for (unsigned p = 0; p < 3; ++p) {
    s->sum[p] = 0;
    s->low[p] = UINT16_MAX;
    s->high[p] = 0;
  }
  s->count = 0;
}

// False when a code is outside the range or a phase's spread is exceeded; the
// sample is then not counted.
static inline __attribute__((always_inline)) bool CurrentOffsetAccumulate(
    CurrentOffset* s, const uint16_t adc[3], uint16_t minimum,
    uint16_t maximum, uint16_t spread) {
  for (unsigned p = 0; p < 3; ++p) {
    const uint16_t code = adc[p];
    if (code < minimum || code > maximum) {
      return false;
    }
    const uint16_t low = code < s->low[p] ? code : s->low[p];
    const uint16_t high = code > s->high[p] ? code : s->high[p];
    if (high - low > spread) {
      return false;
    }
    s->low[p] = low;
    s->high[p] = high;
    s->sum[p] += code;
  }
  ++s->count;
  return true;
}

static inline __attribute__((always_inline)) void CurrentOffsetMean(
    const CurrentOffset* s, float offset_code[3]) {
  for (unsigned p = 0; p < 3; ++p) {
    offset_code[p] = (float)s->sum[p] / (float)s->count;
  }
}

#endif  // HUIYA_CORE_INC_CURRENT_OFFSET_H_
