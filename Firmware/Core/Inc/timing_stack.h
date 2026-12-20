#ifndef HUIYA_CORE_INC_TIMING_STACK_H_
#define HUIYA_CORE_INC_TIMING_STACK_H_

#include <stdint.h>

// Profile-only SWD ABI (four words). validity: 0 unavailable/invalid,
// 1 prepared, 2 final sample. max_used_bound_bytes counts every unpainted byte
// as used, including the 256-byte guard. This is a pattern watermark estimate;
// an overwritten word coincidentally equal to the pattern is undetectable.
typedef struct {
  uint32_t validity, free_bytes, reserved_bytes, max_used_bound_bytes;
} TimingStackMetrics;

extern volatile TimingStackMetrics gTimingStackMetrics;

// Call from sensorTask on PSP after scheduler startup, before stress IRQs
// start. Masks IRQs once while painting at most 3,840 bytes. Never call from an
// ISR.
void TimingStackPrepare(void);
// Call from backgroundTask only at state 3, before TimingProfileStacks freezes
// state 2. Paint scan is final-only; ordinary tick IRQs may conservatively
// reduce the observed free prefix while the scan proceeds.
void TimingStackSample(void);

#endif
