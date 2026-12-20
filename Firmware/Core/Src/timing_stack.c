#include "timing_stack.h"

#include "main.h"
#include "timing_profile.h"

extern uint32_t _sstack;
extern uint32_t _estack;

enum { kStackBytes = 4096U, kGuardBytes = 256U };
static const uint32_t kStackPattern = 0xA95C3E71U;
static uintptr_t painted_end;
volatile TimingStackMetrics gTimingStackMetrics;

void TimingStackPrepare(void) {
  if (__get_IPSR() != 0U || (__get_CONTROL() & 2U) == 0U ||
      gTimingProfileStatus.state != 0U) {
    return;
  }
  const uint32_t saved_primask = __get_PRIMASK();
  __disable_irq();
  const uintptr_t low = (uintptr_t)&_sstack;
  const uintptr_t high = (uintptr_t)&_estack;
  const uintptr_t msp = (uintptr_t)__get_MSP();
  gTimingStackMetrics = (TimingStackMetrics){0};
  painted_end = 0U;
  if (high > low && high - low == kStackBytes &&
      ((low | high | msp) & 3U) == 0U && msp <= high && msp >= low &&
      msp - low >= kGuardBytes) {
    // MSP is stationary in thread mode on PSP. IRQ masking prevents any
    // exception frame from appearing while its unused lower region is painted.
    const uintptr_t end = msp - kGuardBytes;
    for (uintptr_t at = low; at < end; at += sizeof(uint32_t)) {
      *(volatile uint32_t*)at = kStackPattern;
    }
    painted_end = end;
    gTimingStackMetrics.reserved_bytes = (uint32_t)(high - low);
    // Until the final scan, do not present initial free space as a measurement.
    gTimingStackMetrics.max_used_bound_bytes = kStackBytes;
    __DMB();
    gTimingStackMetrics.validity = 1U;
  }
  __DMB();
  __set_PRIMASK(saved_primask);
}

void TimingStackSample(void) {
  if (gTimingProfileStatus.state != 3U || gTimingStackMetrics.validity != 1U ||
      __get_IPSR() != 0U || (__get_CONTROL() & 2U) == 0U) {
    return;
  }
  const uintptr_t low = (uintptr_t)&_sstack;
  const uintptr_t high = (uintptr_t)&_estack;
  const uintptr_t msp = (uintptr_t)__get_MSP();
  if (high <= low || high - low != kStackBytes || painted_end < low ||
      painted_end > high || msp < low || msp > high) {
    gTimingStackMetrics.validity = 0U;
    return;
  }
  uintptr_t at = low;
  while (at < painted_end && *(volatile const uint32_t*)at == kStackPattern) {
    at += sizeof(uint32_t);
  }
  const uint32_t free_bytes = (uint32_t)(at - low);
  gTimingStackMetrics.free_bytes = free_bytes;
  gTimingStackMetrics.max_used_bound_bytes = kStackBytes - free_bytes;
  __DMB();
  gTimingStackMetrics.validity = 2U;
}
