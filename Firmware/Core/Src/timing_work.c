#include "timing_work.h"

#include <string.h>

#include "foc_cases.h"
#include "main.h"
#include "timing_profile.h"

volatile TimingWorkMetrics gTimingWorkMetrics;
volatile uint32_t gTimingWorkCoverage[(kTimingWorkCaseCapacity + 31U) / 32U];

// Keep corpus and output storage off the 2 KiB background stack. Only this
// task owns them. All outputs are discarded after their checksum is consumed.
static FocCase work_case;
static FocOutput work_output;
static TimingWorkMetrics pending;
static uint32_t next_case;
static uint32_t batch_indices[kTimingWorkBatchSize];

void TimingWorkInit(void) {
  if (gTimingProfileStatus.state == 2U || gTimingProfileStatus.state == 3U) {
    return;
  }
  memset((void*)&gTimingWorkMetrics, 0, sizeof(gTimingWorkMetrics));
  memset((void*)gTimingWorkCoverage, 0, sizeof(gTimingWorkCoverage));
  next_case = 0U;
  gTimingWorkMetrics.magic = 0x48545731U;  // HTW1
  gTimingWorkMetrics.version = 1U;
  gTimingWorkMetrics.case_count = FocCaseCount();
  gTimingWorkMetrics.batch_size = kTimingWorkBatchSize;
}

void TimingWorkStep(void) {
  if (gTimingProfileStatus.state != 1U ||
      gTimingWorkMetrics.magic != 0x48545731U ||
      gTimingWorkMetrics.case_count == 0U ||
      gTimingWorkMetrics.case_count > kTimingWorkCaseCapacity) {
    return;
  }
  const uint32_t batch_begin = DWT->CYCCNT;
  pending = gTimingWorkMetrics;
  uint32_t cursor = next_case;
  uint32_t prepared_count = 0U;
  for (uint32_t i = 0U; i < kTimingWorkBatchSize; ++i) {
    if (gTimingProfileStatus.state != 1U) {
      return;  // Discard an interrupted final batch; no post-stop publication.
    }
    const uint32_t index = cursor;
    cursor = (cursor + 1U) % pending.case_count;
    if (!FocCasePrepare(index, &work_case)) {
      ++pending.preparation_failures;
      ++pending.failures;
      continue;
    }
    const uint32_t begin = DWT->CYCCNT;
    const bool returned = FocStep(&work_case.state, &work_case.input,
                                  work_case.now_us, &work_output);
    const uint32_t cycles = DWT->CYCCNT - begin;
    const bool passed = FocCaseCheck(&work_case, returned, &work_output);
    if (!passed) {
      ++pending.failures;
    }
    if (pending.cases == 0U || cycles < pending.case_min_cycles) {
      pending.case_min_cycles = cycles;
    }
    if (pending.cases == 0U || cycles > pending.case_max_cycles) {
      pending.case_max_cycles = cycles;
      pending.worst_case = index;
    }
    const uint32_t old_sum = pending.case_sum_low;
    pending.case_sum_low += cycles;
    pending.case_sum_high += pending.case_sum_low < old_sum ? 1U : 0U;
    ++pending.cases;
    pending.last_case = index;
    uint32_t bits;
    memcpy(&bits, &work_output.duty[0], sizeof(bits));
    pending.checksum =
        (pending.checksum * 33U) ^ bits ^ index ^ (uint32_t)work_output.fault;
    batch_indices[prepared_count++] = index;
  }
  const uint32_t batch_cycles = DWT->CYCCNT - batch_begin;
  ++pending.batches;
  pending.batch_last_cycles = batch_cycles;
  if (batch_cycles > pending.batch_max_cycles) {
    pending.batch_max_cycles = batch_cycles;
  }
  if (batch_cycles > SystemCoreClock / 100U) {
    ++pending.batch_over_10ms;
  }

  // The sole background owner publishes at most six bitmap updates and twenty
  // metric words, with interrupts enabled. State 3 drains in-flight work;
  // TimingProfileStacks, called AFTER Step by this same task, freezes state 2.
  // No IRQ or higher-priority task may call this function or publish state 2.
  const uint32_t publication_begin = DWT->CYCCNT;
  if (gTimingProfileStatus.state != 2U) {
    for (uint32_t i = 0U; i < prepared_count; ++i) {
      const uint32_t index = batch_indices[i];
      const uint32_t mask = 1U << (index % 32U);
      const uint32_t word = index / 32U;
      const uint32_t previous = gTimingWorkCoverage[word];
      if ((previous & mask) == 0U) {
        ++pending.unique_cases;
      }
      gTimingWorkCoverage[word] = previous | mask;
    }
    next_case = cursor;
    gTimingWorkMetrics = pending;
    const uint32_t publication_cycles = DWT->CYCCNT - publication_begin;
    if (publication_cycles > gTimingWorkMetrics.publication_max_cycles) {
      gTimingWorkMetrics.publication_max_cycles = publication_cycles;
    }
  }
  __DMB();
}
