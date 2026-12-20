#ifndef HUIYA_CORE_INC_TIMING_WORK_H_
#define HUIYA_CORE_INC_TIMING_WORK_H_

#include <stdint.h>

enum { kTimingWorkCaseCapacity = 16415, kTimingWorkBatchSize = 6 };

// Profile-only SWD ABI: all fields are 32-bit words. Read after profile
// state=2. Elapsed spans include preemption; these are response times, not
// CPU-only WCET or idle percentage. batch_over_10ms counts start-to-end spans,
// not release deadline misses. The owning RTOS task must count its release
// deadline misses.
typedef struct {
  uint32_t magic, version, case_count, batch_size;
  uint32_t batches, cases, failures, preparation_failures;
  uint32_t unique_cases, last_case, worst_case, case_min_cycles;
  uint32_t case_max_cycles, case_sum_low, case_sum_high;
  uint32_t batch_last_cycles, batch_max_cycles, batch_over_10ms;
  uint32_t checksum, publication_max_cycles;
} TimingWorkMetrics;

extern volatile TimingWorkMetrics gTimingWorkMetrics;
// One bit per prepared/executed case, including failed checks. Coverage is
// published only for complete batches; 2,052 bytes of static RAM.
extern volatile uint32_t
    gTimingWorkCoverage[(kTimingWorkCaseCapacity + 31U) / 32U];

// Call once before TimingProfileStart, then Step from the existing 10 ms
// backgroundTask. No allocation, I/O, board adapter or actuator output.
void TimingWorkInit(void);
void TimingWorkStep(void);

#endif
