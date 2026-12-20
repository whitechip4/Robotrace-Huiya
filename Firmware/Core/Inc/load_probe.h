// F5 production observations. DWT cycles, boot-wide maxima; zero counts mean
// unmeasured. Single writer per group, no IRQ masking and no scheduler hooks.
// SWD: read sequence, group, sequence; accept equal even sequences only.
#ifndef HUIYA_CORE_INC_LOAD_PROBE_H_
#define HUIYA_CORE_INC_LOAD_PROBE_H_
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#if !HUIYA_TUNING_ENABLED && !defined(HUIYA_TIMING_PROFILE)
#define HUIYA_LOAD_PROBE 1
#else
#define HUIYA_LOAD_PROBE 0
#endif

enum { kLoadProbeStages = 8, kLoadProbeStacks = 4 };
typedef struct {
  uint32_t sequence, steps, wall_max, release_start_max, release_publish_max;
  uint32_t publications, publish_refused, gap_max, gaps_late;
  uint32_t own_max, release_end_max;
} LoadProbeControl;
typedef struct {
  uint32_t sequence, steps, total_max, stage_max[kLoadProbeStages];
  uint32_t pair_repeats, pair_skips, queue_max;
  // Synchronous marker implementation: no separate background watermark.
  uint32_t marker_background, watermark_lag_max;
} LoadProbeRun;
typedef struct {
  uint32_t sequence, samples, age_exit_max, aborted, late;
} LoadProbeFoc;
typedef struct {
  uint32_t sequence, passes, period_max, wall_max, record_wait_max;
  uint32_t drains, drain_batch_max, finish_count, finish_max;
  // control, sensor, background, UART; doctor publishes its own status.
  uint32_t stack_valid, stack_free_words[kLoadProbeStacks];
  uint32_t stack_size_words[kLoadProbeStacks];
} LoadProbeBackground;
extern volatile LoadProbeControl gLoadProbeControl;
extern volatile LoadProbeRun gLoadProbeRun;
extern volatile LoadProbeFoc gLoadProbeFoc[2];
// the run board's parts of one control period (own cycles, IRQs
// excluded): the arm, one running period (RunStepStep and the rest of
// RunPeriod, with a Finish at the stop) and Finish alone. periods_long counts
// running periods over 500 us (whether a long period repeats or is single).
typedef struct {
  uint32_t sequence, arms, arm_max, period_max, finish_max, periods_long;
} LoadProbeBoard;
extern volatile LoadProbeBackground gLoadProbeBackground;
extern volatile LoadProbeBoard gLoadProbeBoard;
extern uint32_t gLoadProbeReleaseCycles;  // controlTask only, DWT release.

// Force the complete FOC observation path into its caller's ITCM section.
#define LOAD_PROBE_INLINE static inline __attribute__((always_inline))
LOAD_PROBE_INLINE void LoadProbeBegin(volatile uint32_t* sequence) {
  ++*sequence;
  atomic_thread_fence(memory_order_seq_cst);
}
LOAD_PROBE_INLINE void LoadProbeEnd(volatile uint32_t* sequence) {
  atomic_thread_fence(memory_order_seq_cst);
  ++*sequence;
}
LOAD_PROBE_INLINE void LoadProbeMax(volatile uint32_t* maximum,
                                    uint32_t value) {
  if (value > *maximum) {
    *maximum = value;
  }
}
// One lock-free sum, including nested IRQs exactly once. No PRIMASK or hooks.
// Stamp retries if an IRQ completed across the clock read. The unmeasured
// entry/exit instrumentation remains in the task's conservative own time.
_Static_assert(ATOMIC_INT_LOCK_FREE == 2 &&
                   sizeof(unsigned) == sizeof(uint32_t),
               "IRQ sum requires lock-free 32-bit atomics");
extern _Atomic uint32_t gLoadProbeIrqCycles;
typedef struct {
  uint32_t cycles, irq;
} LoadProbeStamp;
LOAD_PROBE_INLINE LoadProbeStamp
LoadProbeStampRead(volatile const uint32_t* clock) {
  for (;;) {
    const uint32_t irq =
        atomic_load_explicit(&gLoadProbeIrqCycles, memory_order_relaxed);
    atomic_signal_fence(memory_order_seq_cst);
    const uint32_t cycles = *clock;
    atomic_signal_fence(memory_order_seq_cst);
    if (atomic_load_explicit(&gLoadProbeIrqCycles, memory_order_relaxed) ==
        irq) {
      return (LoadProbeStamp){cycles, irq};
    }
  }
}
LOAD_PROBE_INLINE uint32_t LoadProbeOwn(LoadProbeStamp begin,
                                        LoadProbeStamp end) {
  const uint32_t wall = end.cycles - begin.cycles;
  const uint32_t irq = end.irq - begin.irq;
  return irq < wall ? wall - irq : 0U;
}
LOAD_PROBE_INLINE void LoadProbeIrqEnd(LoadProbeStamp begin,
                                       volatile const uint32_t* clock) {
  const LoadProbeStamp end = LoadProbeStampRead(clock);
  atomic_fetch_add_explicit(&gLoadProbeIrqCycles, LoadProbeOwn(begin, end),
                            memory_order_relaxed);
}
// Unsigned subtraction supports DWT and kernel timer rollover. The caller's
// intervals must be shorter than one 32-bit wrap (15.3 s at 280 MHz).
uint32_t LoadProbeReleaseDelay(uint32_t timer, uint32_t release_tick,
                               uint32_t cycles_per_tick);
void LoadProbeControlEnd(uint32_t wall, uint32_t own, uint32_t release_start,
                         uint32_t gap, bool have_gap, bool late);
void LoadProbePublished(uint32_t release_elapsed, bool accepted);
LOAD_PROBE_INLINE void LoadProbeFocEnd(unsigned side, uint32_t age,
                                       uint32_t exit_cycles, uint32_t deadline,
                                       bool aborted) {
  if (side >= 2U) {
    return;
  }
  volatile LoadProbeFoc* f = &gLoadProbeFoc[side];
  LoadProbeBegin(&f->sequence);
  ++f->samples;
  f->aborted += aborted ? 1U : 0U;
  const uint32_t sum =
      age > UINT32_MAX - exit_cycles ? UINT32_MAX : age + exit_cycles;
  LoadProbeMax(&f->age_exit_max, sum);
  f->late += sum >= deadline ? 1U : 0U;
  LoadProbeEnd(&f->sequence);
}
#endif  // HUIYA_CORE_INC_LOAD_PROBE_H_
