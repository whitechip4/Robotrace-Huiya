#include "load_meter.h"

#include <stdatomic.h>
#include <string.h>

static void Put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void Put32(uint8_t* p, uint32_t v) {
  Put16(p, (uint16_t)v);
  Put16(p + 2, (uint16_t)(v >> 16));
}
static void Put64(uint8_t* p, uint64_t v) {
  Put32(p, (uint32_t)v);
  Put32(p + 4, (uint32_t)(v >> 32));
}

void LoadMeterInit(LoadMeter* m, uint32_t cycles) {
  if (m == NULL) {
    return;
  }
  memset(m, 0, sizeof(*m));
  m->in_cycles = m->last_cycles = cycles;
}

// Sum of the class words. Each word is written by that class alone and read
// whole; the sum wraps like the words do, so differences stay exact for any
// span below one counter wrap. Volatile reads: the words change under us.
static uint32_t IsrSum(const LoadMeter* m) {
  const volatile uint32_t* words = m->isr_cycles32;
  uint32_t sum = 0;
  for (unsigned i = 0; i < kLoadIsrClasses; ++i) {
    sum += words[i];
  }
  return sum;
}

// A clock reading and the interrupt sum that belong together. An interrupt
// that finished between the two reads would land on the wrong side of the
// stamp, so the sum is read before and after the clock until it holds still.
static uint32_t Stamp(const LoadMeter* m, LoadClock clock, uint32_t* isr_sum) {
  for (;;) {
    const uint32_t before = IsrSum(m);
    atomic_signal_fence(memory_order_seq_cst);
    const uint32_t cycles = clock();
    atomic_signal_fence(memory_order_seq_cst);
    if (IsrSum(m) == before) {
      *isr_sum = before;
      return cycles;
    }
  }
}

static uint32_t SliceOwn(const LoadMeter* m, uint32_t cycles,
                         uint32_t isr_sum) {
  const uint32_t wall = cycles - m->in_cycles;
  const uint32_t isr = isr_sum - m->isr_sum_at_in;
  return isr < wall ? wall - isr : 0;
}

void LoadMeterSwitchedIn(LoadMeter* m, unsigned slot, LoadClock clock) {
  if (m == NULL || clock == NULL) {
    return;
  }
  uint32_t isr_sum;
  const uint32_t cycles = Stamp(m, clock, &isr_sum);
  m->wall_cycles += cycles - m->last_cycles;
  m->last_cycles = cycles;
  m->current = slot < kLoadSlots ? slot : kLoadSlotOther;
  m->in_cycles = cycles;
  m->isr_sum_at_in = isr_sum;
  ++m->switches;
}

void LoadMeterSwitchedOut(LoadMeter* m, LoadClock clock) {
  if (m == NULL || clock == NULL) {
    return;
  }
  uint32_t isr_sum;
  const uint32_t cycles = Stamp(m, clock, &isr_sum);
  m->task_cycles[m->current] += SliceOwn(m, cycles, isr_sum);
  m->wall_cycles += cycles - m->last_cycles;
  m->last_cycles = cycles;
  // The slice is closed; a SwitchedIn always follows before the next Out.
  m->in_cycles = cycles;
  m->isr_sum_at_in = isr_sum;
}

void LoadMeterIsrBegin(const LoadMeter* m, LoadClock clock,
                       LoadIsrMark* mark) {
  if (m == NULL || clock == NULL || mark == NULL) {
    return;
  }
  mark->cycles = Stamp(m, clock, &mark->isr_sum);
}

void LoadMeterIsrEnd(LoadMeter* m, unsigned isr_class, LoadClock clock,
                     const LoadIsrMark* mark) {
  if (m == NULL || clock == NULL || mark == NULL ||
      isr_class >= kLoadIsrClasses) {
    return;
  }
  uint32_t isr_sum;
  const uint32_t cycles = Stamp(m, clock, &isr_sum);
  const uint32_t elapsed = cycles - mark->cycles;
  const uint32_t nested = isr_sum - mark->isr_sum;
  const uint32_t own = nested < elapsed ? elapsed - nested : 0;
  m->isr_cycles32[isr_class] += own;
  m->isr_cycles[isr_class] += own;
  ++m->isr_count[isr_class];
  if (m->isr_max_generation[isr_class] != m->window_generation) {
    m->isr_max_generation[isr_class] = m->window_generation;
    m->isr_max[isr_class] = 0;
  }
  if (own > m->isr_max[isr_class]) {
    m->isr_max[isr_class] = own;
  }
}

uint64_t LoadMeterOwnCycles(const LoadMeter* m, LoadClock clock) {
  if (m == NULL || clock == NULL) {
    return 0;
  }
  // A context switch anywhere between the first read and the last would mix
  // a closed slice with an open one, or pair the clock with the next slice's
  // start. The switch count moves only inside the scheduler hook, so the
  // whole read, clock included, repeats until it happened within one slice.
  const volatile uint32_t* switches = &m->switches;
  for (;;) {
    const uint32_t before = *switches;
    atomic_signal_fence(memory_order_seq_cst);
    uint32_t isr_sum;
    const uint32_t cycles = Stamp(m, clock, &isr_sum);
    const uint64_t own =
        m->task_cycles[m->current] + SliceOwn(m, cycles, isr_sum);
    atomic_signal_fence(memory_order_seq_cst);
    if (*switches == before) {
      return own;
    }
  }
}

void LoadMeterTotals(const LoadMeter* m, uint32_t cycles, LoadTotals* out) {
  if (m == NULL || out == NULL) {
    return;
  }
  memset(out, 0, sizeof(*out));
  out->wall_cycles = m->wall_cycles + (cycles - m->last_cycles);
  for (unsigned i = 0; i < kLoadSlots; ++i) {
    out->task_cycles[i] = m->task_cycles[i];
  }
  out->task_cycles[m->current] += SliceOwn(m, cycles, IsrSum(m));
  for (unsigned i = 0; i < kLoadIsrClasses; ++i) {
    out->isr_cycles[i] = m->isr_cycles[i];
    out->isr_count[i] = m->isr_count[i];
  }
  out->switches = m->switches;
}

uint32_t LoadMeterNewWindow(LoadMeter* m) {
  if (m == NULL) {
    return 0;
  }
  return ++m->window_generation;
}

uint32_t LoadMeterIsrMax(const LoadMeter* m, unsigned isr_class) {
  if (m == NULL || isr_class >= kLoadIsrClasses ||
      m->isr_max_generation[isr_class] != m->window_generation) {
    return 0;
  }
  return m->isr_max[isr_class];
}

void LoadReportFromTotals(const LoadTotals* begin, const LoadTotals* end,
                          LoadReport* out) {
  if (begin == NULL || end == NULL || out == NULL) {
    return;
  }
  out->wall_cycles = end->wall_cycles - begin->wall_cycles;
  for (unsigned i = 0; i < kLoadSlots; ++i) {
    out->task_cycles[i] = end->task_cycles[i] - begin->task_cycles[i];
  }
  for (unsigned i = 0; i < kLoadIsrClasses; ++i) {
    out->isr_cycles[i] = end->isr_cycles[i] - begin->isr_cycles[i];
    out->isr_count[i] = end->isr_count[i] - begin->isr_count[i];
  }
  out->switches = end->switches - begin->switches;
}

bool LoadReportEncode(const LoadReport* r, uint8_t* out, size_t capacity) {
  if (r == NULL || out == NULL || capacity < LOAD_REPORT_BYTES) {
    return false;
  }
  uint8_t* p = out;
  Put32(p, r->core_hz);
  p += 4;
  Put64(p, r->wall_cycles);
  p += 8;
  for (unsigned i = 0; i < kLoadSlots; ++i, p += 8) {
    Put64(p, r->task_cycles[i]);
  }
  for (unsigned i = 0; i < kLoadIsrClasses; ++i, p += 8) {
    Put64(p, r->isr_cycles[i]);
  }
  for (unsigned i = 0; i < kLoadIsrClasses; ++i, p += 4) {
    Put32(p, r->isr_count[i]);
  }
  for (unsigned i = 0; i < kLoadIsrClasses; ++i, p += 4) {
    Put32(p, r->isr_max[i]);
  }
  const uint32_t words[] = {
      r->switches,
      r->sensor_service_max,
      r->sensor_services,
      r->sensor_long_services,
      r->sensor_missed_wakes,
      r->control_step_max,
      r->control_step_own_max,
      r->control_gap_max,
      r->control_late_wakes,
      r->background_pass_max,
      r->background_pass_own_max,
      r->background_passes,
      r->background_late_wakes,
      r->background_step_max[0],
      r->background_step_max[1],
      r->background_step_max[2],
      r->background_step_max[3],
      r->background_step_max[4],
      r->background_step_max[5],
      r->foc_isr_max[0],
      r->foc_isr_max[1],
      r->foc_entry_age_max[0],
      r->foc_entry_age_max[1]};
  for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); ++i, p += 4) {
    Put32(p, words[i]);
  }
  return (size_t)(p - out) == LOAD_REPORT_BYTES;
}

bool LoadTrailerEncode(const LoadReport* prepare, const LoadReport* run,
                       uint8_t* out, size_t capacity) {
  if (prepare == NULL || run == NULL || out == NULL ||
      capacity < LOAD_TRAILER_BYTES) {
    return false;
  }
  Put32(out, LOAD_TRAILER_MAGIC);
  Put16(out + 4, LOAD_TRAILER_VERSION);
  Put16(out + 6, LOAD_REPORT_BYTES);
  return LoadReportEncode(prepare, out + 8, LOAD_REPORT_BYTES) &&
         LoadReportEncode(run, out + 8 + LOAD_REPORT_BYTES, LOAD_REPORT_BYTES);
}
