// CPU load meter: cycle accounting per task and per interrupt
// class, and the report that the tuning log carries as its trailer. Portable
// C: the caller passes a clock function that returns the cycle counter, so
// the host tests drive it with numbers and the board layer reads DWT.
//
// Ownership. Each counter has one writer: the scheduler hook writes the task
// cycles and the wall clock, each interrupt class writes its own cycles from
// inside that interrupt, and the maxima of a window belong to the generation
// the owner last saw. A higher-priority interrupt may finish between the clock
// read and the read of the interrupt words, so every stamp is taken as a
// consistent pair: the interrupt sum is read before and after the clock and
// the read repeats until the two agree. Readers of the totals mask interrupts.
//
// What the shares mean. A task's time is everything between its switch-in and
// switch-out minus the four wrapped interrupt classes. Interrupts that are not
// wrapped (SysTick, PendSV entry and exit, the HAL tick) stay inside the task
// they interrupted. The time between a switch-out and the next switch-in (the
// scheduler choosing the next task) belongs to no slot.
#ifndef HUIYA_CORE_INC_LOAD_METER_H_
#define HUIYA_CORE_INC_LOAD_METER_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Who was running. 0 is every task without a number, including the scheduler
// before the numbers are assigned.
enum {
  kLoadSlotOther = 0,
  kLoadSlotSensor,
  kLoadSlotControl,
  kLoadSlotBackground,
  kLoadSlotUart,
  kLoadSlotTimer,
  kLoadSlotIdle,
  kLoadSlots
};
// Interrupt classes that the board wraps. Interrupts of one class must not
// preempt each other (same NVIC priority): the class word has one writer at a
// time.
enum {
  kLoadIsrFoc = 0,     // ADC injected completion: both wheels' FOC.
  kLoadIsrPwm,         // TIM1/TIM8 update: compare reload.
  kLoadIsrSensorWake,  // TIM7: the 50 us sensor wake and its notification.
  kLoadIsrUart,        // USART1 and its DMA streams.
  kLoadIsrClasses
};
enum { kLoadBackgroundSteps = 6 };

// Returns the free-running cycle counter.
typedef uint32_t (*LoadClock)(void);

typedef struct {
  uint64_t task_cycles[kLoadSlots];  // Task time without the interrupts in it.
  uint64_t isr_cycles[kLoadIsrClasses];    // Own time, nested interrupts out.
  uint32_t isr_cycles32[kLoadIsrClasses];  // Low words for nesting arithmetic.
  uint32_t isr_count[kLoadIsrClasses];
  uint32_t isr_max[kLoadIsrClasses];  // Longest own time in the window.
  uint32_t isr_max_generation[kLoadIsrClasses];
  uint64_t wall_cycles;  // Extended at every switch.
  uint32_t switches;
  uint32_t window_generation;  // Bumped by a new window; maxima restart.
  unsigned current;            // Slot of the running task.
  uint32_t in_cycles, last_cycles;
  uint32_t isr_sum_at_in;  // Sum of the class words when the slice began.
} LoadMeter;

typedef struct {
  uint32_t cycles;
  uint32_t isr_sum;
} LoadIsrMark;

// Totals as they stand; the open slice goes to the running slot.
typedef struct {
  uint64_t wall_cycles, task_cycles[kLoadSlots], isr_cycles[kLoadIsrClasses];
  uint32_t isr_count[kLoadIsrClasses], switches;
} LoadTotals;

// One window of the run, as stored in the tuning log trailer.
typedef struct {
  uint32_t core_hz;
  uint64_t wall_cycles;
  uint64_t task_cycles[kLoadSlots];
  uint64_t isr_cycles[kLoadIsrClasses];
  uint32_t isr_count[kLoadIsrClasses];
  uint32_t isr_max[kLoadIsrClasses];
  uint32_t switches;
  uint32_t sensor_service_max, sensor_services, sensor_long_services,
      sensor_missed_wakes;
  uint32_t control_step_max, control_step_own_max, control_gap_max,
      control_late_wakes;
  uint32_t background_pass_max, background_pass_own_max, background_passes,
      background_late_wakes;
  uint32_t background_step_max[kLoadBackgroundSteps];
  uint32_t foc_isr_max[2], foc_entry_age_max[2];
} LoadReport;

#define LOAD_REPORT_BYTES 224u
#define LOAD_TRAILER_MAGIC 0x31444F4Cu  // ASCII "LO" stored little-endian.
#define LOAD_TRAILER_VERSION 1u
#define LOAD_TRAILER_BYTES (8u + 2u * LOAD_REPORT_BYTES)

void LoadMeterInit(LoadMeter* m, uint32_t cycles);
// Scheduler hooks. SwitchedIn names the slot that starts running now.
void LoadMeterSwitchedIn(LoadMeter* m, unsigned slot, LoadClock clock);
void LoadMeterSwitchedOut(LoadMeter* m, LoadClock clock);
// Interrupt wrappers: Begin at entry, End before return with the same mark.
void LoadMeterIsrBegin(const LoadMeter* m, LoadClock clock, LoadIsrMark* mark);
void LoadMeterIsrEnd(LoadMeter* m, unsigned isr_class, LoadClock clock,
                     const LoadIsrMark* mark);
// Own cycles of the running slot so far, open slice included, interrupts out.
// Task context of that slot only; repeats its reads across a context switch.
uint64_t LoadMeterOwnCycles(const LoadMeter* m, LoadClock clock);
// Task context, interrupts masked by the caller: the totals right now.
void LoadMeterTotals(const LoadMeter* m, uint32_t cycles, LoadTotals* out);
// Starts a window: maxima restart when their owners next see the generation.
uint32_t LoadMeterNewWindow(LoadMeter* m);
// The maximum of this class if it belongs to the current window, else 0.
uint32_t LoadMeterIsrMax(const LoadMeter* m, unsigned isr_class);
// end - begin into the report's counters; the maxima are the caller's.
void LoadReportFromTotals(const LoadTotals* begin, const LoadTotals* end,
                          LoadReport* out);
// Wire form, little-endian, LOAD_REPORT_BYTES. Returns false if short.
bool LoadReportEncode(const LoadReport* report, uint8_t* out, size_t capacity);
// The trailer: magic, version, report size, then the prepare and run windows.
bool LoadTrailerEncode(const LoadReport* prepare, const LoadReport* run,
                       uint8_t* out, size_t capacity);
#endif  // HUIYA_CORE_INC_LOAD_METER_H_
