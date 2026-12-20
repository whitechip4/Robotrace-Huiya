// Board layer of the CPU load meter. Reads DWT, receives the
// scheduler and interrupt hooks, and collects the owners' maxima into one
// LoadReport per window. Every function is inert until LoadBoardInit ran.
//
// Costs (estimates, not measured on the target). The scheduler hooks add a
// few dozen instructions to each context switch; the interrupt wrappers add
// a DWT read and two sums of the four class words at entry and at exit.
// Nothing here allocates, blocks or masks interrupts except Mark and Report,
// which copy the totals (about 200 bytes) under PRIMASK; the longest hold is
// kept in gLoadBoardMaskCyclesMax.
//
// The meter is built into the production and tuning images and left out of
// the timing-profile image, whose own instrumentation it would disturb.
#ifndef HUIYA_CORE_INC_LOAD_BOARD_H_
#define HUIYA_CORE_INC_LOAD_BOARD_H_
#include <stdbool.h>
#include <stdint.h>

#include "load_meter.h"

#if defined(HUIYA_LOAD_METER_ENABLED) && HUIYA_LOAD_METER_ENABLED && \
    defined(HUIYA_PRODUCTION) && !defined(HUIYA_TIMING_PROFILE)
#define HUIYA_LOAD_METER 1
#else
#define HUIYA_LOAD_METER 0
#endif

// Totals and the maxima's generation at one instant: the start of a window.
typedef struct {
  LoadTotals totals;
  uint32_t generation;
} LoadMark;

#if HUIYA_LOAD_METER
// Longest PRIMASK hold of Mark/Report in cycles, measured from the first to
// the last DWT read inside the mask, for the debugger.
extern volatile uint32_t gLoadBoardMaskCyclesMax;
// Before the scheduler starts.
void LoadBoardInit(void);
// Task numbers for the scheduler hook. Called once from a running task after
// every task exists; the idle and timer tasks come from the kernel.
void LoadBoardAssignTasks(void* sensor, void* control, void* background,
                          void* uart);
// Scheduler hooks (FreeRTOSConfig.h traceTASK_SWITCHED_IN/OUT).
void LoadBoardSwitchedIn(unsigned task_number);
void LoadBoardSwitchedOut(void);
// Interrupt wrappers: Begin at entry, End before return with the same mark.
void LoadBoardIsrBegin(LoadIsrMark* mark);
void LoadBoardIsrEnd(unsigned isr_class, const LoadIsrMark* mark);
// Owners' statistics of the current window. Each is called by its owner.
// missed_wakes_now is the number of wakes this service found merged into it.
void LoadBoardSensorService(uint32_t cycles, bool long_service,
                            uint32_t missed_wakes_now);
void LoadBoardControlStep(uint32_t wall_cycles, uint32_t own_cycles,
                          uint32_t gap_cycles, bool late_wake);
void LoadBoardBackgroundPass(uint32_t wall_cycles, uint32_t own_cycles,
                             const uint32_t step_cycles[kLoadBackgroundSteps],
                             bool late_wake);
// Own cycles of the running task so far (interrupts out) and the raw counter.
uint64_t LoadBoardOwnCycles(void);
uint32_t LoadBoardCycles(void);
// Starts a window from now: the mark holds the totals, and every maximum
// restarts. Task context; masks interrupts briefly.
void LoadBoardMark(LoadMark* mark);
// The window from the mark until now, with the owners' maxima and the motor
// board's FOC interrupt figures. Task context.
void LoadBoardReport(const LoadMark* mark, LoadReport* out);
#else
// Images without the meter keep the call sites and pay nothing.
static inline void LoadBoardInit(void) {}
static inline void LoadBoardAssignTasks(void* s, void* c, void* b, void* u) {
  (void)s;
  (void)c;
  (void)b;
  (void)u;
}
static inline void LoadBoardIsrBegin(LoadIsrMark* mark) { (void)mark; }
static inline void LoadBoardIsrEnd(unsigned isr_class,
                                   const LoadIsrMark* mark) {
  (void)isr_class;
  (void)mark;
}
static inline void LoadBoardSensorService(uint32_t cycles, bool long_service,
                                          uint32_t missed_wakes_now) {
  (void)cycles;
  (void)long_service;
  (void)missed_wakes_now;
}
static inline void LoadBoardControlStep(uint32_t wall_cycles,
                                        uint32_t own_cycles,
                                        uint32_t gap_cycles, bool late_wake) {
  (void)wall_cycles;
  (void)own_cycles;
  (void)gap_cycles;
  (void)late_wake;
}
static inline void LoadBoardBackgroundPass(
    uint32_t wall_cycles, uint32_t own_cycles,
    const uint32_t step_cycles[kLoadBackgroundSteps], bool late_wake) {
  (void)wall_cycles;
  (void)own_cycles;
  (void)step_cycles;
  (void)late_wake;
}
static inline uint64_t LoadBoardOwnCycles(void) { return 0; }
static inline uint32_t LoadBoardCycles(void) { return 0; }
static inline void LoadBoardMark(LoadMark* mark) {
  if (mark != NULL) {
    *mark = (LoadMark){0};
  }
}
static inline void LoadBoardReport(const LoadMark* mark, LoadReport* out) {
  (void)mark;
  if (out != NULL) {
    *out = (LoadReport){0};
  }
}
#endif
#endif  // HUIYA_CORE_INC_LOAD_BOARD_H_
