// FOC interrupt timeline (S0 baseline measurement).
//
// Stamps the stage boundaries of one FOC interrupt with the DWT cycle counter
// so that trigger age, deadline checks, sample read, FOC, the end and the exit
// after this hook can be related inside the same sample; records samples that
// stopped early with their reason and the stage reached; keeps the identity
// and the end time of the last PRIMASK section that ran before the entry, the
// end of the last PWM update interrupt, the longest hold of every PRIMASK
// section and of the runtime board's critical sections, and the control
// task's start period, and the three-phase current sum and each
// phase current's RMS of the run samples per band of the active maximum
// compare. The header names the PWM
// window of the image, so a trigger-sweep dump decodes with its own phase.
// Everything is read over SWD after the run (Software/tools/foc_timeline.py).
//
// Built only with HUIYA_FOC_TIMELINE=1 (the tuning image). Each hook is a few
// loads and stores on DTCM state; the end hooks push one 28-byte record into
// AXI SRAM and update two histogram bins. No masking, no kernel calls.
//
// Collection runs only between FocTimelineReset (task context, before a run)
// and FocTimelineSeal (task context, after the run): outside that window no
// hook writes the table, so the sealed table is a stable snapshot and nothing
// is written before the first reset.
#ifndef HUIYA_CORE_INC_FOC_TIMELINE_H_
#define HUIYA_CORE_INC_FOC_TIMELINE_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pwm_window.h"

#ifndef HUIYA_FOC_TIMELINE
#define HUIYA_FOC_TIMELINE 0
#endif

enum {
  kFocTimelineRing = 128,
  kFocTimelineAgeBins = 32,   // age in 1 us bins; the last bin collects >= 31 us
  kFocTimelineEndBins = 40,   // elapsed in 1 us bins; the last bin collects >= 39 us
  kFocTimelineMaskIds = 32,   // PRIMASK section identities (0: none seen yet)
  kFocTimelinePreloadCycles = kPwmPreloadDeadlineTicks,  // the preload deadline in AdcSideIrq
  // Maximum compare in 0.05 (350-tick) bands; the last collects >= 0.75.
  kFocTimelineDutyBins = 16,
  kFocTimelineDutyBinTicks = 350,
  // "FOL3": the PWM window follows the head and the per-phase RMS follows the
  // phase sums ("FOL2" had neither, "FOLT" no phase sums either).
  kFocTimelineMagic = 0x334c4f46,
};

// Reason of a record. 0 is a normal end; Inhibit backend reasons are stored as
// they are (1..254); the values below mark exits that do not go through Inhibit
// in the interrupt itself.
enum {
  kFocTimelineReasonNormal = 0,
  kFocTimelineReasonInhibitNone = 0xfc,  // Inhibit(0): stop without a backend reason
  kFocTimelineReasonDeadline = 0xfd,  // Deadline() stopped the run
  kFocTimelineReasonGround = 0xfe,    // GroundUpdate() returned false
  kFocTimelineReasonTune = 0xff,      // ExternalIqUpdate() returned false
};
// Stage reached when a record was aborted: 0 before Deadline() returned, 1
// before the sample read finished, 2 before the owner's step (FocRunStep or
// MotorBenchStep) returned, 3 after.
enum { kFocTimelineStageEntry, kFocTimelineStageDeadline, kFocTimelineStageRead,
       kFocTimelineStageBench };

typedef struct {
  uint32_t sample;        // side generation (frames + 1) of the sample
  uint32_t entry_cycles;  // DWT at the entry of AdcSideIrq
  uint16_t age;           // cycles from the ADC trigger (kPwmTriggerPhase) to entry
  uint16_t t_deadline;    // cycles from entry: Deadline() returned
  uint16_t t_read;        // ADC, encoder and halls read, currents converted
  uint16_t t_bench;       // FocRunStep/MotorBenchStep returned (0 outside stage 4)
  uint16_t t_end;         // elapsed when the output was final (normal) or at the abort
  uint16_t t_exit;        // elapsed when the end hook stamped it, its last work
  uint16_t mask_end_ago;  // entry minus the end of the last PRIMASK section
  uint16_t up_end_ago;    // entry minus the end of the last PWM update IRQ (either side)
  uint8_t side;
  uint8_t mask_id;        // which PRIMASK section ended last
  uint8_t reason;         // kFocTimelineReason* or the Inhibit reason
  uint8_t stage;          // kFocTimelineStage* reached (3 for a normal record)
} FocTimelineRecord;

// Three-phase current sum (ia + ib + ic, mA) of the Run samples whose active
// maximum compare falls in one band. The sum of squares is a 64-bit count in
// two words so the table stays 4-byte aligned for the SWD dump.
typedef struct {
  uint32_t count;
  int32_t sum_ma;
  uint32_t square_lo, square_hi;  // sum of squares, mA^2
  uint32_t max_abs_ma;
} FocTimelinePhaseSum;
// The same samples' ia, ib and ic one by one: the sum of squares
// (mA^2) per phase as low and high words; the count is the phase sum's.
typedef struct {
  uint32_t square[3][2];
} FocTimelinePhaseRms;

typedef struct {
  uint32_t magic;             // kFocTimelineMagic once a reset completed
  uint32_t head;              // next ring slot
  // The image's PWM window (pwm_window.h), ticks: the trigger phase, the
  // preload deadline counted from it, the run's highest compare and the
  // later trigger of a trigger-sweep image (0 in production).
  uint32_t trigger_phase, preload_deadline, run_max_compare, trigger_shift;
  uint32_t count[2];          // normal records per side
  uint32_t aborted[2];        // aborted records per side
  uint32_t late[2];           // normal records with age + t_exit >= preload deadline
  FocTimelineRecord worst[2]; // largest age + t_exit per side, normal records
  uint32_t age_bins[2][kFocTimelineAgeBins];   // normal records
  uint32_t end_bins[2][kFocTimelineEndBins];   // normal records, t_end
  uint32_t hook_cycles_max;   // longest t_exit - t_end (the end hook's own cost)
  // TIM1 to TIM8 phase difference as read per side; the window is 5460..5740.
  uint32_t delta_min[2], delta_max[2];
  uint32_t mask_hold_max[kFocTimelineMaskIds];  // cycles per section id
  uint32_t critical_hold_max;   // cycles, runtime board taskENTER_CRITICAL
  // The same maxima counted only while FOC interrupts are running (a normal
  // FOC record ended less than 100 us before the section ended).
  uint32_t mask_hold_run_max[kFocTimelineMaskIds];
  uint32_t critical_hold_run_max;
  // Wall time of the critical sections, which includes FOC interrupts that
  // preempted them (BASEPRI does not stop NVIC 4); the hold maxima above are
  // the sections' own time with that FOC time subtracted.
  uint32_t critical_wall_max, critical_wall_run_max;
  uint32_t control_period_min;  // cycles between control task starts
  uint32_t control_period_max;
  uint32_t control_step_max;    // cycles of one control step
  uint32_t control_steps;
  uint32_t control_late;        // osDelayUntil reported a missed release
  FocTimelinePhaseSum phase_sum[2][kFocTimelineDutyBins];
  FocTimelinePhaseRms phase_rms[2][kFocTimelineDutyBins];
  FocTimelineRecord ring[kFocTimelineRing];  // oldest at head after wrap
} FocTimeline;
// Software/tools/foc_timeline.py decodes the dump by these offsets.
_Static_assert(sizeof(FocTimelineRecord) == 28, "foc_timeline.py RECORD");
_Static_assert(sizeof(FocTimelinePhaseSum) == 20, "foc_timeline.py PHASE_SUM");
_Static_assert(sizeof(FocTimelinePhaseRms) == 24, "foc_timeline.py PHASE_RMS");
_Static_assert(offsetof(FocTimeline, count) == 24, "foc_timeline.py WINDOW");
_Static_assert(offsetof(FocTimeline, phase_sum) == 992,
               "foc_timeline.py control fields end");
_Static_assert(offsetof(FocTimeline, phase_rms) == 1632,
               "foc_timeline.py phase RMS");
_Static_assert(offsetof(FocTimeline, ring) == 2400, "foc_timeline.py ring");

#if HUIYA_FOC_TIMELINE
#include "stm32h7xx.h"

extern FocTimeline gFocTimeline;
extern FocTimelineRecord gFocTimelineCurrent[2];
extern volatile bool gFocTimelineCollect;
extern uint32_t gFocTimelineMaskId, gFocTimelineMaskBeginCycles,
    gFocTimelineMaskDepth, gFocTimelineMaskLastId, gFocTimelineMaskLastEnd,
    gFocTimelineUpEnd[2], gFocTimelineControlLast, gFocTimelineLastFocEnd;
extern volatile uint32_t gFocTimelineFocBusy;

// Signed difference: a BASEPRI section can be preempted by the FOC interrupt
// between reading now and reading the last FOC end, which then lies in the
// future of now; that still counts as running.
static inline bool FocTimelineRunning(uint32_t now) {
  return (int32_t)(now - gFocTimelineLastFocEnd) < (int32_t)(100U * 280U);
}

// Task context, before a run: stops collection, clears the table, starts.
void FocTimelineReset(void);
// The run's highest compare in force: kPwmRunMaxCompare, or
// kPwmRunTwoPhaseMaxCompare for a run started in two-phase mode. Set at
// every FOC run start; the table takes it now while collecting, and at the
// next reset otherwise, so a sealed dump keeps its own run's value.
void FocTimelineRunCeiling(uint32_t compare);
// Task context, after a run: stops collection, then cleans the data cache so
// SWD reads the final table. The table stays unchanged until the next reset.
void FocTimelineSeal(void);
// ADC interrupt, end of AdcSideIrq on the normal path, elapsed = output final.
// Returns the elapsed cycles at its exit stamp, which the interrupt uses for
// its preload deadline so the record and the protection share one time; the
// stamp is the hook's last DWT read and only two halfword stores follow it.
uint32_t FocTimelineEnd(uint8_t side, uint32_t elapsed);
// ADC interrupt, after the protection stop on an early exit.
void FocTimelineAbort(uint8_t side, uint8_t reason, uint8_t stage);

static inline uint16_t FocTimelineClamp(uint32_t cycles) {
  return cycles > 0xffffU ? (uint16_t)0xffffU : (uint16_t)cycles;
}
static inline void FocTimelineEntry(uint8_t side, uint32_t sample,
                                    uint32_t entry, uint32_t age) {
  FocTimelineRecord* r = &gFocTimelineCurrent[side];
  r->sample = sample;
  r->entry_cycles = entry;
  r->age = FocTimelineClamp(age);
  r->t_deadline = r->t_read = r->t_bench = r->t_end = r->t_exit = 0;
  r->side = side;
  r->mask_id = (uint8_t)gFocTimelineMaskLastId;
  r->reason = kFocTimelineReasonNormal;
  r->stage = kFocTimelineStageEntry;
  r->mask_end_ago = FocTimelineClamp(entry - gFocTimelineMaskLastEnd);
  const uint32_t u0 = entry - gFocTimelineUpEnd[0];
  const uint32_t u1 = entry - gFocTimelineUpEnd[1];
  r->up_end_ago = FocTimelineClamp(u0 < u1 ? u0 : u1);
}
static inline void FocTimelineDeadline(uint8_t side) {
  FocTimelineRecord* r = &gFocTimelineCurrent[side];
  r->t_deadline = FocTimelineClamp(DWT->CYCCNT - r->entry_cycles);
  r->stage = kFocTimelineStageDeadline;
}
static inline void FocTimelineRead(uint8_t side) {
  FocTimelineRecord* r = &gFocTimelineCurrent[side];
  r->t_read = FocTimelineClamp(DWT->CYCCNT - r->entry_cycles);
  r->stage = kFocTimelineStageRead;
}
static inline void FocTimelineBench(uint8_t side) {
  FocTimelineRecord* r = &gFocTimelineCurrent[side];
  r->t_bench = FocTimelineClamp(DWT->CYCCNT - r->entry_cycles);
  r->stage = kFocTimelineStageBench;
}
static inline void FocTimelineDelta(uint8_t side, uint32_t delta) {
  if (!gFocTimelineCollect) {
    return;
  }
  if (gFocTimeline.delta_min[side] == 0U ||
      delta < gFocTimeline.delta_min[side]) {
    gFocTimeline.delta_min[side] = delta;
  }
  if (delta > gFocTimeline.delta_max[side]) {
    gFocTimeline.delta_max[side] = delta;
  }
}
// PWM update interrupt, after the compare registers were written.
static inline void FocTimelineUpEnd(uint8_t side) {
  gFocTimelineUpEnd[side] = DWT->CYCCNT;
}
// Amperes to milliamperes, rounded and clamped to +-65535 so that a square
// fits one word.
static inline int32_t FocTimelineMilliamps(float a) {
  const float scaled = a * 1000.0f;
  return scaled > 65535.0f    ? 65535
         : scaled < -65535.0f ? -65535
                              : (int32_t)(scaled + (scaled < 0 ? -.5f : .5f));
}
static inline uint32_t FocTimelineMagnitude(int32_t ma) {
  return ma < 0 ? (uint32_t)-ma : (uint32_t)ma;
}
// Adds one square to a 64-bit sum kept as low and high words.
static inline void FocTimelineSquareAdd(uint32_t* lo, uint32_t* hi,
                                        uint32_t square) {
  const uint32_t sum = *lo + square;
  *hi += sum < square ? 1U : 0U;
  *lo = sum;
}
// ADC interrupt, a Run sample that FocRunStep accepted: its phase currents
// (A) and the largest compare active while it was converted. Adds the
// three-phase sum and each phase's square to the
// compare's band.
static inline void FocTimelinePhaseSumAdd(uint8_t side, uint32_t compare,
                                          const float phase_a[3]) {
  if (!gFocTimelineCollect) {
    return;
  }
  uint32_t bin = compare / kFocTimelineDutyBinTicks;
  if (bin >= kFocTimelineDutyBins) {
    bin = kFocTimelineDutyBins - 1U;
  }
  FocTimelinePhaseSum* b = &gFocTimeline.phase_sum[side][bin];
  const int32_t ma =
      FocTimelineMilliamps(phase_a[0] + phase_a[1] + phase_a[2]);
  const uint32_t magnitude = FocTimelineMagnitude(ma);
  ++b->count;
  b->sum_ma += ma;
  FocTimelineSquareAdd(&b->square_lo, &b->square_hi, magnitude * magnitude);
  if (magnitude > b->max_abs_ma) {
    b->max_abs_ma = magnitude;
  }
  FocTimelinePhaseRms* r = &gFocTimeline.phase_rms[side][bin];
  for (unsigned i = 0; i < 3U; ++i) {
    const uint32_t m = FocTimelineMagnitude(FocTimelineMilliamps(phase_a[i]));
    FocTimelineSquareAdd(&r->square[i][0], &r->square[i][1], m * m);
  }
}
// Inside a PRIMASK section, right after __disable_irq and right before the
// restore. Nested sections keep the outer identity. The identity and end time
// are kept always; the hold maximum only while collecting.
static inline void FocTimelineMaskBegin(uint32_t id) {
  if (gFocTimelineMaskDepth++ == 0U) {
    gFocTimelineMaskId = id;
    gFocTimelineMaskBeginCycles = DWT->CYCCNT;
  }
}
static inline void FocTimelineMaskEnd(void) {
  if (gFocTimelineMaskDepth == 0U || --gFocTimelineMaskDepth != 0U) {
    return;
  }
  const uint32_t now = DWT->CYCCNT;
  const uint32_t held = now - gFocTimelineMaskBeginCycles;
  const uint32_t id = gFocTimelineMaskId < kFocTimelineMaskIds
                          ? gFocTimelineMaskId
                          : kFocTimelineMaskIds - 1U;
  if (gFocTimelineCollect) {
    if (held > gFocTimeline.mask_hold_max[id]) {
      gFocTimeline.mask_hold_max[id] = held;
    }
    if (FocTimelineRunning(now) && held > gFocTimeline.mask_hold_run_max[id]) {
      gFocTimeline.mask_hold_run_max[id] = held;
    }
  }
  gFocTimelineMaskLastId = id;
  gFocTimelineMaskLastEnd = now;
}
// Around taskENTER_CRITICAL / taskEXIT_CRITICAL (runtime board, motor stop).
// The begin value is wall time minus the FOC interrupt time accumulated so
// far, so the end can separate the section's own time from FOC preemption.
typedef struct {
  uint32_t wall, own;
} FocTimelineCriticalMark;
// One consistent pair of the wall clock and the accumulated FOC time: a FOC
// interrupt between the two reads changes busy, so the pair is read again.
static inline FocTimelineCriticalMark FocTimelineCriticalBeginMark(void) {
  uint32_t now, busy;
  do {
    busy = gFocTimelineFocBusy;
    now = DWT->CYCCNT;
  } while (busy != gFocTimelineFocBusy);
  return (FocTimelineCriticalMark){now, now - busy};
}
static inline void FocTimelineCriticalEndMark(FocTimelineCriticalMark begin) {
  uint32_t now, busy;
  do {
    busy = gFocTimelineFocBusy;
    now = DWT->CYCCNT;
  } while (busy != gFocTimelineFocBusy);
  const uint32_t wall = now - begin.wall;
  const uint32_t own = (now - busy) - begin.own;
  if (!gFocTimelineCollect) {
    return;
  }
  const bool running = FocTimelineRunning(now);
  if (own > gFocTimeline.critical_hold_max) {
    gFocTimeline.critical_hold_max = own;
  }
  if (running && own > gFocTimeline.critical_hold_run_max) {
    gFocTimeline.critical_hold_run_max = own;
  }
  if (wall > gFocTimeline.critical_wall_max) {
    gFocTimeline.critical_wall_max = wall;
  }
  if (running && wall > gFocTimeline.critical_wall_run_max) {
    gFocTimeline.critical_wall_run_max = wall;
  }
}
#define FocTimelineCriticalBegin() FocTimelineCriticalBeginMark()
#define FocTimelineCriticalEnd(begin) FocTimelineCriticalEndMark(begin)
// Control task: at the start of a step (after the delay) and at its end.
static inline uint32_t FocTimelineControlBegin(bool late) {
  const uint32_t now = DWT->CYCCNT;
  if (!gFocTimelineCollect) {
    gFocTimelineControlLast = 0;
    return now;
  }
  if (gFocTimelineControlLast != 0U) {
    const uint32_t period = now - gFocTimelineControlLast;
    if (gFocTimeline.control_steps == 0U ||
        period < gFocTimeline.control_period_min) {
      gFocTimeline.control_period_min = period;
    }
    if (period > gFocTimeline.control_period_max) {
      gFocTimeline.control_period_max = period;
    }
    ++gFocTimeline.control_steps;
  }
  if (late) {
    ++gFocTimeline.control_late;
  }
  gFocTimelineControlLast = now;
  return now;
}
static inline void FocTimelineControlEnd(uint32_t begin) {
  const uint32_t step = DWT->CYCCNT - begin;
  if (gFocTimelineCollect && step > gFocTimeline.control_step_max) {
    gFocTimeline.control_step_max = step;
  }
}
#else
static inline void FocTimelineReset(void) {}
static inline void FocTimelineRunCeiling(uint32_t compare) { (void)compare; }
static inline void FocTimelineSeal(void) {}
static inline uint32_t FocTimelineEnd(uint8_t side, uint32_t elapsed) {
  (void)side;
  return elapsed;
}
static inline void FocTimelineAbort(uint8_t side, uint8_t reason,
                                    uint8_t stage) {
  (void)side;
  (void)reason;
  (void)stage;
}
static inline void FocTimelineEntry(uint8_t side, uint32_t sample,
                                    uint32_t entry, uint32_t age) {
  (void)side;
  (void)sample;
  (void)entry;
  (void)age;
}
static inline void FocTimelineDeadline(uint8_t side) { (void)side; }
static inline void FocTimelineRead(uint8_t side) { (void)side; }
static inline void FocTimelineBench(uint8_t side) { (void)side; }
static inline void FocTimelineUpEnd(uint8_t side) { (void)side; }
static inline void FocTimelinePhaseSumAdd(uint8_t side, uint32_t compare,
                                          const float phase_a[3]) {
  (void)side;
  (void)compare;
  (void)phase_a;
}
static inline void FocTimelineDelta(uint8_t side, uint32_t delta) {
  (void)side;
  (void)delta;
}
static inline void FocTimelineMaskBegin(uint32_t id) { (void)id; }
static inline void FocTimelineMaskEnd(void) {}
typedef struct {
  uint32_t wall, own;
} FocTimelineCriticalMark;
static inline FocTimelineCriticalMark FocTimelineCriticalBegin(void) {
  return (FocTimelineCriticalMark){0, 0};
}
static inline void FocTimelineCriticalEnd(FocTimelineCriticalMark begin) {
  (void)begin;
}
static inline uint32_t FocTimelineControlBegin(bool late) {
  (void)late;
  return 0;
}
static inline void FocTimelineControlEnd(uint32_t begin) { (void)begin; }
#endif
#endif  // HUIYA_CORE_INC_FOC_TIMELINE_H_
