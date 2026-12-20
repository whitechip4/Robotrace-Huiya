// FOC interrupt timeline. See foc_timeline.h.
#include "foc_timeline.h"

#if HUIYA_FOC_TIMELINE
#include <stddef.h>
#include <string.h>

#include "fast_code.h"

// Ring and histograms live in AXI SRAM (DTCM is at its static budget); the
// hot per-side state stays in DTCM. The table is NOLOAD, so nothing reads it
// as valid before the first reset wrote the magic word.
FocTimeline gFocTimeline __attribute__((section(".axisram"), aligned(32)));
FocTimelineRecord gFocTimelineCurrent[2];
volatile bool gFocTimelineCollect;
uint32_t gFocTimelineMaskId, gFocTimelineMaskBeginCycles, gFocTimelineMaskDepth,
    gFocTimelineMaskLastId, gFocTimelineMaskLastEnd, gFocTimelineUpEnd[2],
    gFocTimelineControlLast, gFocTimelineLastFocEnd;
volatile uint32_t gFocTimelineFocBusy;
static uint32_t run_ceiling = kPwmRunMaxCompare;

void FocTimelineRunCeiling(uint32_t compare) {
  run_ceiling = compare;
  if (gFocTimelineCollect) {
    gFocTimeline.run_max_compare = compare;
  }
}

void FocTimelineReset(void) {
  // Collection is off while the table is cleared, so an interrupt that runs in
  // between writes nothing. The mask identity bookkeeping is not touched; it
  // belongs to whichever section is open.
  gFocTimelineCollect = false;
  __DSB();
  memset(&gFocTimeline, 0, sizeof(gFocTimeline));
  gFocTimelineControlLast = 0;
  gFocTimelineLastFocEnd = DWT->CYCCNT - 1000000U;  // not running
  gFocTimeline.trigger_phase = kPwmTriggerPhase;
  gFocTimeline.preload_deadline = kPwmPreloadDeadlineTicks;
  gFocTimeline.run_max_compare = run_ceiling;
  gFocTimeline.trigger_shift = kPwmTriggerShiftTicks;
  gFocTimeline.magic = kFocTimelineMagic;
  __DSB();
  gFocTimelineCollect = true;
}

void FocTimelineSeal(void) {
  // Freeze first, then clean: every hook checks the flag before it writes, so
  // the cleaned lines hold the final table until the next reset.
  gFocTimelineCollect = false;
  __DSB();
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_CleanDCache_by_Addr((uint32_t*)&gFocTimeline, sizeof(gFocTimeline));
  }
}

// Copies the record into the ring and returns its slot. t_exit is stamped by
// the caller as its last work, so that everything the hook did is inside it.
HUIYA_FAST_CODE static FocTimelineRecord* Push(const FocTimelineRecord* r) {
  FocTimeline* t = &gFocTimeline;
  uint32_t head = t->head;
  if (head >= kFocTimelineRing) {
    head = 0;
  }
  FocTimelineRecord* slot = &t->ring[head];
  *slot = *r;
  t->head = (head + 1U) % kFocTimelineRing;
  return slot;
}

HUIYA_FAST_CODE uint32_t FocTimelineEnd(uint8_t side, uint32_t elapsed) {
  if (!gFocTimelineCollect) {
    return elapsed;
  }
  FocTimelineRecord* r = &gFocTimelineCurrent[side];
  r->t_end = FocTimelineClamp(elapsed);
  r->stage = kFocTimelineStageBench;
  FocTimeline* t = &gFocTimeline;
  ++t->count[side];
  uint32_t bin = r->age / 280U;
  if (bin >= kFocTimelineAgeBins) {
    bin = kFocTimelineAgeBins - 1U;
  }
  ++t->age_bins[side][bin];
  bin = elapsed / 280U;
  if (bin >= kFocTimelineEndBins) {
    bin = kFocTimelineEndBins - 1U;
  }
  ++t->end_bins[side][bin];
  FocTimelineRecord* slot = Push(r);
  // Provisional exit time for the counters, then every update, then the final
  // stamp as the hook's last DWT read. Only two halfword stores follow it, so
  // the returned time covers everything the hook did; the interrupt judges its
  // preload deadline on that value. late and hook_cycles_max use the
  // provisional time, which precedes the final one by the worst copy (about
  // 30 cycles).
  uint32_t exit_elapsed = DWT->CYCCNT - r->entry_cycles;
  uint16_t t_exit = FocTimelineClamp(exit_elapsed);
  slot->t_exit = t_exit;
  const uint32_t total = (uint32_t)r->age + t_exit;
  if (total >= kFocTimelinePreloadCycles) {
    ++t->late[side];
  }
  const bool worst =
      total > (uint32_t)t->worst[side].age + t->worst[side].t_exit;
  if (worst) {
    t->worst[side] = *slot;
  }
  const uint32_t hook = (uint32_t)t_exit - r->t_end;
  if (hook > t->hook_cycles_max) {
    t->hook_cycles_max = hook;
  }
  exit_elapsed = DWT->CYCCNT - r->entry_cycles;
  gFocTimelineLastFocEnd = r->entry_cycles + exit_elapsed;
  gFocTimelineFocBusy += exit_elapsed;
  t_exit = FocTimelineClamp(exit_elapsed);
  slot->t_exit = t_exit;
  if (worst) {
    t->worst[side].t_exit = t_exit;
  }
  return exit_elapsed;
}

HUIYA_FAST_CODE void FocTimelineAbort(uint8_t side, uint8_t reason,
                                      uint8_t stage) {
  if (!gFocTimelineCollect) {
    return;
  }
  FocTimelineRecord* r = &gFocTimelineCurrent[side];
  r->t_end = FocTimelineClamp(DWT->CYCCNT - r->entry_cycles);
  r->reason = reason == kFocTimelineReasonNormal
                  ? (uint8_t)kFocTimelineReasonInhibitNone
                  : reason;
  r->stage = stage;
  ++gFocTimeline.aborted[side];
  FocTimelineRecord* slot = Push(r);
  const uint32_t exit_elapsed = DWT->CYCCNT - r->entry_cycles;
  gFocTimelineFocBusy += exit_elapsed;
  slot->t_exit = FocTimelineClamp(exit_elapsed);
}
#endif
