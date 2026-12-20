#include "run_record_state.h"

#include <stddef.h>

// The word: generation in bits 8..31, the return expiry in bit 7, the lease
// in bit 6, the failure reason in bits 3..5, the phase in bits 0..2.
#define kPhaseMask UINT32_C(0x7)
#define kFailShift 3
#define kFailMask (UINT32_C(0x7) << kFailShift)
#define kLeasedBit (UINT32_C(1) << 6)
#define kExpiredBit (UINT32_C(1) << 7)
#define kGenerationShift 8

static uint32_t Word(uint32_t generation, RunRecordPhase phase,
                     RunRecordFail fail, uint32_t flags) {
  return (generation & kRunRecordGenerationMask) << kGenerationShift | flags |
         ((uint32_t)fail << kFailShift) | (uint32_t)phase;
}
static uint32_t Generation(uint32_t word) { return word >> kGenerationShift; }
static RunRecordPhase Phase(uint32_t word) {
  return (RunRecordPhase)(word & kPhaseMask);
}
static RunRecordFail Fail(uint32_t word) {
  return (RunRecordFail)((word & kFailMask) >> kFailShift);
}
static uint32_t Load(const RunRecordState* s) {
  return atomic_load_explicit(&((RunRecordState*)s)->word,
                              memory_order_acquire);
}
static uint32_t Returned(const RunRecordState* s) {
  return atomic_load_explicit(&((RunRecordState*)s)->returned,
                              memory_order_acquire);
}
// One swap: true when this caller moved the word from `old`.
static bool Swap(RunRecordState* s, uint32_t* old, uint32_t desired) {
  return atomic_compare_exchange_strong_explicit(
      &s->word, old, desired, memory_order_acq_rel, memory_order_acquire);
}
static bool Running(RunRecordPhase phase) {
  return phase == kRecordRecording || phase == kRecordFinalizing;
}
// The clock in ms, 32 bits: a lease left set reads as lapsed for 24.8 days
// (the signed window), far past any wait before the next run. In us the
// window would close after 35.8 min and refuse Prepare.
static uint32_t Ms(uint64_t now_us) { return (uint32_t)(now_us / 1000u); }
// The lease deadline has passed.
static bool Lapsed(const RunRecordState* s, uint64_t now_us) {
  const uint32_t deadline = atomic_load_explicit(
      &((RunRecordState*)s)->lease_deadline_ms, memory_order_acquire);
  return (int32_t)(deadline - Ms(now_us)) <= 0;
}

void RunRecordStateInit(RunRecordState* s) {
  if (s == NULL) {
    return;
  }
  atomic_init(&s->word, Word(0, kRecordIdle, kRecordFailNone, 0));
  atomic_init(&s->returned, 0u);
  atomic_init(&s->lease_deadline_ms, 0u);
  s->off_us = 0;
  s->off_generation = 0;
  s->off_seen = s->returned_seen = false;
}

// Prepare's word change alone: Recording(g+1) from a returned, unleased,
// unexpired, stopped word. Touches no field of the control task.
static RunRecordPrepareResult Next(RunRecordState* s, uint64_t now_us,
                                   uint32_t* generation) {
  uint32_t old = Load(s);
  for (;;) {
    const uint32_t g = Generation(old);
    if (old & kExpiredBit) {
      return kRecordPrepareFatal;
    }
    if (Running(Phase(old))) {
      return kRecordPrepareBusy;
    }
    if (Returned(s) != g) {
      return kRecordPrepareNotReturned;
    }
    if (old & kLeasedBit) {
      if (!Lapsed(s, now_us)) {
        return kRecordPrepareLeased;
      }
      // A lapsed lease: cleared, then prepared from the cleared word.
      (void)Swap(s, &old, old & ~kLeasedBit);
      old = Load(s);
      continue;
    }
    uint32_t next = (g + 1u) & kRunRecordGenerationMask;
    if (next == 0U) {
      next = 1U;  // UART object generations reserve zero.
    }
    if (Swap(s, &old, Word(next, kRecordRecording, kRecordFailNone, 0))) {
      *generation = next;
      return kRecordPrepared;
    }
    // Another writer moved the word (the lease bit, a load): look again.
  }
}

RunRecordPrepareResult RunRecordStatePrepare(RunRecordState* s, uint64_t now_us,
                                             uint32_t* generation) {
  if (s == NULL) {
    return kRecordPrepareInvalid;
  }
  uint32_t next = 0;
  const RunRecordPrepareResult r = Next(s, now_us, &next);
  if (r == kRecordPrepared) {
    s->off_seen = s->returned_seen = false;
    if (generation != NULL) {
      *generation = next;
    }
  }
  return r;
}

bool RunRecordStateOff(RunRecordState* s, uint64_t now_us) {
  // A record task that failed the record early (Failed before Off) still
  // owes the return: both watches start whatever the phase.
  if (s == NULL || Phase(Load(s)) == kRecordIdle) {
    return false;
  }
  if (!s->off_seen) {
    s->off_seen = true;
    s->off_us = now_us;
    s->off_generation = Generation(Load(s));
  }
  return true;
}

RunRecordPrepareResult RunRecordStateLoadBegin(RunRecordState* s,
                                               uint64_t now_us,
                                               uint32_t* generation) {
  if (s == NULL || generation == NULL) {
    return kRecordPrepareInvalid;
  }
  return Next(s, now_us, generation);
}

bool RunRecordStateLoadEnd(RunRecordState* s, uint32_t generation,
                           bool loaded) {
  if (s == NULL) {
    return false;
  }
  uint32_t old = Load(s);
  while (Phase(old) == kRecordRecording && Generation(old) == generation) {
    const uint32_t ended =
        Word(generation, loaded ? kRecordSealed : kRecordDiscarded,
             kRecordFailNone, old & kExpiredBit);
    if (Swap(s, &old, ended)) {
      return true;
    }
  }
  return false;
}

bool RunRecordStateFinalize(RunRecordState* s) {
  if (s == NULL) {
    return false;
  }
  uint32_t old = Load(s);
  while (Phase(old) == kRecordRecording) {
    if (Swap(s, &old,
             (old & ~(kPhaseMask | kFailMask)) | (uint32_t)kRecordFinalizing)) {
      return true;
    }
  }
  return false;
}

void RunRecordStateWatch(RunRecordState* s, uint64_t now_us) {
  if (s == NULL || !s->off_seen) {
    return;
  }
  const uint64_t elapsed = now_us - s->off_us;
  uint32_t old = Load(s);
  // Only the generation whose Off started the watches: a Flash load
  // (RunRecordStateLoadBegin) moves to a later one without any Off.
  if (Generation(old) != s->off_generation) {
    return;
  }
  if (elapsed >= kRunRecordCompleteUs) {
    while (Running(Phase(old)) && Generation(old) == s->off_generation) {
      const uint32_t failed = (old & ~(kPhaseMask | kFailMask)) |
                              ((uint32_t)kRecordFailDeadline << kFailShift) |
                              (uint32_t)kRecordFailed;
      if (Swap(s, &old, failed)) {
        old = failed;
        break;
      }
    }
  }
  if (s->returned_seen || (old & kExpiredBit) ||
      Generation(old) != s->off_generation) {
    return;
  }
  if (Returned(s) == Generation(old)) {
    s->returned_seen = true;  // Before its deadline: the storage is free.
    return;
  }
  if (elapsed >= kRunRecordReturnUs) {
    while (!(old & kExpiredBit) && Generation(old) == s->off_generation) {
      if (Swap(s, &old, old | kExpiredBit)) {
        break;
      }
    }
  }
}

bool RunRecordStateMayWrite(const RunRecordState* s, uint32_t generation) {
  if (s == NULL) {
    return false;
  }
  const uint32_t word = Load(s);
  return Phase(word) != kRecordIdle && Generation(word) == generation &&
         Returned(s) != generation;
}

bool RunRecordStateFinalizing(const RunRecordState* s, uint32_t generation) {
  if (s == NULL) {
    return false;
  }
  const uint32_t word = Load(s);
  return Phase(word) == kRecordFinalizing && Generation(word) == generation;
}

bool RunRecordStateClose(RunRecordState* s, uint32_t generation,
                         bool complete) {
  if (s == NULL) {
    return false;
  }
  uint32_t old = Load(s);
  for (;;) {
    const RunRecordPhase phase = Phase(old);
    if (Generation(old) != generation ||
        (complete ? phase != kRecordFinalizing : !Running(phase))) {
      return false;  // Already Failed by the watch, or not this generation.
    }
    const uint32_t closed =
        (old & ~(kPhaseMask | kFailMask)) |
        (complete ? (uint32_t)kRecordSealed
                  : ((uint32_t)kRecordFailFinish << kFailShift) |
                        (uint32_t)kRecordFailed);
    if (Swap(s, &old, closed)) {
      return true;
    }
  }
}

void RunRecordStateReturn(RunRecordState* s, uint32_t generation) {
  if (s != NULL) {
    atomic_store_explicit(&s->returned, generation & kRunRecordGenerationMask,
                          memory_order_release);
  }
}

RunRecordStateView RunRecordStateRead(const RunRecordState* s) {
  if (s == NULL) {
    return (RunRecordStateView){0};
  }
  const uint32_t word = Load(s);
  const uint32_t g = Generation(word);
  const bool returned = Returned(s) == g;
  const bool expired = (word & kExpiredBit) != 0;
  return (RunRecordStateView){
      .generation = g,
      .phase = Phase(word),
      .fail = Fail(word),
      .returned = returned,
      .return_expired = expired,
      .leased = (word & kLeasedBit) != 0,
      .readable = Phase(word) == kRecordSealed && returned && !expired};
}

bool RunRecordStateFatal(const RunRecordState* s) {
  return s != NULL && (Load(s) & kExpiredBit) != 0;
}

RunRecordLeaseResult RunRecordStateLease(RunRecordState* s, uint64_t now_us,
                                         uint32_t* generation) {
  if (s == NULL) {
    return kRecordLeaseInvalid;
  }
  uint32_t old = Load(s);
  for (;;) {
    if (old & kExpiredBit) {
      return kRecordLeaseUnreadable;
    }
    if (Phase(old) != kRecordSealed) {
      return kRecordLeaseNoRecord;
    }
    if (Returned(s) != Generation(old)) {
      return kRecordLeaseWaitReturn;
    }
    // The deadline is published before the bit, so Prepare never sees the
    // bit with an older deadline.
    atomic_store_explicit(&s->lease_deadline_ms, Ms(now_us + kRunRecordLeaseUs),
                          memory_order_release);
    if (Swap(s, &old, old | kLeasedBit)) {
      if (generation != NULL) {
        *generation = Generation(old);
      }
      return kRecordLeaseGranted;
    }
  }
}

bool RunRecordStateLeaseHeld(const RunRecordState* s, uint32_t generation,
                             uint64_t now_us) {
  if (s == NULL) {
    return false;
  }
  const uint32_t word = Load(s);
  return Phase(word) == kRecordSealed && (word & kLeasedBit) &&
         !(word & kExpiredBit) && Generation(word) == generation &&
         !Lapsed(s, now_us);
}

void RunRecordStateLeaseEnd(RunRecordState* s, uint32_t generation) {
  if (s == NULL) {
    return;
  }
  uint32_t old = Load(s);
  while ((old & kLeasedBit) && Generation(old) == generation) {
    if (Swap(s, &old, old & ~kLeasedBit)) {
      return;
    }
  }
}

bool RunRecordStateReading(const RunRecordState* s, uint64_t now_us) {
  return s != NULL && (Load(s) & kLeasedBit) && !Lapsed(s, now_us);
}

bool RunRecordStateDiscard(RunRecordState* s, uint64_t now_us) {
  if (s == NULL) {
    return false;
  }
  uint32_t old = Load(s);
  for (;;) {
    if ((old & kExpiredBit) || Returned(s) != Generation(old) ||
        (Phase(old) != kRecordSealed && Phase(old) != kRecordFailed) ||
        ((old & kLeasedBit) && !Lapsed(s, now_us))) {
      return false;
    }
    if (Swap(s, &old,
             Word(Generation(old), kRecordDiscarded, kRecordFailNone, 0))) {
      return true;
    }
  }
}
