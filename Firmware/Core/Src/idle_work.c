#include "idle_work.h"

#include <stddef.h>

void IdleWorkInit(IdleWork* work) {
  if (work != NULL) {
    atomic_init(&work->owner, (uint32_t)kIdleNone);
  }
}
static bool Take(IdleWork* work, IdleWorkKind kind) {
  uint32_t expected = kIdleNone;
  return atomic_compare_exchange_strong_explicit(
      &work->owner, &expected, (uint32_t)kind, memory_order_acq_rel,
      memory_order_acquire);
}
bool IdleWorkClaim(IdleWork* work, IdleWorkKind kind) {
  return work != NULL && kind > kIdleNone && kind < kIdleRun &&
         Take(work, kind);
}
bool IdleWorkClaimRun(IdleWork* work) {
  return work != NULL && Take(work, kIdleRun);
}
bool IdleWorkRelease(IdleWork* work, IdleWorkKind kind) {
  if (work == NULL || kind <= kIdleNone || kind >= kIdleKinds) {
    return false;
  }
  uint32_t expected = (uint32_t)kind;
  return atomic_compare_exchange_strong_explicit(
      &work->owner, &expected, (uint32_t)kIdleNone, memory_order_acq_rel,
      memory_order_acquire);
}
IdleWorkKind IdleWorkOwner(const IdleWork* work) {
  if (work == NULL) {
    return kIdleNone;
  }
  return (IdleWorkKind)atomic_load_explicit(&((IdleWork*)work)->owner,
                                            memory_order_acquire);
}
