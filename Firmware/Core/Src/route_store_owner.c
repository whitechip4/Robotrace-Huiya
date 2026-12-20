#include "route_store_owner.h"

bool RouteStoreOwnerInit(RouteStoreOwner* o, RouteStoreFlash* flash,
                         IdleWork* work) {
  if (o == NULL || flash == NULL || work == NULL || !flash->initialized) {
    return false;
  }
  *o = (RouteStoreOwner){.flash = flash,
                         .work = work,
                         .reason = kRouteStoreOk,
                         .initialized = true};
  const RouteStoreIo io = RouteStoreFlashIo(flash);
  return RouteStoreJobInit(&o->job, &io);
}

// Bank 2 first released, then the arbiter (the reverse of Take).
static void GiveBack(RouteStoreOwner* o) {
  o->changed = o->flash->changed;
  RouteStoreFlashClose(o->flash);
  (void)IdleWorkRelease(o->work, kIdleStore);
  o->held = false;
  o->reserved = false;
}
// kIdleStore, then Bank 2, then a fresh job on the adapter. A reservation
// already holds them with a fresh job: the Begin uses it.
static RouteStoreReason Take(RouteStoreOwner* o) {
  if (o == NULL || !o->initialized) {
    return kRouteStoreInput;
  }
  if (o->held) {
    if (!o->reserved) {
      return kRouteStoreBusy;
    }
    o->reserved = false;
    return kRouteStoreOk;
  }
  if (!IdleWorkClaim(o->work, kIdleStore)) {
    o->reason = kRouteStoreBusy;
    return kRouteStoreBusy;
  }
  if (!RouteStoreFlashOpen(o->flash)) {
    (void)IdleWorkRelease(o->work, kIdleStore);
    o->reason = kRouteStoreBusy;
    return kRouteStoreBusy;
  }
  o->held = true;
  o->busy_seen = o->timed_out = o->changed = false;
  const RouteStoreIo io = RouteStoreFlashIo(o->flash);
  if (!RouteStoreJobInit(&o->job, &io)) {
    GiveBack(o);
    o->reason = kRouteStoreInput;
    return kRouteStoreInput;
  }
  return kRouteStoreOk;
}
// After the job's Begin: a refusal gives everything back at once.
static RouteStoreReason Begun(RouteStoreOwner* o, RouteStoreReason reason) {
  o->reason = reason;
  if (reason != kRouteStoreOk) {
    GiveBack(o);
  }
  return reason;
}

RouteStoreReason RouteStoreOwnerBeginSave(
    RouteStoreOwner* o, const RouteRecord* record,
    const RouteExclusion* exclusions, const RouteContract* contract,
    const RouteStoreInfo* info, bool outputs_off, bool* exclusions_stored) {
  if (exclusions_stored != NULL) {
    *exclusions_stored = false;
  }
  const RouteStoreReason taken = Take(o);
  if (taken != kRouteStoreOk) {
    return taken;
  }
  return Begun(o, RouteStoreJobBeginSave(&o->job, record, exclusions, contract,
                                         info, outputs_off, exclusions_stored));
}
RouteStoreReason RouteStoreOwnerBeginInspect(RouteStoreOwner* o,
                                             bool outputs_off) {
  const RouteStoreReason taken = Take(o);
  if (taken != kRouteStoreOk) {
    return taken;
  }
  return Begun(o, RouteStoreJobBeginInspect(&o->job, outputs_off));
}
RouteStoreReason RouteStoreOwnerBeginLoad(
    RouteStoreOwner* o, const RouteStoreStorage* storage, RouteRecord* record,
    RouteExclusion* exclusions, RouteStoreInfo* info, bool outputs_off) {
  const RouteStoreReason taken = Take(o);
  if (taken != kRouteStoreOk) {
    return taken;
  }
  return Begun(o, RouteStoreJobBeginLoad(&o->job, storage, record, exclusions,
                                         info, outputs_off));
}

RouteStoreJobPhase RouteStoreOwnerStep(RouteStoreOwner* o, bool outputs_off,
                                       uint64_t now_us) {
  if (o == NULL || !o->initialized) {
    return kRouteStoreJobIdle;
  }
  if (!o->held || o->reserved) {
    return o->job.phase;  // A reservation has no job yet.
  }
  (void)RouteStoreJobStep(&o->job, outputs_off);
  if (o->job.io_pending) {
    // Busy since the operation was first seen in flight.
    if (!o->busy_seen) {
      o->busy_seen = true;
      o->busy_since_us = now_us;
    } else if (now_us < o->busy_since_us ||
               now_us - o->busy_since_us > kRouteStoreOwnerPollTimeoutUs) {
      if (o->job.phase == kRouteStoreJobBusy) {
        RouteStoreJobCancel(&o->job);  // No further erase or program.
        o->timed_out = true;
      }
    }
  } else {
    o->busy_seen = false;
  }
  if (RouteStoreJobActive(&o->job)) {
    return kRouteStoreJobBusy;
  }
  o->reason = o->timed_out ? kRouteStoreTimeout : o->job.reason;
  GiveBack(o);
  return o->job.phase;
}
RouteStoreReason RouteStoreOwnerReserve(RouteStoreOwner* o) {
  if (o != NULL && o->held) {
    return kRouteStoreBusy;  // A job, or a reservation already.
  }
  const RouteStoreReason taken = Take(o);
  if (taken == kRouteStoreOk) {
    o->reserved = true;
  }
  return taken;
}
void RouteStoreOwnerUnreserve(RouteStoreOwner* o) {
  if (o != NULL && o->held && o->reserved) {
    GiveBack(o);
  }
}

void RouteStoreOwnerCancel(RouteStoreOwner* o) {
  if (o != NULL && o->held) {
    RouteStoreJobCancel(&o->job);
  }
}
bool RouteStoreOwnerActive(const RouteStoreOwner* o) {
  return o != NULL && o->held;
}
