#include "record_flash.h"

#include "route_exclusion.h"

RouteContract RecordFlashContract(void) {
  return (RouteContract){1, 1, kRouteMarkerQuietMm};
}

bool RecordFlashInit(RecordFlash* f, RouteStoreOwner* owner) {
  if (f == NULL || owner == NULL || !owner->initialized) {
    return false;
  }
  *f = (RecordFlash){.owner = owner,
                     .view = {.content = kRecordFlashUnknown,
                              .content_reason = kRouteStoreOk,
                              .reason = kRouteStoreOk},
                     .initialized = true};
  return true;
}

static bool Ready(const RecordFlash* f) {
  return f != NULL && f->initialized && !f->view.busy;
}
// After an accepted Begin: the op runs, the last result is cleared.
static void Started(RecordFlash* f, RecordFlashOp op) {
  f->view.op = op;
  f->view.busy = true;
  f->view.reason = kRouteStoreOk;
  f->view.section = kRouteStoreSectionNone;
  f->view.exclusions_attached = false;
  f->view.changed = false;
  f->view.sector = 0;
}
// A refused Begin: nothing started, the content stays.
// The per-op result of a save or load (record_flash.h).
static void Result(RecordFlash* f, RecordFlashOp op, RouteStoreReason reason) {
  if (op == kRecordFlashOpSave) {
    f->view.save_reason = reason;
    ++f->view.save_ended;
  } else if (op == kRecordFlashOpLoad) {
    f->view.load_reason = reason;
    ++f->view.load_ended;
  }
}
static RouteStoreReason Refused(RecordFlash* f, RecordFlashOp op,
                                RouteStoreReason reason) {
  f->view.op = op;
  f->view.reason = reason;
  f->view.section = kRouteStoreSectionNone;
  Result(f, op, reason);
  ++f->view.ended;
  return reason;
}

RouteStoreReason RecordFlashBeginInspect(RecordFlash* f, bool outputs_off) {
  if (!Ready(f)) {
    return f != NULL && f->initialized ? kRouteStoreBusy : kRouteStoreInput;
  }
  const RouteStoreReason r = RouteStoreOwnerBeginInspect(f->owner, outputs_off);
  if (r != kRouteStoreOk) {
    return Refused(f, kRecordFlashOpInspect, r);
  }
  Started(f, kRecordFlashOpInspect);
  return r;
}

RouteStoreReason RecordFlashBeginSave(RecordFlash* f, const RouteRecord* record,
                                      const RouteExclusion* exclusions,
                                      const RouteStoreInfo* info,
                                      bool outputs_off) {
  if (!Ready(f)) {
    return f != NULL && f->initialized ? kRouteStoreBusy : kRouteStoreInput;
  }
  f->view.save_record_id = info != NULL ? info->record_id : 0U;
  const RouteContract contract = RecordFlashContract();
  const RouteStoreReason r = RouteStoreOwnerBeginSave(
      f->owner, record, exclusions, &contract, info, outputs_off, NULL);
  if (r != kRouteStoreOk) {
    return Refused(f, kRecordFlashOpSave, r);
  }
  f->before = f->view;
  Started(f, kRecordFlashOpSave);
  // From the commit erase on, Flash holds no valid record until the commit.
  f->view.content = kRecordFlashUnknown;
  return r;
}

RouteStoreReason RecordFlashReserveLoad(RecordFlash* f) {
  if (!Ready(f)) {
    return f != NULL && f->initialized ? kRouteStoreBusy : kRouteStoreInput;
  }
  const RouteStoreReason r = RouteStoreOwnerReserve(f->owner);
  return r == kRouteStoreOk ? r : Refused(f, kRecordFlashOpLoad, r);
}
void RecordFlashUnreserve(RecordFlash* f) {
  if (f != NULL && f->initialized) {
    RouteStoreOwnerUnreserve(f->owner);
  }
}

void RecordFlashRefuseLoad(RecordFlash* f, RouteStoreReason reason) {
  if (f != NULL && f->initialized) {
    RouteStoreOwnerUnreserve(f->owner);
    (void)Refused(f, kRecordFlashOpLoad, reason);
  }
}

RouteStoreReason RecordFlashBeginLoad(RecordFlash* f,
                                      const RouteStoreStorage* storage,
                                      RouteRecord* record,
                                      RouteExclusion* exclusions,
                                      RouteStoreInfo* info, bool outputs_off) {
  if (!Ready(f)) {
    return f != NULL && f->initialized ? kRouteStoreBusy : kRouteStoreInput;
  }
  const RouteStoreReason r = RouteStoreOwnerBeginLoad(
      f->owner, storage, record, exclusions, info, outputs_off);
  if (r != kRouteStoreOk) {
    return Refused(f, kRecordFlashOpLoad, r);
  }
  Started(f, kRecordFlashOpLoad);
  return r;
}

// The reasons that say what Flash holds (as opposed to the store or the
// caller failing): the content becomes None with that reason. An IO refusal
// of a load keeps the content (the operator may try again); one of the
// startup check makes it None, so the check is not repeated every pass.
static bool AboutFlash(RouteStoreReason r) {
  switch (r) {
    case kRouteStoreNone:
    case kRouteStoreInterrupted:
    case kRouteStoreEcc:
    case kRouteStoreCrc:
    case kRouteStoreVersion:
    case kRouteStoreLayout:
    case kRouteStoreMismatch:
    case kRouteStoreRefused:
      return true;
    default:
      return false;
  }
}
static void SetNone(RecordFlash* f, RouteStoreReason why) {
  f->view.content = kRecordFlashNone;
  f->view.content_reason = why;
  f->view.summary = (RouteStoreSummary){0};
}
static void SetValid(RecordFlash* f, const RouteStoreSummary* summary) {
  f->view.content = kRecordFlashValid;
  f->view.content_reason = kRouteStoreOk;
  f->view.summary = *summary;
}

static void Ended(RecordFlash* f) {
  const RouteStoreOwner* o = f->owner;
  const RouteStoreJob* j = &o->job;
  const RouteStoreReason r = o->reason;
  f->view.busy = false;
  f->view.reason = r;
  f->view.section = j->section;
  f->view.changed = o->changed;
  switch (f->view.op) {
    case kRecordFlashOpInspect:
      if (r == kRouteStoreOk) {
        SetValid(f, &j->summary);
      } else if (AboutFlash(r) || r == kRouteStoreIo) {
        SetNone(f, r);
      }  // Cancelled, Timeout, OutputsOn: still Unknown, checked again.
      break;
    case kRecordFlashOpSave:
      if (r == kRouteStoreOk) {
        SetValid(f, &j->writer.header.summary);
      } else if (!o->changed) {
        // Stopped before the first erase: Flash is as it was.
        f->view.content = f->before.content;
        f->view.content_reason = f->before.content_reason;
        f->view.summary = f->before.summary;
      } else {
        f->view.content = kRecordFlashUnknown;  // The caller checks again.
        f->view.summary = (RouteStoreSummary){0};
      }
      break;
    case kRecordFlashOpLoad:
      f->view.exclusions_attached = j->reader.result.exclusions_attached;
      if (r == kRouteStoreOk) {
        SetValid(f, &j->reader.header.summary);
      } else if (AboutFlash(r)) {
        SetNone(f, r);
      }
      break;
    default:
      break;
  }
  Result(f, f->view.op, r);
  ++f->view.ended;
}

bool RecordFlashStep(RecordFlash* f, bool outputs_off, uint64_t now_us) {
  if (f == NULL || !f->initialized || !f->view.busy) {
    return false;
  }
  (void)RouteStoreOwnerStep(f->owner, outputs_off, now_us);
  if (RouteStoreOwnerActive(f->owner)) {
    f->view.sector = f->owner->job.sector;
    return false;
  }
  Ended(f);
  return true;
}

void RecordFlashCancel(RecordFlash* f) {
  if (f != NULL && f->initialized && f->view.busy) {
    RouteStoreOwnerCancel(f->owner);
  }
}
bool RecordFlashBusy(const RecordFlash* f) {
  return f != NULL && f->initialized && f->view.busy;
}
RecordFlashView RecordFlashRead(const RecordFlash* f) {
  return f != NULL ? f->view : (RecordFlashView){0};
}
