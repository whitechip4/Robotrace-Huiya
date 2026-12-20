// The owner of a route store job: one save,
// startup check or Flash -> RAM load at a time, holding the stopped-work
// arbiter (kIdleStore, idle_work.h) and Bank 2 (route_store_flash.h) from a
// granted Begin until the job has ended with nothing in flight. Pure C; the
// background calls it (wiring: menu load, tasks, robot).
//
// Every exit gives both back in the reverse order (Bank 2, then kIdleStore):
// done, failed (IO, CRC, outputs on, ...), cancelled and timed out. A Begin
// that is refused gives them back at once and changes nothing else (a load
// leaves the destinations as they were). A failure with an operation still in
// flight keeps both until poll reports the controller quiescent; when it
// never does, they stay held (no other Flash work starts) until reset.
//
// Timeout: an operation still in flight (poll not yet Done or Error) longer
// than kRouteStoreOwnerPollTimeoutUs after the owner first saw it started
// cancels the job (no further erase or program) and the result is
// kRouteStoreTimeout. A job that had already failed (outputs on, IO, ...)
// keeps that first reason while it waits for the operation to end. The job
// has no clock, so the owner keeps it. The board
// adapter is synchronous and never reports Busy (its own 100 ms limit resets
// the MCU from inside the masked window); the limit is for any other adapter.
//
// A load here is only the store's part. The menu also
// drops the plan first with PlannerTaskDrop while it holds kIdleStore and shows the result. After a job that erased or
// programmed (`changed`), the caller advances the raw catalog revision
// (UartRuntimeStorageChanged).
#ifndef HUIYA_CORE_INC_ROUTE_STORE_OWNER_H_
#define HUIYA_CORE_INC_ROUTE_STORE_OWNER_H_

#include <stdbool.h>
#include <stdint.h>

#include "idle_work.h"
#include "route_store.h"
#include "route_store_flash.h"

enum {
  // A sector erase is at most 2.2 ms and a 128-bit program 20 us
  // (STM32H7A3 datasheet, Table 58); 1 s leaves room for a slow caller.
  kRouteStoreOwnerPollTimeoutUs = 1000000,
};

typedef struct {
  RouteStoreJob job;
  RouteStoreFlash* flash;
  IdleWork* work;
  RouteStoreReason reason;  // Of the last job: Ok, the job's, Busy, Timeout.
  uint64_t busy_since_us;   // When poll was first seen Busy (busy_seen).
  bool initialized;
  bool held;      // kIdleStore and Bank 2 are held for the job.
  bool reserved;  // Held by Reserve; the next Begin uses them.
  bool busy_seen, timed_out;
  bool changed;  // The last job started an erase or program.
} RouteStoreOwner;

bool RouteStoreOwnerInit(RouteStoreOwner* owner, RouteStoreFlash* flash,
                         IdleWork* work);
// The Begin of route_store.h behind kIdleStore and Bank 2. kRouteStoreBusy:
// a job of this owner is active, the arbiter has another owner, or Bank 2
// could not be held. Any other refusal is the job's (outputs on, input).
RouteStoreReason RouteStoreOwnerBeginSave(
    RouteStoreOwner* owner, const RouteRecord* record,
    const RouteExclusion* exclusions, const RouteContract* contract,
    const RouteStoreInfo* info, bool outputs_off, bool* exclusions_stored);
RouteStoreReason RouteStoreOwnerBeginInspect(RouteStoreOwner* owner,
                                             bool outputs_off);
RouteStoreReason RouteStoreOwnerBeginLoad(RouteStoreOwner* owner,
                                          const RouteStoreStorage* storage,
                                          RouteRecord* record,
                                          RouteExclusion* exclusions,
                                          RouteStoreInfo* info,
                                          bool outputs_off);
// Takes kIdleStore and Bank 2 ahead of the next Begin, so the caller changes
// its own state (the menu load: the RAM record and the plan) only once
// the store is its own. Refused like a Begin (Busy). The
// next Begin uses them, a refused one gives them back; so does Unreserve.
RouteStoreReason RouteStoreOwnerReserve(RouteStoreOwner* owner);
void RouteStoreOwnerUnreserve(RouteStoreOwner* owner);
// One RouteStoreJobStep; gives kIdleStore and Bank 2 back once the job has
// ended with nothing in flight. The phase is the job's: Done or Failed only
// after both are given back (owner->reason says why).
RouteStoreJobPhase RouteStoreOwnerStep(RouteStoreOwner* owner, bool outputs_off,
                                       uint64_t now_us);
// RouteStoreJobCancel; the next Step gives both back once quiescent.
void RouteStoreOwnerCancel(RouteStoreOwner* owner);
// kIdleStore and Bank 2 are held.
bool RouteStoreOwnerActive(const RouteStoreOwner* owner);

#endif  // HUIYA_CORE_INC_ROUTE_STORE_OWNER_H_
