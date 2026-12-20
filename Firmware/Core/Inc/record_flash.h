// The Flash side of the first-run record:
// one service on the route store owner (route_store_owner.h) that runs the
// startup check, the save after a normal first run and the menu load, and
// keeps what the menu and STATUS show about Flash. Pure C, no clock of its
// own; the background calls it (record_flash_board.c, run_board.c).
//
// What Flash holds (content), as the service last saw it:
//   Unknown  not checked yet: power-on, or a save that wrote something and
//            then failed (the caller runs the startup check again).
//   None     no valid record; content_reason says why (None, Interrupted,
//            Ecc, Crc, Version, Layout, Mismatch, Refused, Io). The menu shows
//            every one of them as "no record" (spec 5, the interrupted row).
//   Valid    a valid record; summary is the header's display copy.
// A refusal before anything started (Busy, OutputsOn, Input) changes nothing.
// A failure of the store itself (Cancelled, Timeout) keeps the content of a
// load or check and makes a save that changed Flash Unknown.
//
// A save or load failure is only shown (view.reason): it never stops a run
// and never becomes a fault.
#ifndef HUIYA_CORE_INC_RECORD_FLASH_H_
#define HUIYA_CORE_INC_RECORD_FLASH_H_

#include <stdbool.h>
#include <stdint.h>

#include "route_store.h"
#include "route_store_owner.h"

typedef enum {
  kRecordFlashUnknown = 0,
  kRecordFlashNone,
  kRecordFlashValid,
} RecordFlashContent;

typedef enum {
  kRecordFlashOpNone = 0,
  kRecordFlashOpInspect,
  kRecordFlashOpSave,
  kRecordFlashOpLoad,
} RecordFlashOp;

typedef struct {
  RecordFlashContent content;
  RouteStoreReason content_reason;  // Why None.
  RouteStoreSummary summary;        // Valid only.
  RecordFlashOp op;                 // Running (busy) or the last one.
  bool busy;
  RouteStoreReason reason;        // Of the last op once it ended.
  RouteStoreSectionKind section;  // The section a failed op names, if any.
  bool exclusions_attached;       // Load: stored, checked and attached.
  bool changed;                   // The last op erased or programmed.
  uint32_t sector;                // While busy: the job's current sector.
  uint32_t ended;                 // Counts ops that ended (screens' edge).
  // The last save and load apart from the startup check that may follow
  // them: counted and set when the op
  // ended or its Begin was refused. save_record_id names the record the
  // save was for, so the result pages show that run's own result.
  uint32_t save_ended, load_ended;
  RouteStoreReason save_reason, load_reason;
  uint32_t save_record_id;
} RecordFlashView;

typedef struct {
  RouteStoreOwner* owner;
  RecordFlashView view;
  RecordFlashView before;  // Content before a save, while it runs.
  bool initialized;
} RecordFlash;

bool RecordFlashInit(RecordFlash* flash, RouteStoreOwner* owner);
// The Begin of route_store_owner.h; kRouteStoreOk when the op started.
// Busy while another op of this service or any owner of the arbiter runs.
RouteStoreReason RecordFlashBeginInspect(RecordFlash* flash, bool outputs_off);
// info: record_id, line, wheel_radius_m and firmware_id; the writer fills the
// point count and the Start -> Goal distance. The record and exclusions must
// stay unchanged until the save ends (the caller refuses a run meanwhile).
RouteStoreReason RecordFlashBeginSave(RecordFlash* flash,
                                      const RouteRecord* record,
                                      const RouteExclusion* exclusions,
                                      const RouteStoreInfo* info,
                                      bool outputs_off);
// The menu load takes the store first (route_store_owner.h Reserve) and
// changes the RAM record and the plan only after Ok; a refusal is shown as
// the load's (op Load, reason) and nothing else changes. BeginLoad uses the
// reservation; Unreserve gives it back when the caller does not begin.
RouteStoreReason RecordFlashReserveLoad(RecordFlash* flash);
void RecordFlashUnreserve(RecordFlash* flash);
// Unreserve for a load the caller could not begin (its RAM setup failed):
// shown as that load's result, like a refused Begin.
void RecordFlashRefuseLoad(RecordFlash* flash, RouteStoreReason reason);
// Invalidates the destinations first (route_store.h); valid only after Ok.
RouteStoreReason RecordFlashBeginLoad(RecordFlash* flash,
                                      const RouteStoreStorage* storage,
                                      RouteRecord* record,
                                      RouteExclusion* exclusions,
                                      RouteStoreInfo* info, bool outputs_off);
// One owner step (at most one Flash primitive). true in the call the op
// ended; the view then holds its result.
bool RecordFlashStep(RecordFlash* flash, bool outputs_off, uint64_t now_us);
// Cancels the running op (no further erase or program).
void RecordFlashCancel(RecordFlash* flash);
bool RecordFlashBusy(const RecordFlash* flash);
RecordFlashView RecordFlashRead(const RecordFlash* flash);

// The contract every first-run record is saved with (route_load.h).
RouteContract RecordFlashContract(void);

#endif  // HUIYA_CORE_INC_RECORD_FLASH_H_
