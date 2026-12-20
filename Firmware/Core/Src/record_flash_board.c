#include "record_flash_board.h"

#include "idle_work.h"
#include "main.h"
#include "param_flash_board.h"
#include "route_store_board.h"
#include "route_store_flash.h"
#include "route_store_owner.h"

enum { kCyclesPerUs = 280 };  // SYSCLK 280 MHz (DWT cycle counter).

static IdleWork work;
static RouteStoreFlash adapter;
static RouteStoreOwner owner;
static RecordFlash service;
static bool tried, ready;

RecordFlash* RecordFlashBoard(void) {
  if (!tried) {
    tried = true;
    const RouteStoreFlashOps ops = RouteStoreBoardOps();
    IdleWorkInit(&work);
    ready = RouteStoreFlashInit(&adapter, &ops) &&
            RouteStoreOwnerInit(&owner, &adapter, &work) &&
            RecordFlashInit(&service, &owner);
  }
  return ready ? &service : NULL;
}

bool RecordFlashBoardOutputsOff(void) { return RouteStoreBoardOutputsOff(); }

uint64_t RecordFlashBoardNowUs(void) { return (uint64_t)HAL_GetTick() * 1000U; }

// The worst time of the next primitive:
// a sector erase 2.2 ms; anything else at most one 480-byte program, 30
// flash words of up to 20 us each (STM32H7A3 datasheet, Table 58), or the
// scan or read of one 8 KB sector, well inside 700 us.
enum { kEraseWorstUs = 2200, kOtherWorstUs = 700 };

static RecordFlashBoardStats stats;
static uint32_t op_start_ms;
static bool op_timed;

static uint32_t NextWorstUs(const RecordFlash* f) {
  return RouteStoreJobNextErases(&f->owner->job) ? kEraseWorstUs
                                                 : kOtherWorstUs;
}

static void OpEnded(const RecordFlash* f) {
  const RecordFlashView v = RecordFlashRead(f);
  const uint32_t ms = HAL_GetTick() - op_start_ms;
  op_timed = false;
  if (v.op == kRecordFlashOpSave) {
    stats.save_ms = ms;
  } else if (v.op == kRecordFlashOpLoad) {
    stats.load_ms = ms;
  } else {
    stats.inspect_ms = ms;
  }
}

bool RecordFlashBoardStep(uint32_t budget_us) {
  RecordFlash* f = RecordFlashBoard();
  if (f == NULL || !RecordFlashBusy(f)) {
    return false;
  }
  if (!op_timed) {
    op_timed = true;
    op_start_ms = HAL_GetTick();
  }
  const uint32_t start = DWT->CYCCNT;
  const uint32_t budget = budget_us * kCyclesPerUs;
  bool ended = false;
  // The first step always runs (the budget is above the longest one); a
  // further one only when the rest of the budget covers its worst time.
  do {
    if (RecordFlashStep(f, RecordFlashBoardOutputsOff(),
                        RecordFlashBoardNowUs())) {
      ended = true;
      break;
    }
  } while (DWT->CYCCNT - start + NextWorstUs(f) * kCyclesPerUs <= budget);
  const uint32_t us = (DWT->CYCCNT - start) / kCyclesPerUs;
  if (us > stats.pass_max_us) {
    stats.pass_max_us = us;
  }
  if (ended) {
    OpEnded(f);
  }
  return ended;
}

RecordFlashBoardStats RecordFlashBoardReadStats(void) {
  RecordFlashBoardStats out = stats;
  out.masked_max_us =
      gParamFlashBoardStatus.store_max_masked_cycles / kCyclesPerUs;
  return out;
}

void RecordFlashBoardNoteBegin(uint32_t start_cycles) {
  const uint32_t us = (DWT->CYCCNT - start_cycles) / kCyclesPerUs;
  if (us > stats.begin_max_us) {
    stats.begin_max_us = us;
  }
}

uint32_t RecordFlashBoardCycles(void) { return DWT->CYCCNT; }
