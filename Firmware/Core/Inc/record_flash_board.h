// The board's one Flash service of the first-run record: the stopped-
// work arbiter, the Bank 2 adapter on the MCU primitives (route_store_board.h),
// the store job's owner and the record service (record_flash.h). defaultTask
// only (the background pass of run_board.c); nothing here runs in an
// interrupt or the control task.
#ifndef HUIYA_CORE_INC_RECORD_FLASH_BOARD_H_
#define HUIYA_CORE_INC_RECORD_FLASH_BOARD_H_

#include <stdbool.h>
#include <stdint.h>

#include "record_flash.h"

// The service, set up on the first call; NULL if the adapter refused.
RecordFlash* RecordFlashBoard(void);
// Both motor timers' main outputs and the driver enable are off: the same
// condition the Flash primitives check before every erase or program.
bool RecordFlashBoardOutputsOff(void);
// Steps the running op within budget_us of this pass (each step is one
// Flash primitive): the first step always runs, a further one only while
// the rest of the budget covers its worst time (an erase masks interrupts
// up to 2.2 ms, any other step under 0.7 ms). true in the pass the op ended.
bool RecordFlashBoardStep(uint32_t budget_us);
// What the robot shows over UART: the longest background pass of a Flash op, the longest masked
// window of a Bank 2 operation, the longest save Begin (its record check
// runs unmasked in the pass), and the whole time of the last save, load and
// startup check from the first step to the end (ms, passes in between too).
typedef struct {
  uint32_t pass_max_us, masked_max_us, begin_max_us;
  uint32_t save_ms, load_ms, inspect_ms;
} RecordFlashBoardStats;
RecordFlashBoardStats RecordFlashBoardReadStats(void);
// The caller times a save Begin: the cycle counter before, noted after.
uint32_t RecordFlashBoardCycles(void);
void RecordFlashBoardNoteBegin(uint32_t start_cycles);
// The monotonic clock the owner's poll timeout runs on.
uint64_t RecordFlashBoardNowUs(void);

#endif  // HUIYA_CORE_INC_RECORD_FLASH_BOARD_H_
