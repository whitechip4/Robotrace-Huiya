// The Bank 2 adapter of the route store: the
// RouteStoreIo callbacks of route_store.h on the run-data partition, checked
// here before any hardware sees them. Pure C; the hardware primitives come
// from a table (route_store_board.h on the MCU, a pseudo Flash in tests).
//
// What this layer guarantees, whatever the job above it asks:
//   - Only the 32 store sectors at the start of Bank 2: offsets are relative
//     to ROUTE_STORE_FLASH_BASE and every address handed to the primitives
//     lies in [ROUTE_STORE_FLASH_BASE, ROUTE_STORE_FLASH_END), never in
//     Bank 1.
//   - read: at most kRouteStoreIoBytes within one sector, and only a sector
//     whose CRC scan passed since its last erase or program in this session.
//   - program: 16-byte aligned, a multiple of 16 bytes (one 128-bit Flash
//     word), at most kRouteStoreIoBytes, within one sector, only in a sector
//     erased in this session and only above everything already programmed
//     there since that erase, so each word is programmed once after erase.
//   - Nothing starts unless the session is open (Bank 2 held, so raw catalog 2
//     answers BUSY) and the previous operation was collected by poll.
// The primitives are synchronous (the board runs each one in a single masked
// window): poll never reports Busy here. The owner (route_store_owner.h)
// still bounds a Busy poll for any adapter that is not synchronous.
#ifndef HUIYA_CORE_INC_ROUTE_STORE_FLASH_H_
#define HUIYA_CORE_INC_ROUTE_STORE_FLASH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "route_store.h"

// Bank 2 of the STM32H7A3 (2 MiB, dual bank, no bank swap) and the store's
// part of it. The parameter sectors are Bank 1 sectors 126..127, which end at
// ROUTE_STORE_FLASH_BASE (param_flash_board.c asserts it).
#define ROUTE_STORE_FLASH_BASE UINT32_C(0x08100000)
#define ROUTE_STORE_FLASH_BANK2_END UINT32_C(0x08200000)
#define ROUTE_STORE_FLASH_END \
  (ROUTE_STORE_FLASH_BASE +   \
   (uint32_t)kRouteStoreSectors * (uint32_t)kRouteStoreSectorBytes)
_Static_assert(ROUTE_STORE_FLASH_END <= ROUTE_STORE_FLASH_BANK2_END,
               "Store sectors inside Bank 2");
_Static_assert(ROUTE_STORE_FLASH_BASE % kRouteStoreSectorBytes == 0,
               "Store starts on a sector boundary");
_Static_assert(kRouteStoreSectors <= 32, "One bit per store sector");

typedef struct {
  void* context;
  // Bank 2 sector numbers (0 = ROUTE_STORE_FLASH_BASE), physical addresses.
  // Each returns once the controller is idle again.
  // Whole-sector hardware CRC scan: true when it ended with no error flag.
  bool (*scan)(void* context, unsigned sector);
  bool (*read)(void* context, uint32_t address, uint8_t* data, size_t size);
  bool (*erase)(void* context, unsigned sector);
  bool (*program)(void* context, uint32_t address, const uint8_t* data,
                  size_t size);
  // Holds or releases Bank 2 for this store; false when it cannot be held
  // (another Flash maintenance window is open).
  bool (*hold)(void* context, bool held);
} RouteStoreFlashOps;

typedef struct {
  RouteStoreFlashOps ops;
  RouteStoreIoStatus result;  // What poll reports for the last operation.
  bool initialized, open;
  bool pending;      // An operation started and poll has not collected it.
  bool changed;      // An erase or program started in this session.
  uint32_t erased;   // Sectors erased (Done) in this session.
  uint32_t scanned;  // Sectors whose scan passed since their last change.
  // Per sector: the lowest offset within it that may still be programmed.
  uint16_t next_program[kRouteStoreSectors];
  uint32_t refused;  // Calls refused by this layer (diagnostics).
} RouteStoreFlash;

// The checks of read and program, also used by the board as a second guard.
static inline bool RouteStoreFlashSpanValid(uint32_t offset, size_t size,
                                            bool program) {
  const uint32_t limit = (uint32_t)kRouteStoreSectors * kRouteStoreSectorBytes;
  return size > 0 && size <= kRouteStoreIoBytes && offset < limit &&
         size <= limit - offset &&
         offset / kRouteStoreSectorBytes ==
             (offset + (uint32_t)size - 1u) / kRouteStoreSectorBytes &&
         (!program ||
          ((offset | (uint32_t)size) % kRouteStoreProgramBytes == 0));
}

bool RouteStoreFlashInit(RouteStoreFlash* flash, const RouteStoreFlashOps* ops);
// Holds Bank 2 and starts a session with nothing erased or scanned. false:
// already open, or the hold was refused (then nothing changed).
bool RouteStoreFlashOpen(RouteStoreFlash* flash);
// Releases Bank 2. A session closed with an operation not yet polled still
// releases: the primitives are synchronous, so nothing is in flight.
void RouteStoreFlashClose(RouteStoreFlash* flash);
// The callbacks for RouteStoreJobInit; context is `flash`.
RouteStoreIo RouteStoreFlashIo(RouteStoreFlash* flash);

#endif  // HUIYA_CORE_INC_ROUTE_STORE_FLASH_H_
