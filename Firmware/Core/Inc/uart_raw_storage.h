#ifndef HUIYA_UART_RAW_STORAGE_H_
#define HUIYA_UART_RAW_STORAGE_H_
#include "uart_service.h"
typedef struct {
  void* context;
  // claim excludes every other Flash writer until release; no I/O or waits.
  UartResult (*claim)(void* context);
  void (*release)(void* context);
  UartResult (*ready)(void* context);  // Optional quiescence status, no I/O.
  // Optional check for the independent route-store owner, including writes.
  bool (*flash_busy)(void* context);
  // Actual reserved parameter area(id1) or log area(id2), never firmware.
  bool (*read)(void* context, uint32_t id, uint32_t offset, uint8_t* bytes,
               size_t n);
  // Optional cycle counter and between-read budget for stopped catalog work.
  uint32_t (*cycles)(void* context);
  uint32_t prepare_cycles;
  // Optional immutable RAM object published as id3 (tuning log or course). All
  // NULL when absent. info returns false while no object exists; generation is
  // the object's own nonzero generation (not the catalog revision). hold pins
  // that generation until release/expiry; ram_read rechecks the lease after
  // copying. No I/O, no Flash claim: a change of this object advances the
  // catalog revision without re-preparing the Flash objects, whose bytes it
  // never touches.
  bool (*ram_info)(void* context, uint32_t* generation, uint32_t* size,
                   uint32_t* crc);
  bool (*ram_hold)(void* context, uint32_t generation);
  void (*ram_release)(void* context);
  const uint8_t* (*ram_data)(void* context);
  // Alternative to contiguous ram_data: explicit serialization from RAM.
  bool (*ram_read)(void* context, uint32_t offset, uint8_t* data, size_t size);
  const char* ram_format;  // Required with ram_info; a valid object name.
} UartRawIo;
typedef struct {
  UartRawIo io;
  UartObject objects[3];
  uint32_t revision, cursor, crc, count;
  unsigned preparing;
  bool owned, ready, failed, open, writer, requested, ram_held;
  // Run-log IO: a failed Flash read while preparing keeps the
  // catalog ready with the objects from the failed one on listed (crc 0) but
  // not readable, so the RAM object 3 stays readable; an object scanned before
  // it (object 1 when object 2 failed) keeps its crc and opens. Opening a bad
  // one reports IO once and asks for a new scan; a new scan starting clears
  // the mark. Counted for STATUS TIMING FLASH: the failures since boot, the
  // object (1 or 2) and the offset of the last one.
  bool flash_bad;
  uint32_t prepare_failures, failed_object, failed_offset;
} UartRawStorage;
bool UartRawStorageInit(UartRawStorage* state, const UartRawIo* io);
// Call after any non-UART write. Fails if a snapshot is open/being prepared.
void UartRawStorageCancelPreparation(UartRawStorage* state);
bool UartRawStorageInvalidate(UartRawStorage* state);
UartStorageIo UartRawStorageCallbacks(UartRawStorage* state);
#endif
