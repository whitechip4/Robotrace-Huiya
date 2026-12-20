#include "route_store_flash.h"

static bool SectorValid(unsigned sector) { return sector < kRouteStoreSectors; }
static uint32_t Bit(unsigned sector) { return UINT32_C(1) << sector; }

bool RouteStoreFlashInit(RouteStoreFlash* f, const RouteStoreFlashOps* ops) {
  if (f == NULL || ops == NULL || ops->scan == NULL || ops->read == NULL ||
      ops->erase == NULL || ops->program == NULL || ops->hold == NULL) {
    return false;
  }
  *f = (RouteStoreFlash){
      .ops = *ops, .result = kRouteStoreIoDone, .initialized = true};
  return true;
}
bool RouteStoreFlashOpen(RouteStoreFlash* f) {
  if (f == NULL || !f->initialized || f->open ||
      !f->ops.hold(f->ops.context, true)) {
    return false;
  }
  f->open = true;
  f->pending = f->changed = false;
  f->erased = f->scanned = 0;
  f->result = kRouteStoreIoDone;
  for (unsigned i = 0; i < kRouteStoreSectors; ++i) {
    f->next_program[i] = kRouteStoreSectorBytes;  // Nothing until erased.
  }
  return true;
}
void RouteStoreFlashClose(RouteStoreFlash* f) {
  if (f == NULL || !f->open) {
    return;
  }
  f->open = f->pending = false;
  f->erased = f->scanned = 0;
  (void)f->ops.hold(f->ops.context, false);
}

// Every call starts here: a refused one starts nothing and leaves poll as it
// was.
static bool Ready(RouteStoreFlash* f) {
  if (f == NULL || !f->open || f->pending) {
    if (f != NULL) {
      ++f->refused;
    }
    return false;
  }
  return true;
}
static bool Refuse(RouteStoreFlash* f) {
  ++f->refused;
  return false;
}
// Records a started operation; poll reports `ok`.
static bool Started(RouteStoreFlash* f, bool ok) {
  f->pending = true;
  f->result = ok ? kRouteStoreIoDone : kRouteStoreIoError;
  return true;
}

static bool Probe(void* context, unsigned sector) {
  RouteStoreFlash* f = context;
  if (!Ready(f)) {
    return false;
  }
  if (!SectorValid(sector)) {
    return Refuse(f);
  }
  const bool ok = f->ops.scan(f->ops.context, sector);
  f->scanned = ok ? f->scanned | Bit(sector) : f->scanned & ~Bit(sector);
  return Started(f, ok);
}
static bool Read(void* context, uint32_t offset, uint8_t* data, size_t size) {
  RouteStoreFlash* f = context;
  if (!Ready(f)) {
    return false;
  }
  if (data == NULL || !RouteStoreFlashSpanValid(offset, size, false) ||
      (f->scanned & Bit(offset / kRouteStoreSectorBytes)) == 0) {
    return Refuse(f);  // Never a CPU read of a sector not scanned.
  }
  return f->ops.read(f->ops.context, ROUTE_STORE_FLASH_BASE + offset, data,
                     size);
}
static bool Erase(void* context, unsigned sector) {
  RouteStoreFlash* f = context;
  if (!Ready(f)) {
    return false;
  }
  if (!SectorValid(sector)) {
    return Refuse(f);
  }
  // From here the sector's contents are unknown until the erase is Done.
  f->changed = true;
  f->scanned &= ~Bit(sector);
  f->erased &= ~Bit(sector);
  f->next_program[sector] = kRouteStoreSectorBytes;
  const bool ok = f->ops.erase(f->ops.context, sector);
  if (ok) {
    f->erased |= Bit(sector);
    f->next_program[sector] = 0;
  }
  return Started(f, ok);
}
static bool Program(void* context, uint32_t offset, const uint8_t* data,
                    size_t size) {
  RouteStoreFlash* f = context;
  if (!Ready(f)) {
    return false;
  }
  if (data == NULL || !RouteStoreFlashSpanValid(offset, size, true)) {
    return Refuse(f);
  }
  const unsigned sector = offset / kRouteStoreSectorBytes;
  const uint32_t within = offset % kRouteStoreSectorBytes;
  if ((f->erased & Bit(sector)) == 0 || within < f->next_program[sector]) {
    return Refuse(f);  // Not erased in this session, or a word written again.
  }
  f->changed = true;
  f->scanned &= ~Bit(sector);
  // A failed program leaves its words unknown: nothing more in this sector
  // until it is erased again.
  const bool ok = f->ops.program(f->ops.context,
                                 ROUTE_STORE_FLASH_BASE + offset, data, size);
  f->next_program[sector] =
      ok ? (uint16_t)(within + size) : (uint16_t)kRouteStoreSectorBytes;
  return Started(f, ok);
}
static RouteStoreIoStatus Poll(void* context) {
  RouteStoreFlash* f = context;
  if (f == NULL) {
    return kRouteStoreIoError;
  }
  f->pending = false;
  return f->result;
}
RouteStoreIo RouteStoreFlashIo(RouteStoreFlash* f) {
  return (RouteStoreIo){.context = f,
                        .probe = Probe,
                        .read = Read,
                        .erase = Erase,
                        .program = Program,
                        .poll = Poll};
}
