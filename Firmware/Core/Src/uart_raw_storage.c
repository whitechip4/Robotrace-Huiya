#include "uart_raw_storage.h"

#include <string.h>

#include "crc32.h"
static UartResult Claim(void* context) {
  UartRawStorage* s = context;
  if (s->owned || s->writer || s->open) {
    return kUartBusy;
  }
  UartResult e = s->io.claim(s->io.context);
  if (e == kUartOk) {
    s->writer = true;
  }
  return e;
}
static void Release(void* context) {
  UartRawStorage* s = context;
  if (!s->writer) {
    return;
  }
  s->writer = false;
  s->ready = false;
  if (s->revision == UINT32_MAX) {
    s->failed = true;
  } else {
    ++s->revision;
  }
  s->io.release(s->io.context);
}
// Current RAM object (id3) as the catalog would list it; count 2 when absent.
static uint32_t RamObject(const UartRawStorage* s, UartObject* out) {
  uint32_t generation = 0, size = 0, crc = 0;
  if (s->io.ram_info == NULL ||
      !s->io.ram_info(s->io.context, &generation, &size, &crc) ||
      generation == 0) {
    return 2;
  }
  *out = (UartObject){.id = 3,
                      .generation = generation,
                      .version = 1,
                      .size = size,
                      .crc = crc};
  strncpy(out->format, s->io.ram_format, sizeof(out->format) - 1);
  return 3;
}
// Snapshot the RAM object into the catalog for the current revision.
static void SnapshotRam(UartRawStorage* s) {
  UartObject object = {0};
  s->count = RamObject(s, &object);
  s->objects[2] = object;
}
static bool RamChanged(const UartRawStorage* s) {
  UartObject object = {0};
  const uint32_t count = RamObject(s, &object);
  return count != s->count ||
         (count == 3 && (object.generation != s->objects[2].generation ||
                         object.size != s->objects[2].size ||
                         object.crc != s->objects[2].crc));
}
static UartResult Refresh(UartRawStorage* s) {
  if (s->failed) {
    return kUartIo;
  }
  if (s->writer || (s->io.flash_busy && s->io.flash_busy(s->io.context))) {
    return kUartBusy;
  }
  // A changed RAM object is a new catalog revision. Flash objects are
  // unchanged, so their CRCs carry over; only an open snapshot or a writer
  // keeps the old revision until it is released.
  if (s->ready && !s->open && !s->writer && !s->owned && RamChanged(s)) {
    if (s->revision == UINT32_MAX) {
      s->failed = true;
      return kUartIo;
    }
    ++s->revision;
    s->objects[0].generation = s->objects[1].generation = s->revision;
    SnapshotRam(s);
  }
  if (!s->ready) {
    return kUartBusy;
  }
  return kUartOk;
}
static UartResult Catalog(void* context, uint32_t* revision, uint32_t* count) {
  UartRawStorage* s = context;
  const UartResult result = Refresh(s);
  if (result == kUartBusy && !s->ready && !s->writer) {
    s->requested = true;
  }
  if (result != kUartOk) {
    return result;
  }
  *revision = s->revision;
  *count = s->count;
  return kUartOk;
}
static UartResult Info(void* context, uint32_t revision, uint32_t index,
                       UartObject* out) {
  UartRawStorage* s = context;
  const UartResult result = Refresh(s);
  if (result != kUartOk) {
    return result;
  }
  if (revision != s->revision) {
    return kUartExpired;
  }
  if (index >= s->count) {
    return kUartNotFound;
  }
  *out = s->objects[index];
  return kUartOk;
}
static UartResult Open(void* context, uint32_t id, uint32_t generation,
                       UartObject* out) {
  UartRawStorage* s = context;
  if (s->writer || s->open) {
    return kUartBusy;
  }
  const UartResult result = Refresh(s);
  if (result != kUartOk) {
    return result;
  }
  if (id == 3 && s->count == 3) {
    // Pin the RAM object; a stale catalog generation cannot be held.
    if (generation != s->objects[2].generation ||
        !s->io.ram_hold(s->io.context, generation)) {
      return kUartExpired;
    }
    s->ram_held = true;
    s->open = true;
    *out = s->objects[2];
    return kUartOk;
  }
  if (id < 1 || id > 2) {
    return kUartNotFound;
  }
  if (generation != s->revision) {
    return kUartExpired;
  }
  if (s->flash_bad && id >= s->failed_object) {
    // Report the failed preparation once, then scan again without waiting for
    // another catalog request. The new revision drops the crc-0
    // entries.
    s->flash_bad = s->ready = false;
    s->requested = true;
    if (s->revision == UINT32_MAX) {
      s->failed = true;
    } else {
      ++s->revision;
    }
    return kUartIo;
  }
  // The serialized owner invalidates catalog on every other writer's commit.
  UartResult e = s->io.claim(s->io.context);
  if (e != kUartOk) {
    return e;
  }
  s->owned = true;
  s->open = true;
  *out = s->objects[id - 1];
  return kUartOk;
}
static UartResult Read(void* context, const UartObject* object, uint32_t offset,
                       uint8_t* data, size_t n) {
  UartRawStorage* s = context;
  if (!s->open) {
    return kUartExpired;
  }
  if (s->ram_held) {
    const UartObject* held = &s->objects[2];
    if (object->id != 3 || object->generation != held->generation) {
      return kUartExpired;
    }
    if (object->size != held->size || n == 0 || n > 480 ||
        offset > held->size || n > held->size - offset) {
      return kUartSize;
    }
    if (s->io.ram_read != NULL) {
      return s->io.ram_read(s->io.context, offset, data, n) ? kUartOk
                                                            : kUartExpired;
    }
    const uint8_t* source = s->io.ram_data(s->io.context);
    if (source == NULL) {
      return kUartIo;
    }
    memcpy(data, source + offset, n);
    return kUartOk;
  }
  if (!s->owned || object->generation != s->revision) {
    return kUartExpired;
  }
  if (object->id < 1 || object->id > 2) {
    return kUartNotFound;
  }
  const UartObject* expected = &s->objects[object->id - 1];
  if (object->size != expected->size || n == 0 || n > 480 ||
      offset > expected->size || n > expected->size - offset) {
    return kUartSize;
  }
  if (s->io.ready != NULL) {
    const UartResult ready = s->io.ready(s->io.context);
    if (ready != kUartOk) {
      return ready;
    }
  }
  return s->io.read(s->io.context, object->id, offset, data, n) ? kUartOk
                                                                : kUartIo;
}
static void Close(void* context) {
  UartRawStorage* s = context;
  if (!s->open) {
    return;
  }
  s->open = false;
  if (s->ram_held) {
    // No Flash was claimed and no byte changed: the catalog stays prepared.
    s->ram_held = false;
    s->io.ram_release(s->io.context);
    return;
  }
  s->owned = false;
  s->io.release(s->io.context);
}
// The Flash objects could not be prepared: publish the catalog anyway, with
// the object that failed and any after it not readable (crc 0), so that the
// RAM log and an object already scanned can still be read.
static void PrepareFailed(UartRawStorage* s) {
  ++s->prepare_failures;
  s->failed_object = s->objects[s->preparing].id;
  s->failed_offset = s->cursor;
  for (unsigned i = s->preparing; i < 2; i++) {
    s->objects[i].crc = 0;
    s->objects[i].generation = s->revision;
  }
  SnapshotRam(s);
  s->flash_bad = s->ready = true;
  s->requested = s->owned = false;
  s->io.release(s->io.context);
}
static void PrepareBlock(UartRawStorage* s) {
  uint8_t bytes[480];
  UartObject* object = &s->objects[s->preparing];
  const size_t remaining = object->size - s->cursor;
  const size_t n = remaining < sizeof(bytes) ? remaining : sizeof(bytes);
  if (!s->io.read(s->io.context, object->id, s->cursor, bytes, n)) {
    PrepareFailed(s);
    return;
  }
  s->crc = Crc32Update(s->crc, bytes, n);
  s->cursor += (uint32_t)n;
  if (s->cursor != object->size) {
    return;
  }
  object->crc = s->crc ^ UINT32_MAX;
  object->generation = s->revision;
  if (++s->preparing == 2) {
    SnapshotRam(s);
    s->ready = true;
    s->requested = false;
    s->owned = false;
    s->io.release(s->io.context);
  } else {
    s->cursor = 0;
    s->crc = UINT32_MAX;
  }
}
static void Step(void* context) {
  UartRawStorage* s = context;
  if (!s->requested || s->ready || s->failed || s->writer || s->open) {
    return;
  }
  if (!s->owned) {
    if (s->io.claim(s->io.context) != kUartOk) {
      return;
    }
    s->owned = true;
    s->flash_bad = false;  // A new scan: the last failure no longer holds.
    s->preparing = 0;
    s->cursor = 0;
    s->crc = UINT32_MAX;
    return;
  }
  if (s->io.ready != NULL) {
    const UartResult ready = s->io.ready(s->io.context);
    if (ready == kUartBusy) {
      return;
    }
    if (ready != kUartOk) {
      PrepareFailed(s);
      return;
    }
  }
  const uint32_t started = s->io.cycles ? s->io.cycles(s->io.context) : 0;
  // Keep each existing ECC-protected read intact. Return to the background
  // loop after at most 16 blocks or two milliseconds plus the final read.
  for (unsigned block = 0; block < 16 && s->owned; ++block) {
    PrepareBlock(s);
    if (s->io.cycles &&
        s->io.cycles(s->io.context) - started >= s->io.prepare_cycles) {
      break;
    }
  }
}
bool UartRawStorageInit(UartRawStorage* s, const UartRawIo* io) {
  if (!s || !io || !io->claim || !io->release || !io->read) {
    return false;
  }
  const bool ram = io->ram_info != NULL;
  if (ram != (io->ram_hold != NULL) || ram != (io->ram_release != NULL) ||
      ram != (io->ram_data != NULL || io->ram_read != NULL) ||
      (io->ram_data != NULL && io->ram_read != NULL) ||
      ram != (io->ram_format != NULL) ||
      (ram && (io->ram_format[0] == 0 || strlen(io->ram_format) > 48))) {
    return false;
  }
  *s = (UartRawStorage){.io = *io, .revision = 1, .count = 2};
  for (unsigned i = 0; i < 2; i++) {
    s->objects[i] =
        (UartObject){.id = i + 1, .version = 1, .size = i ? 1048576 : 16384};
    memcpy(s->objects[i].format, "opaque", 7);
  }
  return true;
}
bool UartRawStorageInvalidate(UartRawStorage* s) {
  if (!s || s->owned || s->open || s->writer || s->revision == UINT32_MAX) {
    return false;
  }
  ++s->revision;
  s->ready = s->failed = s->flash_bad = false;
  return true;
}
UartStorageIo UartRawStorageCallbacks(UartRawStorage* s) {
  return (UartStorageIo){.context = s,
                         .catalog = Catalog,
                         .info = Info,
                         .open = Open,
                         .read = Read,
                         .close = Close,
                         .claim = Claim,
                         .release = Release,
                         .step = Step};
}

void UartRawStorageCancelPreparation(UartRawStorage* s) {
  if (!s || s->open || s->writer) {
    return;
  }
  if (s->owned) {
    s->owned = false;
    s->io.release(s->io.context);
  }
  s->requested = false;
}
