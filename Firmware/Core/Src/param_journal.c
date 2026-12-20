#include "param_journal.h"

#include <math.h>
#include <string.h>

#include "crc32.h"

static const uint32_t kMagic = UINT32_C(0x31524150);   // PAR1, little endian.
static const uint32_t kCommit = UINT32_C(0x54494D43);  // CMIT.
static const uint32_t kVersion = 1;
static const uint32_t kTimeoutMs = 30000;
enum {
  kScanHeader,
  kScanData,
  kScanCommit,
  kBuildCrc,
  kErase,
  kEraseWait,
  kProgram,
  kProgramWait,
  kVerify,
  kCommitWrite,
  kCommitWait,
  kCommitVerify
};
static uint32_t Read32(const uint8_t* p) {
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
         (uint32_t)p[3] << 24;
}
static void Write32(uint8_t* p, uint32_t v) {
  for (unsigned i = 0; i < 4U; ++i) {
    p[i] = (uint8_t)(v >> (i * 8U));
  }
}
static bool EntryValid(const ParamEntry* entry) {
  return entry->index < kParamMaxCount &&
         (entry->type == kParamU32 || entry->type == kParamI32 ||
          (entry->type == kParamBool && entry->value.u32 <= 1U) ||
          (entry->type == kParamF32 && isfinite(entry->value.f32)));
}
static void WriteEntry(uint8_t* p, const ParamEntry* entry) {
  p[0] = (uint8_t)entry->index;
  p[1] = (uint8_t)(entry->index >> 8);
  p[2] = (uint8_t)entry->type;
  p[3] = 0;
  uint32_t bits;
  if (entry->type == kParamF32) {
    const float value = entry->value.f32 == 0 ? 0 : entry->value.f32;
    memcpy(&bits, &value, 4);
  } else if (entry->type == kParamI32) {
    bits = (uint32_t)entry->value.i32;
  } else {
    bits = entry->value.u32;
  }
  Write32(p + 4, bits);
}
static ParamEntry ReadEntry(const uint8_t* p) {
  ParamEntry entry = {.index = (uint16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8),
                      .type = (ParamType)p[2]};
  const uint32_t bits = Read32(p + 4);
  if (entry.type == kParamF32) {
    memcpy(&entry.value.f32, &bits, 4);
  } else if (entry.type == kParamI32) {
    entry.value.i32 =
        bits <= INT32_MAX ? (int32_t)bits : -1 - (int32_t)(UINT32_MAX - bits);
  } else {
    entry.value.u32 = bits;
  }
  return entry;
}
static uint32_t HeaderCrc(const uint8_t* image) {
  static const uint8_t kZeros[4] = {0};
  uint32_t crc = Crc32Update(UINT32_MAX, image, 24);
  crc = Crc32Update(crc, kZeros, sizeof(kZeros));
  return Crc32Update(crc, image + 28, 4);
}
static ParamError Fail(ParamJournal* s, ParamError error) {
  s->phase = kParamJournalFailed;
  s->error = error;
  s->locked = s->io_pending;
  return error;
}
ParamError ParamJournalInit(ParamJournal* state, const ParamFlashIo* io) {
  if (state == NULL || io == NULL || io->read == NULL || io->erase == NULL ||
      io->program == NULL || io->poll == NULL) {
    return kParamValidation;
  }
  *state = (ParamJournal){.io = *io, .initialized = true};
  return kParamOk;
}
static ParamError Begin(ParamJournal* s, uint32_t schema, uint32_t now_ms,
                        bool stopped, ParamJournalOperation operation) {
  if (s == NULL || !s->initialized) {
    return kParamState;
  }
  if (s->locked || s->phase == kParamJournalBusy) {
    return kParamBusy;
  }
  if (!stopped) {
    return kParamState;
  }
  s->expected_schema = schema;
  s->started_ms = now_ms;
  s->operation = operation;
  s->phase = kParamJournalBusy;
  s->error = kParamOk;
  s->scan_error = kParamNotFound;
  s->sector = 0;
  s->stage = kScanHeader;
  s->best_valid = false;
  s->unreadable_mask = 0;
  s->io_pending = false;
  s->locked = true;
  s->generation = 0;
  return kParamOk;
}
ParamError ParamJournalBeginSave(ParamJournal* s, const ParamSnapshot* snapshot,
                                 uint32_t now_ms, bool stopped) {
  if (snapshot == NULL || snapshot->count > kParamMaxCount) {
    return kParamSize;
  }
  for (size_t i = 0; i < snapshot->count; ++i) {
    if (!EntryValid(&snapshot->entries[i]) ||
        (i != 0 &&
         snapshot->entries[i].index <= snapshot->entries[i - 1].index)) {
      return kParamValidation;
    }
  }
  const ParamError error =
      Begin(s, snapshot->schema, now_ms, stopped, kParamJournalSave);
  if (error != kParamOk) {
    return error;
  }
  memset(s->image, 0xff, sizeof(s->image));
  Write32(s->image, kMagic);
  Write32(s->image + 4, kVersion);
  Write32(s->image + 8, snapshot->schema);
  Write32(s->image + 16, (uint32_t)snapshot->count);
  Write32(s->image + 20, (uint32_t)snapshot->count * 8U);
  Write32(s->image + 28, 0);
  s->image_size = 32 + snapshot->count * 8;
  for (size_t i = 0; i < snapshot->count; ++i) {
    WriteEntry(s->image + 32 + i * 8, &snapshot->entries[i]);
  }
  return kParamOk;
}
ParamError ParamJournalBeginLoad(ParamJournal* s, uint32_t schema,
                                 uint32_t now_ms, bool stopped) {
  return Begin(s, schema, now_ms, stopped, kParamJournalLoad);
}
static ParamError Scanned(ParamJournal* s) {
  if (++s->sector < 2U) {
    s->stage = kScanHeader;
    return kParamOk;
  }
  if (!s->best_valid && s->unreadable_mask != 0U) {
    return Fail(s, kParamIo);
  }
  if (s->operation == kParamJournalLoad) {
    if (!s->best_valid) {
      return Fail(s, s->scan_error);
    }
    if (s->best_schema != s->expected_schema) {
      return Fail(s, kParamSchema);
    }
    s->generation = s->best_generation;
    s->phase = kParamJournalDone;
    s->locked = false;
    return kParamOk;
  }
  if (s->best_valid && s->best_generation == UINT32_MAX) {
    return Fail(s, kParamSize);
  }
  s->generation = s->best_valid ? s->best_generation + 1U : 1U;
  s->sector = s->best_valid ? s->best_sector ^ 1U : 0;
  Write32(s->image + 12, s->generation);
  Write32(s->image + 24, 0);
  s->cursor = 0;
  s->build_crc = UINT32_MAX;
  s->stage = kBuildCrc;
  return kParamOk;
}
static bool HeaderValid(const uint8_t* p) {
  const uint32_t count = Read32(p + 16);
  return Read32(p) == kMagic && Read32(p + 4) == kVersion &&
         Read32(p + 12) != 0 && count <= kParamMaxCount &&
         Read32(p + 20) == count * 8U && Read32(p + 28) == 0;
}
static bool PayloadValid(const uint8_t* p) {
  const uint32_t count = Read32(p + 16);
  uint16_t previous = 0;
  for (uint32_t i = 0; i < count; ++i) {
    const uint8_t* bytes = p + 32 + i * 8U;
    const ParamEntry entry = ReadEntry(bytes);
    if (bytes[3] != 0 || !EntryValid(&entry) ||
        (i != 0 && entry.index <= previous)) {
      return false;
    }
    previous = entry.index;
  }
  return true;
}
static ParamError UnreadableSlot(ParamJournal* s) {
  s->unreadable_mask |= (uint8_t)(1U << s->sector);
  s->scan_error = kParamIo;
  return Scanned(s);
}
static ParamError ScanStep(ParamJournal* s) {
  const uint32_t base = s->sector * kParamSectorBytes;
  if (s->stage == kScanHeader) {
    if (!s->io.read(s->io.context, base, s->scan, 32)) {
      return UnreadableSlot(s);
    }
    if (!HeaderValid(s->scan)) {
      bool erased = true;
      for (unsigned i = 0; i < 32U; ++i) {
        erased = erased && s->scan[i] == 0xffU;
      }
      if (!erased) {
        s->scan_error = kParamValidation;
      }
      return Scanned(s);
    }
    s->scan_size = 32 + (size_t)Read32(s->scan + 20);
    s->scan_crc = HeaderCrc(s->scan);
    s->cursor = 32;
    s->stage = s->cursor < s->scan_size ? kScanData : kScanCommit;
    return kParamOk;
  }
  if (s->stage == kScanData) {
    const size_t remaining = s->scan_size - s->cursor;
    const size_t size = remaining < kParamJobBytes ? remaining : kParamJobBytes;
    if (!s->io.read(s->io.context, base + (uint32_t)s->cursor,
                    s->scan + s->cursor, size)) {
      return UnreadableSlot(s);
    }
    s->scan_crc = Crc32Update(s->scan_crc, s->scan + s->cursor, size);
    s->cursor += size;
    if (s->cursor == s->scan_size) {
      s->stage = kScanCommit;
    }
    return kParamOk;
  }
  if (!s->io.read(s->io.context, base + kParamSectorBytes - kParamProgramBytes,
                  s->scratch, kParamProgramBytes)) {
    return UnreadableSlot(s);
  }
  const uint32_t generation = Read32(s->scan + 12);
  const uint32_t crc = Read32(s->scan + 24);
  if (Read32(s->scratch) != kCommit || Read32(s->scratch + 4) != generation ||
      Read32(s->scratch + 8) != crc || Read32(s->scratch + 12) != ~crc ||
      (s->scan_crc ^ UINT32_MAX) != crc || !PayloadValid(s->scan)) {
    s->scan_error = kParamCrc;
    return Scanned(s);
  }
  if (s->best_valid && generation == s->best_generation) {
    return Fail(s, kParamValidation);
  }
  if (!s->best_valid || generation > s->best_generation) {
    s->best_valid = true;
    s->best_sector = s->sector;
    s->best_generation = generation;
    s->best_schema = Read32(s->scan + 8);
    s->best_crc = crc;
    if (s->operation == kParamJournalLoad) {
      memcpy(s->image, s->scan, s->scan_size);
      s->image_size = s->scan_size;
    }
  }
  return Scanned(s);
}
ParamError ParamJournalStep(ParamJournal* s, uint32_t now_ms, bool stopped) {
  if (s == NULL || !s->initialized) {
    return kParamState;
  }
  if (s->phase == kParamJournalFailed) {
    if (s->io_pending) {
      if (s->io.poll(s->io.context) != kParamIoBusy) {
        s->io_pending = false;
        s->locked = false;
      }
    }
    return s->error;
  }
  if (s->phase != kParamJournalBusy) {
    return kParamState;
  }
  if (!stopped) {
    return Fail(s, kParamState);
  }
  if (now_ms - s->started_ms >= kTimeoutMs) {
    return Fail(s, kParamTimeout);
  }
  if (s->stage <= kScanCommit) {
    return ScanStep(s);
  }
  if (s->stage == kBuildCrc) {
    const size_t remaining = s->image_size - s->cursor;
    const size_t size = remaining < kParamJobBytes ? remaining : kParamJobBytes;
    s->build_crc = Crc32Update(s->build_crc, s->image + s->cursor, size);
    s->cursor += size;
    if (s->cursor == s->image_size) {
      const uint32_t crc = s->build_crc ^ UINT32_MAX;
      Write32(s->image + 24, crc);
      Write32(s->commit, kCommit);
      Write32(s->commit + 4, s->generation);
      Write32(s->commit + 8, crc);
      Write32(s->commit + 12, ~crc);
      s->stage = kErase;
    }
    return kParamOk;
  }
  const uint32_t base = s->sector * kParamSectorBytes;
  const size_t programmed = (s->image_size + 15U) & ~(size_t)15U;
  if (s->stage == kEraseWait || s->stage == kProgramWait ||
      s->stage == kCommitWait) {
    const ParamIoStatus status = s->io.poll(s->io.context);
    if (status == kParamIoBusy) {
      return kParamOk;
    }
    s->io_pending = false;
    if (status != kParamIoDone) {
      return Fail(s, kParamIo);
    }
    if (s->stage == kEraseWait) {
      s->cursor = 0;
      s->stage = kProgram;
    } else if (s->stage == kProgramWait) {
      s->cursor += s->amount;
      if (s->cursor == programmed) {
        s->cursor = 0;
        s->stage = kVerify;
      } else {
        s->stage = kProgram;
      }
    } else {
      s->stage = kCommitVerify;
    }
    return kParamOk;
  }
  if (s->stage == kErase) {
    if (!s->io.erase(s->io.context, s->sector)) {
      return Fail(s, kParamIo);
    }
    s->io_pending = true;
    s->stage = kEraseWait;
  } else if (s->stage == kProgram) {
    const size_t remaining = programmed - s->cursor;
    s->amount = remaining < kParamJobBytes ? remaining : kParamJobBytes;
    if (!s->io.program(s->io.context, base + (uint32_t)s->cursor,
                       s->image + s->cursor, s->amount)) {
      return Fail(s, kParamIo);
    }
    s->io_pending = true;
    s->stage = kProgramWait;
  } else if (s->stage == kVerify) {
    const size_t remaining = programmed - s->cursor;
    const size_t size = remaining < kParamJobBytes ? remaining : kParamJobBytes;
    if (!s->io.read(s->io.context, base + (uint32_t)s->cursor, s->scratch,
                    size)) {
      return Fail(s, kParamIo);
    }
    if (memcmp(s->scratch, s->image + s->cursor, size) != 0) {
      return Fail(s, kParamCrc);
    }
    s->cursor += size;
    if (s->cursor == programmed) {
      s->stage = kCommitWrite;
    }
  } else if (s->stage == kCommitWrite) {
    if (!s->io.program(s->io.context,
                       base + kParamSectorBytes - kParamProgramBytes, s->commit,
                       kParamProgramBytes)) {
      return Fail(s, kParamIo);
    }
    s->io_pending = true;
    s->stage = kCommitWait;
  } else if (s->stage == kCommitVerify) {
    if (!s->io.read(s->io.context,
                    base + kParamSectorBytes - kParamProgramBytes, s->scratch,
                    kParamProgramBytes)) {
      return Fail(s, kParamIo);
    }
    if (memcmp(s->scratch, s->commit, kParamProgramBytes) != 0) {
      return Fail(s, kParamCrc);
    }
    s->phase = kParamJournalDone;
    s->locked = false;
  } else {
    return Fail(s, kParamValidation);
  }
  return kParamOk;
}
ParamError ParamJournalSnapshot(const ParamJournal* s,
                                ParamSnapshot* snapshot) {
  if (s == NULL || snapshot == NULL || s->phase != kParamJournalDone ||
      s->operation != kParamJournalLoad) {
    return kParamState;
  }
  snapshot->schema = Read32(s->image + 8);
  snapshot->ram_generation = 0;
  snapshot->count = Read32(s->image + 16);
  snapshot->diagnostic_count = 0;
  for (size_t i = 0; i < snapshot->count; ++i) {
    snapshot->entries[i] = ReadEntry(s->image + 32 + i * 8);
  }
  return kParamOk;
}
bool ParamJournalLocked(const ParamJournal* s) {
  return s != NULL && s->locked;
}

bool ParamJournalCommitStarted(const ParamJournal* s) {
  return s && s->operation == kParamJournalSave &&
         (s->phase == kParamJournalBusy || s->phase == kParamJournalDone) &&
         (s->stage == kCommitWait || s->stage == kCommitVerify);
}
