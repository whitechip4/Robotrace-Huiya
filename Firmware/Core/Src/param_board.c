#include "param_board.h"

#include <string.h>
ParamError ParamBoardInit(ParamBoard* s, const ParamFlashIo* io, uint32_t now) {
  if (s == NULL) {
    return kParamValidation;
  }
  memset(s, 0, sizeof(*s));
  s->phase = kParamBoardLoading;
  s->error = ParamJournalInit(&s->journal, io);
  if (s->error == kParamOk) {
    s->error = ParamJournalBeginLoad(&s->journal, kParamBoardSchema, now, true);
  }
  if (s->error != kParamOk) {
    s->phase = kParamBoardFailed;
  }
  return s->error;
}
ParamError ParamBoardStep(ParamBoard* s, uint32_t now, bool maintenance) {
  if (s == NULL) {
    return kParamValidation;
  }
  if (s->phase == kParamBoardFailed && ParamJournalLocked(&s->journal)) {
    s->error = ParamJournalStep(&s->journal, now, false);
    return s->error;
  }
  if (s->phase == kParamBoardBlankScan) {
    uint8_t bytes[kParamJobBytes];
    size_t n = 2U * kParamSectorBytes - s->blank_offset;
    if (n > sizeof(bytes)) {
      n = sizeof(bytes);
    }
    const size_t sector_left =
        kParamSectorBytes - s->blank_offset % kParamSectorBytes;
    if (n > sector_left) {
      n = sector_left;
    }
    if (!s->journal.io.read(s->journal.io.context, s->blank_offset, bytes, n)) {
      s->phase = kParamBoardFailed;
      return s->error = kParamIo;
    }
    for (size_t i = 0; i < n; ++i) {
      if (bytes[i] != 0xffU) {
        s->phase = kParamBoardFailed;
        return s->error = kParamValidation;
      }
    }
    s->blank_offset += (uint32_t)n;
    if (s->blank_offset == 2U * kParamSectorBytes) {
      s->blank = s->save_allowed = true;
      s->snapshot.schema = kParamBoardSchema;
      s->phase = kParamBoardReady;
      s->error = kParamOk;
    }
    return s->error;
  }
  if (s->phase != kParamBoardLoading && s->phase != kParamBoardSaving) {
    return s->error;
  }
  const bool saving = s->phase == kParamBoardSaving;
  s->commit_started |= saving && ParamJournalCommitStarted(&s->journal);
  s->error = ParamJournalStep(
      &s->journal, now,
      !saving || (maintenance && (!s->cancel_requested || s->commit_started)));
  s->commit_started |= saving && ParamJournalCommitStarted(&s->journal);
  if (s->journal.phase == kParamJournalDone) {
    if (saving) {
      s->snapshot = s->staged;
    } else {
      s->error = ParamJournalSnapshot(&s->journal, &s->snapshot);
    }
    if (s->error == kParamOk && s->snapshot.schema == kParamBoardSchema) {
      s->loaded = s->save_allowed = true;
      s->blank = false;
      s->phase = kParamBoardReady;
    } else {
      s->save_allowed = false;
      s->phase = kParamBoardFailed;
    }
  } else if (s->journal.phase == kParamJournalFailed) {
    if (!saving && s->error == kParamNotFound) {
      s->phase = kParamBoardBlankScan;
      s->blank_offset = 0;
    } else {
      s->phase = kParamBoardFailed;
    }
  }
  return s->error;
}
ParamError ParamBoardSave(ParamBoard* s, const uint32_t words[2][32],
                          uint8_t mask, uint32_t now, bool maintenance) {
  if (s == NULL || words == NULL || mask == 0U || (mask & ~3U) != 0U) {
    return kParamValidation;
  }
  if (!maintenance) {
    return kParamState;
  }
  if (s->phase != kParamBoardReady &&
      !(s->phase == kParamBoardFailed && !ParamJournalLocked(&s->journal) &&
        (s->loaded || s->blank))) {
    return kParamBusy;
  }
  if (!s->save_allowed || s->snapshot.schema != kParamBoardSchema) {
    return kParamSchema;
  }
  s->staged = s->snapshot;
  size_t keep = 0;
  for (size_t i = 0; i < s->snapshot.count; ++i) {
    const ParamEntry e = s->snapshot.entries[i];
    const bool owned =
        e.index >= 64U && (mask & (1U << ((e.index - 64U) / 32U))) != 0U;
    if (!owned) {
      s->staged.entries[keep++] = e;
    }
  }
  for (unsigned side = 0; side < 2U; ++side) {
    if ((mask & (1U << side)) != 0U) {
      for (unsigned j = 0; j < 32U; ++j) {
        if (keep >= kParamMaxCount) {
          return kParamSize;
        }
        s->staged.entries[keep++] =
            (ParamEntry){.index = (uint16_t)(64U + side * 32U + j),
                         .type = kParamU32,
                         .value.u32 = words[side][j]};
      }
    }
  }
  // Journal requires strictly ascending indices. Preserve values, sort
  // metadata.
  for (size_t i = 1; i < keep; ++i) {
    const ParamEntry e = s->staged.entries[i];
    size_t j = i;
    while (j > 0U && s->staged.entries[j - 1U].index > e.index) {
      s->staged.entries[j] = s->staged.entries[j - 1U];
      --j;
    }
    s->staged.entries[j] = e;
  }
  s->staged.count = keep;
  s->cancel_requested = s->commit_started = false;
  s->error = ParamJournalBeginSave(&s->journal, &s->staged, now, true);
  if (s->error == kParamOk) {
    s->phase = kParamBoardSaving;
  }
  return s->error;
}
bool ParamBoardWords(const ParamBoard* s, unsigned side, uint32_t words[32]) {
  if (s == NULL || words == NULL || side > 1U || !s->loaded) {
    return false;
  }
  uint32_t found = 0;
  for (size_t i = 0; i < s->snapshot.count; ++i) {
    const ParamEntry* e = &s->snapshot.entries[i];
    const unsigned base = 64U + side * 32U;
    if (e->index >= base && e->index < base + 32U) {
      const unsigned j = e->index - base;
      if (e->type != kParamU32 || (found & (UINT32_C(1) << j)) != 0U) {
        return false;
      }
      words[j] = e->value.u32;
      found |= UINT32_C(1) << j;
    }
  }
  return found == UINT32_MAX;
}

void ParamBoardCancel(ParamBoard* s) {
  if (s && s->phase == kParamBoardSaving) {
    s->cancel_requested = true;
  }
}
