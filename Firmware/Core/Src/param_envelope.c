#include "param_envelope.h"

static ParamError EncodeWith(const ParamBoard* board,
                             const ParamEnvelopeLayout* layout,
                             ParamSnapshot* tuning) {
  if (board == NULL || tuning == NULL) {
    return kParamValidation;
  }
  if (board->phase != kParamBoardReady || !board->save_allowed ||
      board->snapshot.schema != kParamBoardSchema) {
    return kParamState;
  }
  if (tuning->count > kParamEnvelopeIdentity) {
    return kParamSize;
  }
  for (size_t i = 0; i < tuning->count; ++i) {
    if (tuning->entries[i].index >= kParamEnvelopeIdentity ||
        (i && tuning->entries[i - 1].index >= tuning->entries[i].index)) {
      return kParamSchema;
    }
  }
  // Refuse foreign low-index data, including legacy data with no identity.
  // A pure calibration legacy record is explicitly safe to upgrade.
  bool identity = false, low = false;
  for (size_t i = 0; i < board->snapshot.count; ++i) {
    const ParamEntry* e = &board->snapshot.entries[i];
    if (e->index < kParamEnvelopeIdentity) {
      low = true;
    }
    if (e->index == kParamEnvelopeIdentity) {
      if (e->type != kParamU32 ||
          (layout != NULL ? !layout->accepts(layout->context, e->value.u32,
                                             &board->snapshot)
                          : e->value.u32 != tuning->schema)) {
        return kParamSchema;
      }
      identity = true;
    }
    if (e->index >= kParamBoardCalFirst && e->type != kParamU32) {
      return kParamSchema;
    }
  }
  if (low && !identity) {
    return kParamSchema;
  }
  const uint32_t schema = layout != NULL ? layout->identity : tuning->schema;
  tuning->entries[tuning->count++] = (ParamEntry){
      .index = kParamEnvelopeIdentity, .type = kParamU32, .value.u32 = schema};
  for (size_t i = 0; i < board->snapshot.count; ++i) {
    if (board->snapshot.entries[i].index >= kParamBoardCalFirst) {
      if (tuning->count >= kParamMaxCount) {
        return kParamSize;
      }
      tuning->entries[tuning->count++] = board->snapshot.entries[i];
    }
  }
  tuning->schema = kParamBoardSchema;
  return kParamOk;
}
ParamError ParamEnvelopeEncode(const ParamBoard* board, ParamSnapshot* tuning) {
  return EncodeWith(board, NULL, tuning);
}
ParamError ParamEnvelopeEncodeLayout(const ParamBoard* board,
                                     const ParamEnvelopeLayout* layout,
                                     ParamSnapshot* entries) {
  return layout == NULL ? kParamValidation : EncodeWith(board, layout, entries);
}
static ParamError DecodeWith(uint32_t schema, const ParamEnvelopeLayout* layout,
                             ParamSnapshot* envelope) {
  if (envelope == NULL) {
    return kParamValidation;
  }
  if (envelope->schema != kParamBoardSchema) {
    return kParamSchema;
  }
  bool identity = false;
  uint32_t stored = 0;
  size_t count = 0;
  for (size_t i = 0; i < envelope->count; ++i) {
    const ParamEntry* e = &envelope->entries[i];
    if (e->index == kParamEnvelopeIdentity) {
      if (e->type != kParamU32 ||
          (layout == NULL && e->value.u32 != schema)) {
        return kParamSchema;
      }
      stored = e->value.u32;
      identity = true;
    } else if (e->index < kParamEnvelopeIdentity) {
      envelope->entries[count++] = *e;
    }
  }
  if (!identity) {
    return kParamNotFound;  // Legacy calibration only: use defaults.
  }
  envelope->count = count;
  envelope->diagnostic_count = 0;
  if (layout != NULL) {
    return layout->decode(layout->context, stored, envelope);
  }
  envelope->schema = schema;
  return kParamOk;
}
ParamError ParamEnvelopeDecode(uint32_t schema, ParamSnapshot* envelope) {
  return DecodeWith(schema, NULL, envelope);
}
ParamError ParamEnvelopeDecodeLayout(const ParamEnvelopeLayout* layout,
                                     ParamSnapshot* envelope) {
  return layout == NULL ? kParamValidation : DecodeWith(0, layout, envelope);
}
void ParamEnvelopeSaved(ParamBoard* board, const ParamSnapshot* envelope) {
  if (board == NULL || envelope == NULL ||
      envelope->schema != kParamBoardSchema) {
    return;
  }
  board->snapshot = *envelope;
  board->loaded = board->save_allowed = true;
  board->blank = false;
  board->phase = kParamBoardReady;
  board->error = kParamOk;
}
