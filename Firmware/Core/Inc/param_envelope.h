#ifndef HUIYA_PARAM_ENVELOPE_H_
#define HUIYA_PARAM_ENVELOPE_H_
#include "param_board.h"
// Index63 stores registry identity. Indices64..127 remain calibration words.
// At most63 registry definitions; never reinterpret a different registry
// schema.
enum { kParamEnvelopeIdentity = 63 };
ParamError ParamEnvelopeEncode(const ParamBoard* board, ParamSnapshot* tuning);
// A registry saved by fixed IDs instead of positions: index63 holds a layout
// version. accepts decides whether SAVE may replace a stored record of that
// identity; decode turns its low entries into a complete current snapshot,
// returning kParamSchema for identities it cannot read.
typedef struct {
  uint32_t identity;
  bool (*accepts)(void* context, uint32_t identity,
                  const ParamSnapshot* stored);
  ParamError (*decode)(void* context, uint32_t identity,
                       ParamSnapshot* snapshot);
  void* context;
} ParamEnvelopeLayout;
ParamError ParamEnvelopeEncodeLayout(const ParamBoard* board,
                                     const ParamEnvelopeLayout* layout,
                                     ParamSnapshot* entries);
ParamError ParamEnvelopeDecodeLayout(const ParamEnvelopeLayout* layout,
                                     ParamSnapshot* envelope);
ParamError ParamEnvelopeDecode(uint32_t registry_schema,
                               ParamSnapshot* envelope);
void ParamEnvelopeSaved(ParamBoard* board, const ParamSnapshot* envelope);
#endif
