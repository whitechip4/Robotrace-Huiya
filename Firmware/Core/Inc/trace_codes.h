#ifndef HUIYA_CORE_INC_TRACE_CODES_H_
#define HUIYA_CORE_INC_TRACE_CODES_H_

#include <stddef.h>
#include <stdint.h>

#ifndef HUIYA_TRACE_ENABLED
#define HUIYA_TRACE_ENABLED 0
#endif

// Dictionary revision1. IDs/units are stable; add new IDs rather than reusing.
enum {
  kTraceDictionaryVersion = 1,
  kTraceCurrentFreshness = 0x0101,
  kTraceCurrentDeadline = 0x0102,
  kTraceFocFault = 0x0103,
  kTraceCurrentSaturation = 0x0104,
  kTraceLineState = 0x0201,
  kTraceTrackingError = 0x0202,
  kTraceSlipState = 0x0203,
  kTraceObservationAge = 0x0204,
  kTraceCorrectionDecision = 0x0205,
  kTraceRunState = 0x0206,
  kTraceStopRequest = 0x0207,
  kTraceQualityState = 0x0208,
  kTracePhaseMismatch = 0x0209,
  kTracePoseUpdate = 0x020a,
  kTraceManualTrigger = 0x0301,
  kTraceFaultTrigger = 0x0302,
  kTraceImportantTrigger = 0x0303
};

#if HUIYA_TRACE_ENABLED
typedef struct {
  uint16_t code;
  const char *name, *arg0_unit, *arg1_unit;
} TraceCodeInfo;

// Frozen export can enumerate this dictionary to produce JSON. No formatter,
// allocation or I/O is part of the producer path. Unknown codes return NULL.
const TraceCodeInfo* TraceCodeLookup(uint16_t code);
const TraceCodeInfo* TraceCodeAt(size_t index);
size_t TraceCodeCount(void);
#endif

#endif  // HUIYA_CORE_INC_TRACE_CODES_H_
