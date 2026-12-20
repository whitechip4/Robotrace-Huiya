#ifndef HUIYA_CORE_INC_TRACE_SIGNAL_H_
#define HUIYA_CORE_INC_TRACE_SIGNAL_H_

#include <stdbool.h>
#include <stdint.h>

// Debug event qualification only. Snapshots keep the unfiltered measurement.
// Assertion is immediate; release requires continuously quiet input. The
// retained state describes an episode, not the instantaneous physical value.
typedef struct {
  uint32_t quiet_since_us;
  bool initialized, active, quiet;
} TraceSignal;

bool TraceSignalUpdate(TraceSignal* signal, bool input, uint32_t now_us,
                       uint32_t release_us);

#endif  // HUIYA_CORE_INC_TRACE_SIGNAL_H_
