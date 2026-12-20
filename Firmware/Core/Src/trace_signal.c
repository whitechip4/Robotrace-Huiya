#include "trace_signal.h"

#include <stddef.h>

bool TraceSignalUpdate(TraceSignal* signal, bool input, uint32_t now_us,
                       uint32_t release_us) {
  if (signal == NULL || release_us >= UINT32_C(0x80000000)) {
    return false;
  }
  if (!signal->initialized) {
    *signal = (TraceSignal){.initialized = true, .active = input};
    return true;
  }
  if (input) {
    const bool changed = !signal->active;
    signal->active = true;
    signal->quiet = false;
    return changed;
  }
  if (!signal->active) {
    return false;
  }
  if (!signal->quiet) {
    signal->quiet_since_us = now_us;
    signal->quiet = true;
  }
  if (now_us - signal->quiet_since_us < release_us) {
    return false;
  }
  signal->active = false;
  signal->quiet = false;
  return true;
}
