#include "optics_demand.h"

#include <stddef.h>

OpticsDemandEdge OpticsDemandStep(OpticsDemand* d, uint32_t ui_session,
                                  uint32_t run_session, bool exclusive,
                                  bool sensor_ready,
                                  uint32_t sensor_generation) {
  OpticsDemandEdge edge = {false, false};
  if (d == NULL || (ui_session == d->ui && run_session == d->run)) {
    return edge;
  }
  const bool was = d->enabled;
  d->ui = ui_session;
  d->run = run_session;
  d->enabled = ui_session != 0U || run_session != 0U;
  d->floor = sensor_generation;
  edge.changed = true;
  // A pair may be in progress for the demand that ended or was handed over.
  edge.abort = was && !exclusive && sensor_ready;
  if (d->enabled) {
    ++d->demands;
  }
  return edge;
}
void OpticsDemandRebase(OpticsDemand* d, uint32_t sensor_generation) {
  if (d != NULL) {
    d->floor = sensor_generation;
  }
}
bool OpticsDemandTakes(const OpticsDemand* d, uint32_t pair_generation) {
  return d != NULL && d->enabled &&
         (int32_t)(pair_generation - d->floor) > 0;
}
void OpticsDemandTiming(Sensor* s, bool fast, OpticsTiming slow,
                        OpticsTiming fast_timing) {
  if (s == NULL) {
    return;
  }
  const OpticsTiming want = fast ? fast_timing : slow;
  if (s->config.period_us != want.period_us ||
      s->config.pulse_max_us != want.pulse_max_us) {
    (void)SensorSetTiming(s, want.period_us, want.pulse_max_us);
  }
}
bool OpticsDemandPublishAllowed(const OpticsDemand* d, uint32_t run_session) {
  return d != NULL && run_session == d->run;
}
bool OpticsDemandRequestAllowed(const OpticsDemand* d, uint32_t run_session,
                                bool fast_timing_held) {
  return d != NULL && (!fast_timing_held || run_session != 0U) &&
         (d->ui != 0U || (run_session != 0U && run_session == d->run));
}
