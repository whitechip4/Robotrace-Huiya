#include "trace.h"

#if HUIYA_TRACE_ENABLED
#include <limits.h>
#include <math.h>
#include <stddef.h>

_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && UINT_MAX == UINT32_MAX,
               "trace requires lock-free32-bit atomic unsigned int");

static void Increment(uint32_t* value) {
  if (*value != UINT32_MAX) {
    ++*value;
  }
}

static bool Relative(const Trace* trace, uint32_t now_us, uint32_t* relative) {
  *relative = now_us - trace->report.origin_us;
  return *relative < UINT32_C(0x80000000);
}

static bool Requested(const Trace* trace) {
  return atomic_load_explicit(&trace->freeze_requested, memory_order_acquire) !=
         0;
}

static bool Frozen(const Trace* trace) {
  return trace != NULL && trace->initialized && Requested(trace) &&
         atomic_load_explicit(&trace->acknowledged[0], memory_order_acquire) &&
         atomic_load_explicit(&trace->acknowledged[1], memory_order_acquire);
}

bool TraceInit(Trace* trace, TraceStorage* storage, uint32_t origin_us,
               const TraceIdentity* identity) {
  if (trace == NULL || storage == NULL || identity == NULL) {
    return false;
  }
  // Reset only under external quiescence; never memset an active atomic object.
  trace->storage = storage;
  trace->report = (TraceReport){.identity = *identity, .origin_us = origin_us};
  atomic_init(&trace->freeze_requested, 0);
  atomic_init(&trace->acknowledged[0], 0);
  atomic_init(&trace->acknowledged[1], 0);
  trace->last_snapshot_us = 0;
  trace->latest_call_us = 0;
  trace->next_snapshot = 0;
  trace->lane_sealed[0] = trace->lane_sealed[1] = false;
  trace->have_snapshot = trace->have_call = false;
  trace->initialized = true;
  return true;
}

bool TraceWriterAcknowledge(Trace* trace, unsigned int lane) {
  if (trace == NULL || !trace->initialized || lane >= kTraceLaneCount ||
      !Requested(trace)) {
    return false;
  }
  trace->lane_sealed[lane] = true;
  atomic_store_explicit(&trace->acknowledged[lane], 1, memory_order_release);
  return true;
}

bool TraceEventWrite(Trace* trace, unsigned int lane, uint32_t now_us,
                     uint16_t code, uint16_t source, int32_t arg0, int32_t arg1,
                     bool first_cause) {
  if (trace == NULL || !trace->initialized || lane >= kTraceLaneCount ||
      trace->lane_sealed[lane]) {
    return false;
  }
  if (Requested(trace)) {
    (void)TraceWriterAcknowledge(trace, lane);
    return false;
  }
  uint32_t time_us;
  if (code == 0 || !Relative(trace, now_us, &time_us)) {
    Increment(&trace->report.event_invalid[lane]);
    return false;
  }
  const TraceEvent event = {time_us, code, source, arg0, arg1};
  if (first_cause && trace->report.first_fault[lane].code == 0) {
    trace->report.first_fault[lane] = event;
  }
  uint32_t count = trace->report.event_count[lane];
  if (count == kTraceEventCapacity) {
    Increment(&trace->report.event_dropped[lane]);
    return false;
  }
  trace->storage->events[lane][count] = event;
  trace->report.event_count[lane] = count + 1;
  return true;
}

void TraceRequestFreeze(Trace* trace) {
  if (trace == NULL || !trace->initialized || Requested(trace)) {
    return;
  }
  trace->report.forced = true;
  atomic_store_explicit(&trace->freeze_requested, 1, memory_order_release);
}

bool TraceTrigger(Trace* trace, uint32_t now_us, uint16_t code, uint16_t source,
                  int32_t arg0, int32_t arg1) {
  if (trace == NULL || !trace->initialized || Requested(trace) ||
      trace->report.triggered || code == 0) {
    return false;
  }
  uint32_t time_us;
  if (!Relative(trace, now_us, &time_us) ||
      time_us > UINT32_C(0x7fffffff) - kTracePostTriggerUs) {
    return false;
  }
  trace->report.trigger = (TraceEvent){time_us, code, source, arg0, arg1};
  trace->report.triggered = true;
  return true;
}

static int32_t Quantize(float value, double scale, int32_t min, int32_t max,
                        unsigned int field, uint16_t valid, uint32_t* flags) {
  if (!(valid & (UINT16_C(1) << field)) || !isfinite(value)) {
    *flags |= UINT32_C(1) << field;
    return 0;
  }
  double scaled = (double)value * scale;
  if (scaled < (double)min || scaled > (double)max) {
    *flags |= UINT32_C(1) << (field + 11);
    return scaled < (double)min ? min : max;
  }
  // Check rounded value as well, before conversion to a bounded integer.
  double rounded = round(scaled);
  if (rounded < (double)min) {
    return min;
  }
  if (rounded > (double)max) {
    return max;
  }
  return (int32_t)rounded;
}

bool TraceSnapshotWrite(Trace* trace, uint32_t now_us,
                        const TraceSnapshotInput* input) {
  if (trace == NULL || !trace->initialized || Requested(trace)) {
    return false;
  }
  uint32_t time_us;
  if (input == NULL || !Relative(trace, now_us, &time_us) ||
      (trace->have_call && time_us < trace->latest_call_us) ||
      (input->valid_fields & ~kTraceValidFields) ||
      (input->state_flags & ~kTraceStateFlags)) {
    Increment(&trace->report.snapshot_invalid);
    return false;
  }
  trace->latest_call_us = time_us;
  trace->have_call = true;
  if (trace->have_snapshot &&
      time_us - trace->last_snapshot_us < kTraceSnapshotPeriodUs) {
    Increment(&trace->report.snapshot_skipped);
    return false;
  }
  TraceSnapshot sample = {.time_us = time_us,
                          .flags = (uint32_t)input->state_flags << 22};
  const uint16_t valid = input->valid_fields;
  sample.progress_mm = Quantize(input->progress_m, 1000, INT32_MIN, INT32_MAX,
                                0, valid, &sample.flags);
  sample.speed_ref_mm_s =
      (int16_t)Quantize(input->speed_ref_m_s, 1000, INT16_MIN, INT16_MAX, 1,
                        valid, &sample.flags);
  sample.encoder_mm_s = (int16_t)Quantize(input->encoder_m_s, 1000, INT16_MIN,
                                          INT16_MAX, 2, valid, &sample.flags);
  sample.estimated_mm_s =
      (int16_t)Quantize(input->estimated_m_s, 1000, INT16_MIN, INT16_MAX, 3,
                        valid, &sample.flags);
  sample.yaw_ref_mrad_s =
      (int16_t)Quantize(input->yaw_ref_rad_s, 1000, INT16_MIN, INT16_MAX, 4,
                        valid, &sample.flags);
  sample.gyro_mrad_s = (int16_t)Quantize(input->gyro_rad_s, 1000, INT16_MIN,
                                         INT16_MAX, 5, valid, &sample.flags);
  sample.line_predicted_0p1mm =
      (int16_t)Quantize(input->line_predicted_m, 10000, INT16_MIN, INT16_MAX, 6,
                        valid, &sample.flags);
  sample.line_observed_0p1mm =
      (int16_t)Quantize(input->line_observed_m, 10000, INT16_MIN, INT16_MAX, 7,
                        valid, &sample.flags);
  sample.left_iq_mA = (int16_t)Quantize(input->left_iq_A, 1000, INT16_MIN,
                                        INT16_MAX, 8, valid, &sample.flags);
  sample.right_iq_mA = (int16_t)Quantize(input->right_iq_A, 1000, INT16_MIN,
                                         INT16_MAX, 9, valid, &sample.flags);
  if (!(valid & (UINT16_C(1) << 10))) {
    sample.flags |= UINT32_C(1) << 10;
  } else if (input->max_age_us > UINT16_MAX) {
    sample.max_age_us = UINT16_MAX;
    sample.flags |= UINT32_C(1) << 21;
  } else {
    sample.max_age_us = (uint16_t)input->max_age_us;
  }
  trace->storage->snapshots[trace->next_snapshot] = sample;
  trace->next_snapshot =
      (uint16_t)((trace->next_snapshot + 1u) % kTraceSnapshotCapacity);
  if (trace->report.snapshot_count == kTraceSnapshotCapacity) {
    Increment(&trace->report.snapshot_overwritten);
  } else {
    ++trace->report.snapshot_count;
  }
  trace->last_snapshot_us = time_us;
  trace->have_snapshot = true;
  if (trace->report.triggered && time_us >= trace->report.trigger.time_us &&
      time_us - trace->report.trigger.time_us >= kTracePostTriggerUs) {
    atomic_store_explicit(&trace->freeze_requested, 1, memory_order_release);
  }
  return true;
}

bool TraceReadReport(const Trace* trace, TraceReport* report) {
  if (report == NULL || !Frozen(trace)) {
    return false;
  }
  *report = trace->report;
  return true;
}

bool TraceReadEvent(const Trace* trace, unsigned int lane, uint32_t index,
                    TraceEvent* event) {
  if (event == NULL || lane >= kTraceLaneCount || !Frozen(trace) ||
      index >= trace->report.event_count[lane]) {
    return false;
  }
  *event = trace->storage->events[lane][index];
  return true;
}

bool TraceReadSnapshot(const Trace* trace, uint32_t index,
                       TraceSnapshot* snapshot) {
  if (snapshot == NULL || !Frozen(trace) ||
      index >= trace->report.snapshot_count) {
    return false;
  }
  uint32_t oldest = (trace->next_snapshot + kTraceSnapshotCapacity -
                     trace->report.snapshot_count) %
                    kTraceSnapshotCapacity;
  *snapshot =
      trace->storage->snapshots[(oldest + index) % kTraceSnapshotCapacity];
  return true;
}
#endif  // HUIYA_TRACE_ENABLED
