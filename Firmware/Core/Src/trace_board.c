#include "trace_board.h"

#if HUIYA_TRACE_ENABLED
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "trace_codes.h"
#include "trace_signal.h"

#if defined(HUIYA_TRACE_TESTS) && HUIYA_TRACE_TESTS
// Host-only deterministic scheduler boundary; entirely absent from firmware.
extern void TraceBoardTestBeforePublish(void);
#endif
_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && UINT_MAX == UINT32_MAX,
               "board trace requires lock-free32-bit load/store");
const uint32_t kTraceBoardFirmwareId = HUIYA_TRACE_FIRMWARE_ID;
TraceStorage gTraceBoardStorage;
Trace gTraceBoard;
volatile TraceReport gTraceBoardReport;
volatile TraceBoardStatus gTraceBoardStatus;
TraceBoardCommand gTraceBoardCommand;
volatile uint32_t gTraceBoardWireMetadata[kTraceBoardMetadataWords];
_Static_assert(sizeof(TraceBoardCommand) == 16 &&
                   offsetof(TraceBoardCommand, request) == 0 &&
                   offsetof(TraceBoardCommand, action) == 4 &&
                   offsetof(TraceBoardCommand, reason) == 8 &&
                   offsetof(TraceBoardCommand, acknowledged) == 12,
               "SWD command ABI");
_Static_assert(sizeof(TraceStorage) == 8192 &&
                   offsetof(TraceStorage, snapshots) == 4096 &&
                   offsetof(TraceEvent, code) == 4 &&
                   offsetof(TraceEvent, source) == 6 &&
                   offsetof(TraceEvent, arg0) == 8 &&
                   offsetof(TraceEvent, arg1) == 12 &&
                   offsetof(TraceSnapshot, progress_mm) == 4 &&
                   offsetof(TraceSnapshot, speed_ref_mm_s) == 8 &&
                   offsetof(TraceSnapshot, encoder_mm_s) == 10 &&
                   offsetof(TraceSnapshot, estimated_mm_s) == 12 &&
                   offsetof(TraceSnapshot, yaw_ref_mrad_s) == 14 &&
                   offsetof(TraceSnapshot, gyro_mrad_s) == 16 &&
                   offsetof(TraceSnapshot, line_predicted_0p1mm) == 18 &&
                   offsetof(TraceSnapshot, line_observed_0p1mm) == 20 &&
                   offsetof(TraceSnapshot, left_iq_mA) == 22 &&
                   offsetof(TraceSnapshot, right_iq_mA) == 24 &&
                   offsetof(TraceSnapshot, max_age_us) == 26 &&
                   offsetof(TraceSnapshot, flags) == 28,
               "SWD fixed-record ABI");
static TraceBoardAcquisition queue[kTraceBoardQueueCapacity], acquisition;
static _Atomic(unsigned int) written, consumed, dropped, fast_active,
    fast_last_ms;
static _Atomic(unsigned int) acquisition_acknowledged;
static _Atomic(unsigned int) fast_fault_ready;
static TraceEvent fast_fault;
static TraceSnapshotInput control;
static uint32_t control_ms, last_dropped, last_failed, last_generation;
static bool have_acquisition, have_control, control_failed, control_saturated;
static TraceSignal acq_quality, acq_age, queue_loss, fast_watch;
static TraceSignal fast_freshness, fast_deadline, fast_saturation;
static TraceSignal control_quality, control_saturation;
static uint16_t last_fast_fault;

static uint32_t TimeUs(uint32_t now_ms) { return now_ms * 1000U; }
static int32_t Integer(uint32_t value) {
  return value > INT32_MAX ? INT32_MAX : (int32_t)value;
}
static void Event(uint16_t code, uint16_t source, uint32_t now_ms, int32_t a,
                  int32_t b, bool first) {
  (void)TraceEventWrite(&gTraceBoard, 1, TimeUs(now_ms), code, source, a, b,
                        first);
}
static void Quality(TraceSignal* signal, bool degraded, uint32_t now_ms,
                    uint16_t source) {
  const bool previous = signal->active;
  if (TraceSignalUpdate(signal, degraded, TimeUs(now_ms), 20000)) {
    Event(kTraceQualityState, source, now_ms, previous, signal->active, false);
  }
}
void TraceBoardInit(uint32_t now_ms, const TraceIdentity* identity) {
  if (identity == NULL) {
    return;
  }
  TraceIdentity bound_identity = *identity;
  // Volatile read keeps the exact ROM symbol in the linked image for the SWD
  // reader; this source fingerprint is an identity check, not authentication.
  const uint32_t compiled_id =
      *(const volatile uint32_t*)&kTraceBoardFirmwareId;
  if (compiled_id != 0) {
    bound_identity.firmware_id = compiled_id;
  }
  (void)TraceInit(&gTraceBoard, &gTraceBoardStorage, TimeUs(now_ms),
                  &bound_identity);
  atomic_init(&written, 0);
  atomic_init(&consumed, 0);
  atomic_init(&dropped, 0);
  atomic_init(&fast_active, 0);
  atomic_init(&fast_last_ms, now_ms);
  atomic_init(&fast_fault_ready, 0);
  atomic_init(&acquisition_acknowledged, 0);
  fast_fault = (TraceEvent){0};
  control = (TraceSnapshotInput){0};
  acquisition = (TraceBoardAcquisition){0};
  acq_quality = acq_age = queue_loss = fast_watch = (TraceSignal){0};
  fast_freshness = fast_deadline = fast_saturation = (TraceSignal){0};
  control_quality = control_saturation = (TraceSignal){0};
  last_dropped = last_failed = last_generation = control_ms = 0;
  have_acquisition = have_control = control_failed = control_saturated = false;
  last_fast_fault = 0;
  gTraceBoardCommand = (TraceBoardCommand){0};
  gTraceBoardReport = (TraceReport){0};
  for (unsigned i = 0; i < kTraceBoardMetadataWords; ++i) {
    gTraceBoardWireMetadata[i] = 0;
  }
  gTraceBoardWireMetadata[0] = UINT32_C(0x31425448);
  gTraceBoardWireMetadata[1] = 1;
  gTraceBoardWireMetadata[2] = 1000;
  gTraceBoardWireMetadata[3] = 1;
  gTraceBoardWireMetadata[16] = bound_identity.firmware_id;
  gTraceBoardWireMetadata[45] = kTraceBoardMetadataWords;
  gTraceBoardWireMetadata[46] = sizeof(TraceStorage);
  gTraceBoardWireMetadata[47] = 1;
  gTraceBoardStatus = (TraceBoardStatus){.magic = UINT32_C(0x31425448),
                                         .version = 1,
                                         .clock_resolution_us = 1000,
                                         .clock_source = 1,
                                         .initialized = true};
}
bool TraceBoardPublishAcquisition(const TraceBoardAcquisition* input) {
  if (!gTraceBoardStatus.initialized) {
    return false;
  }
  if (input == NULL || atomic_load_explicit(&gTraceBoard.freeze_requested,
                                            memory_order_acquire)) {
    TraceBoardAcquisitionPoll();
    return false;
  }
#if defined(HUIYA_TRACE_TESTS) && HUIYA_TRACE_TESTS
  TraceBoardTestBeforePublish();
#endif
  const unsigned head = atomic_load_explicit(&written, memory_order_relaxed);
  const unsigned tail = atomic_load_explicit(&consumed, memory_order_acquire);
  if (head - tail == kTraceBoardQueueCapacity) {
    const unsigned count = atomic_load_explicit(&dropped, memory_order_relaxed);
    if (count != UINT_MAX) {
      atomic_store_explicit(&dropped, count + 1U, memory_order_release);
    }
    TraceBoardAcquisitionPoll();
    return false;
  }
  queue[head % kTraceBoardQueueCapacity] = *input;
  atomic_store_explicit(&written, head + 1U, memory_order_release);
  TraceBoardAcquisitionPoll();
  return true;
}
void TraceBoardAcquisitionPoll(void) {
  // Only the sensor owner may acknowledge: it can be preempted between the
  // initial freeze check and enqueue. Coordinator must wait for this release.
  if (gTraceBoardStatus.initialized &&
      atomic_load_explicit(&gTraceBoard.freeze_requested,
                           memory_order_acquire)) {
    atomic_store_explicit(&acquisition_acknowledged, 1, memory_order_release);
  }
}
void TraceBoardPublishControl(uint32_t now_ms, const TraceSnapshotInput* input,
                              bool failed, bool saturated) {
  if (input == NULL || !gTraceBoardStatus.initialized ||
      gTraceBoardStatus.frozen) {
    return;
  }
  control = *input;
  control_ms = now_ms;
  control_failed = failed;
  control_saturated = saturated;
  have_control = true;
}
void TraceBoardFastStart(void) {
  atomic_store_explicit(&fast_active, 1, memory_order_release);
}
void TraceBoardFastStop(void) {
  atomic_store_explicit(&fast_active, 0, memory_order_release);
}
void TraceBoardFastPoll(uint32_t now_ms) {
  if (gTraceBoardStatus.initialized) {
    atomic_store_explicit(&fast_last_ms, now_ms, memory_order_release);
    (void)TraceWriterAcknowledge(&gTraceBoard, 0);
  }
}
static void FastTrigger(uint32_t now_ms, uint16_t source, uint16_t fault,
                        uint16_t flags) {
  if (atomic_load_explicit(&fast_fault_ready, memory_order_relaxed) == 0) {
    fast_fault = (TraceEvent){.time_us = TimeUs(now_ms),
                              .code = kTraceFaultTrigger,
                              .source = source,
                              .arg0 = fault,
                              .arg1 = flags};
    atomic_store_explicit(&fast_fault_ready, 1, memory_order_release);
  }
}
void TraceBoardFast(uint32_t now_ms, const TraceBoardFastInput* input) {
  if (!gTraceBoardStatus.initialized || input == NULL ||
      !atomic_load_explicit(&fast_active, memory_order_acquire) ||
      TraceWriterAcknowledge(&gTraceBoard, 0)) {
    return;
  }
  atomic_store_explicit(&fast_last_ms, now_ms, memory_order_release);
  const uint32_t now = TimeUs(now_ms);
  if (TraceSignalUpdate(&fast_freshness, !input->fresh, now, 20000)) {
    (void)TraceEventWrite(
        &gTraceBoard, 0, now, kTraceCurrentFreshness, input->source,
        Integer(input->current_age_us),
        fast_freshness.active ? (int32_t)(input->flags | 1U) : 0,
        !input->fresh);
  }
  if (TraceSignalUpdate(&fast_deadline, input->deadline_missed, now, 20000)) {
    (void)TraceEventWrite(&gTraceBoard, 0, now, kTraceCurrentDeadline,
                          input->source, Integer(input->elapsed_us),
                          Integer(input->budget_us), input->deadline_missed);
  }
  const bool was_saturated = fast_saturation.active;
  if (TraceSignalUpdate(&fast_saturation, input->saturated, now, 20000)) {
    // The profile exposes a saturation flag, not requested/limited current.
    // Preserve that distinction instead of inventing CurrentSaturation values.
    (void)TraceEventWrite(&gTraceBoard, 0, now, kTraceQualityState,
                          input->source, was_saturated, fast_saturation.active,
                          false);
  }
  if (input->fault != last_fast_fault) {
    (void)TraceEventWrite(&gTraceBoard, 0, now, kTraceFocFault, input->source,
                          input->fault, input->flags, input->fault != 0);
    if (input->fault != 0) {
      FastTrigger(now_ms, input->source, input->fault, input->flags);
    }
    last_fast_fault = input->fault;
  }
  if (!input->fresh || input->deadline_missed) {
    FastTrigger(now_ms, input->source, 0, input->flags);
  }
}
void TraceBoardControlTick(uint32_t now_ms) {
  if (!gTraceBoardStatus.initialized || gTraceBoardStatus.frozen) {
    return;
  }
  const uint32_t now = TimeUs(now_ms);
  const unsigned head = atomic_load_explicit(&written, memory_order_acquire);
  unsigned tail = atomic_load_explicit(&consumed, memory_order_relaxed);
  for (unsigned i = 0; i < kTraceBoardQueueCapacity && tail != head &&
                       !atomic_load_explicit(&gTraceBoard.freeze_requested,
                                             memory_order_acquire);
       ++i) {
    const TraceBoardAcquisition next = queue[tail % kTraceBoardQueueCapacity];
    ++tail;
    atomic_store_explicit(&consumed, tail, memory_order_release);
    if (now_ms - next.now_ms >= UINT32_C(0x80000000) ||
        (have_acquisition &&
         (next.generation == last_generation ||
          next.now_ms - acquisition.now_ms >= UINT32_C(0x80000000)))) {
      ++gTraceBoardStatus.acquisition_invalid;
      continue;
    }
    acquisition = next;
    have_acquisition = true;
    last_generation = next.generation;
    gTraceBoardStatus.acquisition_generation = next.generation;
    Quality(&acq_quality,
            !next.gyro_valid || !next.acquisition_ready ||
                (next.optical_enabled && !next.optical_valid),
            next.now_ms, kTraceBoardSourceAcquisition);
    const uint32_t age = next.gyro_age_us > next.optical_age_us
                             ? next.gyro_age_us
                             : next.optical_age_us;
    if (TraceSignalUpdate(&acq_age,
                          (next.have_gyro && next.gyro_age_us > 2000) ||
                              (next.optical_enabled && next.have_optical &&
                               next.optical_age_us > 2000),
                          TimeUs(next.now_ms), 20000)) {
      Event(kTraceObservationAge, kTraceBoardSourceAcquisition, next.now_ms,
            Integer(age),
            acq_age.active
                ? ((next.gyro_valid ? 0 : 1) | (next.optical_valid ? 0 : 2) | 8)
                : 0,
            false);
    }
    if (next.sensor_failed != last_failed) {
      Event(kTraceObservationAge, kTraceBoardSourceAcquisition, next.now_ms,
            Integer(age), 4, true);
      (void)TraceTrigger(&gTraceBoard, TimeUs(next.now_ms),
                         kTraceImportantTrigger, kTraceBoardSourceAcquisition,
                         1, 4);
      last_failed = next.sensor_failed;
    }
  }
  const unsigned lost = atomic_load_explicit(&dropped, memory_order_acquire);
  gTraceBoardStatus.acquisition_dropped = lost;
  Quality(&queue_loss, lost != last_dropped, now_ms, kTraceBoardSourceQueue);
  last_dropped = lost;
  const bool fast_running =
      atomic_load_explicit(&fast_active, memory_order_acquire) != 0;
  const unsigned last_fast =
      atomic_load_explicit(&fast_last_ms, memory_order_acquire);
  Quality(&fast_watch, fast_running && now_ms - last_fast > 2U, now_ms,
          kTraceBoardSourceFastWatch);
  if (atomic_load_explicit(&fast_fault_ready, memory_order_acquire)) {
    (void)TraceTrigger(&gTraceBoard, fast_fault.time_us, fast_fault.code,
                       fast_fault.source, fast_fault.arg0, fast_fault.arg1);
  }
  const uint32_t request = gTraceBoardCommand.request;
  if (request != gTraceBoardCommand.acknowledged) {
    atomic_thread_fence(memory_order_acquire);
    const uint32_t action = gTraceBoardCommand.action,
                   reason = gTraceBoardCommand.reason;
    if (action == 1) {
      (void)TraceTrigger(&gTraceBoard, now, kTraceManualTrigger,
                         kTraceBoardSourceControl, Integer(reason), 0);
    } else if (action == 2) {
      TraceRequestFreeze(&gTraceBoard);
    } else {
      ++gTraceBoardStatus.commands_invalid;
    }
    atomic_thread_fence(memory_order_release);
    gTraceBoardCommand.acknowledged = request;
  }
  TraceSnapshotInput snapshot = {0};
  if (have_acquisition && now_ms - acquisition.now_ms <= 2U) {
    if (acquisition.gyro_valid && isfinite(acquisition.gyro_rad_s)) {
      snapshot.gyro_rad_s = acquisition.gyro_rad_s;
      snapshot.valid_fields |= UINT16_C(1) << 5;
    }
    if (acquisition.have_gyro || acquisition.have_optical) {
      const uint32_t source_age =
          acquisition.gyro_age_us > acquisition.optical_age_us
              ? acquisition.gyro_age_us
              : acquisition.optical_age_us;
      // Packet ages use the exact acquisition clock. Snapshot time is coarse;
      // include queue delay plus one tick uncertainty as a conservative bound.
      // Event arguments above deliberately retain exact publication ages.
      const uint32_t delay = (now_ms - acquisition.now_ms + 1U) * 1000U;
      snapshot.max_age_us =
          source_age > UINT32_MAX - delay ? UINT32_MAX : source_age + delay;
      snapshot.valid_fields |= UINT16_C(1) << 10;
    }
  }
  if (have_control && now_ms - control_ms <= 2U) {
    const uint32_t source_age = snapshot.max_age_us;
    const bool age_valid = (snapshot.valid_fields & (UINT16_C(1) << 10)) != 0;
    snapshot = control;
    if (age_valid) {
      snapshot.max_age_us = source_age;
      snapshot.valid_fields |= UINT16_C(1) << 10;
    }
    Quality(&control_quality, control_failed, now_ms,
            kTraceBoardSourceSyntheticControl);
    Quality(&control_saturation, control_saturated, now_ms,
            kTraceBoardSourceSyntheticSaturation);
  }
  (void)TraceSnapshotWrite(&gTraceBoard, now, &snapshot);
  (void)TraceWriterAcknowledge(&gTraceBoard, 1);
  if (!fast_running) {
    (void)TraceWriterAcknowledge(&gTraceBoard, 0);
  }
  TraceReport report;
  if (atomic_load_explicit(&acquisition_acknowledged, memory_order_acquire) &&
      TraceReadReport(&gTraceBoard, &report)) {
    // Sensor ACK proves head/drop are final. Pending packets cannot be turned
    // into events after Core's lane freeze; expose that missing coverage.
    const unsigned final_head =
        atomic_load_explicit(&written, memory_order_acquire);
    const unsigned final_dropped =
        atomic_load_explicit(&dropped, memory_order_acquire);
    const unsigned pending = final_head - tail;
    gTraceBoardStatus.acquisition_dropped =
        final_dropped > UINT_MAX - pending ? UINT_MAX : final_dropped + pending;
    gTraceBoardReport = report;
    gTraceBoardWireMetadata[5] = report.event_count[0];
    gTraceBoardWireMetadata[6] = report.event_count[1];
    gTraceBoardWireMetadata[7] = report.event_dropped[0];
    gTraceBoardWireMetadata[8] = report.event_dropped[1];
    gTraceBoardWireMetadata[9] = report.event_invalid[0];
    gTraceBoardWireMetadata[10] = report.event_invalid[1];
    gTraceBoardWireMetadata[11] = report.snapshot_count;
    gTraceBoardWireMetadata[12] = report.snapshot_overwritten;
    gTraceBoardWireMetadata[13] = report.snapshot_invalid;
    gTraceBoardWireMetadata[14] = report.snapshot_skipped;
    gTraceBoardWireMetadata[15] = report.origin_us;
    gTraceBoardWireMetadata[16] = report.identity.firmware_id;
    gTraceBoardWireMetadata[17] = report.identity.config_id;
    gTraceBoardWireMetadata[18] = report.identity.record_id;
    gTraceBoardWireMetadata[19] = report.identity.session_id;
    gTraceBoardWireMetadata[20] = report.triggered;
    gTraceBoardWireMetadata[21] = report.forced;
    const TraceEvent rows[] = {report.trigger, report.first_fault[0],
                               report.first_fault[1]};
    for (unsigned i = 0; i < 3U; ++i) {
      const unsigned at = 22U + i * 5U;
      gTraceBoardWireMetadata[at] = rows[i].time_us;
      gTraceBoardWireMetadata[at + 1U] = rows[i].code;
      gTraceBoardWireMetadata[at + 2U] = rows[i].source;
      gTraceBoardWireMetadata[at + 3U] = (uint32_t)rows[i].arg0;
      gTraceBoardWireMetadata[at + 4U] = (uint32_t)rows[i].arg1;
    }
    gTraceBoardWireMetadata[37] = gTraceBoardStatus.acquisition_dropped;
    gTraceBoardWireMetadata[38] = gTraceBoardStatus.acquisition_invalid;
    gTraceBoardWireMetadata[39] =
        have_control && (control.state_flags & kTraceBoardSynthetic) ? 1U : 0U;
    gTraceBoardWireMetadata[40] =
        (gTraceBoard.next_snapshot + kTraceSnapshotCapacity -
         report.snapshot_count) %
        kTraceSnapshotCapacity;
    gTraceBoardWireMetadata[41] = kTraceDictionaryVersion;
    gTraceBoardWireMetadata[42] = kTraceEventCapacity;
    gTraceBoardWireMetadata[43] = kTraceSnapshotCapacity;
    gTraceBoardWireMetadata[44] = gTraceBoardCommand.acknowledged;
    atomic_thread_fence(memory_order_release);
    gTraceBoardWireMetadata[4] = 1;
    gTraceBoardStatus.frozen = true;
  }
}
#endif  // HUIYA_TRACE_ENABLED
