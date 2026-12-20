#ifndef HUIYA_CORE_INC_TRACE_H_
#define HUIYA_CORE_INC_TRACE_H_

#include <stdbool.h>
#include <stdint.h>

#ifndef HUIYA_TRACE_ENABLED
#define HUIYA_TRACE_ENABLED 0
#endif

enum {
  kTraceLaneCount = 2,
  kTraceEventCapacity = 128,
  kTraceSnapshotCapacity = 128,
  kTraceSnapshotPeriodUs = 20000,
  kTracePostTriggerUs = 200000,
  kTraceValidFields = 0x7ff,
  kTraceStateFlags = 0x3ff
};

// These fixed-width records describe values, not native-endian wire packets.
// The exporter must encode fields explicitly. Time is relative to origin_us.
typedef struct {
  uint32_t time_us;
  uint16_t code, source;
  int32_t arg0, arg1;
} TraceEvent;

typedef struct {
  uint32_t time_us;
  int32_t progress_mm;
  int16_t speed_ref_mm_s, encoder_mm_s, estimated_mm_s;
  int16_t yaw_ref_mrad_s, gyro_mrad_s;
  int16_t line_predicted_0p1mm, line_observed_0p1mm;
  int16_t left_iq_mA, right_iq_mA;
  uint16_t max_age_us;
  // Fields0..10 invalid;11..21 clipped;22..31 caller state flags.
  uint32_t flags;
} TraceSnapshot;

typedef struct {
  TraceEvent events[kTraceLaneCount][kTraceEventCapacity];
  TraceSnapshot snapshots[kTraceSnapshotCapacity];
} TraceStorage;

typedef struct {
  float progress_m, speed_ref_m_s, encoder_m_s, estimated_m_s;
  float yaw_ref_rad_s, gyro_rad_s;
  float line_predicted_m, line_observed_m, left_iq_A, right_iq_A;
  uint32_t max_age_us;
  uint16_t valid_fields, state_flags;
} TraceSnapshotInput;

typedef struct {
  uint32_t firmware_id, config_id, record_id, session_id;
} TraceIdentity;

typedef struct {
  TraceIdentity identity;
  uint32_t origin_us;
  uint32_t event_count[2], event_dropped[2], event_invalid[2];
  TraceEvent first_fault[2];  // code0 means absent; retained even if lane full.
  uint32_t snapshot_count, snapshot_overwritten, snapshot_invalid;
  uint32_t snapshot_skipped;
  TraceEvent trigger;
  bool triggered, forced;
} TraceReport;

_Static_assert(sizeof(TraceEvent) == 16, "trace event layout");
_Static_assert(sizeof(TraceSnapshot) == 32, "trace snapshot layout");
_Static_assert(sizeof(TraceStorage) == 8192, "trace storage budget");

#if HUIYA_TRACE_ENABLED
#include <stdatomic.h>

// One coordinator owns snapshots, trigger and freeze requests. Exactly one
// producer owns each event lane. No API waits, masks interrupts or allocates.
// Init/reset requires ALL owners and readers externally quiescent. A session
// must be shorter than2^31 us; unsigned clock wrap within it is supported.
typedef struct {
  TraceStorage* storage;
  TraceReport report;
  _Atomic(unsigned int) freeze_requested, acknowledged[2];
  uint32_t last_snapshot_us, latest_call_us;
  uint16_t next_snapshot;
  bool lane_sealed[2], have_snapshot, have_call, initialized;
} Trace;

bool TraceInit(Trace* trace, TraceStorage* storage, uint32_t origin_us,
               const TraceIdentity* identity);
// Acquisition timestamps may arrive out of order. Rows retain append order
// and source timestamps; a frozen reader can merge the two lanes by timestamp.
bool TraceEventWrite(Trace* trace, unsigned int lane, uint32_t now_us,
                     uint16_t code, uint16_t source, int32_t arg0, int32_t arg1,
                     bool first_cause);
// Coordinator time must not regress. At most one snapshot per20ms; no backfill.
bool TraceSnapshotWrite(Trace* trace, uint32_t now_us,
                        const TraceSnapshotInput* input);
bool TraceTrigger(Trace* trace, uint32_t now_us, uint16_t code, uint16_t source,
                  int32_t arg0, int32_t arg1);
void TraceRequestFreeze(Trace* trace);
// Call ONLY in this lane's producer context, after its in-flight write returns.
// A coordinator may call on its behalf ONLY after external proof of quiescence.
// Returns false until freeze requested. Never sets another lane's ACK.
bool TraceWriterAcknowledge(Trace* trace, unsigned int lane);
// Read/copy succeeds only after coordinator seal AND both producer ACKs.
// Frozen APIs never modify storage/metadata. No live or unacknowledged reads.
bool TraceReadReport(const Trace* trace, TraceReport* report);
bool TraceReadEvent(const Trace* trace, unsigned int lane, uint32_t index,
                    TraceEvent* event);
bool TraceReadSnapshot(const Trace* trace, uint32_t index,
                       TraceSnapshot* snapshot);  // oldest first

#define TRACE_DECLARE(name)           \
  static TraceStorage name##_storage; \
  static Trace name
#define TRACE_INIT(name, ...) \
  ((void)TraceInit(&(name), &(name##_storage), __VA_ARGS__))
#define TRACE_EVENT(name, ...) ((void)TraceEventWrite(&(name), __VA_ARGS__))
#define TRACE_SNAPSHOT(name, ...) \
  ((void)TraceSnapshotWrite(&(name), __VA_ARGS__))
#define TRACE_TRIGGER(name, ...) ((void)TraceTrigger(&(name), __VA_ARGS__))
#define TRACE_FREEZE(name) TraceRequestFreeze(&(name))
#define TRACE_POLL(name, ...) \
  ((void)TraceWriterAcknowledge(&(name), __VA_ARGS__))
#else
#define TRACE_DECLARE(...)
#define TRACE_INIT(...) ((void)0)
#define TRACE_EVENT(...) ((void)0)
#define TRACE_SNAPSHOT(...) ((void)0)
#define TRACE_TRIGGER(...) ((void)0)
#define TRACE_FREEZE(...) ((void)0)
#define TRACE_POLL(...) ((void)0)
#endif

#endif  // HUIYA_CORE_INC_TRACE_H_
