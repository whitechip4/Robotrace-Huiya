// Primary run record: the background side of step 9.
// RunStep publishes one message per enabled primary period (the record
// Odometry pose, line quality flags and the marker state), by value; this
// owner consumes the messages in order: it polls the pose into the record,
// adds accepted events and captures the marker exclusion intervals. Moved from
// the Simulator's record_sim.c (M0) with its behaviour; the Simulator still
// consumes each message in the same period, right after RunStep.
//
// Hand-over: RunRecordQueue is a single-producer, single-consumer
// ring of whole messages with sequence numbers. A message never points into
// RunStep, so the consumer may run periods later while the control task keeps
// stepping. A lost message (ring overflow, a sequence gap) invalidates the
// record for second-run use: the record is aborted and its exclusions
// dropped. A lost tail, which no later sequence number reveals,
// is caught at the end: RunRecordFinish completes the record only against
// the producer's end (run, produced count, loss latch). The caller owns
// every array (RunRecordStorage and the
// ring slots); this module keeps descriptors and a small amount of state.
// Portable C, no allocation. The ring orders its own publication with
// RUN_RECORD_PUBLISH_BARRIER; the outside state of the
// record (generation, owner, return) is run_record_state.h.
#ifndef HUIYA_CORE_INC_RUN_RECORD_H_
#define HUIYA_CORE_INC_RUN_RECORD_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "line_process.h"
#include "line_track.h"
#include "marker.h"
#include "route_exclusion.h"
#include "route_record.h"
#include "run_gate.h"

typedef struct {
  RoutePoint* points;
  size_t point_capacity;
  RouteEvent* events;
  size_t event_capacity;
  RouteExclusionInterval* intervals;
  size_t interval_capacity;
} RunRecordStorage;

// The classifier state RouteExclusionCapture reads, copied at the period.
typedef struct {
  MarkerConfig config;
  MarkerFrame previous;
  float pre_corner_quiet_m, first_m, last_active_m;
  uint8_t active_mask, seen_mask;
  bool initialized, fault, have_frame, pending, blocked;
  bool pre_straight, lost_line, saw_wide;
} RunRecordClassifier;

// One enabled primary period, by value: no member points anywhere. `run`
// counts RunStep starts and `sequence` the messages of that run from 0.
typedef struct {
  uint32_t run, sequence;
  uint64_t now_us;
  RouteFrame frame;  // Record Odometry pose, line position, line_flags.
  bool motion_valid;
  bool dedicated_valid;  // The dedicated marker sensors are all usable.
  // Dedicated markers after this period's RunMarkersStep.
  MarkerEvent event;  // The latest event; its id is the event serial number.
  RunGatePhase gate_phase;
  uint32_t gates;
  bool crossing_active;
  bool markers_valid;
  uint8_t last_sides;
  RunRecordClassifier classifier;
  // Line tracking of this period.
  LineStatus line_raw_status;
  LineTrackStatus line_status;
  uint64_t line_captured_us;
} RunRecordMessage;

// The line calibration a record was made with:
// the CRCs of the sensor geometry (GEO1) and of the normalisation (CAL1),
// and the polarity. known false: not known (a record loaded without it);
// polarity_known false: the IDs are known but not the polarity (an old CSV
// whose shape-table section carried only the IDs).
typedef struct {
  uint32_t geometry_id, calibration_id;
  bool black_line, polarity_known;
  bool known;
} RunRecordLineIdentity;

// The producer's end of one record run (RunStepRecordEnd), published once
// the drive is off and after the run's last push.
typedef struct {
  uint32_t run;       // The RunStep record run.
  uint32_t produced;  // Messages given a sequence number in that run.
  bool lost;          // A producer-side loss, latched (see RunRecordQueue).
  bool may_finalize;  // The board reached Off with a record-eligible stop.
} RunRecordEnd;

// the record ring of the board. The record task waits
// at most about 13 ms, 13 messages at one per 1 ms period; 32 slots keep
// 2.4 times that. The poll interval is 1 ms: the record decides by each
// message's own time, so a record task that drains every 10 ms records the
// same points as one that drains every 1 ms.
enum {
  kRunRecordQueueSlots = 32,
  kRunRecordPollMs = 1,
  kRunRecordWaitMessages = 13
};
_Static_assert(kRunRecordQueueSlots >= 2 * kRunRecordWaitMessages,
               "the record ring holds less than twice the record task's wait");
#if defined(__arm__)
// The message is 288 B on the MCU (run_step.h): 32 slots are 9,216 B.
_Static_assert(sizeof(RunRecordMessage) * kRunRecordQueueSlots <= 9216,
               "the record ring exceeds 9,216 bytes");
#endif

// The publication order of the ring (4.3): the producer copies the slot,
// then publishes `written`; the consumer reads `written`, then the slot,
// then publishes `read`; the end is copied before `ended`. A DMB on the MCU,
// nothing on the host (one thread).
#if defined(__arm__)
#define RUN_RECORD_PUBLISH_BARRIER() __asm volatile("dmb" ::: "memory")
#else
#define RUN_RECORD_PUBLISH_BARRIER() ((void)0)
#endif

// Caller storage: `capacity` slots. Push from the control task only, pop
// from the record task only. Initialised by the producer at every start.
// Every producer-side loss is latched and travels in the end: a ring full
// at a push (`dropped`), a NULL or uninitialised push, a message the
// producer did not push (RunRecordQueueDiscard), and RunStep's own latch (a
// period without a message buffer).
typedef struct {
  RunRecordMessage* slots;
  size_t capacity;
  uint32_t written, read;  // Free-running counts.
  uint32_t dropped;        // Pushes refused because the ring was full.
  bool discarded;          // A produced message was not pushed.
  RunRecordEnd end;        // Valid once `ended`.
  bool ended;  // Published after `end` (RunRecordQueueEnd's own barrier).
} RunRecordQueue;

typedef struct {
  RunRecordStorage storage;
  RouteRecord record;
  RouteExclusion exclusions;
  RouteExclusionGaps gaps;  // Display only: not saved, not in fingerprint.
  bool exclusions_present;  // False: a legacy import without the extension.
  const LineProcessConfig* process;
  // The line calibration configured now, and the one of this record: frozen
  // by RunRecordBeginRun, or set by a load (RunRecordSetLoadedIdentity).
  RunRecordLineIdentity config_identity, record_identity;
  uint32_t fingerprint;  // 0 until the record completes or is loaded.
  uint32_t event_id;
  RouteEventInput pending_event;  // A marker awaiting a usable pose snapshot.
  uint64_t last_poll_us, poll_period_us;
  bool polled;
  // Message hand-over of the current run (RunRecordBeginRun).
  uint32_t run, next_sequence;
  uint32_t consumed;  // Messages of the run taken, in order.
  bool accepting;     // From RunRecordBeginRun until RunRecordFinish.
  bool lost;          // A message was lost: the record is not usable.
  uint32_t ignored;   // Messages of another run, discarded.
} RunRecord;

// Clears the record and the exclusions; the record's line identity becomes
// unknown. A configured line process (RunRecordLineConfigure) stays and its
// identity is computed again. The record accepts no message until
// RunRecordBeginRun.
bool RunRecordInit(RunRecord* r, const RunRecordStorage* storage,
                   uint32_t interval_mm, uint32_t poll_ms);
// The run whose messages are recorded (RunStepRecordRun after a start).
// The record's line identity is frozen here: the configured one.
void RunRecordBeginRun(RunRecord* r, uint32_t run);
// The line calibration of the next runs, checked with the one rule of every
// run kind. IDs are CRCs of the actual geometry and
// normalisation. false: refused (the configured identity is unknown and no
// process is kept).
bool RunRecordLineConfigure(RunRecord* r, const LineProcessConfig* process);
// The identity a loaded record carries in its file (after RouteLoad
// succeeded); NULL or an unknown one leaves it unknown.
void RunRecordSetLoadedIdentity(RunRecord* r,
                                const RunRecordLineIdentity* identity);
// One message: the record and exclusions.
// false: not recorded (another run, a gap, or the record is already lost).
bool RunRecordConsume(RunRecord* r, const RunRecordMessage* message);
// Everything waiting in the ring, in order; a refused push also loses the
// record. Returns the number of messages taken.
size_t RunRecordDrain(RunRecord* r, RunRecordQueue* queue);
// The one finalize contract. Stopped only: does nothing while
// the drive is still enabled. Drains the ring, then completes the record
// only when the producer's end is published for this run, latches no loss,
// the ring is empty and every produced message was consumed. A lost end or
// an abnormal stop aborts this record. A normal completed course gets a
// fingerprint (every point). Either way the run
// accepts no further message. true: the record is complete.
bool RunRecordFinish(RunRecord* r, RunRecordQueue* queue, bool run_done,
                     bool drive_disabled);
void RunRecordAbort(RunRecord* r);
// Explicit little-endian CRC of the record configuration, points and events.
// Loops over every point: call when stopped, never per control period.
uint32_t RunRecordComputeFingerprint(const RunRecord* r);

bool RunRecordQueueInit(RunRecordQueue* queue, RunRecordMessage* slots,
                        size_t capacity);
// Control task. false: the ring is full (counted in `dropped`) or the push
// was invalid (latched in `discarded`); the message is lost either way.
bool RunRecordQueuePush(RunRecordQueue* queue, const RunRecordMessage* message);
// Control task: a produced message that will not be pushed.
void RunRecordQueueDiscard(RunRecordQueue* queue);
// Control task, once the drive is off and after the last push of the run:
// publishes the end with the queue's own losses folded into `lost`.
bool RunRecordQueueEnd(RunRecordQueue* queue, const RunRecordEnd* end);
// Record task. false: empty.
bool RunRecordQueuePop(RunRecordQueue* queue, RunRecordMessage* message);

#endif  // HUIYA_CORE_INC_RUN_RECORD_H_
