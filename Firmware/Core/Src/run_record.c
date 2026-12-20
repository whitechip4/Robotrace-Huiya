#include "run_record.h"

#include <math.h>
#include <string.h>

#include "crc32.h"
#include "line_marker.h"
#include "route_exclusion_capture.h"

static uint32_t HashWord(uint32_t crc, uint32_t value) {
  uint8_t bytes[4];
  for (unsigned int i = 0; i < 4; ++i) {
    bytes[i] = (uint8_t)(value >> (8 * i));
  }
  return Crc32Update(crc, bytes, 4);
}
static uint32_t HashFloat(uint32_t crc, float value) {
  uint32_t bits;
  memcpy(&bits, &value, 4);
  return HashWord(crc, bits);
}

uint32_t RunRecordComputeFingerprint(const RunRecord* r) {
  const RouteRecord* d = &r->record;
  // RFP2: the 24-byte point with the line-point codes.
  uint32_t crc = Crc32Update(UINT32_MAX, (const uint8_t*)"RFP2", 4);
  crc = HashFloat(crc, d->config.interval_m);
  crc = HashFloat(crc, d->config.distance_tolerance_m);
  crc = HashWord(crc, (uint32_t)d->point_count);
  crc = HashWord(crc, (uint32_t)d->event_count);
  for (size_t i = 0; i < d->point_count; ++i) {
    const RoutePoint* p = &r->storage.points[i];
    crc = HashWord(crc, p->elapsed_us);
    crc = HashFloat(crc, p->distance_m);
    crc = HashFloat(crc, p->x_m);
    crc = HashFloat(crc, p->y_m);
    crc = HashFloat(crc, p->heading_rad);
    const uint8_t line[4] = {(uint8_t)(uint16_t)p->line_angle_code,
                             (uint8_t)((uint16_t)p->line_angle_code >> 8),
                             p->line_inset_code, p->flags};
    crc = Crc32Update(crc, line, sizeof(line));
  }
  for (size_t i = 0; i < d->event_count; ++i) {
    const RouteEvent* e = &r->storage.events[i];
    crc = HashWord(crc, (uint32_t)e->kind);
    crc = HashWord(crc, e->id);
    crc = HashFloat(crc, e->position_m);
    crc = HashFloat(crc, e->snapshot_distance_m);
    crc = HashWord(crc, e->detected_elapsed_us);
    crc = HashWord(crc, e->confirmed_elapsed_us);
    crc = HashWord(crc, e->snapshot_elapsed_us);
    crc = HashWord(crc, e->row_index);
  }
  return crc ^ UINT32_MAX;
}

bool RunRecordLineConfigure(RunRecord* r, const LineProcessConfig* process) {
  if (r == NULL) {
    return false;
  }
  LineMarker checked_marker;
  if (!LineMarkerInit(&checked_marker, process)) {
    r->config_identity = (RunRecordLineIdentity){0};
    r->process = NULL;
    return false;
  }
  uint32_t geometry = Crc32Update(UINT32_MAX, (const uint8_t*)"GEO1", 4);
  uint32_t calibration = Crc32Update(UINT32_MAX, (const uint8_t*)"CAL1", 4);
  for (unsigned int i = 0; i < 16; ++i) {
    geometry = HashFloat(geometry, process->channel[i].x_m);
    geometry = HashFloat(geometry, process->channel[i].y_m);
    calibration = HashFloat(calibration, process->channel[i].black_delta);
    calibration = HashFloat(calibration, process->channel[i].white_delta);
  }
  calibration = HashFloat(calibration, process->threshold);
  calibration = HashFloat(calibration, process->min_peak);
  calibration = HashFloat(calibration, process->min_weight);
  calibration = HashFloat(calibration, process->max_width_m);
  calibration = HashWord(calibration, process->saturation_count);
  calibration = HashWord(calibration, process->max_age_us);
  r->config_identity =
      (RunRecordLineIdentity){.geometry_id = geometry ^ UINT32_MAX,
                              .calibration_id = calibration ^ UINT32_MAX,
                              .black_line = process->black_line,
                              .polarity_known = true,
                              .known = true};
  r->process = process;
  return true;
}

void RunRecordSetLoadedIdentity(RunRecord* r,
                                const RunRecordLineIdentity* identity) {
  if (r == NULL) {
    return;
  }
  r->record_identity = identity != NULL && identity->known
                           ? *identity
                           : (RunRecordLineIdentity){0};
}

bool RunRecordInit(RunRecord* r, const RunRecordStorage* storage,
                   uint32_t interval_mm, uint32_t poll_ms) {
  if (r == NULL || storage == NULL) {
    return false;
  }
  r->storage = *storage;
  const bool exclusions = RouteExclusionInit(&r->exclusions, storage->intervals,
                                             storage->interval_capacity);
  r->gaps = (RouteExclusionGaps){0};
  r->exclusions_present = true;
  r->fingerprint = 0;
  r->record_identity = (RunRecordLineIdentity){0};
  const RouteRecordConfig recorder = {.interval_m = (float)interval_mm / 1000,
                                      .distance_tolerance_m = .00005f,
                                      .max_pose_age_us = 2000,
                                      .max_line_age_us = 3000};
  const bool record = RouteRecordInit(&r->record, &recorder, storage->points,
                                      storage->point_capacity, storage->events,
                                      storage->event_capacity);
  r->event_id = 0;
  r->pending_event = (RouteEventInput){0};
  r->last_poll_us = 0;
  r->poll_period_us = (uint64_t)poll_ms * 1000;
  r->polled = false;
  r->run = r->next_sequence = r->consumed = r->ignored = 0;
  r->accepting = r->lost = false;
  if (r->process != NULL) {
    // A refused line process leaves the configured identity unknown; the
    // record itself is unaffected.
    (void)RunRecordLineConfigure(r, r->process);
  }
  return record && exclusions;
}

void RunRecordBeginRun(RunRecord* r, uint32_t run) {
  if (r == NULL) {
    return;
  }
  r->run = run;
  r->next_sequence = 0;
  r->consumed = 0;
  r->accepting = true;
  r->lost = false;
  // The run's line calibration is fixed from the start request.
  r->record_identity = r->config_identity;
}

// The record, its events and its exclusions are no longer complete evidence
// of the run: never usable by a second run.
static void Lose(RunRecord* r) {
  if (!r->lost) {
    r->lost = true;
    RunRecordAbort(r);
  }
}

// The classifier view RouteExclusionCapture reads, rebuilt from the copy.
static Marker Classifier(const RunRecordClassifier* c) {
  Marker m = {.config = c->config,
              .previous = c->previous,
              .pre_corner_quiet_m = c->pre_corner_quiet_m,
              .first_m = c->first_m,
              .last_active_m = c->last_active_m,
              .active_mask = c->active_mask,
              .seen_mask = c->seen_mask,
              .initialized = c->initialized,
              .fault = c->fault,
              .have_frame = c->have_frame,
              .pending = c->pending,
              .blocked = c->blocked,
              .saw_wide = c->saw_wide};
  return m;
}

static void RecordStep(RunRecord* r, const RunRecordMessage* in) {
  const uint64_t now_us = in->now_us;
  const MarkerEvent* marker = &in->event;
  const bool fresh_event =
      marker->kind != kMarkerNone && marker->id != r->event_id;
  const uint32_t pose_skips = r->record.pose_skips;
  // In the host, a new accepted marker also schedules a background snapshot.
  // Delayed ordinary polls still store one latest sample, never catch-up rows.
  if (!r->polled || now_us - r->last_poll_us >= r->poll_period_us ||
      fresh_event || r->pending_event.id != 0U || !in->frame.pose.valid) {
    (void)RouteRecordStep(&r->record, &in->frame, now_us);
    r->last_poll_us = now_us;
    r->polled = true;
  }
  const bool skipped = pose_skips != r->record.pose_skips;
  if (!skipped && r->pending_event.id != 0U) {
    (void)RouteRecordAddEvent(&r->record, &r->pending_event, now_us);
    r->pending_event.id = 0U;
  }
  const RunRecordClassifier* c = &in->classifier;
  const bool acquisition_valid =
      in->motion_valid && in->markers_valid && in->dedicated_valid &&
      c->previous.captured_us <= now_us &&
      now_us - c->previous.captured_us <= c->config.max_gap_us &&
      in->line_raw_status != kLineStale && in->line_status != kTrackBadFrame &&
      in->line_captured_us <= now_us &&
      now_us - in->line_captured_us <= r->record.config.max_line_age_us;
  const Marker classifier = Classifier(c);
  (void)RouteExclusionCapture(&r->exclusions, &r->gaps, &r->record, &classifier,
                              marker, in->last_sides, fresh_event,
                              acquisition_valid, in->dedicated_valid);
  if (!fresh_event) {
    return;
  }
  r->event_id = marker->id;
  RouteEventInput event = {.id = marker->id,
                           .position_m = marker->position_m,
                           .detected_us = marker->detected_us,
                           .confirmed_us = marker->confirmed_us};
  if (marker->kind == kMarkerGate && in->gates == 1 &&
      in->gate_phase == kGateRunning) {
    event.kind = kRouteStart;
  } else if (marker->kind == kMarkerGate && in->gates == 2 &&
             in->gate_phase == kGateClearing) {
    event.kind = kRouteFinish;
  } else if (r->record.phase == kRouteRunning &&
             marker->kind == kMarkerPassedGate) {
    event.kind = kRoutePassedGate;
  } else if (r->record.phase == kRouteRunning &&
             marker->kind == kMarkerCorner) {
    event.kind = kRouteCorner;
  } else if (r->record.phase == kRouteRunning && marker->kind == kMarkerCross) {
    event.kind = marker->cross_anchor ? kRouteCrossAnchor : kRouteCross;
  } else {
    return;
  }
  // Keep the event's original times. A skipped pose cannot serve as its
  // snapshot; retry with the next real pose before processing a newer event.
  if (skipped && r->pending_event.id == 0U &&
      (!r->record.have_frame ||
       event.confirmed_us > r->record.latest.pose.captured_us)) {
    r->pending_event = event;
  } else {
    (void)RouteRecordAddEvent(&r->record, &event, now_us);
  }
}

bool RunRecordConsume(RunRecord* r, const RunRecordMessage* m) {
  if (r == NULL || m == NULL) {
    return false;
  }
  if (!r->accepting || m->run != r->run) {
    ++r->ignored;  // Not this run's message (a stale tail, or no run begun).
    return false;
  }
  if (m->sequence != r->next_sequence) {
    Lose(r);  // A message between them never arrived.
  }
  r->next_sequence = m->sequence + 1U;
  if (r->lost) {
    return false;
  }
  ++r->consumed;
  RecordStep(r, m);
  return true;
}

size_t RunRecordDrain(RunRecord* r, RunRecordQueue* q) {
  if (r == NULL || q == NULL) {
    return 0;
  }
  size_t taken = 0;
  RunRecordMessage message;
  while (RunRecordQueuePop(q, &message)) {
    (void)RunRecordConsume(r, &message);
    ++taken;
  }
  if (q->dropped != 0 && r->accepting) {
    Lose(r);  // Covers a dropped tail that no later sequence would reveal.
  }
  return taken;
}

bool RunRecordQueueInit(RunRecordQueue* q, RunRecordMessage* slots,
                        size_t capacity) {
  if (q == NULL) {
    return false;
  }
  *q = (RunRecordQueue){.slots = slots, .capacity = capacity};
  return slots != NULL && capacity > 0 && capacity <= UINT32_MAX / 2;
}

bool RunRecordQueuePush(RunRecordQueue* q, const RunRecordMessage* m) {
  if (q == NULL) {
    return false;
  }
  if (m == NULL || q->slots == NULL || q->capacity == 0) {
    q->discarded = true;  // A produced message that never entered the ring.
    return false;
  }
  const uint32_t read = *(const volatile uint32_t*)&q->read;
  if ((size_t)(q->written - read) >= q->capacity) {
    ++q->dropped;
    return false;
  }
  RUN_RECORD_PUBLISH_BARRIER();  // The consumer is done with the slot.
  q->slots[q->written % q->capacity] = *m;
  RUN_RECORD_PUBLISH_BARRIER();  // The copy is visible before the count.
  *(volatile uint32_t*)&q->written = q->written + 1U;
  return true;
}

bool RunRecordQueuePop(RunRecordQueue* q, RunRecordMessage* m) {
  if (q == NULL || m == NULL || q->slots == NULL) {
    return false;
  }
  const uint32_t written = *(const volatile uint32_t*)&q->written;
  if (written == q->read) {
    return false;
  }
  RUN_RECORD_PUBLISH_BARRIER();  // The slot is read after its count.
  *m = q->slots[q->read % q->capacity];
  RUN_RECORD_PUBLISH_BARRIER();  // Read whole before it is handed back.
  *(volatile uint32_t*)&q->read = q->read + 1U;
  return true;
}

void RunRecordQueueDiscard(RunRecordQueue* q) {
  if (q != NULL) {
    q->discarded = true;
  }
}

bool RunRecordQueueEnd(RunRecordQueue* q, const RunRecordEnd* end) {
  if (q == NULL || end == NULL) {
    return false;
  }
  q->end = *end;
  q->end.lost = end->lost || q->dropped != 0 || q->discarded;
  RUN_RECORD_PUBLISH_BARRIER();  // The end is visible before `ended`.
  *(volatile bool*)&q->ended = true;
  return true;
}

// The producer's end matches what this run consumed: nothing was lost on
// either side and nothing is still waiting.
static bool EndConfirmed(const RunRecord* r, const RunRecordQueue* q) {
  if (q == NULL || !*(const volatile bool*)&q->ended) {
    return false;
  }
  RUN_RECORD_PUBLISH_BARRIER();  // The end is read after `ended`.
  return r->accepting && !r->lost && q->end.run == r->run && !q->end.lost &&
         q->read == *(const volatile uint32_t*)&q->written &&
         r->consumed == q->end.produced && r->next_sequence == q->end.produced;
}

bool RunRecordFinish(RunRecord* r, RunRecordQueue* q, bool run_done,
                     bool drive_disabled) {
  if (r == NULL || !drive_disabled) {
    return false;  // The fingerprint loops over every point: stopped only.
  }
  if (!r->accepting) {
    // No run in progress (never begun, or finished already): nothing new
    // to finalise, and a record completed before stays as it is.
    return r->record.complete;
  }
  (void)RunRecordDrain(r, q);  // Losses found here are latched in r->lost.
  const bool confirmed = EndConfirmed(r, q);
  r->accepting = false;  // Nothing after the end belongs to this record.
  if (!confirmed) {
    Lose(r);  // An unconfirmed end: the tail may be missing.
    return false;
  }
  if (!run_done) {
    RunRecordAbort(r);
    return false;
  }
  if (RouteRecordFinalize(&r->record, run_done, drive_disabled) &&
      r->exclusions_present && !r->exclusions.sealed) {
    // A refusal invalidates the exclusions itself; a second run then keeps
    // its marker corrections off (RouteMatchUseExclusions refuses them).
    (void)RouteExclusionFinalize(&r->exclusions, true);
  }
  if (r->record.complete && r->fingerprint == 0) {
    r->fingerprint = RunRecordComputeFingerprint(r);
  }
  return r->record.complete;
}

void RunRecordAbort(RunRecord* r) {
  RouteRecordAbort(&r->record);
  RouteExclusionInvalidate(&r->exclusions);
  if (!r->exclusions.sealed) {
    // Closes the invalidated capture; its result changes nothing further.
    (void)RouteExclusionFinalize(&r->exclusions, false);
  }
}
