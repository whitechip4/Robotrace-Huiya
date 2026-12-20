#include "run_pose_log.h"

#include <math.h>
#include <string.h>

#include "imu_body_frame.h"

_Static_assert(sizeof(RunPoseLogSample) == RUN_POSE_LOG_SAMPLE_BYTES,
               "RunPoseLogSample is the sample's 12 words");

static int16_t Q16(float value, float scale) {
  const float scaled = value * scale;
  if (!isfinite(scaled)) {
    return INT16_MIN;
  }
  // Saturate one short of INT16_MIN, which stands for "not known".
  return (int16_t)lrintf(fmaxf(-32767.f, fminf(32767.f, scaled)));
}
static int32_t Q32(float value, float scale) {
  const float scaled = value * scale;
  if (!isfinite(scaled)) {
    return INT32_MIN;
  }
  return (int32_t)lrintf(fmaxf(-2.0e9f, fminf(2.0e9f, scaled)));
}

void RunPoseLogReset(RunPoseLog* log) {
  log->sample_next = log->sample_count = log->sample_dropped = 0;
  log->event_next = log->event_count = log->event_dropped = 0;
  log->trace_seen = 0;
  memset(log->reason_seen, 0, sizeof(log->reason_seen));
  log->last_slot = 0;
  log->started = false;
}

static RunPoseLogEvent* NextEvent(RunPoseLog* log) {
  RunPoseLogEvent* event = &log->events[log->event_next];
  log->event_next = (log->event_next + 1U) % kRunPoseLogEvents;
  if (log->event_count < kRunPoseLogEvents) {
    ++log->event_count;
  } else if (log->event_dropped != UINT32_MAX) {
    ++log->event_dropped;
  }
  return event;
}

#if HUIYA_POSE_TRACE
static void TraceEvent(RunPoseLog* log, const RunCrossPoseTrace* trace,
                       uint32_t elapsed_ms) {
  RunPoseLogEvent* e = NextEvent(log);
  const RouteMatchUsed* used = &trace->used;
  *e = (RunPoseLogEvent){.t_ms = elapsed_ms,
                         .kind = used->kind,
                         .result = trace->result == kRunCrossPoseTraceCorner
                                       ? (uint8_t)kRunPoseLogCornerKept
                                       : trace->result,
                         .event_index = used->event_index,
                         .have_path = used->have_path ? 1U : 0U,
                         .count = 1,
                         .detected_mm = Q32(used->detected_m, 1000.f),
                         .predicted_mm = Q32(used->predicted_m, 1000.f),
                         .target_offset_mm = Q16(used->target_offset_m, 1000.f),
                         .est_x_mm = Q16(trace->pose_x_m, 1000.f),
                         .est_y_mm = Q16(trace->pose_y_m, 1000.f),
                         .line_x_mm = Q16(trace->line_x_m, 1000.f),
                         .line_y_mm = Q16(trace->line_y_m, 1000.f),
                         .error_mm = Q16(trace->error_m, 1000.f),
                         .along_mm = Q16(trace->along_m, 1000.f),
                         .dx_mm = Q16(trace->dx_m, 1000.f),
                         .dy_mm = Q16(trace->dy_m, 1000.f)};
}
#endif

// One event per reason whose count rose in the period (count = the rise).
// The observation's kind and place go with the reason the period's Reject()
// set (m->reason) only: a range closing (ResolveWait: ExtraDetection, or an
// overtaken NoCandidate) counts without touching m->reason, and its
// detections are not the period's observation.
static void RejectEvent(RunPoseLog* log, const RunStep* s,
                        RouteMatchReason reason, uint32_t count,
                        uint32_t elapsed_ms) {
  const RouteMatch* m = &s->second_run.match;
  const SecondRunInput* in = &s->view.second_input;
  const bool seen = s->view.second_stepped && in->have_qualified_observation &&
                    m->reason == reason;
  const RouteMatchObservation* o = &in->qualified_observation;
  RunPoseLogEvent* e = NextEvent(log);
  *e = (RunPoseLogEvent){
      .t_ms = elapsed_ms,
      .kind = seen ? (uint8_t)o->kind : 0xFFU,
      .result = (uint8_t)(kRunPoseLogRejected | ((unsigned)reason & 0x7FU)),
      .event_index = 0xFFFFU,
      .have_path = seen && o->have_path ? 1U : 0U,
      .count = (uint8_t)(count < 255U ? count : 255U),
      .detected_mm = seen ? Q32(o->detected_m, 1000.f) : INT32_MIN,
      .predicted_mm = INT32_MIN,
      .target_offset_mm = INT16_MIN,
      .est_x_mm =
          seen && o->have_path ? Q16(o->projected_x_m, 1000.f) : INT16_MIN,
      .est_y_mm =
          seen && o->have_path ? Q16(o->projected_y_m, 1000.f) : INT16_MIN,
      .line_x_mm = INT16_MIN,
      .line_y_mm = INT16_MIN,
      .error_mm = INT16_MIN,
      .along_mm = INT16_MIN,
      .dx_mm = INT16_MIN,
      .dy_mm = INT16_MIN};
}

static void Sample(RunPoseLog* log, const RunStep* s, const RunStepInput* in,
                   uint32_t slot) {
  const RouteFollowInput* p = &s->route_pose;
  const RouteFollower* f = &s->route_follower;
  const bool pose =
      s->view.path_stepped && s->path_fail != kRouteFollowFailPose;
  float accel[3] = {in->accel_m_s2[0], in->accel_m_s2[1], in->accel_m_s2[2]};
  if (in->fusion_sensor_frame) {
    ImuSensorToBody(accel);
  }
  uint16_t flags = 0;
  flags |= pose ? kRunPoseLogFlagPose : 0U;
  flags |= s->path_output.valid ? kRunPoseLogFlagPath : 0U;
  flags |= in->accel_valid ? kRunPoseLogFlagAccel : 0U;
  flags |= s->path_output.pose_corrected ? kRunPoseLogFlagCorrected : 0U;
  flags |= s->path_output.line_matched ? kRunPoseLogFlagLine : 0U;
  RunPoseLogSample* out = &log->samples[log->sample_next];
  log->sample_next = (log->sample_next + 1U) % kRunPoseLogSamples;
  if (log->sample_count < kRunPoseLogSamples) {
    ++log->sample_count;
  } else if (log->sample_dropped != UINT32_MAX) {
    ++log->sample_dropped;
  }
  *out = (RunPoseLogSample){
      .slot = (uint16_t)slot,
      .x_mm = pose ? Q16(p->x_m + f->offset_x_m, 1000.f) : INT16_MIN,
      .y_mm = pose ? Q16(p->y_m + f->offset_y_m, 1000.f) : INT16_MIN,
      .heading_100urad =
          pose ? Q16(remainderf(p->heading_rad, 6.28318531f), 10000.f)
               : INT16_MIN,
      .optical_x_mm = Q16(f->offset_x_m - f->along_x_m, 1000.f),
      .optical_y_mm = Q16(f->offset_y_m - f->along_y_m, 1000.f),
      .marker_x_mm = Q16(f->along_x_m, 1000.f),
      .marker_y_mm = Q16(f->along_y_m, 1000.f),
      .pending_mm = Q16(f->along_pending_m, 1000.f),
      .accel_fwd_cm_s2 = in->accel_valid ? Q16(accel[0], 100.f) : INT16_MIN,
      .accel_lat_cm_s2 = in->accel_valid ? Q16(accel[1], 100.f) : INT16_MIN,
      .flags = flags};
}

void RunPoseLogStep(RunPoseLog* log, const RunStep* step,
                    const RunStepInput* input, uint32_t elapsed_ms) {
  if (log == NULL || step == NULL || input == NULL) {
    return;
  }
  const RunPoseTrack* track = step->config.pose_track;
  const uint32_t* by_reason = step->second_run.match.rejected_by_reason;
  const uint32_t slot = elapsed_ms / RUN_POSE_LOG_PERIOD_MS;
  if (!log->started) {
    // The step empties the track and the match at the start; what the run
    // log's first period holds is this run's.
    log->trace_seen = 0;
    memset(log->reason_seen, 0, sizeof(log->reason_seen));
  }
#if !HUIYA_POSE_TRACE
  (void)track;
#else
  if (track != NULL) {
    if (track->trace_total < log->trace_seen) {
      log->trace_seen = 0;  // A new start emptied the track.
    }
    uint32_t from = log->trace_seen;
    if (track->trace_total - from > kRouteMatchUsedCapacity) {
      from = track->trace_total - kRouteMatchUsedCapacity;
    }
    for (uint32_t i = from; i != track->trace_total; ++i) {
      TraceEvent(log, &track->trace[i % kRouteMatchUsedCapacity], elapsed_ms);
    }
    log->trace_seen = track->trace_total;
  }
#endif
  for (unsigned r = 0; r < (unsigned)kRouteMatchReasonCount; ++r) {
    if (by_reason[r] < log->reason_seen[r]) {
      log->reason_seen[r] = 0;  // A new start emptied the match.
    }
    if (by_reason[r] != log->reason_seen[r]) {
      RejectEvent(log, step, (RouteMatchReason)r,
                  by_reason[r] - log->reason_seen[r], elapsed_ms);
      log->reason_seen[r] = by_reason[r];
    }
  }
  if (!log->started || slot != log->last_slot) {
    Sample(log, step, input, slot);
    log->last_slot = slot;
  }
  log->started = true;
}

static void Put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void Put32(uint8_t* p, uint32_t v) {
  Put16(p, (uint16_t)v);
  Put16(p + 2, (uint16_t)(v >> 16));
}

uint32_t RunPoseLogSize(const RunPoseLog* log) {
  return log == NULL ? 0U
                     : RUN_POSE_LOG_HEADER_BYTES +
                           RUN_POSE_LOG_SAMPLE_BYTES * log->sample_count +
                           RUN_POSE_LOG_EVENT_BYTES * log->event_count;
}

uint32_t RunPoseLogEncode(const RunPoseLog* log, uint8_t* out,
                          uint32_t capacity) {
  if (log == NULL || out == NULL) {
    return 0;
  }
  const uint32_t size = RunPoseLogSize(log);
  if (capacity < size) {
    return 0;
  }
  Put32(out, RUN_POSE_LOG_MAGIC);
  Put16(out + 4, RUN_POSE_LOG_VERSION);
  Put16(out + 6, RUN_POSE_LOG_HEADER_BYTES);
  out[8] = RUN_POSE_LOG_SAMPLE_BYTES;
  out[9] = RUN_POSE_LOG_EVENT_BYTES;
  out[10] = RUN_POSE_LOG_PERIOD_MS;
  out[11] = 0;
  Put16(out + 12, (uint16_t)log->sample_count);
  Put16(out + 14, (uint16_t)log->event_count);
  Put32(out + 16, log->sample_dropped);
  Put32(out + 20, log->event_dropped);
  uint8_t* p = out + RUN_POSE_LOG_HEADER_BYTES;
  const uint32_t first_sample =
      (log->sample_next + kRunPoseLogSamples - log->sample_count) %
      kRunPoseLogSamples;
  for (uint32_t i = 0; i < log->sample_count; ++i) {
    const RunPoseLogSample* s =
        &log->samples[(first_sample + i) % kRunPoseLogSamples];
    const uint16_t words[12] = {s->slot,
                                (uint16_t)s->x_mm,
                                (uint16_t)s->y_mm,
                                (uint16_t)s->heading_100urad,
                                (uint16_t)s->optical_x_mm,
                                (uint16_t)s->optical_y_mm,
                                (uint16_t)s->marker_x_mm,
                                (uint16_t)s->marker_y_mm,
                                (uint16_t)s->pending_mm,
                                (uint16_t)s->accel_fwd_cm_s2,
                                (uint16_t)s->accel_lat_cm_s2,
                                s->flags};
    for (unsigned w = 0; w < 12U; ++w) {
      Put16(p + 2U * w, words[w]);
    }
    p += RUN_POSE_LOG_SAMPLE_BYTES;
  }
  const uint32_t first_event =
      (log->event_next + kRunPoseLogEvents - log->event_count) %
      kRunPoseLogEvents;
  for (uint32_t i = 0; i < log->event_count; ++i) {
    const RunPoseLogEvent* e =
        &log->events[(first_event + i) % kRunPoseLogEvents];
    Put32(p, e->t_ms);
    p[4] = e->kind;
    p[5] = e->result;
    Put16(p + 6, e->event_index);
    p[8] = e->have_path;
    p[9] = e->count;
    Put16(p + 10, 0);
    Put32(p + 12, (uint32_t)e->detected_mm);
    Put32(p + 16, (uint32_t)e->predicted_mm);
    const int16_t halves[9] = {e->target_offset_mm, e->est_x_mm,  e->est_y_mm,
                               e->line_x_mm,        e->line_y_mm, e->error_mm,
                               e->along_mm,         e->dx_mm,     e->dy_mm};
    for (unsigned h = 0; h < 9U; ++h) {
      Put16(p + 20U + 2U * h, (uint16_t)halves[h]);
    }
    Put16(p + 38, 0);
    p += RUN_POSE_LOG_EVENT_BYTES;
  }
  return size;
}
