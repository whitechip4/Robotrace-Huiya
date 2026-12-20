#include "route_record.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "route_follow.h"
#include "route_guard.h"

static const uint32_t kKnownLineFlags = 255u;
// Load bounds; the same values RouteLoad has always used.
static const float kFrameTolerance = .0001f;
static const float kMaxCoordinateM = 100;
static const float kMaxDistanceM = 1000;
static const float kMaxHeadingRad = 10000;
static const float kMaxToleranceM = .001f;
// Window widths of the acceptance contract: any window centred on a point
// lies inside [d_i, d_i + 2 * search]; 1 mm covers the float rounding of
// center +- search (a few um at 60 m).
static const double kWindowMarginM = .001;

_Static_assert(sizeof(RoutePoint) == 24, "Route point RAM budget changed");
_Static_assert(sizeof(RouteEvent) == 32, "Route event RAM budget changed");

static bool Fail(RouteRecord* record, RouteRecordFault fault) {
  if (record != NULL && record->initialized) {
    if (record->fault == kRouteNoFault) {
      record->fault = fault;
    }
    record->phase = kRouteInvalid;
    record->complete = false;
  }
  return false;
}

static bool FinitePose(const OdometryOutput* pose) {
  return isfinite(pose->distance_m) && isfinite(pose->x_m) &&
         isfinite(pose->y_m) && isfinite(pose->heading_rad) &&
         isfinite(pose->gyro_rad_s);
}

static bool SamePose(const OdometryOutput* a, const OdometryOutput* b) {
  return a->distance_m == b->distance_m && a->x_m == b->x_m &&
         a->y_m == b->y_m && a->heading_rad == b->heading_rad &&
         a->gyro_rad_s == b->gyro_rad_s && a->generation == b->generation;
}

static bool IntervalValid(float interval_m) {
  return isfinite(interval_m) && interval_m >= kRouteRecordMinIntervalM &&
         interval_m <= kRouteRecordMaxIntervalM;
}

static void NormalizeLine(RouteRecord* record, RouteFrame* frame) {
  if (!isfinite(frame->line_x_m) || !isfinite(frame->line_y_m)) {
    frame->line_x_m = 0.0f;
    frame->line_y_m = 0.0f;
    frame->line_flags |= kRouteLineInvalid;
  }
  if (frame->line_us > frame->pose.captured_us) {
    frame->line_flags |= kRouteLineInvalid;
  } else if (frame->pose.captured_us - frame->line_us >
             record->config.max_line_age_us) {
    frame->line_flags |= kRouteLineStale;
  }
  if (record->have_frame && frame->line_us < record->latest.line_us) {
    frame->line_flags |= kRouteLineInvalid;
  }
  const uint32_t unusable = kRouteLineAmbiguous | kRouteLineRecovering |
                            kRouteLineHeld | kRouteLineMissing |
                            kRouteLineStale | kRouteLineInvalid;
  if ((frame->line_flags & unusable) != 0) {
    frame->line_flags &= ~kRouteLineMeasured;
  }
  if (frame->line_flags == 0) {
    frame->line_flags = kRouteLineMissing;
  }
}

static bool StoreLatest(RouteRecord* record) {
  if (record->point_count >= record->point_capacity) {
    return Fail(record, kRoutePointOverflow);
  }
  const RouteFrame* frame = &record->latest;
  // The same float expression as RouteLoad and the path builder, so a record
  // accepted here is never refused there for its gaps.
  if (record->point_count > 0 &&
      frame->pose.distance_m -
              record->points[record->point_count - 1].distance_m >
          kRouteRecordMaxGapM) {
    return Fail(record, kRoutePointGap);
  }
  uint32_t flags = frame->line_flags & ~kRouteLineRepeated;
  if (record->have_line_record &&
      frame->line_generation == record->last_line_generation) {
    flags |= kRouteLineRepeated;
  }
  int16_t angle = 0;
  uint8_t inset = 0;
  if ((flags & kRouteLineMeasured) != 0 &&
      !RouteLineEncode(frame->line_x_m, frame->line_y_m, &angle, &inset)) {
    // Out of the encodable range: never a valid observation.
    flags = (flags & ~kRouteLineMeasured) | kRouteLineInvalid;
    angle = 0;
    inset = 0;
  }
  record->points[record->point_count] = (RoutePoint){
      .elapsed_us = (uint32_t)(frame->pose.captured_us - record->origin_us),
      .distance_m = frame->pose.distance_m,
      .x_m = frame->pose.x_m,
      .y_m = frame->pose.y_m,
      .heading_rad = frame->pose.heading_rad,
      .line_angle_code = angle,
      .line_inset_code = inset,
      .flags = (uint8_t)flags};
  ++record->point_count;
  record->last_line_generation = frame->line_generation;
  record->have_line_record = true;
  return true;
}

bool RouteRecordInit(RouteRecord* record, const RouteRecordConfig* config,
                     RoutePoint* points, size_t point_capacity,
                     RouteEvent* events, size_t event_capacity) {
  if (record == NULL || config == NULL || points == NULL || events == NULL ||
      point_capacity == 0 || event_capacity == 0 ||
      point_capacity > HUIYA_ROUTE_POINTS ||
      event_capacity > HUIYA_ROUTE_EVENTS ||
      !IntervalValid(config->interval_m) ||
      !isfinite(config->distance_tolerance_m) ||
      config->distance_tolerance_m < 0.0f ||
      config->distance_tolerance_m > kMaxToleranceM ||
      config->distance_tolerance_m >= config->interval_m ||
      config->max_pose_age_us == 0 || config->max_line_age_us == 0) {
    return false;
  }
  *record = (RouteRecord){.config = *config,
                          .points = points,
                          .events = events,
                          .point_capacity = point_capacity,
                          .event_capacity = event_capacity,
                          .phase = kRouteArmed,
                          .initialized = true};
  return true;
}

bool RouteRecordStep(RouteRecord* record, const RouteFrame* frame,
                     uint64_t now_us) {
  if (record == NULL || !record->initialized || frame == NULL) {
    return Fail(record, kRouteInvalidInput);
  }
  if (record->fault != kRouteNoFault) {
    return false;
  }
  const bool frozen =
      record->phase == kRouteGoal || record->phase == kRouteComplete;
  if (record->have_call && now_us < record->last_call_us) {
    return Fail(record, kRouteTimingFault);
  }
  // The captured course no longer depends on the braking pose clock.
  if (frozen && frame->pose.fault == kOdometryTimingFault) {
    return true;
  }
  if (frame->pose.fault == kOdometryInvalidSample ||
      frame->pose.fault == kOdometryStaleSample) {
    if (!frozen) {
      ++record->pose_skips;
      record->last_call_us = now_us;
      record->have_call = true;
    }
    return true;
  }
  if (!frame->pose.valid || frame->pose.fault != kOdometryNoFault) {
    return Fail(record, kRouteOdometryFault);
  }
  if (!FinitePose(&frame->pose) ||
      (frame->line_flags & ~kKnownLineFlags) != 0) {
    return Fail(record, kRouteInvalidInput);
  }
  // Normal braking can move the axle slightly backwards after the goal. The
  // acquired course is frozen; explicit fault/Abort still invalidates it.
  if (frozen) {
    return true;
  }
  if (frame->pose.captured_us > now_us ||
      (record->have_frame &&
       (frame->pose.captured_us < record->latest.pose.captured_us ||
        frame->pose.captured_us - record->origin_us > UINT32_MAX))) {
    return Fail(record, kRouteTimingFault);
  }
  record->last_call_us = now_us;
  record->have_call = true;
  if (record->have_frame) {
    if (frame->pose.captured_us == record->latest.pose.captured_us &&
        !SamePose(&frame->pose, &record->latest.pose)) {
      return Fail(record, kRouteInvalidInput);
    }
    // a period behind the furthest point adds no point
    // and keeps the record; the points stay increasing.
    if ((double)record->furthest_m - (double)frame->pose.distance_m >
        (double)record->config.distance_tolerance_m) {
      ++record->pose_skips;
      return true;
    }
  }
  if (now_us - frame->pose.captured_us > record->config.max_pose_age_us) {
    ++record->pose_skips;
    return true;
  }
  if (!record->have_frame) {
    record->origin_us = frame->pose.captured_us;
    record->furthest_m = frame->pose.distance_m;
  }
  RouteFrame latest = *frame;
  NormalizeLine(record, &latest);
  record->latest = latest;
  record->have_frame = true;
  record->furthest_m = fmaxf(record->furthest_m, frame->pose.distance_m);
  if (record->point_count == 0 ||
      (double)frame->pose.distance_m -
              (double)record->points[record->point_count - 1].distance_m >=
          (double)record->config.interval_m) {
    return StoreLatest(record);
  }
  return true;
}

static uint32_t FindDetectionRow(const RouteRecord* record,
                                 uint32_t detected_elapsed_us) {
  // Binary search makes delayed marker linkage bounded by log2(capacity).
  size_t first = 0;
  size_t end = record->point_count;
  while (first + 1 < end) {
    const size_t middle = first + (end - first) / 2;
    if (record->points[middle].elapsed_us <= detected_elapsed_us) {
      first = middle;
    } else {
      end = middle;
    }
  }
  return (uint32_t)first;
}

bool RouteRecordAddEvent(RouteRecord* record, const RouteEventInput* event,
                         uint64_t now_us) {
  if (record == NULL || !record->initialized || event == NULL) {
    return Fail(record, kRouteInvalidInput);
  }
  if (record->fault != kRouteNoFault) {
    return false;
  }
  if (!record->have_frame || record->point_count == 0 ||
      record->phase == kRouteGoal || record->phase == kRouteComplete ||
      (unsigned)event->kind > (unsigned)kRoutePassedGate ||
      event->id <= record->last_event_id || !isfinite(event->position_m) ||
      event->detected_us < record->origin_us ||
      event->confirmed_us < event->detected_us ||
      event->confirmed_us > now_us || now_us < record->last_call_us ||
      event->confirmed_us > record->latest.pose.captured_us ||
      event->confirmed_us - record->origin_us > UINT32_MAX ||
      (record->event_count > 0 &&
       (event->confirmed_us - record->origin_us <
            record->events[record->event_count - 1].confirmed_elapsed_us ||
        event->detected_us - record->origin_us <
            record->events[record->event_count - 1].detected_elapsed_us)) ||
      (event->kind == kRouteStart && record->phase != kRouteArmed) ||
      (event->kind == kRouteFinish && (record->phase != kRouteRunning ||
                                       event->position_m <= record->start_m))) {
    return Fail(record, kRouteEventFault);
  }
  if (record->event_count >= record->event_capacity) {
    return Fail(record, kRouteEventOverflow);
  }
  if (event->kind == kRouteFinish &&
      record->points[record->point_count - 1].elapsed_us !=
          record->latest.pose.captured_us - record->origin_us &&
      !StoreLatest(record)) {
    return false;
  }
  const uint32_t detected_elapsed_us =
      (uint32_t)(event->detected_us - record->origin_us);
  record->events[record->event_count] = (RouteEvent){
      .kind = event->kind,
      .id = event->id,
      .position_m = event->position_m,
      .snapshot_distance_m = record->latest.pose.distance_m,
      .detected_elapsed_us = detected_elapsed_us,
      .confirmed_elapsed_us =
          (uint32_t)(event->confirmed_us - record->origin_us),
      .snapshot_elapsed_us =
          (uint32_t)(record->latest.pose.captured_us - record->origin_us),
      .row_index = FindDetectionRow(record, detected_elapsed_us)};
  ++record->event_count;
  record->last_event_id = event->id;
  record->last_call_us = now_us;
  if (event->kind == kRouteStart) {
    record->start_m = event->position_m;
    record->start_detected_us = event->detected_us;
    record->phase = kRouteRunning;
  } else if (event->kind == kRouteFinish) {
    record->goal_m = event->position_m;
    record->goal_detected_us = event->detected_us;
    record->phase = kRouteGoal;
  }
  return true;
}

bool RouteRecordFinalize(RouteRecord* record, bool run_done,
                         bool drive_disabled) {
  if (record == NULL || !record->initialized ||
      record->fault != kRouteNoFault || !run_done || !drive_disabled ||
      record->point_count < 2 ||
      record->points[record->point_count - 1].elapsed_us <=
          record->points[0].elapsed_us ||
      (record->phase != kRouteGoal && record->phase != kRouteComplete)) {
    return false;
  }
  RouteAcceptReason reason = kRouteAcceptOk;
  if (record->phase == kRouteGoal && !RouteRecordAcceptable(record, &reason)) {
    // Never publish a record a later stage (Flash, load, planning) refuses;
    // keep why for the result screen and the UART status.
    record->accept_reason = reason;
    return Fail(record, kRouteNotAccepted);
  }
  record->phase = kRouteComplete;
  record->complete = true;
  return true;
}

void RouteRecordAbort(RouteRecord* record) {
  (void)Fail(record, kRouteAborted);
}

static bool Bounded(float value, float bound) {
  return isfinite(value) && fabsf(value) <= bound;
}

static bool Refuse(RouteAcceptReason* reason, RouteAcceptReason value) {
  if (reason != NULL) {
    *reason = value;
  }
  return false;
}

// Line-point encoding contract on a stored point: no -32768 angle code, and
// zero codes when the point is not Measured.
static bool LineCodesValid(const RoutePoint* p) {
  return p->line_angle_code >= -kRouteLineAngleCodeMax &&
         ((p->flags & kRouteLineMeasured) != 0 ||
          (p->line_angle_code == 0 && p->line_inset_code == 0));
}

// Largest n_i + 1 over every point i, where n_i counts the points with
// distance in [d_i, d_i + width]: the segments route_follow.c's LocalWindow
// (window points + 1) and route_guard.c's window (Lower and one back) see
// around any centre. Points are strictly increasing; two indices, O(n).
static bool WindowsFit(const RoutePoint* points, size_t count, double width_m,
                       size_t max_segments) {
  size_t last = 0;
  for (size_t i = 0; i < count; ++i) {
    if (last < i) {
      last = i;
    }
    const double end = (double)points[i].distance_m + width_m;
    while (last + 1 < count && (double)points[last + 1].distance_m <= end) {
      ++last;
    }
    if (last - i + 2 > max_segments) {
      return false;
    }
  }
  return true;
}

bool RouteRecordAcceptable(const RouteRecord* r, RouteAcceptReason* reason) {
  if (r == NULL || r->points == NULL || r->events == NULL) {
    return Refuse(reason, kRouteAcceptInput);
  }
  const RouteRecordConfig* c = &r->config;
  if (!IntervalValid(c->interval_m) || !isfinite(c->distance_tolerance_m) ||
      c->distance_tolerance_m < 0 || c->distance_tolerance_m > kMaxToleranceM ||
      c->distance_tolerance_m >= c->interval_m || c->max_pose_age_us == 0 ||
      c->max_line_age_us == 0) {
    return Refuse(reason, kRouteAcceptConfig);
  }
  const RoutePoint* points = r->points;
  const size_t n = r->point_count;
  if (n < 3 || n > HUIYA_ROUTE_POINTS || n > r->point_capacity) {
    return Refuse(reason, kRouteAcceptPointCount);
  }
  for (size_t i = 0; i < n; ++i) {
    const RoutePoint* p = &points[i];
    if (!Bounded(p->distance_m, kMaxDistanceM) || p->distance_m < 0 ||
        !Bounded(p->x_m, kMaxCoordinateM) ||
        !Bounded(p->y_m, kMaxCoordinateM) ||
        !Bounded(p->heading_rad, kMaxHeadingRad) ||
        (i && (p->elapsed_us <= points[i - 1].elapsed_us ||
               p->distance_m <= points[i - 1].distance_m))) {
      return Refuse(reason, kRouteAcceptPoint);
    }
    if (i && p->distance_m - points[i - 1].distance_m > kRouteRecordMaxGapM) {
      return Refuse(reason, kRouteAcceptGap);
    }
    if (!LineCodesValid(p)) {
      return Refuse(reason, kRouteAcceptLine);
    }
  }
  if (points[0].elapsed_us != 0 || fabsf(points[0].x_m) > kFrameTolerance ||
      fabsf(points[0].y_m) > kFrameTolerance ||
      fabsf(points[0].distance_m) > kFrameTolerance ||
      fabsf(points[0].heading_rad) > kFrameTolerance) {
    return Refuse(reason, kRouteAcceptPoint);
  }
  const RouteEvent* events = r->events;
  const size_t m = r->event_count;
  if (m < 2 || m > HUIYA_ROUTE_EVENTS || m > r->event_capacity) {
    return Refuse(reason, kRouteAcceptEventCount);
  }
  const RoutePoint* last = &points[n - 1];
  for (size_t i = 0; i < m; ++i) {
    const RouteEvent* e = &events[i];
    if ((uint32_t)e->kind > (uint32_t)kRoutePassedGate || e->id == 0 ||
        e->row_index >= n || e->row_index > UINT16_MAX ||
        !Bounded(e->position_m, kMaxDistanceM) ||
        !Bounded(e->snapshot_distance_m, kMaxDistanceM) ||
        e->detected_elapsed_us > e->confirmed_elapsed_us ||
        e->confirmed_elapsed_us > e->snapshot_elapsed_us ||
        e->snapshot_elapsed_us > last->elapsed_us ||
        points[e->row_index].elapsed_us > e->detected_elapsed_us ||
        (e->row_index + 1 < n &&
         points[e->row_index + 1].elapsed_us <= e->detected_elapsed_us) ||
        e->snapshot_distance_m + c->distance_tolerance_m <
            points[e->row_index].distance_m ||
        e->snapshot_distance_m > last->distance_m + c->distance_tolerance_m ||
        (i && (e->id <= events[i - 1].id ||
               e->position_m < events[i - 1].position_m ||
               e->detected_elapsed_us < events[i - 1].detected_elapsed_us ||
               e->confirmed_elapsed_us < events[i - 1].confirmed_elapsed_us ||
               e->snapshot_elapsed_us < events[i - 1].snapshot_elapsed_us)) ||
        (i == 0 ? e->kind != kRouteStart : e->kind == kRouteStart) ||
        (i == m - 1 ? e->kind != kRouteFinish : e->kind == kRouteFinish)) {
      return Refuse(reason, kRouteAcceptEvent);
    }
  }
  const RouteEvent* goal = &events[m - 1];
  if (goal->position_m <= events[0].position_m ||
      goal->snapshot_elapsed_us != last->elapsed_us ||
      fabsf(goal->snapshot_distance_m - last->distance_m) > kFrameTolerance) {
    return Refuse(reason, kRouteAcceptEvent);
  }
  if (!WindowsFit(points, n, 2.0 * (double)kRouteFollowSearchM + kWindowMarginM,
                  kRouteFollowMaxSegments)) {
    return Refuse(reason, kRouteAcceptFollowWindow);
  }
  if (!WindowsFit(points, n, 2.0 * (double)kRouteGuardSearchM + kWindowMarginM,
                  kRouteGuardMaxSegments)) {
    return Refuse(reason, kRouteAcceptGuardWindow);
  }
  if (reason != NULL) {
    *reason = kRouteAcceptOk;
  }
  return true;
}

static uint32_t Percent(size_t used, size_t capacity) {
  return capacity == 0 ? 0 : (uint32_t)(used * 100 / capacity);
}

bool RouteRecordGetStatus(const RouteRecord* r, RouteRecordStatus* status) {
  if (status == NULL) {
    return false;
  }
  *status = (RouteRecordStatus){0};
  if (r == NULL || !r->initialized) {
    return false;
  }
  // Counts never exceed the capacities (StoreLatest and AddEvent refuse
  // first); 90 % is "above 7372 of 8192 points".
  *status = (RouteRecordStatus){
      .points = (uint32_t)r->point_count,
      .point_capacity = (uint32_t)r->point_capacity,
      .events = (uint32_t)r->event_count,
      .event_capacity = (uint32_t)r->event_capacity,
      .point_percent = Percent(r->point_count, r->point_capacity),
      .event_percent = Percent(r->event_count, r->event_capacity),
      .points_warning = r->point_count * 10 > r->point_capacity * 9,
      .events_warning = r->event_count * 10 > r->event_capacity * 9,
      .points_full = r->fault == kRoutePointOverflow,
      .events_full = r->fault == kRouteEventOverflow,
      .accept_reason = r->accept_reason};
  return true;
}

const char* RouteAcceptReasonName(RouteAcceptReason reason) {
  switch (reason) {
    case kRouteAcceptOk:
      return "OK";
    case kRouteAcceptInput:
      return "INPUT";
    case kRouteAcceptConfig:
      return "CONFIG";
    case kRouteAcceptPointCount:
      return "POINTS";
    case kRouteAcceptPoint:
      return "POINT";
    case kRouteAcceptGap:
      return "GAP";
    case kRouteAcceptLine:
      return "LINE";
    case kRouteAcceptEventCount:
      return "EVENTS";
    case kRouteAcceptEvent:
      return "EVENT";
    case kRouteAcceptFollowWindow:
      return "FOLLOW";
    case kRouteAcceptGuardWindow:
      return "GUARD";
  }
  return "UNKNOWN";
}

size_t RouteRecordStatusText(const RouteRecordStatus* s, char* text,
                             size_t size) {
  if (s == NULL || text == NULL || size == 0) {
    return 0;
  }
  const char* state = s->points_full || s->events_full         ? "FULL"
                      : s->points_warning || s->events_warning ? "WARN"
                                                               : "OK";
  const bool refused = s->accept_reason != kRouteAcceptOk;
  const int length = snprintf(
      text, size, "REC P %lu/%lu %lu%% E %lu/%lu %lu%% %s%s%s",
      (unsigned long)s->points, (unsigned long)s->point_capacity,
      (unsigned long)s->point_percent, (unsigned long)s->events,
      (unsigned long)s->event_capacity, (unsigned long)s->event_percent, state,
      refused ? " REFUSED " : "",
      refused ? RouteAcceptReasonName(s->accept_reason) : "");
  if (length < 0 || (size_t)length >= size) {
    text[0] = '\0';
    return 0;
  }
  return (size_t)length;
}
