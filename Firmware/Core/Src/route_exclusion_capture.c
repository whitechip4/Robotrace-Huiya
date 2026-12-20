#include "route_exclusion_capture.h"

#include <math.h>

static uint32_t DetectionRow(const RouteRecord* record, uint64_t detected_us) {
  if (detected_us <= record->origin_us) {
    return 0;
  }
  const uint64_t elapsed = detected_us - record->origin_us;
  size_t left = 0, right = record->point_count;
  while (left < right) {
    const size_t middle = left + (right - left) / 2;
    if ((uint64_t)record->points[middle].elapsed_us <= elapsed) {
      left = middle + 1;
    } else {
      right = middle;
    }
  }
  return (uint32_t)(left > 0 ? left - 1 : 0);
}
// the closed candidate's reason as interval bits (display only).
static uint16_t EventReasons(const MarkerEvent* event) {
  if (event->kind == kMarkerCross) {
    return kRouteExclusionCross;
  }
  switch ((MarkerReason)event->reason) {
    case kMarkerReasonBeforeStart:
    case kMarkerReasonCrossBeforeStart:
      return kRouteExclusionBeforeStart;
    case kMarkerReasonTooLong:
      return kRouteExclusionTooLong;
    case kMarkerReasonShort:
      return kRouteExclusionShort;
    case kMarkerReasonOnePoint:
    case kMarkerReasonSwung:
      return kRouteExclusionRightReacted;
    default:
      return 0;  // Dense has its own bit; None adds nothing.
  }
}
static uint32_t LastRow(const RouteRecord* record) {
  return (uint32_t)(record->point_count > 0 ? record->point_count - 1 : 0);
}
static bool AddNormalized(RouteExclusion* exclusions,
                          const RouteExclusionInterval* interval) {
  if (!RouteExclusionAdd(exclusions, interval)) {
    return false;
  }
  // A delayed rejection can extend the last raw-reaction interval backwards
  // into its predecessor. Keep partial diagnostic records normalized too.
  while (exclusions->count > 1) {
    const RouteExclusionInterval last =
        exclusions->intervals[exclusions->count - 1];
    const RouteExclusionInterval* before =
        &exclusions->intervals[exclusions->count - 2];
    if (last.begin_m > before->end_m || last.end_m < before->begin_m) {
      break;
    }
    --exclusions->count;
    if (!RouteExclusionAdd(exclusions, &last)) {
      return false;
    }
  }
  return true;
}
// counts the periods without a valid acquisition and the distance
// between the classifier frames around them, and excludes that stretch if a
// whole reaction fits in it.
static bool CaptureGap(RouteExclusion* exclusions, RouteExclusionGaps* gaps,
                       const RouteRecord* record, const Marker* marker,
                       bool observed, bool sides_measured) {
  if (!observed) {
    if (!gaps->open) {
      ++gaps->count;
      gaps->gap_m = 0;
    }
    gaps->missed = true;
  }
  gaps->open = !observed;
  if (!marker->have_frame || !marker->previous.valid) {
    return true;
  }
  const MarkerFrame* frame = &marker->previous;
  if (gaps->have_last && frame->captured_us == gaps->last_us) {
    return true;  // No new frame: the gap, if any, is still running.
  }
  if (!sides_measured) {
    return true;  // Its channels read zero: the classifier saw no side here.
  }
  const float begin = fminf(gaps->last_m, frame->distance_m);
  const float end = fmaxf(gaps->last_m, frame->distance_m);
  const uint64_t begin_us = gaps->last_us;
  const bool missed = gaps->have_last && gaps->missed;
  gaps->last_m = frame->distance_m;
  gaps->last_us = frame->captured_us;
  gaps->have_last = true;
  gaps->missed = false;
  if (!missed) {
    return true;
  }
  gaps->gap_m += end - begin;
  gaps->distance_m += end - begin;
  gaps->max_m = fmaxf(gaps->max_m, gaps->gap_m);
  if (end - begin <= marker->config.min_width_m) {
    return true;
  }
  const RouteExclusionInterval interval = {
      .begin_m = begin + marker->config.sensor_forward_m,
      .end_m = end + marker->config.sensor_forward_m,
      .first_row = DetectionRow(record, begin_us),
      .last_row = LastRow(record),
      .reasons = kRouteExclusionAcquisitionGap,
      .sources = kRouteExclusionDedicated,
      .quality = kRouteExclusionUncertain};
  return AddNormalized(exclusions, &interval);
}
static bool AddIgnored(RouteExclusion* exclusions, const RouteRecord* record,
                       float first_m, float last_m, uint64_t detected_us,
                       const Marker* marker, uint16_t extra) {
  if (!isfinite(first_m) || !isfinite(last_m)) {
    RouteExclusionInvalidate(exclusions);
    return false;
  }
  // Ignored shapes lack a calibrated projection/error distribution. Keep full
  // sensor reach plus half the classifier's maximum width, one record interval
  // and roundoff around the nominal sensor plane. This conservative envelope
  // needs hardware calibration; it does not assert a measured error guarantee.
  const float margin = fabsf(marker->config.sensor_forward_m) +
                       .5f * marker->config.max_width_m +
                       record->config.interval_m +
                       record->config.distance_tolerance_m;
  const RouteExclusionInterval interval = {
      .begin_m = first_m + marker->config.sensor_forward_m - margin,
      .end_m = last_m + marker->config.sensor_forward_m + margin,
      .first_row = DetectionRow(record, detected_us),
      .last_row = LastRow(record),
      .reasons = (uint16_t)(kRouteExclusionIgnored | extra),
      .sources = kRouteExclusionDedicated,
      .quality = kRouteExclusionObserved | kRouteExclusionUncertain};
  return AddNormalized(exclusions, &interval);
}
bool RouteExclusionCapture(RouteExclusion* exclusions, RouteExclusionGaps* gaps,
                           const RouteRecord* record, const Marker* marker,
                           const MarkerEvent* event, uint8_t last_sides,
                           bool fresh_event, bool acquisition_valid,
                           bool sides_measured) {
  if (exclusions == NULL || gaps == NULL || record == NULL || marker == NULL ||
      event == NULL) {
    RouteExclusionInvalidate(exclusions);
    return false;
  }
  if (record->phase == kRouteGoal || record->phase == kRouteComplete ||
      exclusions->sealed) {
    return true;
  }
  // A broken record or classifier, not a missed period: no such record
  // completes, whatever the exclusions say.
  if (!record->initialized || record->points == NULL ||
      record->point_count > record->point_capacity ||
      record->point_count > UINT32_MAX || record->fault != kRouteNoFault ||
      !marker->initialized || marker->fault || (fresh_event && !event->valid)) {
    RouteExclusionInvalidate(exclusions);
    return false;
  }
  const bool have_frame = marker->have_frame && marker->previous.valid;
  if (!CaptureGap(exclusions, gaps, record, marker,
                  acquisition_valid && have_frame, sides_measured)) {
    return false;
  }
  if (!have_frame) {
    return true;
  }
  // Preserve an adopted Corner before considering raw left activity.
  if (fresh_event && event->kind == kMarkerCorner) {
    return true;
  }
  // A Gate after Start (Goal) keeps the left reaction its candidate took in
  // covered; before the quiet rule covered it while still open. The Start Gate is recorded before Running and adds nothing.
  const bool cover =
      event->kind != kMarkerGate || record->phase == kRouteRunning;
  if (fresh_event && cover && (last_sides & 3u) != 0 &&
      !AddIgnored(exclusions, record, marker->first_m, marker->last_active_m,
                  event->detected_us, marker, EventReasons(event))) {
    return false;
  }
  const bool ignored =
      marker->blocked ||
      (marker->pending && (marker->saw_wide || (marker->seen_mask & 12u) != 0));
  // Blocked too-wide candidates emit once, but every later left reaction
  // (including one channel) still needs coverage.
  if ((marker->active_mask & 3u) != 0 && ignored) {
    return AddIgnored(exclusions, record, marker->previous.distance_m,
                      marker->previous.distance_m, marker->previous.captured_us,
                      marker, 0);
  }
  return true;
}
