#include "run_markers.h"

#include <stddef.h>

// Explicit experiment settings moved from the Simulator (M0); hardware
// acquisition and calibration of the dedicated sensors are not wired yet.
// reaction 5 mm, close 40 mm,
// candidate 60 mm, every left marker a Corner, ON/OFF .55/.35.
// wide_memory_m is the existing 60 mm (the line array leads the marker sensors
// by 13..30 mm).
const MarkerConfig kRunMarkerConfig = {.on_threshold = .55f,
                                       .off_threshold = .35f,
                                       .min_width_m = .005f,
                                       .max_width_m = .06f,
                                       .clear_m = .04f,
                                       .wide_memory_m = .06f,
                                       .sensor_forward_m = .03f,
                                       // 20 deg (09: Goal swing).
                                       .max_goal_swing_rad = .34906585f,
                                       // Not a judging condition: the
                                       // record's completeness and the
                                       // long_gaps count read it.
                                       .max_gap_us = kLineMaxPairGapUs};
static const RunGateConfig kRunConfig = {.min_gate_spacing_m = .2f,
                                         .clear_goal_m = .15f,
                                         .stop_limit_m = .85f,
                                         .stopped_speed_m_s = .005f,
                                         .stopped_yaw_rad_s = .02f,
                                         .distance_tolerance_m = .00005f,
                                         .hold_us = 2000000,
                                         .max_step_us = 2000,
                                         .max_event_age_us = 5000};
static const LineCrossConfig kCrossConfig = {.straight_m = .03f,
                                             .clear_m = .065f,
                                             .max_distance_m = .12f,
                                             .max_entry_yaw_rad_s = 3,
                                             .heading_kp = 8,
                                             .max_yaw_rad_s = 1,
                                             .distance_tolerance_m = .00005f,
                                             .max_duration_us = 500000,
                                             .max_gap_us = 2000};
static const int kWideChannels = 12;
static const float kWideThreshold = .55f;

bool RunMarkersInit(RunMarkers* d) {
  if (d == NULL) {
    return false;
  }
  *d = (RunMarkers){0};
  // Every part is set up, so each refusal shows (not only the first).
  const bool marker = MarkerInit(&d->marker, &kRunMarkerConfig);
  const bool gate = RunGateInit(&d->gate, &kRunConfig);
  const bool crossing = LineCrossInit(&d->crossing, &kCrossConfig);
  d->valid = marker && gate && crossing;
  return d->valid;
}

bool RunMarkersDiscardObservation(RunMarkers* d) {
  if (d == NULL) {
    return false;
  }
  // the marker judging does not depend on the optical context.
  return LineCrossDiscardObservation(&d->crossing);
}

void RunMarkersStep(RunMarkers* d, const float reflection[4],
                    const LineFrame* acquisition,
                    const float line_reflection[HUIYA_LINE_CHANNELS],
                    const LineTrackOutput* line, float distance_m,
                    float pair_distance_m, float speed_m_s, float yaw_rad_s,
                    float pair_yaw_rad_s, uint64_t now_us, bool motion_valid,
                    bool accepted, bool dedicated_missing, bool pairs_valid,
                    MarkerGoalCheck goal_check, const void* goal_context) {
  if (d == NULL || reflection == NULL || acquisition == NULL ||
      line_reflection == NULL || line == NULL) {
    if (d != NULL) {
      d->valid = false;
    }
    return;
  }
  uint16_t bright = 0;
  for (int i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    if (line_reflection[i] >= kWideThreshold) {
      bright |= (uint16_t)(1U << i);
    }
  }
  const uint16_t unknown = line->observation.unknown_mask;
  bright &= (uint16_t)~unknown;
  // Count an isolated unknown only when both neighbours are bright.
  bright |= (uint16_t)(unknown & (bright << 1) & (bright >> 1));
  uint16_t undecided = unknown & (uint16_t)~bright;
  int lit = 0;
  for (; bright != 0; bright &= (uint16_t)(bright - 1U)) {
    ++lit;
  }
  const bool wide = lit >= kWideChannels;
  int possible = lit;
  for (; undecided != 0 && possible < kWideChannels;
       undecided &= (uint16_t)(undecided - 1U)) {
    ++possible;
  }
  // the pair's age and completeness are RunStep's acceptance; 500 ms
  // without an accepted pair, or a tracked pair the line process refused,
  // makes the acquisition invalid.: RunGate and
  // LineCross count it and continue; it stops nothing.
  const bool line_usable =
      line->raw_status == kLineOk || line->raw_status == kLineLost ||
      line->raw_status == kLineAmbiguous || line->raw_status == kLineEdge ||
      line->raw_status == kLineSaturated;
  const bool acquisition_valid = motion_valid && pairs_valid && line_usable;
  const bool wide_usable = line_usable && (wide || possible < kWideChannels);
  const bool crossing_valid = acquisition_valid && wide_usable;
  const bool line_measured = line->observation.valid && !line->recovering &&
                             line->raw_status != kLineSaturated;
  // The marker frame does not depend on the main line's state: only the pair and the
  // motion decide. A pair whose line array is unusable has no broad-line
  // value: Marker skips it for the broad line.
  const bool marker_frame_valid = motion_valid && pairs_valid;
  d->distance_m = distance_m;
  MarkerEvent event = {.valid = true};
  const bool fresh_optical =
      accepted &&
      (!d->have_optical || (acquisition->on_id != d->optical_generation &&
                            acquisition->captured_us > d->optical_us));
  MarkerFrame frame = {.distance_m = pair_distance_m,
                       .yaw_rad_s = pair_yaw_rad_s,
                       .captured_us = acquisition->captured_us,
                       .generation = acquisition->on_id,
                       .wide_line = wide && wide_usable,
                       .line_unusable = !wide_usable,
                       .line_x_m = line->x_m,
                       .line_y_m = line->y_m,
                       .line_valid = line_measured &&
                                     line->observation.status == kLineOk &&
                                     wide_usable && !wide,
                       .line_lost = line->recovering || line->stop_required,
                       .valid = marker_frame_valid};
  for (int i = 0; i < 4; ++i) {
    frame.reflection[i] = reflection[i];
  }
  const bool cross_ok =
      fresh_optical
          ? LineCrossStep(&d->crossing, wide, line_measured, crossing_valid,
                          distance_m, yaw_rad_s, now_us)
          : LineCrossHold(&d->crossing, crossing_valid, distance_m, yaw_rad_s,
                          now_us);
  // Once the goal is committed, optical flicker cannot start another run.
  // A period without an accepted pair is no new observation: Marker is not
  // called, so its candidate and distances stay as they are. An
  // accepted pair after any gap continues the same candidate: the judging
  // counts distance only; a long gap is only counted.
  // an accepted pair without the dedicated values
  // still gives Marker its motion and line array; the four give no ON/OFF,
  // edge or ON distance (no zero, no held value as seen).
  frame.reflection_unknown = dedicated_missing;
  bool marker_ok = true;
  if (fresh_optical) {
    if (d->marker.have_frame &&
        acquisition->captured_us > d->marker.previous.captured_us &&
        acquisition->captured_us - d->marker.previous.captured_us >
            d->marker.config.max_gap_us) {
      ++d->long_gaps;
    }
    marker_ok = d->gate.phase >= kGateClearing ||
                MarkerStepWithGoalCheck(&d->marker, &frame, &event, goal_check,
                                        goal_context);
    d->have_optical = true;
    d->optical_generation = acquisition->on_id;
    d->optical_us = acquisition->captured_us;
  }
  if (event.kind != kMarkerNone) {
    d->latest = event;
    d->last_wide = d->marker.saw_wide;
    d->last_sides = d->marker.seen_mask;
    d->last_left_pairs = d->marker.left_pairs;
    d->last_right_pairs = d->marker.right_pairs;
    d->last_width_m = d->marker.last_active_m - d->marker.first_m;
    d->last_corner_quiet_m = d->marker.pre_corner_quiet_m;
    d->last_right_on_m = d->marker.right_on_m;
    d->last_left_on_m = d->marker.left_on_m;
    d->last_wide_on_m = d->marker.wide_on_m;
    d->corners += event.kind == kMarkerCorner ? 1U : 0U;
    d->crosses += event.kind == kMarkerCross ? 1U : 0U;
    d->rejected += event.kind == kMarkerRejected ? 1U : 0U;
    d->cross_anchors +=
        event.kind == kMarkerCross && event.cross_anchor ? 1U : 0U;
    if (event.kind == kMarkerRejected && event.reason < kMarkerReasonCount &&
        d->rejected_by_reason[event.reason] < UINT16_MAX) {
      ++d->rejected_by_reason[event.reason];
    }
    if (event.kind == kMarkerRejected &&
        event.reason == kMarkerReasonCrossBeforeStart &&
        d->crosses_before_start < UINT16_MAX) {
      ++d->crosses_before_start;
    }
  }
  d->valid = RunGateStep(&d->gate, &event, distance_m, speed_m_s, yaw_rad_s,
                         now_us, crossing_valid && cross_ok && marker_ok);
}
