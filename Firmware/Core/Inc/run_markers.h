// Dedicated marker, crossing and gate work of one control period. Moved unchanged from the Simulator's course_drive.c (M0): the
// marker classifier still runs synchronously here, and its event goes to
// RunGate in the same call. Portable C: no I/O, clock or allocation.
#ifndef HUIYA_CORE_INC_RUN_MARKERS_H_
#define HUIYA_CORE_INC_RUN_MARKERS_H_

#include "line_cross.h"
#include "line_track.h"
#include "run_gate.h"

typedef struct {
  Marker marker;
  RunGate gate;
  LineCross crossing;
  MarkerEvent latest;
  // Evidence of the latest event, for display only.
  bool last_wide;
  uint8_t last_sides, last_left_pairs, last_right_pairs;
  float last_width_m, last_corner_quiet_m;
  uint32_t corners, crosses, rejected;
  uint32_t optical_generation;
  uint64_t optical_us;
  bool have_optical;
  float distance_m;
  bool valid;
  // Candidates of a crossing's shape rejected before Start, display
  // only: a missed Start shows here. Saturates; fills the padding after valid.
  uint16_t crosses_before_start;
  // display only: the latest event's ON distances (right, left,
  // broad line) and the accepted pairs that came after a gap longer than
  // max_gap_us (counted, never discarded or stopped).
  float last_right_on_m, last_left_on_m, last_wide_on_m;
  uint32_t long_gaps;
  // record only: crossings whose four pulses fit
  // (the only ones a correction may use), and rejected by MarkerReason.
  uint32_t cross_anchors;
  uint16_t rejected_by_reason[kMarkerReasonCount];
} RunMarkers;

// false: a part refused its fixed settings (valid stays false).
extern const MarkerConfig kRunMarkerConfig;
bool RunMarkersInit(RunMarkers* markers);
// The optical context is unknown: the crossing hold needs
// two new normal observations. The marker judging is not affected. false: a part is
// not initialized.
bool RunMarkersDiscardObservation(RunMarkers* markers);
// reflection: the four dedicated channels (right gate two, left corner two),
// already zero where the dedicated sensor is unavailable. distance_m and
// yaw_rad_s are measured now (the control clock: crossing hold and gate);
// pair_distance_m and pair_yaw_rad_s are the same measurements at the pair's
// capture time (the marker classifier). No course pose enters.
//
// Optical pairs: `accepted` is RunStep's
// acceptance of this period's pair (new, complete, at most 2 ms old). A
// period without an accepted pair (a repeat, an old or incomplete pair) is
// not passed to Marker, so the candidate, its history and the quiet distance
// stay as they are, and the crossing hold advances on the control clock
// without counting it (LineCrossHold); it stops nothing by itself. An
// accepted pair is passed with its own capture time and distance: Marker
// continues across any gap (a gap above max_gap_us is only counted in
// long_gaps). `pairs_valid`, the line process's refusal and invalid motion
// inputs are data integrity: RunGate and LineCross count them and continue;
// they stop nothing.
// `dedicated_missing` is an accepted pair whose
// dedicated four have no value (one at the rail): the crossing and Marker take
// its motion and line array, the four decide nothing (MarkerFrame
// reflection_unknown).
void RunMarkersStep(RunMarkers* markers, const float reflection[4],
                    const LineFrame* acquisition,
                    const float line_reflection[HUIYA_LINE_CHANNELS],
                    const LineTrackOutput* line, float distance_m,
                    float pair_distance_m, float speed_m_s, float yaw_rad_s,
                    float pair_yaw_rad_s, uint64_t now_us, bool motion_valid,
                    bool accepted, bool dedicated_missing, bool pairs_valid,
                    MarkerGoalCheck goal_check, const void* goal_context);

#endif  // HUIYA_CORE_INC_RUN_MARKERS_H_
