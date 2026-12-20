#ifndef HUIYA_CORE_INC_MARKER_H_
#define HUIYA_CORE_INC_MARKER_H_

#include <stdbool.h>
#include <stdint.h>

// Every length is
// distance travelled; the only angle is the Goal's heading swing (20 deg),
// and there is no main-line, time or pair-interval condition.
typedef struct {
  float on_threshold, off_threshold;  // Per channel, 0.55 / 0.35.
  float min_width_m;       // ON distance that makes a side "reacted" (5 mm).
  float max_width_m;       // Longest ON span of a candidate (60 mm).
  float clear_m;           // All OFF this far closes the candidate (40 mm).
  float wide_memory_m;     // The line array sits 13..30 mm ahead of the marker
                           // sensors: a broad line it saw this far before the
                           // candidate opened belongs to the candidate.
  float sensor_forward_m;  // Marker sensors ahead of the axle (30 mm).
  // After Start, a right candidate is the Goal only while its heading swing
  // (the integrated median yaw's max minus min, from the opening to the
  // decision) is within this (20 deg). Not for Start, Corner or Cross.
  float max_goal_swing_rad;
  uint32_t max_gap_us;  // Not a judging condition: RunRecord's exclusion
                        // completeness reads it.
} MarkerConfig;

typedef struct {
  float reflection[4];  // CI, CO, GI, GO; calibrated OFF/ON differences.
  float distance_m;     // Signed forward encoder odometry at acquisition.
  float yaw_rad_s;      // CrossAnchor only.
  uint64_t captured_us;
  uint32_t generation;
  float line_x_m, line_y_m;  // Reliable normal main-line point, body frame.
  bool line_valid;     // Never a held/wide/ambiguous or predicted observation.
  bool wide_line;      // Raw line array is broad; never crop before this test.
  bool line_lost;      // Main line missing; not a judging condition.
  bool line_unusable;  // Line array unusable: no broad-line value (skipped).
  bool valid;          // All four channels, encoder and gyro are valid.
  // the four have no value this pair (one at the rail).
  // Distance, heading and the line array count; ON/OFF stays as it was and
  // no ON distance is added across it. reflection[] is not read.
  bool reflection_unknown;
} MarkerFrame;

typedef enum {
  kMarkerNone,
  kMarkerCorner,
  kMarkerGate,
  kMarkerCross,
  kMarkerRejected,
  kMarkerPassedGate  // Recording only: a first-run gate passed in practice.
} MarkerKind;

// Why a closed candidate gave no Start/Goal/Corner/Cross.
typedef enum {
  kMarkerReasonNone,         // Given (or nothing closed).
  kMarkerReasonBeforeStart,  // Before Start, without a right reaction.
  kMarkerReasonTooLong,      // An ON span over max_width_m.
  kMarkerReasonShort,        // No side reached min_width_m.
  kMarkerReasonOnePoint,     // Right only, GI or GO alone.
  kMarkerReasonSwung,        // Right only, both points, over the swing.
  kMarkerReasonGoalEarly,    // Two-point Goal before the second-run window.
  // Before Start, the shape of a crossing: not Start. Counted so a missed Start can be noticed.
  kMarkerReasonCrossBeforeStart,
  kMarkerReasonCount
} MarkerReason;

typedef struct {
  MarkerKind kind;
  uint32_t id;
  float position_m;  // Estimated marker center, including sensor X offset.
  uint64_t detected_us, confirmed_us;
  bool valid;
  bool cross_anchor;  // Qualified geometry; kind remains the broad Cross veto.
  uint8_t reason;     // MarkerReason of a Rejected candidate, else None.
} MarkerEvent;

typedef struct {
  float x_m, y_m;
} MarkerAnchorPoint;
// First failed check for each detected cross, or a successful fit.
typedef enum {
  kAnchorFitPassed,
  kAnchorFitInactive,
  kAnchorFitPreLine,
  kAnchorFitStep,
  kAnchorFitTurn,
  kAnchorFitPulseEdges,
  kAnchorFitPostLine,
  kAnchorFitWide,
  kAnchorFitPairs,
  kAnchorFitTime,
  kAnchorFitBaseline,
  kAnchorFitPulseWidth,
  kAnchorFitWidthSpread,
  kAnchorFitVariance,
  kAnchorFitMainSlope,
  kAnchorFitOrthogonal,
  kAnchorFitDirection,
  kAnchorFitResidual,
  kAnchorFitStation,
  kAnchorFitCount,
} MarkerAnchorFitResult;

typedef struct {
  MarkerAnchorPoint normal[2], post[2], entered[4], center[4];
  float normal_m[2], post_from_m, pulse_from_m[4], width_m[4];
  uint32_t entered_us[4], center_us[4];
  union {
    float angle_rad;   // Sum of absolute yaw changes, setting 0.
    float max_step_m;  // Largest acquisition-to-acquisition travel, setting 1.
  };
  uint8_t normal_count, post_count, began_mask, ended_mask;
  bool active;
  uint8_t first_failure;  // MarkerAnchorFitResult, zero until a check fails.
} MarkerCrossAnchor;

// Frames the classifier did not use, display only (none of them stops).
typedef struct {
  uint32_t invalid;     // valid false or a non-finite value.
  uint32_t disordered;  // Capture time not after the last used frame.
  uint32_t reversed;    // Distance behind the furthest; the furthest is used.
} MarkerSkips;

typedef struct {
  MarkerConfig config;
  MarkerFrame previous;  // The last used frame.
  float furthest_m;      // Distances never go back (the furthest is used).
  // Candidate (pending): ON spans are side ON distances (first..last).
  float first_m, last_active_m;  // Any side ON.
  float run_first_m;             // Where the current unbroken ON stretch began.
  float right_first_m, right_last_m, left_first_m, left_last_m;
  float right_on_m, left_on_m, wide_on_m;  // ON distance inside the candidate.
  // Since the last left reaction, at the opening. Display only: every left
  // marker is a Corner.
  float pre_corner_quiet_m;
  float inner_on_m, outer_on_m;      // GI and GO ON distance each (the Goal).
  float turn_rad;                    // Heading since the opening (median yaw).
  // Its extremes in the candidate; from the right side's first ON frame when
  // the left had already reacted.
  float turn_min_rad, turn_max_rad;
  // the last pair that saw the four, its distance and
  // the low 32 bits of its time (0: none yet). seen_m fills the padding
  // before first_us and seen_us the tail: RunStep stays at its 7200 B
  // (scripts/check_route_ram.py), so the Marker stays at 520 B.
  float seen_m;
  uint64_t first_us;
  uint32_t seen_us;
  // Across candidates.
  float last_left_m;  // Last frame with a left channel ON.
  // The broad line (09 「広い線の数え方」): the unbroken length over usable
  // pairs and its last pair; where it last reached min_width_m and that
  // length (display). One position only; stretches are never added up.
  float wide_run_m, wide_from_m;
  float last_wide_m, last_wide_len_m;
  float yaw_history[2], filtered_yaw_rad_s;  // CrossAnchor only.
  uint32_t event_id;
  uint32_t rejected;   // Rejected candidates, display only.
  uint32_t one_point;  // After Start, right with GI or GO only, display only.
  uint32_t swung;      // After Start, both points over the swing, ditto.
  uint32_t gates;      // Gates given: the first is Start.
  MarkerSkips skips;
  uint8_t active_mask, seen_mask, left_pairs, right_pairs;
  bool initialized, have_frame, pending;
  // a frame without the four's values came since the
  // last one with them; the next adds no ON distance (none was seen), and an
  // edge it finds is put halfway from the last seen pair (seen_m, seen_us).
  bool unseen_gap;
  bool in_wide;   // The last usable pair was broad.
  bool blocked;   // A too-long candidate: the next opens after all OFF.
  bool saw_wide;  // The candidate's broad-line evidence (CrossAnchor too).
  bool fault;     // Only a refused configuration (never set by a frame).
  // (marker.mirror, a test setting): the course is run
  // the other way, so its markers lie on the other side. Each frame's four
  // channels are taken as GI, GO, CI, CO (inner with inner, outer with
  // outer); a missing value moves with its channel. The cross anchor keeps
  // each sensor's real Y. Set only before the first frame (MarkerSetMirror).
  bool mirror;
  // A frame was given, usable or not: mirror is fixed from then.
  bool mirror_fixed;
  // points without a usable calibration, in this
  // struct's (already mirrored) order. Never ON; their side is judged by its
  // other point alone. 0: every judgement is as before.
  uint8_t missing_mask;
  bool cross_fit_relaxed;  // Sampled at the start of a course run.
  MarkerCrossAnchor cross;
  uint32_t anchor_fit[kAnchorFitCount];
} Marker;

bool MarkerInit(Marker* marker, const MarkerConfig* config);
// false (nothing changed) once a frame was given (even an
// unusable one), or when
// not initialized. MarkerInit clears it.
bool MarkerSetMirror(Marker* marker, bool mirror);
// physical points (bit 0..3 = CI, CO, GI, GO) taken
// as never reacting; the Goal and the cross anchor then need the points that
// remain. Call after MarkerSetMirror. False (nothing changed) as there.
bool MarkerSetMissing(Marker* marker, uint8_t physical_mask);
// Consume every acquisition record once, fixed memory, no waiting or I/O.
// - A side (right GI/GO, left CI/CO) is ON when either of its channels is ON
//   (hysteresis on_threshold / off_threshold per channel). A side has
//   "reacted" once its ON distance inside the candidate reaches min_width_m;
//   the distance between two used frames counts when the side is ON at both.
// - A candidate opens when a side turns ON and closes after clear_m with
//   every side OFF, deciding once. Before the first Gate (Start), the
//   right side reacted -> Gate, whatever else was seen (a too-long span
//   too, decided at max_width_m); any other candidate before Start is
//   Rejected (only Start is given before Start). After Start: both
//   sides reacted, or the broad line
//   was seen for min_width_m (including the stretch seen within
//   wide_memory_m before the opening) -> Cross (CrossAnchor when it fits);
//   right only with GI and GO each reacted (each that is not missing) and
//   within max_goal_swing_rad
//   heading swing -> Gate (one of them only: counted in one_point; over the
//   swing: counted in swung; both Rejected); left only -> Corner; otherwise
//   Rejected. An ON span over max_width_m decides at once (both sides or broad
//   -> Cross, else Rejected) and the next candidate opens only after every
//   channel is OFF.
// - Nothing else: a record that is invalid, not after the last used capture
//   time, or non-finite is not used (counted in skips); a distance behind the
//   furthest uses the furthest. A repeated record (same generation and
//   capture time) is a no-op. Never latches; false only for NULL or not
//   initialized.
bool MarkerStep(Marker* marker, const MarkerFrame* frame, MarkerEvent* event);
// Optional second-run acceptance. Called only after Start for a right
// candidate with at least one qualified point and acceptable heading swing.
// NULL keeps 's two-point rule; with one right point missing
// it then takes kMarkerGoalLone only.
typedef enum {
  kMarkerGoalOnePoint = 0,  // GI or GO alone although the other could react.
  kMarkerGoalBothPoints = 1,
  kMarkerGoalLone = 2,      // The only right point there is.
  kMarkerGoalLoneLong = 3,  // Ditto, first to last ON longer than the marker.
  // the right part of a candidate whose sides
  // were ON apart with no broad frame; refused, it is a Cross.
  kMarkerGoalSplit = 4,
} MarkerGoalPoints;
// position_m: the candidate's, as its event would give it.
typedef bool (*MarkerGoalCheck)(const void* context, MarkerGoalPoints points,
                                float position_m);
bool MarkerStepWithGoalCheck(Marker* marker, const MarkerFrame* frame,
                             MarkerEvent* event, MarkerGoalCheck goal_check,
                             const void* goal_context);

// Cross anchor v1: all four dedicated sensors (X=config.sensor_forward_m,
// CI/CO/GI/GO Y=+.060/+.078/-.060/-.078 m) must have one complete pulse
// (those not missing, with at least one on each side).
// The pulse centres fit a transverse stripe; pre/post normal-line samples
// fit its main-line intersection. A bounded local encoder/gyro transform
// removes body yaw and lateral placement from the longitudinal station.
// Qualification requires corroborating wide-line evidence, >=20 mm normal
// baselines, small fit/width errors, <=4 deg candidate rotation, <=6 mm per
// acquisition and <=250 ms duration. Incomplete/ambiguous shapes remain broad
// Cross events only. Effective optical-spot calibration remains required.
// Qualified detected_us is the average of the pulse-centre times; position_m
// is the original-main-line station, NOT current axle or first-edge distance.

#endif  // HUIYA_CORE_INC_MARKER_H_
