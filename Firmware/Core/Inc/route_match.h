#ifndef HUIYA_CORE_INC_ROUTE_MATCH_H_
#define HUIYA_CORE_INC_ROUTE_MATCH_H_
#include "route_exclusion.h"
#include "route_plan.h"

typedef struct {
  float window_m, max_window_m, drift_per_m;
  float max_correction_m, correction_rate_m_s, heading_tolerance_rad;
} RouteMatchConfig;
typedef enum { kRouteMatchLegacy, kRouteMatchProtected } RouteMatchMode;
typedef enum {
  kRouteMatchNoRejection,
  kRouteMatchNotReady,
  kRouteMatchDuplicate,
  kRouteMatchObservationInvalid,
  kRouteMatchNotCorrection,
  kRouteMatchIncompleteExclusions,
  kRouteMatchMissingSourceMap,
  kRouteMatchExcluded,
  kRouteMatchNoCandidate,
  kRouteMatchAmbiguous,
  kRouteMatchCandidateOverflow,
  kRouteMatchResidualTooLarge,
  kRouteMatchDisabled,
  // the one Corner in the window is not one the plan
  // chose to use (corner_use). Appended so the logged numbers above stay.
  kRouteMatchNotSelected,
  // two or more detections of the same kind fell
  // in a chosen marker's range, so none of them corrects. Counted per
  // detection when the robot has passed the range.
  kRouteMatchExtraDetection,
  kRouteMatchReasonCount
} RouteMatchReason;

enum { kRouteCornerWords = (HUIYA_ROUTE_EVENTS + 31) / 32 };
typedef struct {
  // Normally 0. Otherwise a Corner with another within this distance is not
  // chosen: only to compare with the rule before.
  uint32_t isolation_mm;
  // N, C and X: no other marker and no exclusion in before_m ahead of the
  // Corner, the curvature there within +-before_per_m and changing no more
  // than that. Zero before_m disables it.
  float before_m, before_per_m;
  // X only: the largest change of the curvature from just before the Corner to
  // after_m past it. Zero after_per_m disables it.
  float after_m, after_per_m;
} RouteCornerConfig;
extern const RouteCornerConfig kRouteCornerConfig;
typedef enum {
  kRouteCornerGap,
  kRouteCornerExcluded,
  kRouteCornerBend,
  kRouteCornerPath,
  kRouteCornerAfterBend,
  kRouteCornerReasonCount
} RouteCornerReason;
typedef struct {
  uint32_t bits[kRouteCornerWords];
  uint16_t chosen, skipped[kRouteCornerReasonCount];
} RouteCornerMask;
typedef struct {
  RouteCornerMask masks[2];  // N/C and X, respectively.
  bool advanced;
} RouteCornerSelection;

// record only: the corrections of this run. Every
// count is of one population: the Corner and CrossAnchor
// observations while marker_anchor is on. count = corner + cross; the reasons
// are those of the same observations not used (16-bit, saturating).
enum { kRouteMatchAnchorHistory = 16 };
typedef struct {
  float detected_m;  // Raw observation distance, before correction.
  uint16_t event_index;
} RouteMatchAnchorPosition;

typedef struct {
  RouteMatchAnchorPosition positions[kRouteMatchAnchorHistory];
  int16_t correction_mm[kRouteMatchAnchorHistory];
} RouteMatchAnchorHistory;

typedef struct {
  uint32_t count;  // Accepted corrections; history[(count - 1) % 16] is last.
  float sum_abs_m, max_abs_m;
  // Optional diagnostic history, in the caller's cold RAM.
  RouteMatchAnchorHistory* history;
  uint16_t corner, cross;
  uint16_t rejected_by_reason[kRouteMatchReasonCount];
  // The markers chosen for this run (anchor_use, and corner_use for X),
  // taken when the run starts (RouteMatchUseMarkerAnchors).
  uint16_t chosen_corner, chosen_cross;
} RouteMatchAnchorLog;
typedef struct {
  RouteEventKind kind;
  uint32_t id;
  // Common monotonic physical-observation identity from the input owner.
  // Both sensors observing one object must share this ID. An independent
  // per-sensor ID cannot establish physical identity.
  uint32_t object_id;
  // Optional learned-footprint identity. Check AFTER candidate uniqueness;
  // never use this hint to hide another nearby/missing-template Corner.
  uint32_t expected_primary_id;  // 0 dedicated/unconstrained legacy caller.
  float detected_m, heading_rad;
  // the marker's progress by the pose at the detection, projected onto
  // the path, in the match's own progress (EventProgress's metres, from the
  // Start). With marker anchors the marker is looked for around it; without
  // it around the wheels' prediction. It never enters the correction.
  float path_m;  // With have_path.
  float projected_x_m, projected_y_m;  // Pose used to place path_m.
  // Additional detection geometry uncertainty. Marker anchors and wide
  // cross-only matching allow the drift only and do not add it.
  float half_width_m;
  // Small fields share bytes: RunStep holds this twice (its 7 KiB budget).
  uint8_t source : 4, quality : 4;
  // Classified geometry; a line pulse alone is insufficient.
  bool corner_shape : 1;
  bool cross_anchor : 1;  // Qualified canonical Cross, never a broad veto.
  bool have_path : 1;     // path_m is known.
  bool place_after_accept : 1;  // Pose and wheel identity come from RunStep.
} RouteMatchObservation;
typedef struct {
  uint32_t observation_id, primary_id;
  uint32_t window_events, candidates, reason;
  float observed_m, predicted_m, primary_m, residual_m;
} RouteCrossMatch;
enum {
  kRouteMatchWaitIndexBits = 9,
  kRouteMatchWaitIndexMask = (1U << kRouteMatchWaitIndexBits) - 1U,
};
// a chosen marker waits for the end of its range.
// The detections of its kind whose prediction (before any correction from
// them) lies within range_m of the marker are counted; the first one's ID
// and distance are kept. Past the range, exactly one corrects, unless the
// other kind's marker, detected later or further on, corrected meanwhile.
typedef struct {
  uint32_t observation_id;  // The first detection's.
  float detected_m;         // The first detection's raw distance.
  float range_m;            // Half the range around the marker.
  float path_offset_m;      // have_path: its path_m less its raw distance.
  float path_shift_m;       // Later XY moves along this detection's tangent.
  uint16_t count;
  uint16_t index : kRouteMatchWaitIndexBits;  // The chosen record event.
  bool active : 1;
  bool have_path : 1;
} RouteMatchAnchorWait;
_Static_assert(HUIYA_ROUTE_EVENTS <= kRouteMatchWaitIndexMask + 1U,
               "Route match wait index width");
// One accepted correction: the detection and the record event it was taken
// for. At most three in one period (both waits closing, and a wait closed by
// the next detection).
enum { kRouteMatchUsedCapacity = 4 };
typedef struct {
  float detected_m;       // Raw distance with the axle beside the marker.
  float target_offset_m;  // The match's, with this correction.
  float predicted_m;      // The progress it was looked for around.
  uint16_t event_index;
  uint8_t kind;    // RouteEventKind.
  bool have_path;  // Looked for by the pose on the path, not the wheels.
} RouteMatchUsed;
typedef struct {
  RouteMatchConfig config;
  const RouteRecord* route;
  const float* event_progress_m;
  const RouteExclusion* exclusions;
  const RoutePlanPoint* source_map;
  float progress_m, raw_m, offset_m, target_offset_m;
  float
      anchor_offset_m;  // START reference shift, separate from slip correction.
  float anchor_progress_m;  // Monotonic progress with just the START shift.
  float heading_offset_rad, uncertainty_m, last_match_raw_m;
  float last_residual_m;
  // Record only: the heading summed since the Start against the
  // record's, at the last marker a search took; NAN when the heading at the
  // detection was no longer known.
  float heading_error_rad;
  size_t last_index;
  uint32_t last_id, accepted, rejected, ambiguous;
  uint32_t accepted_corner, accepted_cross;
  uint32_t rejected_by_reason[kRouteMatchReasonCount];
  uint32_t last_object_id;
  // Cross-only matches skipped because the sum of crossing corrections since
  // Start would pass +-cross_total_m. ResidualTooLarge.
  uint32_t capped;
  float cross_total_m;  // 0.12 after Init; zero means no limit.
  uint32_t candidate_searches;  // Candidate searches by Observe (one each).
  size_t candidates_checked;    // Markers of the kind the last search counted.
  uint32_t cross_index[(HUIYA_ROUTE_EVENTS + 31) / 32];
  RouteMatchMode mode;
  RouteMatchReason reason;
  uint64_t now_us;
  bool ready, anchored, have_step, valid, exclusions_ready, correction_enabled;
  bool cross_only;  // Only qualified CrossAnchor may change the target offset.
  bool wide_cross_only;  // X's cross-only correction uses the line-run width.
  // with cross_only, a
  // qualified Corner corrects as well (only those set in corner_use; NULL is
  // every Corner).: a marker is accepted within the
  // drift (RouteMatchDrift) up to a limit (crossing anchor_error_m, Corner
  // 1 m on N and C, max_window_m on X = with corner_use), without
  // max_correction_m or the crossing sum, and only when no other
  // recorded marker of its kind, before or after, lies within the whole drift.
  // The order stays; the heading decides nothing.
  bool marker_anchor;
  // (N and C with second.line_anchor): the Goal is also judged on the
  // Start reference (main's progress). It decides no Corner limit.
  bool line_anchor;
  // The basic run (N): its drift grows by 25 mm/m, C's and X's by 15
  // (RouteMatchDrift). The robot's N was +8 to +22 mm/m off.
  bool basic_run;
  const uint32_t* corner_use;  // Bit per record event, (events + 31) / 32.
  RouteMatchAnchorLog anchor_log;
  // the markers chosen before the run.
  // Every Corner until RouteMatchPrepareCorners keeps those its conditions
  // allow, and every CrossAnchor: neighbours are told apart at
  // the detection.
  uint32_t anchor_use[kRouteCornerWords];
  // Also the widest range of a crossing. 0 until RouteMatchSelectAnchors.
  float anchor_error_m;
  // [0] Corner, [1] crossing. anchor_done is set when a waiting
  // marker corrects (in Step, or in Observe once a later detection lies past
  // its range) and cleared at the next Step; the probe of the detection used
  // (cross_pose), its kind and raw distance are then in anchor_used*.
  RouteMatchAnchorWait anchor_wait[2];
  RouteCrossMatch anchor_used;
  RouteEventKind anchor_used_kind;
  float anchor_used_detected_m;
  bool anchor_done;
  // The last observation was not decided: a correction of this period moves
  // the pose its path_m came from. Give it again in the next period,
  // with a new path_m.
  bool held;
  uint8_t used_count;  // Of used, below.
  // every accepted correction, one entry per Accept, so
  // the pose uses exactly the same detections (two waiting markers can close
  // in one Step; anchor_used keeps the last only). The reader empties it
  // (used_count = 0); unread, it keeps the first ones.
  RouteMatchUsed used[kRouteMatchUsedCapacity];
} RouteMatch;
// The widest range of a crossing.
#define HUIYA_ROUTE_ANCHOR_ERROR_M 0.3f
extern const RouteMatchConfig kRouteMatchDefaultConfig;
// Retimed geometry can add arc-length reconstruction error to encoder drift.
// Keep the same candidate window and slew rate; allow a unique match across it.
extern const RouteMatchConfig kRouteMatchGeometricConfig;
bool RouteMatchInit(RouteMatch* match, const RouteRecord* route,
                    const RouteMatchConfig* config);
// Stopped debug configuration, before the first Step. Disables only later
// optical distance corrections; START anchoring, event consumption and all
// observation/safety validation remain active. Init restores enabled=true.
bool RouteMatchSetCorrectionEnabled(RouteMatch* match, bool enabled);
// Index CrossAnchor and legacy Cross in the immutable record before Step.
bool RouteMatchUseCrossOnly(RouteMatch* match);
// Before Step: the limit of the sum of crossing corrections since Start, in
// 0..1 m (Init: 0.12 m). Zero means no limit. Only cross-only matching uses it.
bool RouteMatchSetCrossTotalLimit(RouteMatch* match, float limit_m);
// After RouteMatchUseCrossOnly and before Step:
// Corner and crossing re-anchor progress as described at marker_anchor.
// corner_use is kept, not copied; NULL (N and C) lets every Corner correct,
// up to 1 m.
bool RouteMatchUseMarkerAnchors(RouteMatch* match, const uint32_t* corner_use);
// After RouteMatchUseMarkerAnchors with corner_use NULL, before Step: the
// line runs' Goal (line_anchor above).
bool RouteMatchUseLineAnchors(RouteMatch* match);
// Before Step, after RouteMatchUseDistances: set every Corner and CrossAnchor
// in anchor_use. error_m in (0, 1] m is a crossing's widest range. Only
// marker_anchor uses it.
bool RouteMatchSelectAnchors(RouteMatch* match, float error_m);
// How far the progress may be off at raw_m: 20 mm + 25 mm/m (N) or 15 mm/m
// (C and X) since the Start or the last accepted marker's detection. Design
// values, not measured on the robot.
float RouteMatchDrift(const RouteMatch* match, float raw_m);
// The recorded marker of the kind nearest to what the wheels predict for a
// detection at raw_m; false without one. A search by the wheels takes it or
// none.
bool RouteMatchNearestByWheels(const RouteMatch* match, RouteEventKind kind,
                               float raw_m, size_t* index);
// Number of prepared Corner or CrossAnchor landmarks.
uint32_t RouteMatchAnchorCount(const RouteMatch* match, RouteEventKind kind);
// After RouteMatchSelectAnchors and RouteMatchUseExclusions: build N and C's
// mask and, with geometry (X's plan mask), X's own from the record, and keep
// the run's one in anchor_use.
void RouteMatchPrepareCorners(RouteMatch* match,
                              const RouteCornerConfig* config,
                              const uint32_t* geometry,
                              RouteCornerSelection* selection);
bool RouteCornerSelected(const RouteCornerMask* mask, size_t event);
// Install immutable marker distances along a geometrically modified path,
// before the first Step. The primary record and marker IDs remain untouched.
bool RouteMatchUseDistances(RouteMatch* match, const float* event_progress_m,
                            size_t count, float initial_progress_m);
// Select the new protected mode explicitly, including missing/invalid metadata.
// Missing/incomplete data leaves Start anchoring and driving available but
// disables Corner correction. Intervals restrict Corner observations; a
// qualified Cross has separate all-four-channel shape/identity requirements,
// and only the acquisition gaps restrict it.
// The object and intervals remain immutable.
bool RouteMatchUseExclusions(RouteMatch* match,
                             const RouteExclusion* exclusions);
// Pair each primary RoutePoint with its retimed RoutePlanPoint, without an
// extra distance array. Install after UseDistances, before Step; preparation
// checks strict monotonicity and marker correspondence. Required in protected
// mode for any modified-distance geometry.
bool RouteMatchUseSourceMap(RouteMatch* match, const RoutePlanPoint* points,
                            size_t count);
// Separate course progress from the monotonic logging odometer. Call from a
// single owner. Apply matching results coherently at the control boundary.
bool RouteMatchStep(RouteMatch* match, float encoder_m, uint64_t now_us);
// Held detections get their original turn before their kind's wait expires.
bool RouteMatchStepWithHeld(RouteMatch* m, float raw, uint64_t now,
                            unsigned held_kinds);
// Gate progress of that step before observing a new marker, without writes.
// The advanced crossing trial keeps gate acceptance on the START reference;
// with marker anchors it is the corrected progress.
bool RouteMatchPredictGateProgress(const RouteMatch* match, float encoder_m,
                                   uint64_t now_us, float* progress_m);
// The same step's progress from the Start alone, no marker correction in it
// (cross-only matching; main's gate progress for N and C).
bool RouteMatchPredictStartProgress(const RouteMatch* match, float encoder_m,
                                    uint64_t now_us, float* progress_m);
// Call once per accepted optical event, using DETECTION distance, not current
// axle distance. START anchors once; isolated Corner and qualified CrossAnchor
// events correct later. Legacy broad Cross cannot shift progress.
// ID is the live event ID, never assumed equal to the primary recording's ID.
// Ambiguous/missing/out-of-order candidates do not shift correspondence.
bool RouteMatchMarker(RouteMatch* match, RouteEventKind kind, uint32_t id,
                      float detected_m, float heading_rad);
// Shared dedicated/line observation path. The owner deduplicates identity and
// certifies shape/quality; unknown, raw line-only or uncertain classifications
// are never affirmative correction evidence.
bool RouteMatchObserve(RouteMatch* match,
                       const RouteMatchObservation* observation);
// RouteMatchObserve that also writes the crossing log entry of a qualified
// CrossAnchor observation (what RouteMatchProbeCross gives before it), with
// one candidate search for both. With crossing correction on,
// a match skipped for the +-cross_total_m sum logs ResidualTooLarge.
// Other observations leave a NotCorrection entry without an observation ID.
bool RouteMatchObserveCross(RouteMatch* match,
                            const RouteMatchObservation* observation,
                            RouteCrossMatch* log);
// Replay the existing crossing criteria against the current progress without
// updating correspondence, uncertainty or either offset. Only CrossAnchor
// observations are supplied by the caller. The result is for logging only.
RouteCrossMatch RouteMatchProbeCross(const RouteMatch* match,
                                     const RouteMatchObservation* observation);
#endif  // HUIYA_CORE_INC_ROUTE_MATCH_H_
