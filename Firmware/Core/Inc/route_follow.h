#ifndef HUIYA_CORE_INC_ROUTE_FOLLOW_H_
#define HUIYA_CORE_INC_ROUTE_FOLLOW_H_
#include "route_path.h"
#include "route_plan.h"
// Search window: +-kRouteFollowSearchM of source distance, at most
// kRouteFollowMaxSegments segments. Shared with the record acceptance contract
// (RouteRecordAcceptable), which checks the actual points against the same
// values.
enum { kRouteFollowMaxSegments = 64 };
static const float kRouteFollowSearchM = .12f;
typedef enum {
  kRouteFollowInvalid = 0,
  kRouteFollowValid,
  kRouteFollowNoMatch,
  kRouteFollowAmbiguous,
  kRouteFollowSearchLimit,
  kRouteFollowLookaheadLimit
} RouteFollowStatus;
typedef enum {
  kRouteFollowCorrectionNone,
  kRouteFollowCorrectionApplied,
  kRouteFollowCorrectionDisabled,
  kRouteFollowCorrectionInvalid,
  kRouteFollowCorrectionStale,
  kRouteFollowCorrectionRepeated,
  kRouteFollowCorrectionPrediction,
  kRouteFollowCorrectionResidual,
  kRouteFollowCorrectionForwardAmbiguous,
  kRouteFollowCorrectionUncertainty,
  kRouteFollowCorrectionSearchLimit,
  kRouteFollowCorrectionReasonCount
} RouteFollowCorrectionReason;
// why a Step published no output (record only). The
// owner adds kRouteFollowFailPose when it gave no pose to Step at all.
typedef enum {
  kRouteFollowFailNone = 0,
  kRouteFollowFailPose,       // Owner: no route pose (not aligned, transform).
  kRouteFollowFailInput,      // Refused input (not ready, values, line range).
  kRouteFollowFailWindow,     // No search window around the progress (+-0.12).
  kRouteFollowFailPastEnd,    // Ahead of the record's last point by > 0.12 m.
  kRouteFollowFailHeading,    // No segment in the window faces the heading.
  kRouteFollowFailError,      // Nearest segment farther than 80 mm.
  kRouteFollowFailReference,  // Path reference at the line sample refused.
  kRouteFollowFailLookahead,  // Lookahead past the plan or its segment limit.
  kRouteFollowFailTarget,     // Lookahead target not ahead of the body.
  kRouteFollowFailLineFallback,  // Owner: second.line_fallback on the line.
  kRouteFollowFailCount
} RouteFollowFail;
typedef struct {
  bool enabled;
  bool forward_guard;  // Experimental, disabled by default until validation.
  float max_forward_uncertainty_m, max_prediction_spread_m;
} RouteFollowCorrectionConfig;
extern const RouteFollowCorrectionConfig kRouteFollowDefaultCorrectionConfig;
typedef struct {
  float x_m, y_m, heading_rad, progress_m, speed_m_s;
  float line_x_m, line_y_m;
  bool line_valid;
  // Advanced tracking observes the original line to correct pose, without
  // blending line steering. Timestamps prevent reusing one optical sample.
  bool position_only;
  uint64_t pose_us, line_us;
  // Conservative possible pose displacement along BODY forward X, in metres.
  // This is not source/retimed progress uncertainty. The owner must transform
  // and bound its estimate; a value above the configured maximum is rejected,
  // never clipped into an acceptable interval. Zero denotes known forward pose.
  float forward_uncertainty_m;
} RouteFollowInput;
typedef struct {
  float curvature_per_m, progress_m, error_m;
  RoutePathPoint target;
  float line_shift_x_m, line_shift_y_m;  // Desired path minus reference line,
                                         // rotated into the current body frame.
  bool valid;
  float predicted_line_y_m, line_residual_m;
  float predicted_line_y_min_m, predicted_line_y_max_m;
  RouteFollowCorrectionReason correction_reason;
  bool line_matched, pose_corrected;
  RouteFollowStatus status, prediction_status;
  size_t projection_segments, prediction_segments, lookahead_segments;
} RouteFollowOutput;
typedef struct {
  const RoutePath* path;
  const RoutePlan* distance_plan;
  RouteFollowCorrectionConfig correction;
  float offset_x_m, offset_y_m;
  // the marker correction. move_x/y_m is the part still
  // to move, along_pending_m the same part in metres along the path;
  // along_x/y_m is what the offset has been moved by since the start and
  // along_applied_m that in signed metres along the path.
  float move_x_m, move_y_m, along_pending_m;
  float along_x_m, along_y_m, along_applied_m;
  float move_left_m;  // The travel over which the rest is made.
  uint64_t last_line_us;
  bool have_line;
  bool ready, have_step;
  // the RouteFollowFail of the last Step,
  // kRouteFollowFailNone when it published a valid output. Kept out of
  // RouteFollowOutput so the run hash does not see it.
  uint8_t fail;
  float curvature_limit_per_m;
} RouteFollower;
bool RouteFollowInit(RouteFollower* follower, const RoutePath* path);
// Stopped configuration before the first valid Step input. Init restores the
// default enabled correction / disabled experimental guard. These switches
// never change geometric tracking, steering or drive supervision.
bool RouteFollowConfigureCorrections(RouteFollower* follower,
                                     const RouteFollowCorrectionConfig* config);
// The values RouteFollowConfigureCorrections accepts, checked without a
// follower (a set-up checks its settings before it touches the plan).
bool RouteFollowCorrectionConfigValid(
    const RouteFollowCorrectionConfig* config);
// Stopped preflight for the complete immutable source grid. Rejects malformed
// grids or any possible +/-120 mm window exceeding 64 candidate segments,
// including windows centred between source nodes. No geometry scan/heap/I/O.
// Separate from Init so runtime limit handling remains available defensively.
bool RouteFollowCheckBudget(const RoutePath* path);
// The same preflight in bounded slices. One work unit is
// one source-distance check or one window probe (6 probes per source point),
// so a check costs 7 units per point. RouteFollowCheckBudget runs these exact
// steps in one call, so every budget gives the same verdict.
typedef enum {
  kRouteFollowBudgetRunning,
  kRouteFollowBudgetPassed,
  kRouteFollowBudgetFailed
} RouteFollowBudgetStatus;
typedef struct {
  const RoutePath* path;
  size_t cursor, last_work, total_work;
  RouteFollowBudgetStatus status;
} RouteFollowBudgetCheck;
// False (status Failed) for a malformed path header; nothing is scanned.
bool RouteFollowBudgetBegin(RouteFollowBudgetCheck* check,
                            const RoutePath* path);
// At most budget units. Budget 0 makes no progress.
RouteFollowBudgetStatus RouteFollowBudgetStep(RouteFollowBudgetCheck* check,
                                              size_t budget);
// Stopped work: validate the final generated path against immutable cumulative
// plan distances. No distance array is allocated. Attach after every rebuild;
// all plan/path/source buffers must stay immutable until the next Init.
// Failure detaches the previous plan. Unattached followers retain a bounded
// legacy segment walk and explicitly reject a lookahead exceeding 64 segments.
bool RouteFollowAttachPlan(RouteFollower* follower, const RoutePlan* plan);
// Predict the original recorded line at an actual optical group's forward X.
// Uses only the local distance-labelled branch and a fresh estimated pose;
// ambiguous/sideways intersections are rejected. This is not an observation.
bool RouteFollowPredictLine(const RouteFollower* follower,
                            const RouteFollowInput* input, float forward_m,
                            uint64_t now_us, float* expected_y_m);
// Distinguishes candidate-budget exhaustion from an absent/ambiguous line.
// Segment counter is optional and counts geometric tests, not binary search.
RouteFollowStatus RouteFollowPredictLineStatus(const RouteFollower* follower,
                                               const RouteFollowInput* input,
                                               float forward_m, uint64_t now_us,
                                               float* expected_y_m,
                                               size_t* segments);
// 1 ms pure geometry. Search is bounded around distance-matched progress;
// a nearby crossing at another course position is not a candidate. Invalid
// output asks the caller to fall back to line following at reduced speed.
// Each full source-distance window is preflighted against the 64-segment
// budget; exhaustion never chooses an arbitrary subset or another branch.
bool RouteFollowStep(RouteFollower* follower, const RouteFollowInput* input,
                     float dt_s, RouteFollowOutput* output);
// the same projection of a pose onto the path, without the optical
// update or any other change: the source progress (metres of the record from
// the Start) of the nearest point in the window around centre_m, for a pose
// on the path (the follower's offset included). False where Step has none.
bool RouteFollowProject(const RouteFollower* follower, float x_m, float y_m,
                        float heading_rad, float centre_m, float* progress_m);
// Metres along the generated path (the attached plan's distance) of a source
// progress, through the source-grid segment and fraction that hold it, as the
// projection publishes progress. Without an attached plan the path keeps the
// record grid and the label is returned. False outside the recording.
bool RouteFollowPlanDistance(const RouteFollower* follower, float progress_m,
                             float* plan_m);
// second.cross_pose. Queue one marker correction: move the
// pose by (x_m, y_m), which is along_m metres along the path. The direction
// stays as given. RouteFollowTravel makes it. No limit on the amount. The
// caller queues it once per marker.
bool RouteFollowMove(RouteFollower* follower, float x_m, float y_m,
                     float along_m);
// The wheels went travel_m further (0 or more) since the last call: make that
// part of the queued correction. Called before Step, with or without a
// projection; a period left out is made up by the next one's travel.
void RouteFollowTravel(RouteFollower* follower, float travel_m);
// take back the offset the marker corrections
// moved and drop the queued part (a new run starts without the last run's).
void RouteFollowClearAlong(RouteFollower* follower);
#endif  // HUIYA_CORE_INC_ROUTE_FOLLOW_H_
