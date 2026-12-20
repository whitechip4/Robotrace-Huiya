#ifndef HUIYA_CORE_INC_LINE_PHASE_H_
#define HUIYA_CORE_INC_LINE_PHASE_H_

#include <stdbool.h>
#include <stdint.h>

enum {
  kLinePhaseMaxVertices = 65,
  kLinePhaseMaxHistory = 12,
  kLinePhaseMaxCandidates = 81,
  kLinePhaseMaxStepWork = 64
};

// ORIGINAL recorded main line in its own frame, ordered by original progress.
// Never substitute generated/shortcut route geometry or simulator truth.
typedef struct {
  float s_m, x_m, y_m;
} LinePhaseVertex;

typedef struct {
  float x_m, y_m, heading_rad, distance_m;  // Actual sensor-only odometry.
  float sensor_x_m, observed_y_m;  // Real main-line point in body frame.
  uint64_t pose_us, observed_us;
  bool valid, main_reliable;
} LinePhaseSample;

// Axle pose at the OLDEST sample: original-line phase, offset along the left
// normal, body yaw relative to that original segment's tangent. All three are
// hypotheses; no implicit lateral=0 / yaw=0 constraint or map-yaw observation.
typedef struct {
  float phase_m, lateral_m, yaw_rad;
} LinePhaseHypothesis;

typedef struct {
  // Full original-progress association interval around phase + measured
  // signed distance since oldest sample. Must include the real sensor offset
  // and motion uncertainty. Missing original geometry never clips to an end.
  float association_half_window_m, sensor_half_width_m;
  float max_rms_m, ambiguity_mse_m2;
  float phase_resolution_m, lateral_resolution_m, yaw_resolution_rad;
  uint32_t max_age_us, max_history_us, max_gap_us, max_solve_us;
} LinePhaseConfig;

typedef enum {
  kLinePhasePending,
  kLinePhaseCandidateSetFit,  // Only ranks supplied finite hypotheses.
  kLinePhaseAmbiguous,
  kLinePhasePoorFit,
  kLinePhaseWindowIncomplete,
  kLinePhaseBranchAmbiguous,
  kLinePhaseInvalid,
  kLinePhaseStale,
  kLinePhaseMissing
} LinePhaseReason;

typedef enum {
  kLinePhaseUnscored,
  kLinePhaseScored,
  kLinePhaseOutsideWindow,
  kLinePhaseNoIntersection,
  kLinePhaseMultipleIntersections,
  kLinePhaseNumeric
} LinePhaseCandidateReason;

typedef struct {
  float mse_m2;
  LinePhaseCandidateReason reason;
} LinePhaseCandidate;

typedef struct {
  LinePhaseReason reason;
  uint64_t observation_start_us, observation_end_us, begun_us, evaluated_at_us;
  uint32_t work_done, segment_checks;
  float best_rms_m, next_mse_m2;
  // Extents of supplied candidates within best MSE + ambiguity_mse_m2.
  // These are NOT confidence bounds or bounds outside the supplied grid.
  LinePhaseHypothesis minimum, maximum;
  uint8_t best_index, near_count, scored_count;
  bool complete, window_incomplete, branch_ambiguous;
} LinePhaseReport;

typedef struct {
  const LinePhaseVertex* vertices;
  const LinePhaseSample* history;
  const LinePhaseHypothesis* hypotheses;
  uint8_t vertex_count, history_count, hypothesis_count;
  bool original_line_valid;
} LinePhaseInput;

typedef struct {
  LinePhaseInput input;
  LinePhaseConfig config;
  LinePhaseCandidate candidates[kLinePhaseMaxCandidates];
  LinePhaseReport report;
  float rotation_c, rotation_s, anchor_x_m, anchor_y_m;
  float body_x_m, body_y_m, body_c, body_s;
  float association_min_m, association_max_m;
  float intersection_y_m, intersection_s_m, previous_s_m, sum_squared_m2;
  float best_mse_m2;
  uint8_t candidate, sample, segment, stage, reduce, best_index;
  bool have_previous, active, numeric_invalid;
} LinePhase;

_Static_assert(sizeof(LinePhase) <= 1280, "line phase job budget");
_Static_assert(sizeof(LinePhase) +
                       kLinePhaseMaxVertices * sizeof(LinePhaseVertex) +
                       kLinePhaseMaxHistory * sizeof(LinePhaseSample) +
                       kLinePhaseMaxCandidates * sizeof(LinePhaseHypothesis) <=
                   4096,
               "line phase job plus full caller arrays budget");

// Diagnostic foundation ONLY: no correction output, commands, heap, I/O or
// route-follow state. Begin clears old results even on invalid/missing input.
// Arrays must remain immutable/alive until complete or restarted. Caller owns
// acquisition coherence and supplies genuine original-line validity. History
// requires >=3 ordered, fresh, time-aligned reliable observations. Inertial /
// encoder odometry is motion prediction, never independent position evidence.
bool LinePhaseBegin(LinePhase* job, const LinePhaseConfig* config,
                    const LinePhaseInput* input, uint64_t now_us);
// Bounded incremental work; budget must be 1..64. One unit is a segment check
// or a constant-work setup/finalize/reduction. No whole-solve MCU call. Read
// report.complete; an unfinished job stays Pending and exposes no best fit.
// Worst case <= candidates*(segments + history*(segments+2)+2) + 2*candidates
// work units. This is an operation bound, NOT a measured MCU timing guarantee.
// now_us must remain monotonic. A solve deadline or expired optical evidence
// ends the job as Stale, clearing any best candidate. Whole maximum-size jobs
// may exceed the deadline; reduce the grid/history or decline to evaluate.
bool LinePhaseStep(LinePhase* job, uint8_t work_budget, uint64_t now_us);
// A completed diagnostic snapshot can expire after its last Step. Check at
// consumption time; a retained result is never automatically current.
bool LinePhaseCurrent(const LinePhase* job, uint64_t now_us);

// A unique sampled minimum NEVER proves observability between/outside supplied
// hypotheses. Supply lateral/yaw alternatives as well as phase alternatives;
// straight/constant-arc/repeating/branch cases must remain unresolved. A future
// estimator needs sensitivity/coverage validation before any control adoption.

#endif  // HUIYA_CORE_INC_LINE_PHASE_H_
