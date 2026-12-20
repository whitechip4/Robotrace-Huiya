#ifndef HUIYA_CORE_INC_ROUTE_SMOOTH_H_
#define HUIYA_CORE_INC_ROUTE_SMOOTH_H_
#include "route_path.h"

typedef struct {
  float max_offset_m;
  float body_radius_m;  // Disc guaranteed inside the projected body footprint.
  float line_width_m;
  float position_margin_m;
  float marker_lock_m;
  uint32_t iterations;
  uint32_t max_point_visits;  // Complete sweeps only; zero keeps the reference.
  float body_width_m;         // Zero selects legacy disc mode.
  float body_depth_m;      // Centered transverse capsule diameter, not a box.
  float smoothing_span_m;  // Bending regularization length scale.
} RouteSmoothConfig;
typedef struct {
  float original_length_m, candidate_length_m, max_offset_m;
  uint32_t updates;
  uint32_t iterations_run;
  uint64_t point_visits;
  uint64_t constraint_visits;  // Width mode: includes bounded full-path checks.
  bool converged;     // No quantized updates; not proof of a global optimum.
  bool work_limited;  // Work budget exhausted; not a wall-clock deadline.
  bool ready;
  float min_overlap_margin_m;
  float last_trial_step_m;  // Last trial movement, before line search.
  bool stalled;  // No energy-decreasing feasible step at current resolution.
  bool width_mode;
} RouteSmoothResult;
extern const RouteSmoothConfig kRouteSmoothDefaultConfig;
// Width-mode geometry of the Huiya chassis.
RouteSmoothConfig RouteSmoothHuiyaShape(void);
// Stopped work only. Generates a constrained path. Metrics do not reject it.
// Failure detaches shifts; callers must refuse preparation, not change mode.
// Segment interpolation has the same correspondence to the reference line,
// so endpoint displacement bounds also bound every point between endpoints.
bool RouteSmooth(RoutePath* path, const RouteSmoothConfig* config,
                 RoutePathShift* shifts, size_t capacity,
                 RouteSmoothResult* result);
#endif  // HUIYA_CORE_INC_ROUTE_SMOOTH_H_
