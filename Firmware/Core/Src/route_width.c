#include "route_width.h"

#include <math.h>

#include "route_memory.h"

typedef struct {
  RoutePathPoint value;
  RoutePathPoint scratch;  // Gradient, then the pre-trial displacement.
  float inverse_diagonal, lower1;
} WidthWork;
// Stopped planner only; shared static workspace, not reentrant.
static WidthWork work[HUIYA_ROUTE_POINTS]
    __attribute__((section(".axisram"), used, aligned(32)));
_Static_assert(sizeof(work) == 196608, "Width workspace stays within 192 KiB");
const size_t kRouteWidthWorkspaceBytes = sizeof(work);

static const float kUnitM = .00001f;
static const float kGeometryGuardM = .00004f;
static const float kTransitionM = .12f;

static float Length(float x, float y) { return sqrtf(x * x + y * y); }
static float Clamp(float v, float lo, float hi) {
  return fmaxf(lo, fminf(hi, v));
}
bool RouteWidthConfigValid(const RouteSmoothConfig* c) {
  return c != NULL && isfinite(c->body_width_m) && c->body_width_m >= .02f &&
         c->body_width_m <= .25f && isfinite(c->body_depth_m) &&
         c->body_depth_m >= .01f && c->body_depth_m <= c->body_width_m &&
         isfinite(c->line_width_m) && c->line_width_m >= .005f &&
         c->line_width_m <= .05f && isfinite(c->position_margin_m) &&
         c->position_margin_m >= .001f &&
         c->position_margin_m + kGeometryGuardM <
             (c->body_depth_m + c->line_width_m) * .5f &&
         isfinite(c->max_offset_m) && c->max_offset_m >= 0 &&
         c->max_offset_m <= .125f && isfinite(c->marker_lock_m) &&
         c->marker_lock_m >= .025f && c->marker_lock_m <= 1 &&
         isfinite(c->smoothing_span_m) && c->smoothing_span_m >= .02f &&
         c->smoothing_span_m <= 1 && c->iterations > 0 && c->iterations <= 1000;
}
static bool Tangent(RoutePathPoint a, RoutePathPoint b, RoutePathPoint* u) {
  const float dx = b.x_m - a.x_m, dy = b.y_m - a.y_m;
  const float n = Length(dx, dy);
  if (!isfinite(n) || n < kRouteStraightMinStepM || n > .2f) {
    return false;
  }
  *u = (RoutePathPoint){dx / n, dy / n};
  return true;
}
static float SpineDistance(RoutePathPoint d, RoutePathPoint u, float half) {
  const float x = d.x_m * u.x_m + d.y_m * u.y_m;
  const float y = -d.x_m * u.y_m + d.y_m * u.x_m;
  return Length(x, fmaxf(0, fabsf(y) - half));
}
static bool VertexMargin(const RoutePath* p, const RouteSmoothConfig* c,
                         size_t i, float* margin) {
  const RoutePathPoint q = RoutePathAt(p, i), base = p->points[i];
  const RoutePathPoint d = {q.x_m - base.x_m, q.y_m - base.y_m};
  RoutePathPoint a = {0}, b = {0};
  if (i && !Tangent(RoutePathAt(p, i - 1), q, &a)) {
    return false;
  }
  if (i + 1 < p->count && !Tangent(q, RoutePathAt(p, i + 1), &b)) {
    return false;
  }
  if (!i) {
    a = b;
  }
  if (i + 1 == p->count) {
    b = a;
  }
  const float half = (c->body_width_m - c->body_depth_m) * .5f;
  const float radius = (c->body_depth_m + c->line_width_m) * .5f;
  const float dot = Clamp(a.x_m * b.x_m + a.y_m * b.y_m, -1, 1);
  // Every intermediate heading is <= half the turn from one endpoint.
  // Distance to a fixed segment is 1-Lipschitz. Cover continuous rotation.
  const float rotation =
      Length(d.x_m, d.y_m) * sqrtf(fmaxf(0, 2 * (1 - sqrtf((1 + dot) * .5f))));
  *margin = radius -
            fmaxf(SpineDistance(d, a, half), SpineDistance(d, b, half)) -
            rotation;
  return isfinite(*margin);
}
bool RouteWidthCheck(const RoutePath* path, const RouteSmoothConfig* config,
                     float* min_margin_m) {
  if (!RouteWidthConfigValid(config) || path == NULL || !path->ready ||
      path->points == NULL || path->count < 3 || min_margin_m == NULL) {
    return false;
  }
  *min_margin_m = 1;
  for (size_t i = 0; i < path->count; ++i) {
    float margin;
    if (!VertexMargin(path, config, i, &margin)) {
      return false;
    }
    *min_margin_m = fminf(*min_margin_m, margin);
  }
  // On a segment the reference-to-candidate vector is linear. Distance to a
  // capsule spine is convex: endpoints bound the whole interior. Vertex
  // rotation is bounded above. No unrelated nearest branch is substituted.
  return *min_margin_m >= config->position_margin_m + kGeometryGuardM;
}
static float LocalLimit(const RoutePath* path, const RouteSmoothConfig* c,
                        size_t i, size_t event, float previous_gate) {
  const RouteRecord* r = path->source;
  const float s = r->points[i].distance_m;
  float clearance = fminf(s - r->points[0].distance_m,
                          r->points[path->count - 1].distance_m - s);
  if (event < r->event_count) {
    clearance = fminf(
        clearance, fabsf(r->events[event].position_m - s) - c->marker_lock_m);
  }
  // Corner events correct progress when observed; they do not require the
  // axle to visit the old centreline. Start/finish gates do remain anchored.
  if (isfinite(previous_gate)) {
    clearance = fminf(clearance, fabsf(previous_gate - s) - c->marker_lock_m);
  }
  const float t = Clamp(clearance / kTransitionM, 0, 1);
  return c->max_offset_m * t * t * t * (10 + t * (-15 + 6 * t));
}
static bool Fixed(const RoutePath* path, const RouteSmoothConfig* c, size_t i,
                  size_t event, float previous_gate) {
  const float limit = LocalLimit(path, c, i, event, previous_gate);
  const float x = (float)path->shifts[i].x_units * kUnitM;
  const float y = (float)path->shifts[i].y_units * kUnitM;
  const float offset2 = x * x + y * y;
  const float active = fmaxf(0, limit - 5 * kUnitM);
  // Freeze active offset bounds, allowing free interior points to keep moving.
  return limit <= 2 * kUnitM ||
         (offset2 > 4 * kUnitM * kUnitM && offset2 >= active * active);
}
static RoutePathPoint Project(RoutePathPoint d, RoutePathPoint u,
                              const RouteSmoothConfig* c, float limit) {
  const float half = (c->body_width_m - c->body_depth_m) * .5f;
  const float radius = (c->body_depth_m + c->line_width_m) * .5f -
                       c->position_margin_m - kGeometryGuardM;
  float x = d.x_m * u.x_m + d.y_m * u.y_m;
  float y = -d.x_m * u.y_m + d.y_m * u.x_m;
  const float spine_y = Clamp(y, -half, half);
  const float n = Length(x, y - spine_y);
  if (n > radius) {
    x *= radius / n;
    y = spine_y + (y - spine_y) * radius / n;
  }
  d = (RoutePathPoint){x * u.x_m - y * u.y_m, x * u.y_m + y * u.x_m};
  const float offset = Length(d.x_m, d.y_m);
  if (offset > limit) {
    d.x_m *= limit / offset;
    d.y_m *= limit / offset;
  }
  return d;
}
static float Segment(const RoutePath* path, size_t i, float spacing) {
  const RoutePathPoint a = RoutePathAt(path, i - 1), b = RoutePathAt(path, i);
  return fmaxf(.2f, Length(b.x_m - a.x_m, b.y_m - a.y_m) / spacing);
}
static RoutePathShift Quantize(RoutePathPoint d) {
  return (RoutePathShift){(int16_t)lroundf(d.x_m / kUnitM),
                          (int16_t)lroundf(d.y_m / kUnitM)};
}
static void AddGradient(size_t i, float x, float y) {
  work[i].scratch.x_m += x;
  work[i].scratch.y_m += y;
}
static bool GradientPoint(const RoutePath* path, size_t i, float weight) {
  const RoutePathPoint a = RoutePathAt(path, i - 1), b = RoutePathAt(path, i);
  RoutePathPoint u;
  if (!Tangent(a, b, &u)) {
    return false;
  }
  AddGradient(i - 1, -u.x_m, -u.y_m);
  AddGradient(i, u.x_m, u.y_m);
  if (i + 1 == path->count) {
    return true;
  }
  const RoutePathPoint c = RoutePathAt(path, i + 1);
  RoutePathPoint v;
  if (!Tangent(b, c, &v)) {
    return false;
  }
  const float l = Length(b.x_m - a.x_m, b.y_m - a.y_m);
  const float r = Length(c.x_m - b.x_m, c.y_m - b.y_m);
  const float h = (l + r) * .5f;
  const float dx = u.x_m - v.x_m, dy = u.y_m - v.y_m;
  const float angle = dx * dx + dy * dy;
  const float k2 = angle / (h * h);
  const float angular = weight * (1 + 2 * weight * k2) / h;
  const float radial = weight * k2 * (1 + 3 * weight * k2) * .5f;
  const float gu = 2 * angular * (-dx * u.y_m + dy * u.x_m) / l;
  const float gv = 2 * angular * (dx * v.y_m - dy * v.x_m) / r;
  const float gx = -gu * u.y_m - radial * u.x_m;
  const float gy = gu * u.x_m - radial * u.y_m;
  const float hx = -gv * v.y_m - radial * v.x_m;
  const float hy = gv * v.x_m - radial * v.y_m;
  AddGradient(i - 1, -gx, -gy);
  AddGradient(i, gx - hx, gy - hy);
  AddGradient(i + 1, hx, hy);
  return true;
}
static bool ProjectPoint(RouteWidthBuilder* b, size_t i) {
  RoutePath* path = b->path;
  const RouteSmoothConfig* c = &b->config;
  RoutePathShift* shifts = b->shifts;
  const RoutePathPoint q = work[i].value, base = path->points[i];
  const size_t lo = i ? i - 1 : i, hi = i + 1 < path->count ? i + 1 : i;
  RoutePathPoint u;
  if (!Tangent(work[lo].value, work[hi].value, &u)) {
    if (!Tangent(path->points[lo], path->points[hi], &u)) {
      return false;
    }
  }
  RoutePathPoint d = {q.x_m - base.x_m, q.y_m - base.y_m};
  RoutePathPoint before = u, after = u;
  if (i) {
    (void)Tangent(work[i - 1].value, q, &before);
  }
  if (i + 1 < path->count) {
    (void)Tangent(q, work[i + 1].value, &after);
  }
  const float dot =
      Clamp(before.x_m * after.x_m + before.y_m * after.y_m, -1, 1);
  const float bound = LocalLimit(path, c, i, b->event, b->previous_gate);
  const float rotation = fminf(Length(d.x_m, d.y_m), bound) *
                         sqrtf(fmaxf(0, 2 * (1 - sqrtf((1 + dot) * .5f))));
  RouteSmoothConfig inset = *c;
  inset.position_margin_m =
      fminf(c->position_margin_m + rotation + .001f,
            (c->body_depth_m + c->line_width_m) * .5f - .0001f);
  const float limit = fmaxf(0, bound - 2 * kUnitM);
  d = Project(Project(Project(d, u, &inset, limit), before, &inset, limit),
              after, &inset, limit);
  const RoutePathShift next = Quantize(d), old = shifts[i];
  work[i].scratch = (RoutePathPoint){(float)old.x_units * kUnitM,
                                     (float)old.y_units * kUnitM};
  b->changed += next.x_units != old.x_units || next.y_units != old.y_units;
  b->movement =
      fmaxf(b->movement, kUnitM * Length((float)next.x_units - old.x_units,
                                         (float)next.y_units - old.y_units));
  shifts[i] = next;
  return true;
}

enum {
  kWidthEvents,
  kWidthStraight,
  kWidthPoints,
  kWidthClear,
  kWidthInitialize,
  kWidthEnergyBegin,
  kWidthEnergy,
  kWidthInitialEnergy,
  kWidthIteration,
  kWidthEventAdvance,
  kWidthFactor,
  kWidthGradientClear,
  kWidthGradient,
  kWidthGradientScale,
  kWidthSolveForward,
  kWidthSolveBackward,
  kWidthProjectPeak,
  kWidthProjectAbsolute,
  kWidthProject,
  kWidthProjectSave,
  kWidthTrial,
  kWidthTrialEnergy,
  kWidthCheckBegin,
  kWidthCheck,
  kWidthTrialCheck,
  kWidthBlend,
  kWidthAfterBlend,
  kWidthAfterIteration,
  kWidthRefinedEnergy,
  kWidthFinishIterations,
  kWidthRepairBegin,
  kWidthRepair,
  kWidthRepairScale,
  kWidthFinalCheck,
  kWidthRepairFailed,
  kWidthMetrics
};
static RouteWidthBuilder* owner;
static void WidthFail(RouteWidthBuilder* b) {
  b->status = kRouteWidthInvalid;
  b->result->ready = false;
  b->path->shifts = NULL;
  if (owner == b) {
    owner = NULL;
  }
}
void RouteWidthCancel(RouteWidthBuilder* b) {
  if (b != NULL && owner == b && b->status == kRouteWidthRunning) {
    WidthFail(b);
    b->status = kRouteWidthCancelled;
  }
}
bool RouteWidthBegin(RouteWidthBuilder* b, RoutePath* path,
                     const RouteSmoothConfig* c, RoutePathShift* shifts,
                     size_t capacity, RouteSmoothResult* result) {
  // Reject a second job without touching either job's live workspace/results.
  if (b == NULL || owner != NULL) {
    return false;
  }
  *b = (RouteWidthBuilder){.status = kRouteWidthInvalid};
  if (path == NULL || result == NULL) {
    return false;
  }
  *result = (RouteSmoothResult){.width_mode = true};
  path->shifts = NULL;
  path->shift_unit_m = kUnitM;
  if (!RouteWidthConfigValid(c) || !path->ready || path->points == NULL ||
      path->source == NULL || path->source->points == NULL || shifts == NULL ||
      path->count < 3 || path->count > capacity ||
      path->count > HUIYA_ROUTE_POINTS ||
      path->count != path->source->point_count ||
      (path->source->event_count && path->source->events == NULL)) {
    return false;
  }
  b->path = path;
  b->shifts = shifts;
  b->result = result;
  b->config = *c;
  b->status = kRouteWidthRunning;
  owner = b;
  return true;
}
static void EventsBegin(RouteWidthBuilder* b, unsigned after) {
  b->event = 0;
  b->previous_gate = -INFINITY;
  b->index = 0;
  b->event_phase = after;
  b->phase = kWidthEventAdvance;
}
static void EnergyBegin(RouteWidthBuilder* b, unsigned after) {
  b->energy_phase = after;
  b->phase = kWidthEnergyBegin;
}
static void CheckBegin(RouteWidthBuilder* b, unsigned after) {
  b->check_phase = after;
  b->phase = kWidthCheckBegin;
}
RouteWidthStatus RouteWidthStep(RouteWidthBuilder* b, size_t budget) {
  if (b == NULL) {
    return kRouteWidthInvalid;
  }
  b->last_work = 0;
  if (b->status != kRouteWidthRunning || owner != b) {
    return b->status;
  }
  RoutePath* path = b->path;
  const RouteRecord* r = path->source;
  const RouteSmoothConfig* c = &b->config;
  RouteSmoothResult* result = b->result;
  RoutePathShift* shifts = b->shifts;
  const size_t n = path->count;
  const uint64_t reserve = n * 8;
  while (b->last_work < budget && b->status == kRouteWidthRunning) {
    ++b->last_work;
    ++b->total_work;
    const size_t i = b->index;
    switch (b->phase) {
      case kWidthPoints: {
        // The same check the straightening made on every row it wrote.
        if (!RouteStraightRowValid(i ? &path->points[i - 1] : NULL,
                                   path->points[i]) ||
            !isfinite(r->points[i].distance_m) ||
            (i && r->points[i].distance_m <= r->points[i - 1].distance_m)) {
          WidthFail(b);
          break;
        }
        if (++b->index == n) {
          // The line as measured, before the straightening moved it.
          result->original_length_m = b->straight.measured_length_m;
          b->index = 0;
          b->phase = kWidthClear;
        }
        break;
      }
      case kWidthEvents:
        if (i < r->event_count) {
          if (!isfinite(r->events[i].position_m) ||
              (i && r->events[i].position_m < r->events[i - 1].position_m)) {
            WidthFail(b);
            break;
          }
          ++b->index;
        } else if (RouteStraightBegin(&b->straight, path, c->marker_lock_m,
                                      kTransitionM)) {
          b->index = 0;
          b->phase = kWidthStraight;
        } else {
          WidthFail(b);
        }
        break;
      case kWidthStraight: {
        const RouteStraightStatus status =
            RouteStraightStep(&b->straight, budget - b->last_work + 1);
        // This unit is already counted.
        b->last_work += b->straight.last_work - 1;
        b->total_work += b->straight.last_work - 1;
        if (status == kRouteStraightDone) {
          b->phase = kWidthPoints;
        }
        break;
      }
      case kWidthClear:
        shifts[i] = (RoutePathShift){0};
        if (++b->index == n) {
          b->phase = kWidthInitialize;
        }
        break;
      case kWidthInitialize:
        path->shifts = shifts;
        b->spacing = (r->points[n - 1].distance_m - r->points[0].distance_m) /
                     (float)(n - 1);
        if (!isfinite(b->spacing) || b->spacing < kRouteStraightMinStepM ||
            b->spacing > .2f) {
          WidthFail(b);
          break;
        }
        b->requested_weight = c->smoothing_span_m * c->smoothing_span_m / 10;
        b->weight = fminf(b->requested_weight, .001f);
        b->refining = b->requested_weight <= .001f;
        b->length_limit = INFINITY;
        b->conditioning = 1;
        result->converged = c->max_offset_m <= 2 * kUnitM;
        EnergyBegin(b, kWidthInitialEnergy);
        break;
      case kWidthEnergyBegin:
        b->energy_sum = b->length_sum = b->previous_length = 0;
        b->previous = (RoutePathPoint){0};
        b->index = 1;
        b->phase = kWidthEnergy;
        break;
      case kWidthEnergy: {
        const RoutePathPoint a = RoutePathAt(path, i - 1),
                             q = RoutePathAt(path, i);
        RoutePathPoint u;
        if (!Tangent(a, q, &u)) {
          b->energy_sum = INFINITY;
          b->phase = b->energy_phase;
          break;
        }
        const float ds = Length(q.x_m - a.x_m, q.y_m - a.y_m);
        b->length_sum += ds;
        b->energy_sum += ds;
        if (i > 1) {
          const float h = (b->previous_length + ds) * .5f;
          const float dx = b->previous.x_m - u.x_m,
                      dy = b->previous.y_m - u.y_m;
          const float a2 = dx * dx + dy * dy;
          const float k2 = a2 / (h * h);
          b->energy_sum += b->weight * k2 * (1 + b->weight * k2) * h;
        }
        b->previous = u;
        b->previous_length = ds;
        if (++b->index == n) {
          b->phase = b->energy_phase;
        }
        break;
      }
      case kWidthInitialEnergy:
        b->energy = b->energy_sum;
        b->path_length = b->length_sum;
        b->phase = kWidthIteration;
        break;
      case kWidthIteration: {
        if (result->iterations_run >= c->iterations || result->converged) {
          b->phase = kWidthFinishIterations;
          break;
        }
        if (result->point_visits + result->constraint_visits + 11 * n +
                reserve >
            c->max_point_visits) {
          result->work_limited = true;
          b->phase = kWidthFinishIterations;
          break;
        }
        const float step = .025f;
        const float tension = step / b->spacing;
        const float bending =
            8 * step * b->weight / (b->spacing * b->spacing * b->spacing);
        b->strength = b->conditioning * (sqrtf(bending) + tension * .5f);
        b->previous_fixed = true;
        EventsBegin(b, kWidthFactor);
        break;
      }
      case kWidthEventAdvance:
        if (b->event < r->event_count &&
            (r->events[b->event].kind == kRouteCorner ||
             r->events[b->event].position_m <
                 r->points[i].distance_m - c->marker_lock_m)) {
          if (r->events[b->event].kind != kRouteCorner) {
            b->previous_gate = r->events[b->event].position_m;
          }
          ++b->event;
        } else {
          b->phase = b->event_phase;
        }
        break;
      case kWidthFactor: {
        const float before = i ? b->strength / Segment(path, i, b->spacing) : 0;
        const float after =
            i + 1 < n ? b->strength / Segment(path, i + 1, b->spacing) : 0;
        // The event cursor has already advanced one bounded item at a time.
        const bool fixed = Fixed(path, c, i, b->event, b->previous_gate);
        const float diagonal = fixed ? 1 : 1 + before + after;
        const float adjacent = fixed || b->previous_fixed ? 0 : -before;
        work[i].lower1 = i ? adjacent * work[i - 1].inverse_diagonal : 0;
        work[i].inverse_diagonal = 1 / (diagonal - work[i].lower1 * adjacent);
        b->previous_fixed = fixed;
        b->phase = kWidthEventAdvance;
        if (++b->index == n) {
          b->index = 0;
          b->phase = kWidthGradientClear;
        }
        break;
      }
      case kWidthGradientClear:
        work[i].scratch = (RoutePathPoint){0};
        if (++b->index == n) {
          b->index = 1;
          b->phase = kWidthGradient;
        }
        break;
      case kWidthGradient:
        if (!GradientPoint(path, i, b->weight)) {
          WidthFail(b);
        } else if (++b->index == n) {
          EventsBegin(b, kWidthGradientScale);
        }
        break;
      case kWidthGradientScale: {
        const float factor =
            Fixed(path, c, i, b->event, b->previous_gate) ? 0 : -.025f;
        work[i].scratch.x_m *= factor;
        work[i].scratch.y_m *= factor;
        b->phase = kWidthEventAdvance;
        if (++b->index == n) {
          b->index = 0;
          b->solve_pass = 0;
          b->phase = kWidthSolveForward;
        }
        break;
      }
      case kWidthSolveForward: {
        RoutePathPoint value = b->solve_pass ? work[i].value : work[i].scratch;
        if (i) {
          value.x_m -= work[i].lower1 * work[i - 1].value.x_m;
          value.y_m -= work[i].lower1 * work[i - 1].value.y_m;
        }
        work[i].value = value;
        if (++b->index == n) {
          b->index = n - 1;
          b->phase = kWidthSolveBackward;
        }
        break;
      }
      case kWidthSolveBackward: {
        RoutePathPoint value = {work[i].value.x_m * work[i].inverse_diagonal,
                                work[i].value.y_m * work[i].inverse_diagonal};
        if (i + 1 < n) {
          value.x_m -= work[i + 1].lower1 * work[i + 1].value.x_m;
          value.y_m -= work[i + 1].lower1 * work[i + 1].value.y_m;
        }
        work[i].value = value;
        if (i) {
          --b->index;
        } else if (++b->solve_pass < 2) {
          b->phase = kWidthSolveForward;
        } else {
          result->point_visits += 9 * n;
          b->peak = 0;
          b->phase = kWidthProjectPeak;
        }
        break;
      }
      case kWidthProjectPeak:
        if (!isfinite(work[i].value.x_m) || !isfinite(work[i].value.y_m)) {
          WidthFail(b);
          break;
        }
        b->peak = fmaxf(b->peak, Length(work[i].value.x_m, work[i].value.y_m));
        if (++b->index == n) {
          b->scale = b->peak > .005f ? .005f / b->peak : 1;
          b->index = 0;
          b->phase = kWidthProjectAbsolute;
        }
        break;
      case kWidthProjectAbsolute: {
        const RoutePathPoint z = RoutePathAt(path, i);
        work[i].value.x_m = z.x_m + b->scale * work[i].value.x_m;
        work[i].value.y_m = z.y_m + b->scale * work[i].value.y_m;
        if (++b->index == n) {
          b->changed = 0;
          b->movement = 0;
          EventsBegin(b, kWidthProject);
        }
        break;
      }
      case kWidthProject:
        if (!ProjectPoint(b, i)) {
          WidthFail(b);
          break;
        }
        b->phase = kWidthEventAdvance;
        if (++b->index == n) {
          b->index = 0;
          b->phase = kWidthProjectSave;
        }
        break;
      case kWidthProjectSave:
        work[i].value = (RoutePathPoint){(float)shifts[i].x_units * kUnitM,
                                         (float)shifts[i].y_units * kUnitM};
        if (++b->index == n) {
          b->fraction = 1;
          b->valid = false;
          b->trial = 0;
          b->phase = kWidthTrial;
        }
        break;
      case kWidthTrial:
        if (result->point_visits + result->constraint_visits + 2 * n + reserve >
            c->max_point_visits) {
          result->work_limited = true;
          b->fraction = 0;
          b->index = 0;
          b->next_phase = kWidthAfterIteration;
          b->phase = kWidthBlend;
          b->changed = 0;
        } else {
          EnergyBegin(b, kWidthTrialEnergy);
        }
        break;
      case kWidthTrialEnergy:
        b->next_energy = b->energy_sum;
        b->next_length = b->length_sum;
        CheckBegin(b, kWidthTrialCheck);
        break;
      case kWidthCheckBegin:
        result->min_overlap_margin_m = 1;
        b->check_valid = true;
        b->index = 0;
        b->phase = kWidthCheck;
        break;
      case kWidthCheck: {
        float margin;
        if (!VertexMargin(path, c, i, &margin)) {
          b->check_valid = false;
          b->phase = b->check_phase;
          break;
        }
        result->min_overlap_margin_m =
            fminf(result->min_overlap_margin_m, margin);
        if (++b->index == n) {
          b->check_valid = result->min_overlap_margin_m >=
                           c->position_margin_m + kGeometryGuardM;
          b->phase = b->check_phase;
        }
        break;
      }
      case kWidthTrialCheck:
        result->point_visits += n;
        result->constraint_visits += n;
        if (isfinite(b->next_energy) && b->next_energy <= b->energy &&
            b->check_valid && b->next_length <= b->length_limit) {
          b->energy = b->next_energy;
          b->path_length = b->next_length;
          b->valid = true;
          b->phase = kWidthAfterIteration;
        } else {
          b->fraction *= .5f;
          b->index = 0;
          b->next_phase = kWidthAfterBlend;
          b->phase = kWidthBlend;
        }
        break;
      case kWidthBlend: {
        const RoutePathPoint a = work[i].scratch, value = work[i].value;
        shifts[i] = Quantize(
            (RoutePathPoint){a.x_m + b->fraction * (value.x_m - a.x_m),
                             a.y_m + b->fraction * (value.y_m - a.y_m)});
        if (++b->index == n) {
          b->phase = b->next_phase;
        }
        break;
      }
      case kWidthAfterBlend:
        if (++b->trial < 8) {
          b->phase = kWidthTrial;
        } else {
          b->fraction = 0;
          b->index = 0;
          b->changed = 0;
          b->next_phase = kWidthAfterIteration;
          b->phase = kWidthBlend;
        }
        break;
      case kWidthAfterIteration:
        result->updates += b->changed;
        ++result->iterations_run;
        result->converged = b->valid && b->changed == 0;
        result->stalled = !b->valid && !result->work_limited;
        result->last_trial_step_m = b->movement;
        if (!b->refining && !result->work_limited &&
            (result->stalled || result->converged ||
             result->iterations_run >= c->iterations / 2 ||
             result->point_visits + result->constraint_visits >=
                 c->max_point_visits / 2)) {
          b->refining = true;
          b->length_limit = b->path_length * 1.05f;
          b->weight = b->requested_weight;
          b->conditioning = 1;
          b->rejected_directions = 0;
          EnergyBegin(b, kWidthRefinedEnergy);
        } else if (b->refining && result->stalled &&
                   b->rejected_directions < 4) {
          ++b->rejected_directions;
          b->conditioning *= .25f;
          result->stalled = false;
          b->phase = kWidthIteration;
        } else {
          b->phase = result->stalled || result->work_limited
                         ? kWidthFinishIterations
                         : kWidthIteration;
        }
        break;
      case kWidthRefinedEnergy:
        b->energy = b->energy_sum;
        b->path_length = b->length_sum;
        result->point_visits += n;
        result->stalled = result->converged = false;
        b->phase = kWidthIteration;
        break;
      case kWidthFinishIterations:
        if (result->iterations_run) {
          b->repair_pass = 0;
          b->phase = kWidthRepairBegin;
        } else {
          CheckBegin(b, kWidthFinalCheck);
        }
        break;
      case kWidthRepairBegin:
        b->index = 0;
        b->check_valid = true;
        b->phase = kWidthRepair;
        break;
      case kWidthRepair: {
        if (result->point_visits + result->constraint_visits >=
            c->max_point_visits) {
          result->work_limited = true;
          WidthFail(b);
          break;
        }
        ++result->constraint_visits;
        float margin;
        if (!VertexMargin(path, c, i, &margin)) {
          result->min_overlap_margin_m = -1;
          WidthFail(b);
          break;
        }
        b->check_valid =
            b->check_valid && margin >= c->position_margin_m + kGeometryGuardM;
        if (++b->index == n) {
          if (b->check_valid) {
            CheckBegin(b, kWidthFinalCheck);
          } else {
            b->index = 0;
            b->phase = kWidthRepairScale;
          }
        }
        break;
      }
      case kWidthRepairScale:
        shifts[i].x_units = (int16_t)((float)shifts[i].x_units * .75f);
        shifts[i].y_units = (int16_t)((float)shifts[i].y_units * .75f);
        if (++b->index == n) {
          if (++b->repair_pass < 8) {
            b->phase = kWidthRepairBegin;
          } else {
            CheckBegin(b, kWidthRepairFailed);
          }
        }
        break;
      case kWidthRepairFailed:
        WidthFail(b);
        break;
      case kWidthFinalCheck:
        if (!b->check_valid) {
          WidthFail(b);
        } else {
          b->index = 0;
          b->phase = kWidthMetrics;
        }
        break;
      case kWidthMetrics:
        result->max_offset_m = fmaxf(result->max_offset_m,
                                     Length((float)shifts[i].x_units * kUnitM,
                                            (float)shifts[i].y_units * kUnitM));
        if (i) {
          const RoutePathPoint a = RoutePathAt(path, i - 1),
                               q = RoutePathAt(path, i);
          result->candidate_length_m += Length(q.x_m - a.x_m, q.y_m - a.y_m);
        }
        if (++b->index == n) {
          result->ready = true;
          b->status = kRouteWidthDone;
          owner = NULL;
        }
        break;
      default:
        WidthFail(b);
        break;
    }
  }
  return b->status;
}
bool RouteWidthSmooth(RoutePath* path, const RouteSmoothConfig* config,
                      RoutePathShift* shifts, size_t capacity,
                      RouteSmoothResult* result) {
  RouteWidthBuilder builder;
  if (!RouteWidthBegin(&builder, path, config, shifts, capacity, result)) {
    return false;
  }
  while (RouteWidthStep(&builder, 256) == kRouteWidthRunning) {
  }
  return builder.status == kRouteWidthDone;
}
