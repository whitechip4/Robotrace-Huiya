#include "route_smooth.h"

#include <math.h>
#include <string.h>

#include "route_width.h"

static const float kQuantumM = .000001f;
static const float kRelaxation = .45f;
static const float kMaxOffsetM = .03f;
static const float kTransitionM = .2f;

const RouteSmoothConfig kRouteSmoothDefaultConfig = {
    .max_offset_m = .008f,
    .body_radius_m = .02f,
    .line_width_m = .019f,
    .position_margin_m = .01f,
    .marker_lock_m = .1f,
    .iterations = 200,
    .max_point_visits = 2400000,
    .body_depth_m = .130f,
    .smoothing_span_m = .32f};

RouteSmoothConfig RouteSmoothHuiyaShape(void) {
  RouteSmoothConfig shape = kRouteSmoothDefaultConfig;
  shape.body_width_m = .168f;
  // 60 mm. 8 mm took no shortcut; the width
  // spec's 125 mm cut so far inside a 180-degree R10 corner on the robot that
  // it looked off the course (the plan reaches the body edge, ~84 mm, with no
  // room for position error). The shared default keeps 's 8 mm
  // trial value for the older paths.
  shape.max_offset_m = .060f;
  return shape;
}

// Only for differences of validated coordinates (within +/-100 m) and
// bounded shifts. Squaring cannot overflow; this is not a general hypotf.
static float Length(float x, float y) { return sqrtf(x * x + y * y); }
bool RouteSmooth(RoutePath* path, const RouteSmoothConfig* config,
                 RoutePathShift* shifts, size_t capacity,
                 RouteSmoothResult* result) {
  if (result == NULL || path == NULL) {
    return false;
  }
  if (config != NULL && config->body_width_m != 0) {
    return RouteWidthSmooth(path, config, shifts, capacity, result);
  }
  path->shift_unit_m = kQuantumM;
  *result = (RouteSmoothResult){0};
  path->shifts = NULL;
  if (!path->ready || path->source == NULL || path->source->points == NULL ||
      path->points == NULL || shifts == NULL || path->count < 3 ||
      path->count != path->source->point_count || path->count > capacity ||
      config == NULL || !isfinite(config->max_offset_m) ||
      config->max_offset_m < 0 || config->max_offset_m > kMaxOffsetM ||
      !isfinite(config->body_radius_m) || config->body_radius_m < .001f ||
      config->body_radius_m > .2f || !isfinite(config->line_width_m) ||
      config->line_width_m < .005f || config->line_width_m > .05f ||
      !isfinite(config->position_margin_m) || config->position_margin_m < 0 ||
      !isfinite(config->marker_lock_m) || config->marker_lock_m < .025f ||
      config->marker_lock_m > 1 || config->iterations == 0 ||
      config->iterations > 1000) {
    return false;
  }
  const RouteRecord* record = path->source;
  const float envelope = config->body_radius_m + config->line_width_m * .5f -
                         config->position_margin_m;
  if (envelope <= 0 || (record->event_count && record->events == NULL)) {
    return false;
  }
  const float limit = fminf(config->max_offset_m, envelope);
  for (size_t i = 0; i < path->count; ++i) {
    const RoutePathPoint p = path->points[i];
    if (!isfinite(p.x_m) || !isfinite(p.y_m) || fabsf(p.x_m) > 100 ||
        fabsf(p.y_m) > 100 || !isfinite(record->points[i].distance_m) ||
        (i &&
         record->points[i].distance_m <= record->points[i - 1].distance_m)) {
      return false;
    }
    if (i) {
      const float length = hypotf(p.x_m - path->points[i - 1].x_m,
                                  p.y_m - path->points[i - 1].y_m);
      if (length < .0001f || length > .2f) {
        return false;
      }
      result->original_length_m += length;
    }
  }
  for (size_t i = 0; i < record->event_count; ++i) {
    if (!isfinite(record->events[i].position_m) ||
        (i &&
         record->events[i].position_m < record->events[i - 1].position_m)) {
      return false;
    }
  }
  memset(shifts, 0, path->count * sizeof(*shifts));
  path->shifts = shifts;
  result->converged = limit <= 2 * kQuantumM;
  for (uint32_t iteration = 0;
       iteration < config->iterations && limit > 2 * kQuantumM; ++iteration) {
    if (path->count - 2 > config->max_point_visits - result->point_visits) {
      result->work_limited = true;
      break;
    }
    size_t event = 0;
    uint32_t changed = 0;
    ++result->iterations_run;
    RoutePathPoint a = RoutePathAt(path, 0), b = RoutePathAt(path, 1), c;
    // Advance even for pinned/rejected points; accepted b is immediately
    // visible to the next point, preserving the Gauss-Seidel update order.
    for (size_t i = 1; i + 1 < path->count; ++i, a = b, b = c) {
      c = RoutePathAt(path, i + 1);
      ++result->point_visits;
      const float distance = record->points[i].distance_m;
      while (event < record->event_count &&
             record->events[event].position_m <
                 distance - config->marker_lock_m - kQuantumM) {
        ++event;
      }
      if (record->points[i].flags != kRouteLineMeasured ||
          (event < record->event_count &&
           fabsf(record->events[event].position_m - distance) <=
               config->marker_lock_m + kQuantumM)) {
        continue;
      }
      float clearance =
          fminf(distance - record->points[0].distance_m,
                record->points[path->count - 1].distance_m - distance);
      if (event < record->event_count) {
        clearance = fminf(clearance,
                          fabsf(record->events[event].position_m - distance) -
                              config->marker_lock_m);
      }
      if (event > 0) {
        clearance = fminf(
            clearance, fabsf(record->events[event - 1].position_m - distance) -
                           config->marker_lock_m);
      }
      const float t = fmaxf(0, fminf(1, clearance / kTransitionM));
      const float local_limit = limit * t * t * t * (10 + t * (-15 + 6 * t));
      if (local_limit <= 2 * kQuantumM) {
        continue;
      }
      const RoutePathPoint base = path->points[i];
      float dx =
          b.x_m + kRelaxation * ((a.x_m + c.x_m) * .5f - b.x_m) - base.x_m;
      float dy =
          b.y_m + kRelaxation * ((a.y_m + c.y_m) * .5f - b.y_m) - base.y_m;
      const float offset = Length(dx, dy), safe = local_limit - 2 * kQuantumM;
      if (offset > safe) {
        dx *= safe / offset;
        dy *= safe / offset;
      }
      const RoutePathShift candidate = {(int16_t)lroundf(dx / kQuantumM),
                                        (int16_t)lroundf(dy / kQuantumM)};
      if (candidate.x_units == shifts[i].x_units &&
          candidate.y_units == shifts[i].y_units) {
        continue;
      }
      const RoutePathPoint q = {
          base.x_m + (float)candidate.x_units * kQuantumM,
          base.y_m + (float)candidate.y_units * kQuantumM};
      const float ax = base.x_m - path->points[i - 1].x_m,
                  ay = base.y_m - path->points[i - 1].y_m;
      const float cx = path->points[i + 1].x_m - base.x_m,
                  cy = path->points[i + 1].y_m - base.y_m;
      if ((q.x_m - a.x_m) * ax + (q.y_m - a.y_m) * ay <
              .2f * (ax * ax + ay * ay) ||
          (c.x_m - q.x_m) * cx + (c.y_m - q.y_m) * cy <
              .2f * (cx * cx + cy * cy)) {
        continue;
      }
      const float before = Length(b.x_m - a.x_m, b.y_m - a.y_m) +
                           Length(c.x_m - b.x_m, c.y_m - b.y_m);
      const float after = Length(q.x_m - a.x_m, q.y_m - a.y_m) +
                          Length(c.x_m - q.x_m, c.y_m - q.y_m);
      if (after > before + kQuantumM * .1f) {
        continue;
      }
      shifts[i] = candidate;
      b = q;
      ++changed;
    }
    result->updates += changed;
    if (changed == 0) {
      result->converged = true;
      break;
    }
  }
  for (size_t i = 0; i < path->count; ++i) {
    result->max_offset_m = fmaxf(result->max_offset_m,
                                 hypotf((float)shifts[i].x_units * kQuantumM,
                                        (float)shifts[i].y_units * kQuantumM));
    if (i) {
      const RoutePathPoint a = RoutePathAt(path, i - 1),
                           b = RoutePathAt(path, i);
      result->candidate_length_m += hypotf(b.x_m - a.x_m, b.y_m - a.y_m);
    }
  }
  result->ready = true;
  return true;
}
