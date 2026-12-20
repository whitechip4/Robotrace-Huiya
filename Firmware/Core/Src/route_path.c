#include "route_path.h"

#include <math.h>

static const float kMaxGapM = .25f;
static const float kMaxPositionM = 100;
enum {
  kPathValidate,
  kPathInitialize,
  kPathObserve,
  kPathInterpolate,
  kPathPublish
};
bool RoutePathObservation(const RoutePoint* q, float after_m, float* distance_m,
                          RoutePathPoint* point) {
  if (q->flags != kRouteLineMeasured) {
    return false;
  }
  float x, y;
  RoutePointLine(q, &x, &y);  // Decoded by the line-point contract.
  if (!isfinite(x) || !isfinite(y) || x < .02f || x > .25f || fabsf(y) > .15f) {
    return false;
  }
  const float curvature = 2 * y / (x * x + y * y);
  const float arc =
      fabsf(curvature) < .0001f ? x : 2 * atan2f(y, x) / curvature;
  const float distance = q->distance_m + arc;
  if (distance <= after_m + .00001f) {
    return false;
  }
  const float c = cosf(q->heading_rad), s = sinf(q->heading_rad);
  *distance_m = distance;
  *point = (RoutePathPoint){q->x_m + c * x - s * y, q->y_m + s * x + c * y};
  return true;
}
// The last row (see kRoutePathEndStepM): when it lies too close to the row
// before, it goes kRoutePathEndStepM along the row before's step, or along
// the recorded heading when that step has no direction either.
static void EndRow(RoutePathPoint* p, size_t i, float heading_rad) {
  const float dx = p[i].x_m - p[i - 1].x_m, dy = p[i].y_m - p[i - 1].y_m;
  if (sqrtf(dx * dx + dy * dy) >= kRoutePathEndStepM) {
    return;
  }
  float ux = p[i - 1].x_m - p[i - 2].x_m, uy = p[i - 1].y_m - p[i - 2].y_m;
  float n = sqrtf(ux * ux + uy * uy);
  if (!(n >= kRoutePathEndStepM)) {
    ux = cosf(heading_rad);
    uy = sinf(heading_rad);
    n = 1;
  }
  p[i] = (RoutePathPoint){p[i - 1].x_m + kRoutePathEndStepM * ux / n,
                          p[i - 1].y_m + kRoutePathEndStepM * uy / n};
}
bool RoutePathBegin(RoutePathBuilder* b, RoutePath* path, const RouteRecord* r,
                    RoutePathPoint* points, size_t cap) {
  if (path != NULL) {
    *path = (RoutePath){0};
  }
  if (b == NULL) {
    return false;
  }
  *b = (RoutePathBuilder){.status = kRoutePathInvalid};
  if (path == NULL || r == NULL || points == NULL || !r->initialized ||
      !r->complete || r->phase != kRouteComplete || r->fault != kRouteNoFault ||
      r->points == NULL || r->point_count < 3 || r->point_count > cap ||
      r->point_count > r->point_capacity || !isfinite(r->start_m) ||
      !isfinite(r->goal_m) || r->goal_m <= r->start_m) {
    return false;
  }
  b->output = path;
  b->source = r;
  b->points = points;
  b->status = kRoutePathRunning;
  return true;
}
RoutePathStatus RoutePathStep(RoutePathBuilder* b, size_t budget) {
  if (b == NULL) {
    return kRoutePathInvalid;
  }
  b->last_work = 0;
  if (b->status != kRoutePathRunning) {
    return b->status;
  }
  const RouteRecord* r = b->source;
  while (b->last_work < budget && b->status == kRoutePathRunning) {
    ++b->last_work;
    ++b->total_work;
    const size_t i = b->index;
    switch (b->phase) {
      case kPathValidate: {
        const RoutePoint* q = &r->points[i];
        if (!isfinite(q->distance_m) || !isfinite(q->x_m) ||
            !isfinite(q->y_m) || !isfinite(q->heading_rad) ||
            fabsf(q->x_m) > kMaxPositionM || fabsf(q->y_m) > kMaxPositionM ||
            fabsf(q->distance_m) > 1000 || fabsf(q->heading_rad) > 10000 ||
            (i && (q->distance_m <= r->points[i - 1].distance_m ||
                   q->distance_m - r->points[i - 1].distance_m >
                       kRouteRecordMaxGapM))) {
          b->status = kRoutePathInvalid;
        } else if (++b->index == r->point_count) {
          b->phase = kPathInitialize;
        }
        break;
      }
      case kPathInitialize:
        b->left_m = r->points[0].distance_m;
        b->left = (RoutePathPoint){r->points[0].x_m, r->points[0].y_m};
        b->index = 0;
        b->phase = kPathObserve;
        break;
      case kPathObserve:
        if (b->cursor == r->point_count) {
          b->status = kRoutePathInvalid;
        } else if (RoutePathObservation(&r->points[b->cursor++], b->left_m,
                                        &b->right_m, &b->right)) {
          b->phase = kPathInterpolate;
        }
        break;
      case kPathInterpolate: {
        const float distance = r->points[i].distance_m;
        if (b->right_m < distance) {
          b->left = b->right;
          b->left_m = b->right_m;
          b->phase = kPathObserve;
          break;
        }
        const float gap = b->right_m - b->left_m;
        if (gap > kMaxGapM) {
          b->status = kRoutePathInvalid;
          break;
        }
        b->max_gap_m = fmaxf(b->max_gap_m, gap);
        const float t = (distance - b->left_m) / gap;
        b->points[i] =
            (RoutePathPoint){b->left.x_m + t * (b->right.x_m - b->left.x_m),
                             b->left.y_m + t * (b->right.y_m - b->left.y_m)};
        if (i + 1 == r->point_count) {
          EndRow(b->points, i, r->points[i].heading_rad);
        }
        if (++b->index == r->point_count) {
          b->phase = kPathPublish;
        }
        break;
      }
      case kPathPublish:
        *b->output = (RoutePath){.source = r,
                                 .points = b->points,
                                 .count = r->point_count,
                                 .max_observation_gap_m = b->max_gap_m,
                                 .ready = true};
        b->status = kRoutePathDone;
        break;
      default:
        b->status = kRoutePathInvalid;
        break;
    }
  }
  return b->status;
}
bool RoutePathBuild(RoutePath* path, const RouteRecord* source,
                    RoutePathPoint* points, size_t capacity) {
  RoutePathBuilder builder;
  if (!RoutePathBegin(&builder, path, source, points, capacity)) {
    return false;
  }
  while (RoutePathStep(&builder, 256) == kRoutePathRunning) {
  }
  return builder.status == kRoutePathDone;
}
RoutePathPoint RoutePathAt(const RoutePath* path, size_t index) {
  RoutePathPoint point = path->points[index];
  if (path->shifts != NULL) {
    const float unit = path->shift_unit_m > 0 ? path->shift_unit_m : .000001f;
    point.x_m += (float)path->shifts[index].x_units * unit;
    point.y_m += (float)path->shifts[index].y_units * unit;
  }
  return point;
}
static bool Query(const RoutePath* path, float distance_m,
                  RoutePathPoint* point, float* heading_rad, bool shifted) {
  if (path == NULL || !path->ready || point == NULL || heading_rad == NULL ||
      !isfinite(distance_m) || fabsf(distance_m) > 1000) {
    return false;
  }
  const float s = distance_m + path->source->start_m;
  size_t low = 1, high = path->count - 1;
  while (low < high) {
    const size_t middle = low + (high - low) / 2;
    if (path->source->points[middle].distance_m < s) {
      low = middle + 1;
    } else {
      high = middle;
    }
  }
  const float a = path->source->points[low - 1].distance_m;
  const float b = path->source->points[low].distance_m;
  const RoutePathPoint left =
      shifted ? RoutePathAt(path, low - 1) : path->points[low - 1];
  const RoutePathPoint right =
      shifted ? RoutePathAt(path, low) : path->points[low];
  const float dx = right.x_m - left.x_m;
  const float dy = right.y_m - left.y_m;
  float t = (s - a) / (b - a);
  if (s > b && b - a < kRoutePathEndStepM) {
    // Past a short last row: on along its direction, metre for metre (its
    // step may be far longer than its record distance, see
    // kRoutePathEndStepM). Any other last row extends as before.
    const float length = sqrtf(dx * dx + dy * dy);
    if (length > 0) {
      t = 1 + (s - b) / length;
    }
  }
  *point = (RoutePathPoint){left.x_m + t * dx, left.y_m + t * dy};
  *heading_rad = atan2f(dy, dx);
  return true;
}
bool RoutePathQuery(const RoutePath* path, float distance_m,
                    RoutePathPoint* point, float* heading_rad) {
  return Query(path, distance_m, point, heading_rad, true);
}
bool RoutePathReference(const RoutePath* path, float distance_m,
                        RoutePathPoint* point, float* heading_rad) {
  return Query(path, distance_m, point, heading_rad, false);
}
