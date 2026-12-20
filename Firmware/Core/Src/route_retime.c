#include "route_retime.h"

#include <math.h>

// 経路上の車軸と先読み点の弦から、追従と同じ 2*y/|弦|² を求める。
// 先読み区間の末端だけで曲率が大きい場合も、実際の弦に沿って計画する。
static float PreviewCurvature(const void* context, const RoutePlanPoint* points,
                              size_t i, size_t right, float target_m) {
  const RoutePath* path = context;
  const RoutePathPoint q = RoutePathAt(path, i);
  const RoutePathPoint next = RoutePathAt(path, i + 1);
  const float nx = next.x_m - q.x_m, ny = next.y_m - q.y_m;
  const float nn = hypotf(nx, ny);
  if (nn == 0) {
    return 0;
  }
  float tx = nx / nn, ty = ny / nn;
  if (i != 0) {
    const RoutePathPoint before = RoutePathAt(path, i - 1);
    const float bx = q.x_m - before.x_m, by = q.y_m - before.y_m;
    const float bn = hypotf(bx, by);
    if (bn > 0) {
      tx += bx / bn;
      ty += by / bn;
    }
  }
  const RoutePathPoint a = RoutePathAt(path, right - 1);
  const RoutePathPoint b = RoutePathAt(path, right);
  const float from = points[right - 1].distance_m;
  const float t = (target_m - from) / (points[right].distance_m - from);
  const float dx = a.x_m - q.x_m + t * (b.x_m - a.x_m);
  const float dy = a.y_m - q.y_m + t * (b.y_m - a.y_m);
  const float length2 = dx * dx + dy * dy;
  return tx * dx + ty * dy > 0
             ? 2 * (tx * dy - ty * dx) / (hypotf(tx, ty) * length2)
             : 0;
}

enum {
  kRetimeBaseline,
  kRetimeArc,
  kRetimeMapSearch,
  kRetimeMapValue,
  kRetimeStart,
  kRetimeEvent,
  kRetimeShift,
  kRetimeLeft,
  kRetimeRight,
  kRetimeCurve,
  kRetimeLimit,
  kRetimePublish
};
bool RouteRetimeBegin(RouteRetimeBuilder* b, RoutePlan* plan,
                      const RoutePath* path, const RoutePlanConfig* config,
                      RoutePlanPoint* points, size_t capacity,
                      float* event_progress_m, size_t event_capacity) {
  if (plan != NULL) {
    *plan = (RoutePlan){0};
  }
  if (b == NULL) {
    return false;
  }
  *b = (RouteRetimeBuilder){.status = kRouteRetimeInvalid};
  if (plan == NULL || path == NULL || !path->ready || path->source == NULL ||
      path->points == NULL || path->count != path->source->point_count ||
      event_progress_m == NULL || event_capacity < path->source->event_count ||
      !RoutePlanBegin(&b->plan_builder, &b->candidate, path->source, config,
                      points, capacity)) {
    return false;
  }
  b->output = plan;
  b->path = path;
  b->config = *config;
  b->points = points;
  b->capacity = capacity;
  b->event_progress_m = event_progress_m;
  b->status = kRouteRetimeRunning;
  return true;
}
static void MapBegin(RouteRetimeBuilder* b, float raw, unsigned after) {
  b->map_raw_m = raw;
  b->map_left = 1;
  b->map_right = b->path->count - 1;
  b->map_phase = after;
  b->phase = kRetimeMapSearch;
}
RouteRetimeStatus RouteRetimeStep(RouteRetimeBuilder* b, size_t budget) {
  if (b == NULL) {
    return kRouteRetimeInvalid;
  }
  b->last_work = 0;
  if (b->status != kRouteRetimeRunning) {
    return b->status;
  }
  const RoutePath* path = b->path;
  const RouteRecord* r = path->source;
  const RoutePlanConfig* c = &b->config;
  RoutePlanPoint* points = b->points;
  const size_t n = path->count;
  while (b->last_work < budget && b->status == kRouteRetimeRunning) {
    if (b->phase == kRetimeBaseline || b->phase == kRetimeLimit) {
      const RoutePlanBuildStatus status =
          RoutePlanStep(&b->plan_builder, budget - b->last_work);
      b->last_work += b->plan_builder.last_work;
      b->total_work += b->plan_builder.last_work;
      if (status != kRoutePlanBuildRunning && status != kRoutePlanBuildDone) {
        b->status = kRouteRetimeInvalid;
      } else if (status == kRoutePlanBuildDone) {
        b->candidate.ready = false;
        b->phase = b->phase == kRetimeBaseline ? kRetimeArc : kRetimePublish;
        b->index = 0;
      }
      continue;
    }
    ++b->last_work;
    ++b->total_work;
    const size_t i = b->index;
    switch (b->phase) {
      case kRetimeArc: {
        const RoutePathPoint q = RoutePathAt(path, i);
        if (!isfinite(q.x_m) || !isfinite(q.y_m) || fabsf(q.x_m) > 100 ||
            fabsf(q.y_m) > 100) {
          b->status = kRouteRetimeInvalid;
          break;
        }
        if (i) {
          const RoutePathPoint before = RoutePathAt(path, i - 1);
          const float ds = hypotf(q.x_m - before.x_m, q.y_m - before.y_m);
          if (ds < .0001f || ds > .2f) {
            b->status = kRouteRetimeInvalid;
            break;
          }
          b->length_m += ds;
        }
        points[i] = (RoutePlanPoint){.distance_m = b->length_m};
        if (++b->index == n) {
          MapBegin(b, r->start_m, kRetimeStart);
        }
        break;
      }
      case kRetimeMapSearch:
        if (b->map_left < b->map_right) {
          const size_t middle = b->map_left + (b->map_right - b->map_left) / 2;
          if (r->points[middle].distance_m < b->map_raw_m) {
            b->map_left = middle + 1;
          } else {
            b->map_right = middle;
          }
        } else {
          b->phase = kRetimeMapValue;
        }
        break;
      case kRetimeMapValue: {
        const size_t right = b->map_left;
        const float a = r->points[right - 1].distance_m,
                    q = r->points[right].distance_m;
        b->map_value_m =
            points[right - 1].distance_m +
            (b->map_raw_m - a) / (q - a) *
                (points[right].distance_m - points[right - 1].distance_m);
        b->phase = b->map_phase;
        break;
      }
      case kRetimeStart:
        b->start_m = b->map_value_m;
        b->index = 0;
        MapBegin(b, r->events[0].position_m, kRetimeEvent);
        break;
      case kRetimeEvent:
        b->event_progress_m[i] = b->map_value_m - b->start_m;
        if (++b->index < r->event_count) {
          MapBegin(b, r->events[b->index].position_m, kRetimeEvent);
        } else {
          b->index = 0;
          b->phase = kRetimeShift;
        }
        break;
      case kRetimeShift:
        points[i].distance_m -= b->start_m;
        if (++b->index == n) {
          b->index = 0;
          b->phase = kRetimeLeft;
        }
        break;
      case kRetimeLeft:
        if (b->left + 1 < i &&
            points[b->left + 1].distance_m <
                points[i].distance_m - c->curvature_window_m * .5f) {
          ++b->left;
        } else {
          b->phase = kRetimeRight;
        }
        break;
      case kRetimeRight:
        if (b->right + 1 < n &&
            points[b->right].distance_m <
                points[i].distance_m + c->curvature_window_m * .5f) {
          ++b->right;
        } else {
          b->phase = kRetimeCurve;
        }
        break;
      case kRetimeCurve:
        if (b->left == i || b->right == i) {
          points[i].curvature_per_m = 0;
        } else {
          const RoutePathPoint a = RoutePathAt(path, b->left),
                               q = RoutePathAt(path, i),
                               z = RoutePathAt(path, b->right);
          const float ax = q.x_m - a.x_m, ay = q.y_m - a.y_m,
                      cx = z.x_m - q.x_m, cy = z.y_m - q.y_m;
          const float angle = atan2f(ax * cy - ay * cx, ax * cx + ay * cy);
          points[i].curvature_per_m =
              2 * angle /
              (points[b->right].distance_m - points[b->left].distance_m) *
              c->curvature_factor;
        }
        b->phase = kRetimeLeft;
        if (++b->index == n) {
          if (!RoutePlanBeginCurve(&b->plan_builder, &b->candidate, c, points,
                                   n,
                                   b->event_progress_m[r->event_count - 1])) {
            b->status = kRouteRetimeInvalid;
          } else {
            if (c->force_model != NULL) {
              b->plan_builder.preview_context = path;
              b->plan_builder.preview_curvature = PreviewCurvature;
            }
            b->phase = kRetimeLimit;
          }
        }
        break;
      case kRetimePublish:
        b->candidate.source = r;
        b->candidate.event_progress_m = b->event_progress_m;
        b->candidate.geometric = b->candidate.ready = true;
        *b->output = b->candidate;
        b->status = kRouteRetimeDone;
        break;
      default:
        b->status = kRouteRetimeInvalid;
        break;
    }
  }
  return b->status;
}
bool RouteRetime(RoutePlan* plan, const RoutePath* path,
                 const RoutePlanConfig* config, RoutePlanPoint* points,
                 size_t capacity, float* event_progress_m,
                 size_t event_capacity) {
  RouteRetimeBuilder builder;
  if (!RouteRetimeBegin(&builder, plan, path, config, points, capacity,
                        event_progress_m, event_capacity)) {
    return false;
  }
  while (RouteRetimeStep(&builder, 256) == kRouteRetimeRunning) {
  }
  return builder.status == kRouteRetimeDone;
}

// (SR/26 "X の Corner を選ぶ"): seen and gentle.
// Seen: both CI and CO are on the marker for a lateral shift of -11.5 to
// +10.5 mm; the looking-back length is that same 10.5 mm
// (one number, no separate 18 mm).
static const float kCornerSeenM = .0105f;
static const float kCornerBendM = .12f;

// First row at or after distance_m (count when none).
static size_t RowAtOrAfter(const RouteRecord* r, float distance_m) {
  size_t low = 0, high = r->point_count;
  while (low < high) {
    const size_t middle = low + (high - low) / 2;
    if (r->points[middle].distance_m < distance_m) {
      low = middle + 1;
    } else {
      high = middle;
    }
  }
  return low;
}
static void CornerNext(RouteCornerUseBuilder* b, bool chosen) {
  if (chosen) {
    b->bits[b->event / 32] |= UINT32_C(1) << (b->event % 32);
    ++b->chosen;
  }
  ++b->event;
  b->check = 0;
}
static void CornerGentleBegin(RouteCornerUseBuilder* b) {
  b->row = RowAtOrAfter(b->record, b->at - kCornerBendM);
  b->check = 2;
}
bool RouteCornerUseBegin(RouteCornerUseBuilder* b, const RoutePlan* plan,
                         const RoutePath* path, uint32_t* bits, size_t words) {
  if (b == NULL || bits == NULL) {
    return false;
  }
  for (size_t w = 0; w < words; ++w) {
    bits[w] = 0;
  }
  const RouteRecord* r = path != NULL ? path->source : NULL;
  *b = (RouteCornerUseBuilder){.plan = plan,
                               .path = path,
                               .record = r,
                               .bits = bits,
                               .words = words,
                               .total_work = words,
                               .seen_m = kCornerSeenM,
                               .lead_m = kCornerSeenM};
  // Anything else than the final plan over the path's rows: none chosen.
  b->running = plan != NULL && r != NULL && path->ready &&
               plan->points != NULL && r->points != NULL && r->events != NULL &&
               plan->count == path->count && path->count == r->point_count;
  return true;
}
bool RouteCornerUseStep(RouteCornerUseBuilder* b, size_t budget) {
  if (b == NULL || !b->running) {
    return false;
  }
  const RouteRecord* r = b->record;
  for (size_t work = 0; work < budget; ++work) {
    ++b->total_work;
    if (b->check == 0) {
      if (b->event >= r->event_count || b->event / 32 >= b->words) {
        b->running = false;
        break;
      }
      if (r->events[b->event].kind != kRouteCorner) {
        CornerNext(b, false);
        continue;
      }
      b->at = r->events[b->event].position_m;
      if (b->path->shifts == NULL) {
        CornerGentleBegin(b);
      } else {
        const size_t i = RowAtOrAfter(r, b->at - b->lead_m);
        b->row = i > 0 ? i - 1 : 0;
        b->check = 1;
      }
    } else if (b->check == 1) {
      if (b->row >= r->point_count) {
        CornerGentleBegin(b);
        continue;
      }
      const RoutePath* p = b->path;
      const float unit = p->shift_unit_m > 0 ? p->shift_unit_m : .000001f;
      const float shift = hypotf((float)p->shifts[b->row].x_units * unit,
                                 (float)p->shifts[b->row].y_units * unit);
      if (!(shift <= b->seen_m)) {
        CornerNext(b, false);
      } else if (r->points[b->row].distance_m >= b->at) {
        CornerGentleBegin(b);
      } else {
        ++b->row;
      }
    } else {
      if (b->row >= r->point_count ||
          r->points[b->row].distance_m > b->at + kCornerBendM) {
        CornerNext(b, true);
        continue;
      }
      const float v = b->plan->config.max_speed_m_s;
      if (!(fabsf(b->plan->points[b->row].curvature_per_m) * v * v <
            b->plan->config.lateral_accel_m_s2)) {
        CornerNext(b, false);
      } else {
        ++b->row;
      }
    }
  }
  return b->running;
}
size_t RouteCornerUse(const RoutePlan* plan, const RoutePath* path,
                      uint32_t* bits, size_t words) {
  RouteCornerUseBuilder b;
  if (!RouteCornerUseBegin(&b, plan, path, bits, words)) {
    return 0;
  }
  while (RouteCornerUseStep(&b, 256)) {
  }
  return b.chosen;
}
