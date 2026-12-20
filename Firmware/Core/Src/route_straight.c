#include "route_straight.h"

#include <math.h>

enum {
  kStraightZone,
  kStraightSeek,
  kStraightFit,
  kStraightAxis,
  kStraightResidual,
  kStraightEdges,
  kStraightBeyond,
  kStraightPlace,
  kStraightCross,
  kStraightContinuation,
  kStraightWrite,
  kStraightTail
};

float RouteStraightStepLength(RoutePathPoint from, RoutePathPoint to) {
  const float x = to.x_m - from.x_m, y = to.y_m - from.y_m;
  return sqrtf(x * x + y * y);
}
bool RouteStraightRowValid(const RoutePathPoint* previous, RoutePathPoint p) {
  if (!isfinite(p.x_m) || !isfinite(p.y_m) || fabsf(p.x_m) > 100 ||
      fabsf(p.y_m) > 100) {
    return false;
  }
  if (previous == NULL) {
    return true;
  }
  const float step = RouteStraightStepLength(*previous, p);
  return step >= kRouteStraightMinStepM && step <= kRouteStraightMaxStepM;
}
static float Along(const RouteStraightBuilder* b, RoutePathPoint q) {
  return (q.x_m - b->origin.x_m) * b->axis.x_m +
         (q.y_m - b->origin.y_m) * b->axis.y_m;
}
static RoutePathPoint OnLine(const RouteStraightBuilder* b, float along) {
  return (RoutePathPoint){b->origin.x_m + along * b->axis.x_m,
                          b->origin.y_m + along * b->axis.y_m};
}
static float Across(const RouteStraightBuilder* b, RoutePathPoint q) {
  return (q.y_m - b->origin.y_m) * b->axis.x_m -
         (q.x_m - b->origin.x_m) * b->axis.y_m;
}
// The measured rows' sideways slope at an edge is fitted over this distance
// outside it (about three rows), with the edge row itself.
static const float kSlopeReachM = .03f;
// Rows this close in distance give no slope.
static const float kSlopeSpreadM = .0025f;

static void FitClear(RouteStraightBuilder* b) {
  b->fit_n = b->fit_s = b->fit_a = b->fit_ss = b->fit_sa = 0;
}
// Only rows near the line count, so a misread point does not tilt the edge.
static void FitAdd(RouteStraightBuilder* b, float s, float across) {
  if (!(fabsf(across) <= kRouteStraightMaxResidualM)) {
    return;
  }
  b->fit_n += 1;
  b->fit_s += s;
  b->fit_a += across;
  b->fit_ss += s * s;
  b->fit_sa += s * across;
}
// How an edge's shift changes per metre outside the zone (side -1 before it,
// +1 after it): it cancels the measured rows' slope, so the path leaves the
// line in the line's direction. Cut so that the moved amount, the row's
// offset plus the slope times up to fade_m, stays within 4 mm.
static RoutePathPoint EdgeSlope(const RouteStraightBuilder* b, float across,
                                float side) {
  const float n = b->fit_n;
  const float spread = n * b->fit_ss - b->fit_s * b->fit_s;
  float a = 0;
  if (n >= 2 && spread >= n * n * kSlopeSpreadM * kSlopeSpreadM) {
    a = (n * b->fit_sa - b->fit_s * b->fit_a) / spread;
  }
  if (!isfinite(a)) {
    a = 0;
  }
  const float most = kRouteStraightMaxResidualM;
  a = side * fmaxf((-most - across) / b->fade_m,
                   fminf((most - across) / b->fade_m, side * a));
  return (RoutePathPoint){a * b->axis.y_m, -a * b->axis.x_m};
}
// A row in the zone: the first and the last become the edges, and all of them
// must be near the line, in order along it and, where they are written, far
// enough apart to have a direction.
static void AddRow(RouteStraightBuilder* b, float distance_m,
                   RoutePathPoint q) {
  const float along = Along(b, q), across = Across(b, q);
  const RoutePathPoint p = OnLine(b, along);
  const RouteStraightEdge edge = {.distance_m = distance_m,
                                  .shift = {p.x_m - q.x_m, p.y_m - q.y_m}};
  if (fabsf(across) > kRouteStraightMaxResidualM ||
      (b->has_rows && (!(along > b->leave_along_m) ||
                       !RouteStraightRowValid(&b->leave_point, p)))) {
    b->straight = false;
  }
  if (!b->has_rows) {
    FitAdd(b, distance_m - b->low_m, across);
    b->enter = edge;
    b->enter.slope = EdgeSlope(b, across, -1);
    b->enter_along_m = along;
    b->has_rows = true;
  }
  b->leave = edge;
  b->leave_along_m = along;
  b->leave_across_m = across;
  b->leave_point = p;
}
// Writes the next row, in order from the first: every row goes through here.
// A moved place that fails the check the later stages make (against the row
// written before) is not written: the row stays as measured.
static void Put(RouteStraightBuilder* b, RoutePathPoint q) {
  RoutePathPoint* row = &b->path->points[b->row];
  const RoutePathPoint measured = *row;
  if (b->row) {
    b->measured_length_m += RouteStraightStepLength(b->measured, measured);
  }
  if (!RouteStraightRowValid(b->row ? &row[-1] : NULL, q)) {
    q = measured;
  }
  b->measured = measured;
  *row = q;
}
// 1 at the edge, 0 from length on, level at both ends.
static float Fade(float distance, float length) {
  const float t = fmaxf(0, fminf(1, distance / length));
  return 1 - t * t * t * (10 + t * (-15 + 6 * t));
}
static void AddFade(RoutePathPoint* q, const RouteStraightEdge* edge, float s,
                    float length) {
  const float f = Fade(fabsf(s - edge->distance_m), length);
  if (f == 0) {
    return;  // Also before the first zone, whose edge is at -infinity.
  }
  const float x = s - edge->distance_m;
  q->x_m += f * (edge->shift.x_m + x * edge->slope.x_m);
  q->y_m += f * (edge->shift.y_m + x * edge->slope.y_m);
}
// 端から外へ向かう差を足す。入口は外から順に走査するが、差の
// 向きは出口と同じで、符号付きの合計は外端の横ずれと端の横ずれの差。
static void CheckContinuation(const RouteStraightBuilder* b, size_t inner,
                              bool* project, RouteStraightTrend* trend) {
  const float a = Across(b, b->path->points[b->index]);
  if (fabsf(a) > kRouteStraightMaxResidualM) {
    *project = false;
    return;
  }
  const float delta = a - Across(b, b->path->points[inner]);
  trend->net_m += delta;
  trend->variation_m += fabsf(delta);
}
// 隣の行で一度だけ逆向きに動いても緩い円弧を投影しない。
// 変化の半分以上が往復なら、377〜382 行のような振れを抑える。
static bool ShouldProject(RouteStraightTrend trend) {
  return trend.variation_m >= 2 * fabsf(trend.net_m);
}
// 接続の全長で投影の重みを下げる。両端で重みの 1・2 階微分は 0。
static RoutePathPoint CrossJoin(const RouteStraightBuilder* b,
                                const RouteStraightEdge* edge, float s,
                                RoutePathPoint measured) {
  const float f = Fade(fabsf(s - edge->distance_m), b->fade_m);
  const float shift = f * Across(b, measured);
  return (RoutePathPoint){measured.x_m + shift * b->axis.y_m,
                          measured.y_m - shift * b->axis.x_m};
}
// The next measured line point in the zone; false while there is none in this
// row, *end when the zone has no more rows.
static bool NextSeen(RouteStraightBuilder* b, RoutePathPoint* q, bool* end) {
  const RouteRecord* r = b->path->source;
  if (b->index == r->point_count ||
      r->points[b->index].distance_m > b->high_m) {
    *end = true;
    return false;
  }
  float distance;
  if (!RoutePathObservation(&r->points[b->index++], b->after_m, &distance, q)) {
    return false;
  }
  b->after_m = distance;
  return distance <= b->high_m;
}
static void SeenBegin(RouteStraightBuilder* b, unsigned phase) {
  b->index = b->scan;
  b->after_m = b->low_m;
  b->phase = phase;
}
static void AddSeen(RouteStraightBuilder* b, RoutePathPoint q) {
  if (b->seen == 0) {
    b->origin = b->first_seen = q;
  }
  const float x = q.x_m - b->origin.x_m, y = q.y_m - b->origin.y_m;
  b->sum.x_m += x;
  b->sum.y_m += y;
  b->xx += x * x;
  b->xy += x * y;
  b->yy += y * y;
  b->last_seen = q;
  ++b->seen;
}
// Principal axis of the points, directed from the first to the last.
static bool SetAxis(RouteStraightBuilder* b) {
  const float dx = b->last_seen.x_m - b->first_seen.x_m,
              dy = b->last_seen.y_m - b->first_seen.y_m;
  if (b->seen < kRouteStraightMinPoints ||
      !(hypotf(dx, dy) >= kRouteStraightMinSpanM)) {
    return false;
  }
  const float n = (float)b->seen;
  const float mx = b->sum.x_m / n, my = b->sum.y_m / n;
  const float xx = b->xx - n * mx * mx, xy = b->xy - n * mx * my,
              yy = b->yy - n * my * my;
  const float angle = .5f * atan2f(2 * xy, xx - yy);
  b->axis = (RoutePathPoint){cosf(angle), sinf(angle)};
  if (b->axis.x_m * dx + b->axis.y_m * dy < 0) {
    b->axis = (RoutePathPoint){-b->axis.x_m, -b->axis.y_m};
  }
  b->origin.x_m += mx;
  b->origin.y_m += my;
  return isfinite(angle);
}
bool RouteStraightBegin(RouteStraightBuilder* b, RoutePath* path, float lock_m,
                        float fade_m) {
  if (b == NULL) {
    return false;
  }
  *b = (RouteStraightBuilder){.status = kRouteStraightIdle};
  if (path == NULL || !path->ready || path->points == NULL ||
      path->source == NULL || path->source->points == NULL ||
      path->count != path->source->point_count ||
      (path->source->event_count && path->source->events == NULL) ||
      !(lock_m > kRouteStraightReadErrorM) || !(fade_m > 0)) {
    return false;
  }
  b->path = path;
  b->half_m = lock_m - kRouteStraightReadErrorM;
  b->fade_m = fade_m;
  b->before.distance_m = -INFINITY;
  b->status = kRouteStraightRunning;
  return true;
}
RouteStraightStatus RouteStraightStep(RouteStraightBuilder* b, size_t budget) {
  if (b == NULL) {
    return kRouteStraightIdle;
  }
  b->last_work = 0;
  if (b->status != kRouteStraightRunning) {
    return b->status;
  }
  const RouteRecord* r = b->path->source;
  const size_t n = b->path->count;
  while (b->last_work < budget && b->status == kRouteStraightRunning) {
    ++b->last_work;
    ++b->total_work;
    RoutePathPoint q;
    bool end = false;
    switch (b->phase) {
      case kStraightZone:
        if (b->event < r->event_count) {
          const RouteEvent* e = &r->events[b->event];
          if (e->kind == kRouteCorner) {
            ++b->event;
            break;
          }
          if (!b->open || e->position_m - b->half_m <=
                              b->high_m + 2 * kRouteStraightReadErrorM) {
            if (!b->open) {
              b->low_m = e->position_m - b->half_m;
              b->open = true;
            }
            b->high_m = e->position_m + b->half_m;
            ++b->event;
            break;
          }
        }
        b->phase = b->open ? kStraightSeek : kStraightTail;
        b->open = false;
        break;
      case kStraightSeek:
        if (b->scan < n &&
            r->points[b->scan].distance_m < b->low_m - kRouteStraightReachM) {
          ++b->scan;
          break;
        }
        b->seen = 0;
        b->sum = (RoutePathPoint){0};
        b->xx = b->xy = b->yy = b->residual_m = 0;
        b->straight = b->has_rows = false;
        SeenBegin(b, kStraightFit);
        break;
      case kStraightFit:
        if (NextSeen(b, &q, &end)) {
          AddSeen(b, q);
        } else if (end) {
          b->phase = kStraightAxis;
        }
        break;
      case kStraightAxis:
        b->straight = SetAxis(b);
        FitClear(b);
        SeenBegin(b, kStraightResidual);
        if (!b->straight) {
          b->index = b->row;
          b->phase = kStraightEdges;
        }
        break;
      case kStraightResidual:
        if (NextSeen(b, &q, &end)) {
          b->residual_m = fmaxf(b->residual_m, fabsf(Across(b, q)));
        } else if (end) {
          b->straight = b->residual_m <= kRouteStraightMaxResidualM;
          b->index = b->row;
          b->phase = kStraightEdges;
        }
        break;
      case kStraightEdges:
        if (b->index < n && r->points[b->index].distance_m <= b->high_m) {
          const float s = r->points[b->index].distance_m;
          if (s >= b->low_m) {
            AddRow(b, s, b->path->points[b->index]);
          } else if (s >= b->low_m - kSlopeReachM) {
            FitAdd(b, s - b->low_m, Across(b, b->path->points[b->index]));
          }
          ++b->index;
        } else {
          FitClear(b);
          FitAdd(b, b->leave.distance_m - b->high_m, b->leave_across_m);
          b->phase = kStraightBeyond;
        }
        break;
      case kStraightBeyond:
        if (b->index < n &&
            r->points[b->index].distance_m <= b->high_m + kSlopeReachM) {
          FitAdd(b, r->points[b->index].distance_m - b->high_m,
                 Across(b, b->path->points[b->index]));
          ++b->index;
        } else {
          b->leave.slope = EdgeSlope(b, b->leave_across_m, 1);
          b->phase = kStraightPlace;
        }
        break;
      case kStraightPlace:
        ++b->zones;
        b->project_enter = b->project_leave = false;
        b->straight =
            b->straight && b->has_rows &&
            b->leave_along_m - b->enter_along_m >= kRouteStraightMinSpanM;
        if (b->straight) {
          ++b->straight_zones;
          b->index = b->event;
          b->phase = kStraightCross;
          break;
        } else {
          b->enter = (RouteStraightEdge){.distance_m = b->low_m};
          b->leave = (RouteStraightEdge){.distance_m = b->high_m};
        }
        b->phase = kStraightWrite;
        break;
      case kStraightCross:
        // Corner を飛ばし、Start・Goal を含む区間は従来どおりにする。
        if (!b->index || r->events[b->index - 1].position_m < b->low_m) {
          b->project_enter =
              b->enter.distance_m - b->before.distance_m >= 2 * b->fade_m;
          b->project_leave = b->event == r->event_count ||
                             r->events[b->event].position_m - b->half_m >=
                                 b->leave.distance_m + 2 * b->fade_m;
          b->enter_trend = b->leave_trend = (RouteStraightTrend){0};
          // scan は直線の手前 kRouteStraightReachM から。コースの
          // 最初から続く長い自由区間を二度調べずに済む。
          b->index = b->fade_m <= kRouteStraightReachM ? b->scan : b->row;
          b->phase = kStraightContinuation;
        } else {
          const RouteEventKind kind = r->events[--b->index].kind;
          if (kind != kRouteCorner && kind != kRouteCross &&
              kind != kRouteCrossAnchor) {
            b->phase = kStraightWrite;
          }
        }
        break;
      case kStraightContinuation: {
        // 片側の途中で投影を切り替えると曲がりの入口に曲率が集中する。
        // 直線を外れる行があれば、その側は端の移動と傾きだけでつなぐ。
        const float s =
            b->index < n ? r->points[b->index].distance_m : INFINITY;
        if ((!b->project_enter && !b->project_leave) ||
            s >= b->leave.distance_m + b->fade_m) {
          b->project_enter &= ShouldProject(b->enter_trend);
          b->project_leave &= ShouldProject(b->leave_trend);
          b->phase = kStraightWrite;
          break;
        }
        // 区間内に行があるので、内側の隣は両側とも必ず存在する。
        if (b->project_enter && s < b->low_m &&
            s > b->enter.distance_m - b->fade_m) {
          CheckContinuation(b, b->index + 1, &b->project_enter,
                            &b->enter_trend);
        } else if (b->project_leave && s > b->high_m) {
          CheckContinuation(b, b->index - 1, &b->project_leave,
                            &b->leave_trend);
        }
        ++b->index;
        break;
      }
      case kStraightWrite: {
        const float s = b->row < n ? r->points[b->row].distance_m : INFINITY;
        if (s > b->high_m) {
          if (b->project_leave && s < b->leave.distance_m + b->fade_m) {
            Put(b, CrossJoin(b, &b->leave, s, b->path->points[b->row]));
            ++b->row;
            break;
          }
          b->before = b->leave;
          b->phase = kStraightZone;
          break;
        }
        RoutePathPoint* p = &b->path->points[b->row];
        q = *p;
        if (b->project_enter && s < b->low_m &&
            s > b->enter.distance_m - b->fade_m) {
          Put(b, CrossJoin(b, &b->enter, s, q));
        } else if (s < b->low_m) {
          const float length =
              fminf(b->fade_m, b->enter.distance_m - b->before.distance_m);
          AddFade(&q, &b->before, s, length);
          AddFade(&q, &b->enter, s, length);
          Put(b, q);
        } else {
          Put(b, b->straight ? OnLine(b, Along(b, q)) : q);
        }
        ++b->row;
        break;
      }
      case kStraightTail:
        // Up to the last row, so the first row past the fade is checked too.
        if (b->row == n) {
          b->status = kRouteStraightDone;
        } else {
          q = b->path->points[b->row];
          AddFade(&q, &b->before, r->points[b->row].distance_m, b->fade_m);
          Put(b, q);
          ++b->row;
        }
        break;
      default:
        b->status = kRouteStraightDone;
        break;
    }
  }
  return b->status;
}
