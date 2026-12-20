#include "route_start.h"

#include <math.h>

#include "route_straight.h"

static const float kSpacingM = .008f;
static const uint64_t kLineMaxAgeUs = 3000;
static const float kReferenceHalfM = .08f;
// Start's surroundings are straight by rule (2-5) for 100 mm.
static const float kLongFitM = .1f;
enum { kReferencePoints = 24 };  // Rows are 10 mm apart: 17 in the window.

typedef struct {
  float x_m, y_m;  // Mean of the points.
  float angle_rad, cos, sin, residual_m;
} StartLine;

static bool PoseValid(const RouteFollowInput* p) {
  return p && isfinite(p->x_m) && isfinite(p->y_m) && fabsf(p->x_m) <= 100 &&
         fabsf(p->y_m) <= 100 && isfinite(p->heading_rad) &&
         fabsf(p->heading_rad) <= 10000 && isfinite(p->progress_m) &&
         fabsf(p->progress_m) <= 1000;
}
static bool ObservationValid(const RouteFollowInput* p) {
  return PoseValid(p) && p->line_valid && p->line_us <= p->pose_us &&
         p->pose_us - p->line_us <= kLineMaxAgeUs && isfinite(p->line_x_m) &&
         p->line_x_m >= .02f && p->line_x_m <= .25f && isfinite(p->line_y_m) &&
         fabsf(p->line_y_m) <= .15f;
}
static RoutePathPoint LinePoint(const RouteFollowInput* p) {
  const float c = cosf(p->heading_rad), s = sinf(p->heading_rad);
  return (RoutePathPoint){p->x_m + c * p->line_x_m - s * p->line_y_m,
                          p->y_m + s * p->line_x_m + c * p->line_y_m};
}
// Principal axis of n >= 2 points, directed from the first to the last.
static StartLine FitLine(const RoutePathPoint* q, size_t n) {
  float mx = 0, my = 0, xx = 0, xy = 0, yy = 0;
  for (size_t i = 0; i < n; ++i) {
    mx += q[i].x_m;
    my += q[i].y_m;
  }
  mx /= (float)n;
  my /= (float)n;
  for (size_t i = 0; i < n; ++i) {
    const float x = q[i].x_m - mx, y = q[i].y_m - my;
    xx += x * x;
    xy += x * y;
    yy += y * y;
  }
  float angle = .5f * atan2f(2 * xy, xx - yy);
  float c = cosf(angle), b = sinf(angle);
  if (c * (q[n - 1].x_m - q[0].x_m) + b * (q[n - 1].y_m - q[0].y_m) < 0) {
    c = -c;
    b = -b;
    angle = atan2f(b, c);
  }
  float residual = 0;
  for (size_t i = 0; i < n; ++i) {
    residual =
        fmaxf(residual, fabsf(-b * (q[i].x_m - mx) + c * (q[i].y_m - my)));
  }
  return (StartLine){mx, my, angle, c, b, residual};
}
static float Span(const RoutePathPoint* q, size_t n) {
  return hypotf(q[n - 1].x_m - q[0].x_m, q[n - 1].y_m - q[0].y_m);
}
// One record point 1 mm off turns the 10 mm segment at Start by 5.7 deg, and
// the run keeps that heading to the end. Start's surroundings are
// straight by rule, so a line over them replaces the segment; when they are
// not, the segment stays. Only measured line points count: the path's own
// points also fill gaps of up to 250 mm, from outside the straight.
static void FitReference(RouteStart* s, const RouteRecord* r) {
  const float from = r->start_m - kReferenceHalfM;
  const float to = r->start_m + kReferenceHalfM;
  RoutePathPoint q[kReferencePoints];
  size_t n = 0;
  float distance = from;
  for (size_t i = 0; i < r->point_count && r->points[i].distance_m <= to &&
                     n < (size_t)kReferencePoints;
       ++i) {
    if (r->points[i].distance_m >= from - kRouteStraightReachM &&
        RoutePathObservation(&r->points[i], distance, &distance, &q[n]) &&
        distance <= to) {
      ++n;
    }
  }
  if (n < kRouteStraightMinPoints || !(Span(q, n) >= kRouteStraightMinSpanM)) {
    return;
  }
  const StartLine line = FitLine(q, n);
  s->reference_residual_m = line.residual_m;
  if (!isfinite(line.angle_rad) ||
      !(line.residual_m <= kRouteStraightMaxResidualM)) {
    return;
  }
  const float along = (s->reference.x_m - line.x_m) * line.cos +
                      (s->reference.y_m - line.y_m) * line.sin;
  s->reference = (RoutePathPoint){line.x_m + along * line.cos,
                                  line.y_m + along * line.sin};
  s->reference_heading_rad = line.angle_rad;
  s->reference_fitted = true;
}
bool RouteStartInit(RouteStart* s, const RoutePath* p) {
  if (!s) {
    return false;
  }
  *s = (RouteStart){0};
  if (!p || !p->ready || !p->source || !p->points || !p->source->points ||
      p->count < 3 || p->count != p->source->point_count ||
      !isfinite(p->source->start_m) ||
      !RoutePathReference(p, 0, &s->reference, &s->reference_heading_rad) ||
      !isfinite(s->reference.x_m) || !isfinite(s->reference.y_m) ||
      !isfinite(s->reference_heading_rad)) {
    return false;
  }
  FitReference(s, p->source);
  s->ready = true;
  return true;
}
bool RouteStartObserve(RouteStart* s, const RouteFollowInput* p) {
  if (!s || !s->ready || !ObservationValid(p) ||
      (s->count && p->line_us <= s->last_line_us)) {
    return false;
  }
  s->last_line_us = p->line_us;
  const RoutePathPoint q = LinePoint(p);
  if (s->count) {
    const RoutePathPoint last = s->observations[s->count - 1];
    if (hypotf(q.x_m - last.x_m, q.y_m - last.y_m) < kSpacingM) {
      return true;
    }
  }
  if (s->count == (size_t)kRouteStartLongFit) {
    for (size_t i = 1; i < (size_t)kRouteStartLongFit; ++i) {
      s->observations[i - 1] = s->observations[i];
    }
    --s->count;
  }
  s->observations[s->count++] = q;
  return true;
}
bool RouteStartAlign(RouteStart* s, const RouteFollowInput* p) {
  if (!s || !s->ready || !ObservationValid(p)) {
    return false;
  }
  if (s->aligned) {
    return true;
  }
  if (s->count < kRouteStraightMinPoints || p->progress_m < 0 ||
      p->progress_m > .2f || p->pose_us < s->last_line_us ||
      p->pose_us - s->last_line_us > kLineMaxAgeUs) {
    return false;
  }
  // The last six points alone decide whether to align, as before.
  size_t n = s->count < (size_t)kRouteStartShortFit
                 ? s->count
                 : (size_t)kRouteStartShortFit;
  const RoutePathPoint* recent = &s->observations[s->count - n];
  if (Span(recent, n) < kRouteStraightMinSpanM) {
    return false;
  }
  StartLine fit = FitLine(recent, n);
  if (cosf(fit.angle_rad - p->heading_rad) < .5f ||
      fit.residual_m > kRouteStraightMaxResidualM) {
    return false;
  }
  size_t m = s->count;
  while (m > n && Span(&s->observations[s->count - m], m) > kLongFitM) {
    --m;
  }
  if (m > n) {
    // Twice the length more than halves the heading error on a straight.
    const StartLine all = FitLine(&s->observations[s->count - m], m);
    if (all.residual_m <= kRouteStraightMaxResidualM &&
        cosf(all.angle_rad - p->heading_rad) >= .5f) {
      fit = all;
      n = m;
    }
  }
  s->fitted = (uint8_t)n;
  s->observation_residual_m = fit.residual_m;
  s->angle_rad = s->reference_heading_rad - fit.angle_rad;
  const float c = cosf(s->angle_rad), b = sinf(s->angle_rad);
  const RoutePathPoint line = LinePoint(p);
  const float px = c * p->x_m - b * p->y_m, py = b * p->x_m + c * p->y_m;
  const float lx = c * line.x_m - b * line.y_m,
              ly = b * line.x_m + c * line.y_m;
  const float tx = cosf(s->reference_heading_rad),
              ty = sinf(s->reference_heading_rad);
  const float along = (s->reference.x_m - px) * tx +
                      (s->reference.y_m - py) * ty + p->progress_m;
  const float normal =
      -(s->reference.x_m - lx) * ty + (s->reference.y_m - ly) * tx;
  s->x_m = along * tx - normal * ty;
  s->y_m = along * ty + normal * tx;
  s->aligned = true;
  return true;
}
bool RouteStartTransform(const RouteStart* s, const RouteFollowInput* p,
                         RouteFollowInput* o) {
  if (!s || !s->aligned || !o || !PoseValid(p)) {
    return false;
  }
  const float c = cosf(s->angle_rad), b = sinf(s->angle_rad);
  *o = *p;
  o->x_m = c * p->x_m - b * p->y_m + s->x_m;
  o->y_m = b * p->x_m + c * p->y_m + s->y_m;
  o->heading_rad = p->heading_rad + s->angle_rad;
  return true;
}
