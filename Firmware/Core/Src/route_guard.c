#include "route_guard.h"

#include <math.h>
#include <string.h>

static const float kOpticalMarginM = .004f;
static const float kBoundaryM = .02f;
static const uint64_t kLineMaxAgeUs = 3000;

static float Clamp(float x, float lo, float hi) {
  return fminf(hi, fmaxf(lo, x));
}
static size_t Lower(const RoutePath* p, float raw) {
  size_t lo = 0, hi = p->count - 1;
  while (lo < hi) {
    const size_t mid = lo + (hi - lo) / 2;
    if (p->source->points[mid].distance_m < raw) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  return lo;
}
static float Distance2(RoutePathPoint a, RoutePathPoint b, float x, float y) {
  const float dx = b.x_m - a.x_m, dy = b.y_m - a.y_m;
  const float length2 = dx * dx + dy * dy;
  const float t =
      length2 > 1e-12f
          ? Clamp(((x - a.x_m) * dx + (y - a.y_m) * dy) / length2, 0, 1)
          : 0;
  const float ex = x - a.x_m - t * dx, ey = y - a.y_m - t * dy;
  return ex * ex + ey * ey;
}
// Verdict of one point from its 16 sensor masks.
static uint8_t Classify(uint16_t inner, uint16_t outer) {
  if (!outer) {
    return kRouteBlind;
  }
  unsigned clusters = 0;
  bool previous = false;
  for (unsigned ch = 0; ch < HUIYA_LINE_CHANNELS; ++ch) {
    const bool on = (outer & (1U << ch)) != 0;
    if (on && !previous) {
      ++clusters;
    }
    previous = on;
  }
  // Edge channels and multiple intersections are not guaranteed landmarks.
  return clusters == 1 && (inner & 0x7ffeU) && !(outer & 0x8001U)
             ? kRouteVisible
             : kRouteBoundary;
}

// Competition bias: a false stop while still on the course is the worst
// outcome, so stops need large, persistent evidence; the rest only slows.
const RouteGuardConfig kRouteGuardDefaultConfig = {
    .missing_slow_m = .3f,
    .missing_stop_m = 1,
    .error_slow_m = .06f,
    .error_stop_m = .12f,
    .overlap_stop_margin_m = .03f,
    .initial_uncertainty_m = .002f,
    .drift_per_m = .005f,
    .uncertainty_limit_m = .02f,
    .missing_slow_us = 300000,
    .missing_stop_us = 1000000,
    .blind_limit_us = 5000000,
    .deviation_stop_us = 250000};
static float BodyWidth(const RouteSmoothConfig* body) {
  return body->body_width_m > 0 ? body->body_width_m : 2 * body->body_radius_m;
}
static float BodyDepth(const RouteSmoothConfig* body) {
  return body->body_width_m > 0 ? body->body_depth_m : BodyWidth(body);
}
bool RouteGuardGeometryValid(const LineProcessConfig* sensors,
                             const RouteSmoothConfig* body) {
  if (!sensors || !body) {
    return false;
  }
  const float width = BodyWidth(body), depth = BodyDepth(body);
  if (!isfinite(width) || !isfinite(depth) || width < .01f || width > .25f ||
      depth < .01f || depth > width || !isfinite(body->line_width_m) ||
      body->line_width_m <= 2 * kOpticalMarginM || body->line_width_m > .05f) {
    return false;
  }
  for (size_t i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    const LineChannel* q = &sensors->channel[i];
    if (!isfinite(q->x_m) || !isfinite(q->y_m) || fabsf(q->x_m) > .1f ||
        fabsf(q->y_m) > .15f || (i && q->y_m <= sensors->channel[i - 1].y_m)) {
      return false;
    }
  }
  return true;
}
enum {
  kBuildCheck,
  kBuildVisibility,
  kBuildEvents,
  kBuildErode,
  kBuildCount,
  kBuildDone
};
bool RouteGuardPlanBegin(RouteGuardPlanBuilder* b, RouteGuardPlan* plan,
                         const RoutePath* path,
                         const LineProcessConfig* sensors,
                         const RouteSmoothConfig* body, uint8_t* zones,
                         size_t capacity) {
  if (plan) {
    *plan = (RouteGuardPlan){0};
  }
  if (!b) {
    return false;
  }
  *b = (RouteGuardPlanBuilder){.plan = plan, .status = kRouteGuardBuildInvalid};
  if (!plan || !path || !path->ready || !path->points || !path->source ||
      !path->source->points || path->count < 3 || path->count > capacity ||
      path->count != path->source->point_count || !zones ||
      path->count > HUIYA_ROUTE_POINTS || !isfinite(path->source->start_m) ||
      path->source->event_count > path->source->event_capacity ||
      (path->source->event_count && !path->source->events) ||
      !RouteGuardGeometryValid(sensors, body)) {
    return false;
  }
  b->path = path;
  b->sensors = sensors;
  b->zones = zones;
  b->width_m = BodyWidth(body);
  b->depth_m = BodyDepth(body);
  b->line_width_m = body->line_width_m;
  b->half_m = body->line_width_m * .5f;
  b->status = kRouteGuardBuildRunning;
  return true;
}
static void NextPoint(RouteGuardPlanBuilder* b) {
  if (++b->index == b->path->count) {
    b->index = 0;
    ++b->phase;
  }
}
static bool CheckUnit(RouteGuardPlanBuilder* b) {
  const RoutePath* path = b->path;
  const size_t i = b->index;
  const RoutePathPoint q = RoutePathAt(path, i), p = path->points[i];
  const float raw = path->source->points[i].distance_m;
  if (!isfinite(raw) || fabsf(raw) > 1000 || !isfinite(q.x_m) ||
      !isfinite(q.y_m) || fabsf(q.x_m) > 100 || fabsf(q.y_m) > 100 ||
      !isfinite(p.x_m) || !isfinite(p.y_m) || fabsf(p.x_m) > 100 ||
      fabsf(p.y_m) > 100 ||
      (i && raw <= path->source->points[i - 1].distance_m)) {
    return false;
  }
  NextPoint(b);
  return true;
}
static void StartChannel(RouteGuardPlanBuilder* b) {
  const LineChannel* sensor = &b->sensors->channel[b->channel];
  b->x_m = b->qx_m + b->c * sensor->x_m - b->s * sensor->y_m;
  b->y_m = b->qy_m + b->s * sensor->x_m + b->c * sensor->y_m;
  b->best = INFINITY;
  b->j = b->lo + 1;
}
// One unit of the visibility of point index: window set-up, one segment test
// of one sensor (the last one also closes the channel), or the verdict.
static void VisibilityUnit(RouteGuardPlanBuilder* b) {
  const RoutePath* p = b->path;
  const size_t i = b->index;
  if (!b->open) {
    const RoutePathPoint q = RoutePathAt(p, i);
    const RoutePathPoint before = RoutePathAt(p, i ? i - 1 : i);
    const RoutePathPoint after = RoutePathAt(p, i + 1 < p->count ? i + 1 : i);
    const float dx = after.x_m - before.x_m, dy = after.y_m - before.y_m;
    const float norm = sqrtf(dx * dx + dy * dy);
    if (norm < .0001f) {
      b->zones[i] = kRouteBoundary;
      NextPoint(b);
      return;
    }
    const float raw = p->source->points[i].distance_m;
    size_t lo = Lower(p, raw - kRouteGuardSearchM),
           hi = Lower(p, raw + kRouteGuardSearchM);
    if (lo) {
      --lo;
    }
    if (hi - lo > kRouteGuardMaxSegments) {
      b->zones[i] = kRouteBoundary;
      NextPoint(b);
      return;
    }
    b->c = dx / norm;
    b->s = dy / norm;
    b->qx_m = q.x_m;
    b->qy_m = q.y_m;
    b->lo = lo;
    b->hi = hi;
    b->inner = b->outer = 0;
    b->channel = 0;
    b->open = true;
    StartChannel(b);
    return;
  }
  if (b->channel < HUIYA_LINE_CHANNELS) {
    if (b->j <= b->hi) {
      b->best = fminf(b->best, Distance2(p->points[b->j - 1], p->points[b->j],
                                         b->x_m, b->y_m));
      ++b->j;
    }
    if (b->j > b->hi) {
      const float half = b->half_m;
      if (b->best < (half - kOpticalMarginM) * (half - kOpticalMarginM)) {
        b->inner |= (uint16_t)(1U << b->channel);
      }
      if (b->best < (half + kOpticalMarginM) * (half + kOpticalMarginM)) {
        b->outer |= (uint16_t)(1U << b->channel);
      }
      if (++b->channel < HUIYA_LINE_CHANNELS) {
        StartChannel(b);
      }
    }
    return;
  }
  b->zones[i] = Classify(b->inner, b->outer);
  b->open = false;
  NextPoint(b);
}
// Even a qualified transverse landmark merges the raw main-line image. One
// unit opens an event or marks one point of a crossing's +-120 mm.
static bool EventUnit(RouteGuardPlanBuilder* b) {
  const RoutePath* path = b->path;
  if (b->sub == 0) {
    if (b->event == path->source->event_count) {
      ++b->phase;
      return true;
    }
    const RouteEvent* event = &path->source->events[b->event];
    if (!isfinite(event->position_m)) {
      return false;
    }
    if (event->kind != kRouteCross && event->kind != kRouteCrossAnchor) {
      ++b->event;
      return true;
    }
    b->lo = Lower(path, event->position_m - .12f);
    b->hi = Lower(path, event->position_m + .12f);
    b->j = b->lo;
    b->sub = 1;
    return true;
  }
  b->zones[b->j] = kRouteBoundary;
  if (b->j++ == b->hi) {
    b->sub = 0;
    ++b->event;
  }
  return true;
}
// Keep raw labels in low bits while eroding only the required-visible area.
// One unit moves one cursor, inspects one neighbour or stores one label.
static void ErodeUnit(RouteGuardPlanBuilder* b) {
  const RoutePath* path = b->path;
  const size_t i = b->index;
  const float raw = path->source->points[i].distance_m;
  switch (b->sub) {
    case 0:
      if (b->left + 1 < i &&
          path->source->points[b->left + 1].distance_m < raw - kBoundaryM) {
        ++b->left;
      } else {
        b->sub = 1;
      }
      return;
    case 1:
      if (b->right + 1 < path->count &&
          path->source->points[b->right].distance_m < raw + kBoundaryM) {
        ++b->right;
      } else {
        b->zone = b->zones[i] & 3U;
        b->j = b->left;
        b->sub = b->zone == kRouteVisible ? 2 : 3;
      }
      return;
    case 2:
      if ((b->zones[b->j] & 3U) != kRouteVisible) {
        b->zone = kRouteBoundary;
        b->sub = 3;
      } else if (b->j++ == b->right) {
        b->sub = 3;
      }
      return;
    default:
      b->zones[i] |= (uint8_t)(b->zone << 2);
      b->sub = 0;
      NextPoint(b);
      return;
  }
}
RouteGuardBuildStatus RouteGuardPlanStep(RouteGuardPlanBuilder* b,
                                         size_t budget) {
  if (!b) {
    return kRouteGuardBuildInvalid;
  }
  b->last_work = 0;
  while (b->status == kRouteGuardBuildRunning && b->last_work < budget) {
    ++b->last_work;
    ++b->total_work;
    bool ok = true;
    switch (b->phase) {
      case kBuildCheck:
        ok = CheckUnit(b);
        break;
      case kBuildVisibility:
        VisibilityUnit(b);
        break;
      case kBuildEvents:
        ok = EventUnit(b);
        break;
      case kBuildErode:
        ErodeUnit(b);
        break;
      case kBuildCount: {
        uint8_t* zone = &b->zones[b->index];
        *zone >>= 2;
        ++b->counts[*zone];
        NextPoint(b);
        break;
      }
      default:
        ok = false;
        break;
    }
    if (!ok) {
      b->status = kRouteGuardBuildInvalid;
    } else if (b->phase == kBuildDone) {
      RouteGuardPlan plan = {.path = b->path,
                             .zones = b->zones,
                             .width_m = b->width_m,
                             .depth_m = b->depth_m,
                             .line_width_m = b->line_width_m,
                             .ready = true};
      memcpy(plan.counts, b->counts, sizeof(plan.counts));
      *b->plan = plan;
      b->status = kRouteGuardBuildDone;
    }
  }
  return b->status;
}
bool RouteGuardPlanBuild(RouteGuardPlan* plan, const RoutePath* path,
                         const LineProcessConfig* sensors,
                         const RouteSmoothConfig* body, uint8_t* zones,
                         size_t capacity) {
  RouteGuardPlanBuilder builder;
  return RouteGuardPlanBegin(&builder, plan, path, sensors, body, zones,
                             capacity) &&
         RouteGuardPlanStep(&builder, SIZE_MAX) == kRouteGuardBuildDone;
}
RouteVisibility RouteGuardZone(const RouteGuardPlan* plan, float progress) {
  if (!plan || !plan->ready || !isfinite(progress)) {
    return kRouteBoundary;
  }
  const RoutePath* p = plan->path;
  const float raw = progress + p->source->start_m;
  if (raw < p->source->points[0].distance_m ||
      raw > p->source->points[p->count - 1].distance_m) {
    return kRouteBoundary;
  }
  const size_t i = Lower(p, raw);
  const uint8_t a = plan->zones[i], b = plan->zones[i ? i - 1 : i];
  return a == b && a <= kRouteBlind ? (RouteVisibility)a : kRouteBoundary;
}
bool RouteGuardInit(RouteGuard* guard, const RouteGuardPlan* plan,
                    const RouteGuardConfig* config) {
  if (!guard) {
    return false;
  }
  *guard = (RouteGuard){0};
  if (!plan || !plan->ready || !config) {
    return false;
  }
  const RouteGuardConfig* c = config;
  if (!isfinite(c->missing_slow_m) || c->missing_slow_m <= 0 ||
      !isfinite(c->missing_stop_m) || c->missing_stop_m <= c->missing_slow_m ||
      !isfinite(c->error_slow_m) || c->error_slow_m <= 0 ||
      !isfinite(c->error_stop_m) || c->error_stop_m <= c->error_slow_m ||
      !isfinite(c->overlap_stop_margin_m) || c->overlap_stop_margin_m < 0 ||
      !isfinite(c->initial_uncertainty_m) || c->initial_uncertainty_m <= 0 ||
      !isfinite(c->drift_per_m) || c->drift_per_m <= 0 ||
      !isfinite(c->uncertainty_limit_m) ||
      c->uncertainty_limit_m <= c->initial_uncertainty_m ||
      !c->missing_slow_us || c->missing_stop_us <= c->missing_slow_us ||
      c->blind_limit_us < c->missing_stop_us || !c->deviation_stop_us) {
    return false;
  }
  *guard = (RouteGuard){.plan = plan,
                        .config = *c,
                        .encoder_high_water_m = -INFINITY,
                        .ready = true};
  return true;
}
bool RouteGuardStep(RouteGuard* guard, const RouteGuardInput* input,
                    uint64_t now_us, RouteGuardOutput* output) {
  if (!output) {
    return false;
  }
  *output = (RouteGuardOutput){.reason = kRouteGuardInput};
  if (!guard || !guard->ready) {
    return false;
  }
  if (guard->output.stop) {
    *output = guard->output;
    return true;
  }
  const RouteGuardInput* in = input;
  RoutePathPoint line;
  float tangent;
  if (!in || !isfinite(in->encoder_m) || !isfinite(in->source_progress_m) ||
      !isfinite(in->path_error_m) || in->path_error_m < 0 ||
      !isfinite(in->x_m) || !isfinite(in->y_m) || !isfinite(in->heading_rad) ||
      fabsf(in->x_m) > 100 || fabsf(in->y_m) > 100 ||
      fabsf(in->heading_rad) > 10000 ||
      (guard->have_step && now_us <= guard->now_us) ||
      !RoutePathReference(guard->plan->path, in->source_progress_m, &line,
                          &tangent)) {
    // Missing guard inputs are not evidence of course-out. Preserve the
    // budgets and rebase the next valid step so it cannot count this interval.
    *output = guard->output;
    output->reason = kRouteGuardInput;
    output->observed = false;
    output->deviation_us = 0;
    guard->have_step = false;
    guard->deviating = false;
    guard->confirmations = 0;
    guard->output = *output;
    return false;
  }
  RouteGuardOutput out = guard->output;
  out.reason = kRouteGuardNone;
  out.slow = false;
  out.observed = false;
  // Do not count elapsed distance or time across a late period.
  const bool continuous = guard->have_step && now_us - guard->now_us <= 2000;
  const float ds =
      continuous ? fmaxf(0, in->encoder_m - guard->encoder_high_water_m) : 0;
  const uint64_t dt = continuous ? now_us - guard->now_us : 0;
  guard->encoder_high_water_m =
      fmaxf(guard->encoder_high_water_m, in->encoder_m);
  guard->now_us = now_us;
  guard->have_step = true;
  out.zone = RouteGuardZone(guard->plan, in->source_progress_m);
  out.blind_m += ds;
  out.blind_us += dt;
  const bool line_usable = in->acquisition_valid && !in->ambiguous &&
                           in->line_us >= guard->line_us &&
                           in->line_us <= now_us &&
                           now_us - in->line_us <= kLineMaxAgeUs;
  if (!line_usable) {
    guard->confirmations = 0;
    if (in->line_us > guard->line_us && in->line_us <= now_us) {
      guard->line_us = in->line_us;
    }
  } else if (in->line_us > guard->line_us) {
    // Confirmation belongs to optical frames, not control invocations.
    // RouteFollow reports no new match when the same valid frame is reused.
    // Such rereads neither erase evidence nor reset the drift/missing budget.
    guard->line_us = in->line_us;
    if (in->line_matched) {
      if (guard->confirmations < 2) {
        ++guard->confirmations;
      }
      out.observed = guard->confirmations >= 2;
    } else {
      guard->confirmations = 0;
    }
  }
  if (out.observed) {
    out.blind_m = 0;
    out.blind_us = 0;
    out.missing_m = 0;
    out.missing_us = 0;
  } else if (out.zone == kRouteVisible) {
    out.missing_m += ds;
    out.missing_us += dt;
  }
  const RouteGuardConfig* c = &guard->config;
  out.uncertainty_m = c->initial_uncertainty_m + c->drift_per_m * out.blind_m;
  const float dx = line.x_m - in->x_m, dy = line.y_m - in->y_m;
  const float co = cosf(in->heading_rad), si = sinf(in->heading_rad);
  const float along = co * dx + si * dy;
  const float side =
      fmaxf(0, fabsf(-si * dx + co * dy) -
                   (guard->plan->width_m - guard->plan->depth_m) * .5f);
  out.overlap_m = (guard->plan->depth_m + guard->plan->line_width_m) * .5f -
                  sqrtf(along * along + side * side);
  // A healthy sample clears the deviation. A late period with severe
  // evidence preserves it, with dt == 0 for the unobserved interval.
  const bool severe = !in->path_valid || in->path_error_m >= c->error_stop_m ||
                      out.overlap_m < -c->overlap_stop_margin_m;
  out.deviation_us = severe && guard->deviating ? out.deviation_us + dt : 0;
  guard->deviating = severe;
  if (severe || in->path_error_m >= c->error_slow_m ||
      out.overlap_m <= out.uncertainty_m) {
    out.reason = kRouteGuardDeviation;
    out.slow = true;
    out.stop = out.deviation_us >= c->deviation_stop_us;
  }
  if (!out.stop && (out.uncertainty_m >= .75f * c->uncertainty_limit_m ||
                    out.blind_us >= (uint64_t)c->blind_limit_us * 3U / 4U)) {
    out.reason = kRouteGuardUncertain;
    out.slow = true;
  }
  if (!out.stop && (out.missing_m >= c->missing_slow_m ||
                    out.missing_us >= c->missing_slow_us)) {
    out.reason = kRouteGuardMissing;
    out.slow = true;
    out.stop = out.missing_m >= c->missing_stop_m &&
               out.missing_us >= c->missing_stop_us;
  }
  guard->output = out;
  *output = out;
  return true;
}
