#include "route_match.h"

#include <math.h>
#include <string.h>

const RouteMatchConfig kRouteMatchDefaultConfig = {
    .window_m = .06f,
    .max_window_m = .12f,
    .drift_per_m = .005f,
    .max_correction_m = .08f,
    .correction_rate_m_s = .15f,
    .heading_tolerance_rad = .6f};

const RouteMatchConfig kRouteMatchGeometricConfig = {
    .window_m = .06f,
    .max_window_m = .12f,
    .drift_per_m = .005f,
    .max_correction_m = .12f,
    .correction_rate_m_s = .15f,
    .heading_tolerance_rad = .6f};

// 200 mm before the marker and 4 /m are
// design values, not measured on the robot.
const RouteCornerConfig kRouteCornerConfig = {
    .before_m = .2f, .before_per_m = 4, .after_m = .3f, .after_per_m = 4};

enum { kCrossIndexWordBits = 32 };

// how far the progress may be off at a detection,
// u = 20 mm + k x the wheel distance since the last reference (the Start or
// the last accepted marker, both at their detection). Design values: the
// robot's N was +8 to +22 mm/m off, its C and X up to about +14 mm/m.
static const float kDriftBaseM = .02f;
static const float kDriftBasicPerM = .025f;  // N
static const float kDriftPathPerM = .015f;   // C and X
// The widest range in which a Corner of N and C is accepted (the query's 1 m).
static const float kLineCornerMaxM = 1.f;

// Advanced crossing correction: the sum of every accepted
// crossing correction since Start stays within this limit. The path follower
// searches the primary record only +-120 mm around this progress; a larger
// sum leaves the true branch outside it (figure eight, two false matches
// +54.6 and +82.0 mm: 9 periods without a projection). A match that would
// pass it is skipped and counted (capped); the run goes on with the offset it
// had. A steadily growing true error also passes it,
// so the run sets it from second.cross_total_mm; zero is none.
static const float kCrossTotalLimitM = .12f;
static const float kCrossTotalLimitMaxM = 1.f;

bool RouteMatchInit(RouteMatch* m, const RouteRecord* r,
                    const RouteMatchConfig* c) {
  if (m == NULL) {
    return false;
  }
  *m = (RouteMatch){0};
  if (r == NULL || c == NULL || !r->complete || r->phase != kRouteComplete ||
      r->fault != kRouteNoFault || r->points == NULL || r->events == NULL ||
      r->point_count < 2 || r->point_count > r->point_capacity ||
      r->event_count < 2 || r->event_count > r->event_capacity ||
      !isfinite(r->start_m) || !isfinite(r->points[0].distance_m) ||
      !isfinite(c->window_m) || c->window_m <= 0 ||
      !isfinite(c->max_window_m) || c->max_window_m < c->window_m ||
      c->max_window_m > 1 || !isfinite(c->drift_per_m) || c->drift_per_m < 0 ||
      c->drift_per_m > .2f || !isfinite(c->max_correction_m) ||
      c->max_correction_m <= 0 || c->max_correction_m > c->max_window_m ||
      !isfinite(c->correction_rate_m_s) || c->correction_rate_m_s <= 0 ||
      c->correction_rate_m_s > 1 || !isfinite(c->heading_tolerance_rad) ||
      c->heading_tolerance_rad <= 0 || c->heading_tolerance_rad > 1.5f) {
    return false;
  }
  for (size_t i = 0; i < r->event_count; ++i) {
    const RouteEvent* e = &r->events[i];
    if (e->row_index >= r->point_count || !isfinite(e->position_m) ||
        !isfinite(r->points[e->row_index].heading_rad) ||
        (i > 0 && e->position_m < r->events[i - 1].position_m)) {
      return false;
    }
  }
  if (r->events[0].kind != kRouteStart) {
    return false;
  }
  const float offset = r->points[0].distance_m - r->start_m;
  *m = (RouteMatch){.config = *c,
                    .route = r,
                    .progress_m = offset,
                    .offset_m = offset,
                    .target_offset_m = offset,
                    .anchor_offset_m = offset,
                    .cross_total_m = kCrossTotalLimitM,
                    .uncertainty_m = c->window_m,
                    .mode = kRouteMatchLegacy,
                    .correction_enabled = true,
                    .ready = true,
                    .valid = true};
  return true;
}
bool RouteMatchSetCorrectionEnabled(RouteMatch* m, bool enabled) {
  if (m == NULL || !m->ready || !m->valid || m->have_step) {
    return false;
  }
  m->correction_enabled = enabled;
  return true;
}
bool RouteMatchUseCrossOnly(RouteMatch* m) {
  if (m == NULL || !m->ready || !m->valid || m->have_step ||
      m->route->event_count > HUIYA_ROUTE_EVENTS) {
    return false;
  }
  for (size_t i = 0; i < m->route->event_count; ++i) {
    const RouteEventKind kind = m->route->events[i].kind;
    if (kind == kRouteCrossAnchor || kind == kRouteCross) {
      const uint32_t bit = UINT32_C(1) << (i % kCrossIndexWordBits);
      m->cross_index[i / kCrossIndexWordBits] |= bit;
    }
  }
  m->cross_only = true;
  return true;
}
static uint16_t Count16(uint32_t count) {
  return count < UINT16_MAX ? (uint16_t)count : UINT16_MAX;
}
static void Bump16(uint16_t* count) {
  *count = *count < UINT16_MAX ? (uint16_t)(*count + 1U) : UINT16_MAX;
}
bool RouteMatchUseMarkerAnchors(RouteMatch* m, const uint32_t* corner_use) {
  if (m == NULL || !m->ready || !m->valid || m->have_step || !m->cross_only) {
    return false;
  }
  // Preparation normally selected already; the start then only copies.
  if (m->anchor_error_m <= 0 &&
      !RouteMatchSelectAnchors(m, HUIYA_ROUTE_ANCHOR_ERROR_M)) {
    return false;
  }
  m->marker_anchor = true;
  m->corner_use = corner_use;
  if (corner_use != NULL) {
    // Only Corners are set in corner_use: count the bits both hold, word by
    // word, without reading the record events. The array holds
    // (events + 31) / 32 words; no word past the record is read.
    uint32_t chosen = 0;
    for (size_t w = 0; w < (m->route->event_count + 31U) / 32U; ++w) {
      for (uint32_t bits = m->anchor_use[w] & corner_use[w]; bits != 0U;
           bits &= bits - 1U) {
        ++chosen;
      }
    }
    m->anchor_log.chosen_corner = Count16(chosen);
  }
  return true;
}
bool RouteMatchUseLineAnchors(RouteMatch* m) {
  if (m == NULL || !m->ready || !m->valid || m->have_step ||
      !m->marker_anchor || m->corner_use != NULL) {
    return false;
  }
  m->line_anchor = true;
  return true;
}
bool RouteMatchSetCrossTotalLimit(RouteMatch* m, float limit_m) {
  if (m == NULL || !m->ready || !m->valid || m->have_step ||
      !isfinite(limit_m) || limit_m < 0 || limit_m > kCrossTotalLimitMaxM) {
    return false;
  }
  m->cross_total_m = limit_m;
  return true;
}
bool RouteMatchUseDistances(RouteMatch* m, const float* positions, size_t count,
                            float initial) {
  if (m == NULL || !m->ready || !m->valid || m->have_step ||
      positions == NULL || count != m->route->event_count || count < 2 ||
      !isfinite(initial) || initial > 0 || initial < -10 ||
      fabsf(positions[0]) > .00001f) {
    return false;
  }
  for (size_t i = 0; i < count; ++i) {
    if (!isfinite(positions[i]) || positions[i] < 0 || positions[i] > 1000 ||
        (i && positions[i] < positions[i - 1])) {
      return false;
    }
  }
  if (positions[count - 1] <= 0) {
    return false;
  }
  m->event_progress_m = positions;
  m->source_map = NULL;
  m->progress_m = m->offset_m = m->target_offset_m = m->anchor_offset_m =
      initial;
  return true;
}
static float EventProgress(const RouteMatch* m, size_t i) {
  return m->event_progress_m != NULL
             ? m->event_progress_m[i]
             : m->route->events[i].position_m - m->route->start_m;
}
static bool UseBit(const uint32_t* bits, size_t i) {
  return (bits[i / kCrossIndexWordBits] &
          (UINT32_C(1) << (i % kCrossIndexWordBits))) != 0U;
}
static void SetBit(uint32_t* bits, size_t i) {
  bits[i / kCrossIndexWordBits] |= UINT32_C(1) << (i % kCrossIndexWordBits);
}
// Every Corner and every crossing whose shape was confirmed, however close the
// next one is. RouteMatchPrepareCorners narrows the Corners; the
// run tells neighbours apart by the drift (FindCandidate).
bool RouteMatchSelectAnchors(RouteMatch* m, float error_m) {
  if (m == NULL || !m->ready || !m->valid || m->have_step ||
      m->route->event_count > HUIYA_ROUTE_EVENTS || !isfinite(error_m) ||
      error_m <= 0 || error_m > 1) {
    return false;
  }
  memset(m->anchor_use, 0, sizeof m->anchor_use);
  m->anchor_error_m = error_m;
  for (size_t i = 0; i < m->route->event_count; ++i) {
    const RouteEventKind kind = m->route->events[i].kind;
    if (kind == kRouteCorner || kind == kRouteCrossAnchor) {
      SetBit(m->anchor_use, i);
    }
  }
  m->anchor_log.chosen_corner = Count16(RouteMatchAnchorCount(m, kRouteCorner));
  m->anchor_log.chosen_cross =
      Count16(RouteMatchAnchorCount(m, kRouteCrossAnchor));
  return true;
}
uint32_t RouteMatchAnchorCount(const RouteMatch* m, RouteEventKind kind) {
  uint32_t count = 0;
  if (m == NULL || m->route == NULL) {
    return 0;
  }
  for (size_t i = 0; i < m->route->event_count && i < HUIYA_ROUTE_EVENTS; ++i) {
    count += m->route->events[i].kind == kind && UseBit(m->anchor_use, i);
  }
  return count;
}

bool RouteCornerSelected(const RouteCornerMask* mask, size_t i) {
  return i < HUIYA_ROUTE_EVENTS && UseBit(mask->bits, i);
}

static size_t RecordRow(const RouteRecord* r, float distance) {
  size_t low = 0, high = r->point_count;
  while (low < high) {
    const size_t mid = low + (high - low) / 2;
    if (r->points[mid].distance_m < distance) {
      low = mid + 1;
    } else {
      high = mid;
    }
  }
  return low;
}

static float RecordCurvature(const RouteRecord* r, size_t i, float limit) {
  const RoutePoint* p = r->points;
  const float at = p[i].distance_m;
  size_t a = i, b = i;
  while (a > 0 && p[a].distance_m > at - .025f) {
    --a;
  }
  // Only samples at or before the limit (the marker, the checked range's end).
  while (b + 1 < r->point_count && p[b].distance_m < at + .025f &&
         p[b + 1].distance_m <= limit) {
    ++b;
  }
  const float span = p[b].distance_m - p[a].distance_m;
  const float turn = p[b].heading_rad - p[a].heading_rad;
  return span > 0 ? atan2f(sinf(turn), cosf(turn)) / span : 0;
}

// The comparison with the rule before only (isolation_mm, normally 0):
// another Corner within it, before or after.
static bool CornerCrowded(const RouteMatch* m, size_t i, float distance) {
  const RouteEvent* e = m->route->events;
  const float at = EventProgress(m, i);
  for (size_t j = i; j > 0 && at - EventProgress(m, j - 1) <= distance; --j) {
    if (e[j - 1].kind == kRouteCorner) {
      return true;
    }
  }
  for (size_t j = i + 1;
       j < m->route->event_count && EventProgress(m, j) - at <= distance; ++j) {
    if (e[j].kind == kRouteCorner) {
      return true;
    }
  }
  return false;
}

static RouteCornerReason CornerBefore(const RouteMatch* m, size_t i,
                                      const RouteCornerConfig* c) {
  if (c->before_m == 0) {
    return kRouteCornerReasonCount;
  }
  const RouteRecord* r = m->route;
  const float at = r->events[i].position_m;
  const float begin = at - c->before_m;
  if (i == 0 || r->events[i - 1].position_m >= begin ||
      (i + 1 < r->event_count && r->events[i + 1].position_m == at)) {
    return kRouteCornerGap;
  }
  if (!m->exclusions_ready ||
      RouteExclusionCheck(m->exclusions, begin, at) != kRouteExclusionClear) {
    return kRouteCornerExcluded;
  }
  size_t row = RecordRow(r, begin);
  if (row == r->point_count) {
    return kRouteCornerBend;
  }
  if (row > 0 && r->points[row].distance_m > begin) {
    --row;
  }
  // The limit also holds for the change: +4 to -4 /m is a hard reversal.
  float low = INFINITY, high = -INFINITY;
  for (; row < r->point_count && r->points[row].distance_m < at; ++row) {
    const float curvature = RecordCurvature(r, row, at);
    low = fminf(low, curvature);
    high = fmaxf(high, curvature);
    if (fabsf(curvature) > c->before_per_m || high - low > c->before_per_m) {
      return kRouteCornerBend;
    }
  }
  return kRouteCornerReasonCount;
}

static RouteCornerReason CornerAfter(const RouteMatch* m, size_t i,
                                     const RouteCornerConfig* c) {
  if (c->after_per_m == 0) {
    return kRouteCornerReasonCount;
  }
  const RouteRecord* r = m->route;
  const float at = r->events[i].position_m;
  const float end = at + c->after_m;
  if (end > r->goal_m) {
    return kRouteCornerAfterBend;
  }
  // The curvature just before the marker, cut off at it, so that the change at
  // the marker itself counts in full too.
  const size_t first = RecordRow(r, at - .025f);
  if (first >= r->point_count) {
    return kRouteCornerAfterBend;
  }
  float low = RecordCurvature(r, first, at), high = low;
  // Nothing past the end counts: a bend that begins there is not "after".
  for (size_t row = first;
       row < r->point_count && r->points[row].distance_m <= end; ++row) {
    const float curvature = RecordCurvature(r, row, end);
    low = fminf(low, curvature);
    high = fmaxf(high, curvature);
  }
  return high - low > c->after_per_m ? kRouteCornerAfterBend
                                     : kRouteCornerReasonCount;
}

static void StoreCorner(RouteCornerMask* mask, size_t i,
                        RouteCornerReason reason) {
  const uint32_t bit = UINT32_C(1) << (i % kCrossIndexWordBits);
  uint32_t* word = &mask->bits[i / kCrossIndexWordBits];
  if (reason != kRouteCornerReasonCount) {
    *word &= ~bit;
    ++mask->skipped[reason];
  } else {
    *word |= bit;
    ++mask->chosen;
  }
}

void RouteMatchPrepareCorners(RouteMatch* m, const RouteCornerConfig* config,
                              const uint32_t* geometry,
                              RouteCornerSelection* selection) {
  *selection = (RouteCornerSelection){.advanced = geometry != NULL};
  RouteCornerMask* nc = &selection->masks[0];
  RouteCornerMask* x = &selection->masks[1];
  const RouteRecord* r = m->route;
  const RouteCornerMask* active = geometry != NULL ? x : nc;
  for (size_t i = 0; i < r->event_count; ++i) {
    if (r->events[i].kind != kRouteCorner) {
      continue;
    }
    RouteCornerReason before = CornerBefore(m, i, config);
    if (config->isolation_mm != 0 &&
        CornerCrowded(m, i, (float)config->isolation_mm * .001f)) {
      before = kRouteCornerGap;
    }
    StoreCorner(nc, i, before);
    if (geometry != NULL) {
      // Independent of N and C's mask: the plan's condition, then
      // the record before and after the marker.
      RouteCornerReason reason =
          !UseBit(geometry, i) ? kRouteCornerPath : before;
      if (reason == kRouteCornerReasonCount) {
        reason = CornerAfter(m, i, config);
      }
      StoreCorner(x, i, reason);
    }
    // FindCandidate still counts every nearby Corner before this final check.
    const uint32_t bit = UINT32_C(1) << (i % kCrossIndexWordBits);
    uint32_t* word = &m->anchor_use[i / kCrossIndexWordBits];
    *word = (*word & ~bit) | (active->bits[i / kCrossIndexWordBits] & bit);
  }
  m->anchor_log.chosen_corner = active->chosen;
}
bool RouteMatchUseExclusions(RouteMatch* m, const RouteExclusion* exclusions) {
  if (m == NULL || !m->ready || !m->valid || m->have_step) {
    return false;
  }
  m->mode = kRouteMatchProtected;
  m->exclusions = exclusions;
  m->exclusions_ready = false;
  if (!RouteExclusionValidate(exclusions) || !exclusions->complete) {
    m->reason = kRouteMatchIncompleteExclusions;
    return false;
  }
  for (size_t i = 0; i < exclusions->count; ++i) {
    if (exclusions->intervals[i].last_row >= m->route->point_count) {
      m->reason = kRouteMatchIncompleteExclusions;
      return false;
    }
  }
  m->exclusions_ready = true;
  m->reason = kRouteMatchNoRejection;
  return true;
}
static bool SourcePosition(const RouteMatch* m, float plan, float* source) {
  const RouteRecord* r = m->route;
  if (m->event_progress_m == NULL) {
    *source = plan + r->start_m;
    return isfinite(*source);
  }
  if (m->source_map == NULL || plan < m->source_map[0].distance_m ||
      plan > m->source_map[r->point_count - 1].distance_m) {
    return false;
  }
  size_t left = 1, right = r->point_count - 1;
  while (left < right) {
    const size_t middle = left + (right - left) / 2;
    if (m->source_map[middle].distance_m < plan) {
      left = middle + 1;
    } else {
      right = middle;
    }
  }
  const float a = m->source_map[left - 1].distance_m;
  const float b = m->source_map[left].distance_m;
  *source = r->points[left - 1].distance_m +
            (plan - a) / (b - a) *
                (r->points[left].distance_m - r->points[left - 1].distance_m);
  return isfinite(*source);
}

bool RouteMatchUseSourceMap(RouteMatch* m, const RoutePlanPoint* points,
                            size_t count) {
  if (m == NULL || !m->ready || !m->valid || m->have_step) {
    return false;
  }
  m->source_map = NULL;
  if (points == NULL || m->event_progress_m == NULL ||
      count != m->route->point_count) {
    return false;
  }
  for (size_t i = 0; i < count; ++i) {
    if (!isfinite(points[i].distance_m) ||
        !isfinite(m->route->points[i].distance_m) ||
        (i > 0 && (points[i].distance_m <= points[i - 1].distance_m ||
                   m->route->points[i].distance_m <=
                       m->route->points[i - 1].distance_m))) {
      return false;
    }
  }
  m->source_map = points;
  for (size_t i = 0; i < m->route->event_count; ++i) {
    float source = 0;
    if (!SourcePosition(m, EventProgress(m, i), &source) ||
        fabsf(source - m->route->events[i].position_m) > .002f) {
      m->source_map = NULL;
      return false;
    }
  }
  return true;
}
static bool MotionUsable(const RouteMatch* m, float raw, uint64_t now) {
  return isfinite(raw) &&
         !(m->have_step && (now <= m->now_us || raw + .001f < m->raw_m));
}

static float NextOffset(const RouteMatch* m, uint64_t now) {
  const float dt = m->have_step ? (float)(now - m->now_us) / 1000000 : 0;
  const float change = m->config.correction_rate_m_s * dt;
  return m->offset_m +
         fmaxf(-change, fminf(change, m->target_offset_m - m->offset_m));
}

static void UpdateUncertainty(RouteMatch* m) {
  const float window = m->config.window_m;
  m->uncertainty_m = fminf(
      m->config.max_window_m,
      window + fabsf(m->raw_m - m->last_match_raw_m) * m->config.drift_per_m);
  if (m->cross_only && m->correction_enabled) {
    // The table and the next crossing still use the slewed estimate.
    m->uncertainty_m = fmaxf(m->uncertainty_m,
                             fabsf(m->target_offset_m - m->offset_m) + window);
  }
}

bool RouteMatchPredictGateProgress(const RouteMatch* m, float raw, uint64_t now,
                                   float* progress_m) {
  if (m == NULL || !m->ready || !m->valid || !MotionUsable(m, raw, now) ||
      progress_m == NULL) {
    return false;
  }
  // with marker anchors the Goal is judged on
  // the corrected (course) progress; the follower keeps the route progress.
  *progress_m = m->cross_only && !m->marker_anchor
                    ? fmaxf(m->anchor_progress_m, raw + m->anchor_offset_m)
                    : fmaxf(m->progress_m, raw + NextOffset(m, now));
  return true;
}
bool RouteMatchPredictStartProgress(const RouteMatch* m, float raw,
                                    uint64_t now, float* progress_m) {
  if (m == NULL || !m->ready || !m->valid || !m->cross_only ||
      !MotionUsable(m, raw, now) || progress_m == NULL) {
    return false;
  }
  *progress_m = fmaxf(m->anchor_progress_m, raw + m->anchor_offset_m);
  return true;
}

// One accepted correction: the target offset, the matched index and the
// counts (with marker anchors also the correction record).
static void Accept(RouteMatch* m, RouteEventKind kind, size_t index,
                   float residual, float detected, float predicted) {
  m->target_offset_m =
      (m->marker_anchor ? m->target_offset_m : m->offset_m) + residual;
  if (m->used_count < kRouteMatchUsedCapacity) {
    m->used[m->used_count++] =
        (RouteMatchUsed){.detected_m = detected,
                         .target_offset_m = m->target_offset_m,
                         .predicted_m = predicted,
                         .event_index = (uint16_t)index,
                         .kind = (uint8_t)kind};
  }
  m->last_residual_m = residual;
  m->last_match_raw_m = detected;
  if (m->cross_only) {
    UpdateUncertainty(m);
  }
  m->last_index = index;
  ++m->accepted;
  RouteMatchAnchorLog* a = &m->anchor_log;
  if (a->history != NULL) {
    const float mm = fmaxf(-32767.f, fminf(32767.f, residual * 1000));
    const uint32_t at = (m->accepted - 1U) % kRouteMatchAnchorHistory;
    a->history->correction_mm[at] = (int16_t)lroundf(mm);
    a->history->positions[at] = (RouteMatchAnchorPosition){
        .detected_m = detected, .event_index = (uint16_t)index};
  }
  if (m->marker_anchor) {
    const float size = fabsf(residual);
    ++a->count;
    a->sum_abs_m += size;
    a->max_abs_m = fmaxf(a->max_abs_m, size);
  }
  if (kind == kRouteCrossAnchor) {
    ++m->accepted_cross;
  } else {
    ++m->accepted_corner;
  }
}

static bool OnPath(const RouteMatchObservation* seen) {
  return seen->have_path && isfinite(seen->path_m);
}
// Progress less raw distance for a detection: by its pose on the path
// where it has one, by the wheels since the last correction otherwise.
static float PredictionOffset(const RouteMatch* m,
                              const RouteMatchObservation* observation) {
  return OnPath(observation) ? observation->path_m - observation->detected_m
                             : m->target_offset_m;
}
static float WaitOffset(const RouteMatch* m, const RouteMatchAnchorWait* w) {
  return w->have_path ? w->path_offset_m : m->target_offset_m;
}
// A newer correction stands: it was detected later, or lies further on.
static bool WaitOvertaken(const RouteMatch* m, const RouteMatchAnchorWait* w) {
  return w->detected_m < m->last_match_raw_m || w->index <= m->last_index;
}
// the robot is past a chosen marker's range.
// Exactly one detection in it corrects, by the residual it has against the
// correction decided now (the one it had, unless the other kind's marker
// corrected meanwhile). Two or more correct nothing and are counted as
// ExtraDetection; progress, index and drift stay as if none was seen. So does
// one that a newer correction has overtaken: the other kind's marker
// was detected later, or lies further on in the record, and stays the
// reference. It is counted as NoCandidate, like a marker behind last_index.
static void ResolveWait(RouteMatch* m, size_t slot) {
  RouteMatchAnchorWait* w = &m->anchor_wait[slot];
  if (!w->active) {
    return;
  }
  w->active = false;
  RouteMatchAnchorLog* a = &m->anchor_log;
  const bool overtaken = WaitOvertaken(m, w);
  if (w->count != 1 || overtaken) {
    const RouteMatchReason reason =
        w->count != 1 ? kRouteMatchExtraDetection : kRouteMatchNoCandidate;
    m->rejected += w->count;
    m->rejected_by_reason[reason] += w->count;
    for (uint16_t i = 0; i < w->count; ++i) {
      Bump16(&a->rejected_by_reason[reason]);
    }
    return;
  }
  const RouteEventKind kind = slot != 0 ? kRouteCrossAnchor : kRouteCorner;
  const RouteEvent* e = &m->route->events[w->index];
  const float predicted = w->detected_m + m->target_offset_m;
  const float residual = EventProgress(m, w->index) - predicted;
  const size_t at = m->used_count;
  Accept(m, kind, w->index, residual, w->detected_m,
         w->detected_m + WaitOffset(m, w));
  if (m->used_count > at) {
    m->used[at].have_path = w->have_path;
  }
  Bump16(slot != 0 ? &a->cross : &a->corner);
  m->anchor_used =
      (RouteCrossMatch){.observation_id = w->observation_id,
                        .primary_id = e->id,
                        .candidates = 1,
                        .reason = kRouteMatchNoRejection,
                        .observed_m = w->detected_m + m->anchor_offset_m,
                        .predicted_m = predicted,
                        .primary_m = e->position_m - m->route->start_m,
                        .residual_m = residual};
  m->anchor_used_kind = kind;
  m->anchor_used_detected_m = w->detected_m;
  m->anchor_done = true;
}
// a correction decided in this period moves the pose at its end. A
// detection placed before that is not decided now, even if it only got a
// wheel/pose identity. RunStep refreshes both after handling the correction.
static bool Hold(RouteMatch* m, const RouteMatchObservation* seen,
                 uint32_t previous_id, uint32_t previous_object_id) {
  if (!m->marker_anchor || (!OnPath(seen) && !seen->place_after_accept) ||
      m->used_count == 0) {
    return false;
  }
  m->held = true;
  m->last_id = previous_id;
  m->last_object_id = previous_object_id;
  return true;
}

bool RouteMatchStepWithHeld(RouteMatch* m, float raw, uint64_t now,
                            unsigned held_kinds) {
  if (m == NULL || !m->ready || !m->valid) {
    return false;
  }
  if (!MotionUsable(m, raw, now)) {
    m->valid = false;
    return false;
  }
  m->anchor_done = false;
  m->offset_m = NextOffset(m, now);
  m->progress_m = fmaxf(m->progress_m, raw + m->offset_m);
  if (m->cross_only && m->anchored) {
    m->anchor_progress_m =
        fmaxf(m->anchor_progress_m, raw + m->anchor_offset_m);
  }
  m->raw_m = raw;
  UpdateUncertainty(m);
  m->now_us = now;
  m->have_step = true;
  // A marker is reported about 20 mm after the axle passes it (clear_m 40
  // minus sensor_forward_m 30 plus half its width), so the range is closed
  // window_m after its end: every detection inside it has come by then.
  for (size_t slot = 0; slot < 2; ++slot) {
    const RouteMatchAnchorWait* w = &m->anchor_wait[slot];
    const RouteEventKind kind = slot == 0 ? kRouteCorner : kRouteCrossAnchor;
    if (w->active && (held_kinds & (1U << kind)) == 0 &&
        raw + WaitOffset(m, w) >
            EventProgress(m, w->index) + w->range_m + m->config.window_m) {
      ResolveWait(m, slot);
    }
  }
  return true;
}

bool RouteMatchStep(RouteMatch* m, float raw, uint64_t now) {
  return RouteMatchStepWithHeld(m, raw, now, 0);
}
static bool Reject(RouteMatch* m, RouteMatchReason reason) {
  m->reason = reason;
  ++m->rejected;
  if ((unsigned)reason < kRouteMatchReasonCount) {
    ++m->rejected_by_reason[reason];
  }
  return false;
}
// The first event from index left on whose progress is at least progress, or
// with after set beyond it.
static size_t FirstEvent(const RouteMatch* m, size_t left, float progress,
                         bool after) {
  size_t right = m->route->event_count;
  while (left < right) {
    const size_t middle = left + (right - left) / 2;
    const float at = EventProgress(m, middle);
    if (at < progress || (after && at == progress)) {
      left = middle + 1;
    } else {
      right = middle;
    }
  }
  return left;
}
// The number of events of the kind in [first, upper) and the first of them. A
// crossing whose shape was not confirmed counts as a crossing. With
// cross_only the crossings come from the index, 16 words at most.
static size_t CountKind(const RouteMatch* m, RouteEventKind kind, size_t first,
                        size_t upper, size_t* found) {
  const bool cross = kind == kRouteCrossAnchor;
  size_t count = 0;
  if (cross && m->cross_only) {
    while (first < upper) {
      const size_t word = first / kCrossIndexWordBits;
      const size_t next = (word + 1U) * kCrossIndexWordBits;
      uint32_t bits =
          m->cross_index[word] & (UINT32_MAX << (first % kCrossIndexWordBits));
      if (upper < next) {
        bits &= (UINT32_C(1) << (upper % kCrossIndexWordBits)) - 1U;
      }
      if (count == 0 && bits != 0U) {
        *found = word * kCrossIndexWordBits + (size_t)__builtin_ctz(bits);
      }
      count += (size_t)__builtin_popcount(bits);
      first = next;
    }
    return count;
  }
  for (size_t i = first; i < upper; ++i) {
    const RouteEventKind at = m->route->events[i].kind;
    if (at == kind || (cross && at == kRouteCross)) {
      *found = count == 0 ? i : *found;
      ++count;
    }
  }
  return count;
}
static RouteMatchReason ObservationReason(
    const RouteMatch* m, const RouteMatchObservation* observation) {
  if (!m->ready || !m->valid || !m->have_step || observation == NULL) {
    return kRouteMatchNotReady;
  }
  // The heading anchors the Start; at a Corner or a crossing it is only
  // recorded, and NAN says that the history no longer had it.
  if (!isfinite(observation->detected_m) ||
      (observation->kind != kRouteCorner &&
       observation->kind != kRouteCrossAnchor &&
       !isfinite(observation->heading_rad)) ||
      observation->id == 0 || !isfinite(observation->half_width_m) ||
      observation->half_width_m < 0 || observation->half_width_m > .2f ||
      observation->object_id == 0) {
    return kRouteMatchObservationInvalid;
  }
  if (observation->id <= m->last_id ||
      observation->object_id <= m->last_object_id) {
    return kRouteMatchDuplicate;
  }
  return kRouteMatchNoRejection;
}

static RouteMatchReason CorrectionReason(
    const RouteMatch* m, const RouteMatchObservation* observation) {
  const bool cross = observation->kind == kRouteCrossAnchor;
  if (!m->anchored || (observation->kind != kRouteCorner && !cross)) {
    return kRouteMatchNotCorrection;
  }
  if ((cross ? !observation->cross_anchor : !observation->corner_shape) ||
      (observation->source != kRouteExclusionDedicated &&
       observation->source != kRouteExclusionLine &&
       observation->source !=
           (kRouteExclusionDedicated | kRouteExclusionLine)) ||
      observation->quality != kRouteExclusionObserved) {
    return kRouteMatchObservationInvalid;
  }
  return kRouteMatchNoRejection;
}

typedef struct {
  size_t index, window_events, count;
  float predicted_m, residual_m, uncertainty_m, heading_error_rad;
} RouteMatchCandidate;

static float DriftOver(const RouteMatch* m, float distance_m) {
  return kDriftBaseM + (m->basic_run ? kDriftBasicPerM : kDriftPathPerM) *
                           fmaxf(0, distance_m);
}
float RouteMatchDrift(const RouteMatch* m, float raw_m) {
  return DriftOver(m, raw_m - m->last_match_raw_m);
}
bool RouteMatchNearestByWheels(const RouteMatch* m, RouteEventKind kind,
                               float raw_m, size_t* index) {
  const float predicted =
      raw_m + (m->marker_anchor ? m->target_offset_m : m->offset_m);
  float nearest = INFINITY;
  for (size_t i = 0; i < m->route->event_count; ++i) {
    const float apart = fabsf(EventProgress(m, i) - predicted);
    if (m->route->events[i].kind == kind && apart < nearest) {
      nearest = apart;
      *index = i;
    }
  }
  return isfinite(nearest);
}
// a detection inside a waiting marker's range is a second
// reaction to that marker, unless a further recorded marker of the kind lies
// as far from it as the robot went between the two detections, within the
// drift over that distance: by the wheels, or by the two places on the path
// (the wheels may slip more than the drift between them). Markers
// are 100 mm apart or more and 19 x 40 mm in size, so a second reaction to
// one never reaches the next. A projection that jumps is no travel:
// the wheels must have come nearer to the further marker than to this one.
static bool MarkerApart(const RouteMatch* m, const RouteMatchAnchorWait* w,
                        RouteEventKind kind, float apart, float wheels) {
  const float marker = EventProgress(m, w->index);
  const float at = marker + apart;
  const float drift = DriftOver(m, apart);
  const float last = fminf(at + drift, marker + 2 * wheels);
  const size_t first = FirstEvent(m, w->index + 1, at - drift, false);
  size_t found = 0;
  return CountKind(m, kind, first, FirstEvent(m, first, last, true), &found) !=
         0;
}
static bool NextMarkerSeen(const RouteMatch* m, const RouteMatchAnchorWait* w,
                           const RouteMatchObservation* seen) {
  const float wheels = seen->detected_m - w->detected_m;
  return MarkerApart(m, w, seen->kind, wheels, wheels) ||
         (w->have_path && OnPath(seen) && isfinite(w->path_shift_m) &&
          MarkerApart(
              m, w, seen->kind,
              seen->path_m - w->path_shift_m - w->detected_m - w->path_offset_m,
              wheels));
}
// Record only: the heading summed since the Start against
// the record's. A slide shifts it for the rest of the run, so it decides
// nothing about a correction.
static float HeadingError(const RouteMatch* m, const RouteEvent* event,
                          float heading) {
  const float difference = m->route->points[event->row_index].heading_rad -
                           heading - m->heading_offset_rad;
  return atan2f(sinf(difference), cosf(difference));
}

static RouteMatchReason FindCandidate(const RouteMatch* m,
                                      const RouteMatchObservation* observation,
                                      RouteMatchCandidate* result) {
  const RouteEventKind kind = observation->kind;
  const bool cross = kind == kRouteCrossAnchor;
  const RouteRecord* r = m->route;
  // the prediction starts from the correction
  // already decided, not the slewed one, so a pending correction never
  // widens the window. The pose on the path goes before the wheels.
  const float prediction =
      observation->detected_m +
      (m->marker_anchor ? PredictionOffset(m, observation) : m->offset_m);
  result->predicted_m = prediction;
  // Only an advanced run (X) has corner_use, so the limit follows the kind of
  // run and not a switch (line_anchor).
  const bool line_corner = !cross && m->corner_use == NULL;
  const bool cross_only = cross && m->wide_cross_only && m->correction_enabled;
  const bool open = (m->marker_anchor && (cross || line_corner)) || cross_only;
  // a marker is accepted within the drift up to its
  // kind's limit, and only when no other recorded marker of the kind lies
  // within the whole drift, which the limit does not shorten. The drift is
  // the whole allowance: half_width_m widens only the matching before it.
  float uncertainty = m->uncertainty_m + observation->half_width_m;
  float drift = 0;
  if (m->marker_anchor || cross_only) {
    const float pending =
        cross_only ? fabsf(m->target_offset_m - m->offset_m) : 0;
    const float limit = cross         ? (m->marker_anchor ? m->anchor_error_m
                                                          : HUIYA_ROUTE_ANCHOR_ERROR_M)
                        : line_corner ? kLineCornerMaxM
                                      : m->config.max_window_m;
    drift = RouteMatchDrift(m, observation->detected_m) + pending;
    uncertainty = fminf(limit, drift);
  }
  result->uncertainty_m = uncertainty;
  if (m->mode == kRouteMatchProtected) {
    // A crossing is matched without a complete table too: all
    // but the acquisition gaps are about left reactions (see below).
    if (!cross && !m->exclusions_ready) {
      return kRouteMatchIncompleteExclusions;
    }
    // Only the recorded part of the range has exclusions to check: a range
    // past the record's end beside the Goal still takes its crossing.
    float low = prediction - uncertainty, high = prediction + uncertainty;
    if (m->source_map != NULL) {
      low = fmaxf(low, m->source_map[0].distance_m);
      high = fminf(high, m->source_map[r->point_count - 1].distance_m);
    }
    float begin = 0, end = 0;
    if (low > high || !SourcePosition(m, low, &begin) ||
        !SourcePosition(m, high, &end)) {
      return kRouteMatchMissingSourceMap;
    }
    // These intervals describe LEFT-side reactions that are not Corners.
    // A
    // dense Corner group is not thinned in a B2 record: every member is a
    // Corner, and several targets left in the window skip the correction
    // (kRouteMatchAmbiguous below). A separately qualified
    // all-four-pulse Cross is not an isolated left Corner observation. Its
    // aliases (including unqualified Cross) are checked below instead. A
    // crossing the first run lost in an acquisition gap is no such alias, so
    // a gap in the range skips this one.
    if (m->exclusions_ready) {
      const RouteExclusionResult exclusion = RouteExclusionCheckReasons(
          m->exclusions, begin, end,
          cross ? kRouteExclusionAcquisitionGap : kRouteExclusionReasonMask);
      if (exclusion != kRouteExclusionClear) {
        return exclusion == kRouteExclusionBlocked
                   ? kRouteMatchExcluded
                   : kRouteMatchIncompleteExclusions;
      }
    }
  }
  const size_t first =
      FirstEvent(m, m->last_index + 1, prediction - uncertainty, false);
  const size_t upper = FirstEvent(m, first, prediction + uncertainty, true);
  result->window_events = upper - first;
  size_t candidate = 0, count = CountKind(m, kind, first, upper, &candidate);
  if (count == 1 && drift > 0) {
    // Every recorded marker of the kind counts: those before the last match
    // and those not chosen for correction too.
    const size_t low = FirstEvent(m, 0, prediction - drift, false);
    size_t other = 0;
    count = CountKind(m, kind, low,
                      FirstEvent(m, low, prediction + drift, true), &other);
  }
  result->count = count;
  if (count != 1) {
    return count > 1 ? kRouteMatchAmbiguous : kRouteMatchNoCandidate;
  }
  // A nearby unqualified/legacy crossing is an ambiguity witness, never an
  // affirmative landmark. Missing it cannot shift identity to another Cross.
  if (cross && r->events[candidate].kind != kRouteCrossAnchor) {
    return kRouteMatchNotCorrection;
  }
  if (observation->expected_primary_id != 0 &&
      r->events[candidate].id != observation->expected_primary_id) {
    return kRouteMatchNoCandidate;
  }
  const float residual = EventProgress(m, candidate) - prediction;
  result->index = candidate;
  result->heading_error_rad =
      HeadingError(m, &r->events[candidate], observation->heading_rad);
  result->residual_m = residual;
  if (!open && fabsf(residual) > m->config.max_correction_m) {
    return kRouteMatchResidualTooLarge;
  }
  // A Corner the plan did not choose still counted as a candidate above, so
  // a chosen one beside it is never taken alone.
  // Every marker is first checked against the choice made before the run;
  // an advanced run's Corner also needs the plan's.
  if (m->marker_anchor && (!UseBit(m->anchor_use, candidate) ||
                           (!cross && m->corner_use != NULL &&
                            !UseBit(m->corner_use, candidate)))) {
    return kRouteMatchNotSelected;
  }
  return kRouteMatchNoRejection;
}

static void FillProbe(const RouteMatch* m, RouteMatchReason reason,
                      const RouteMatchCandidate* candidate,
                      RouteCrossMatch* probe) {
  probe->reason = reason;
  probe->predicted_m = candidate->predicted_m;
  probe->window_events = (uint32_t)candidate->window_events;
  probe->candidates = (uint32_t)candidate->count;
  if (reason == kRouteMatchNoRejection ||
      reason == kRouteMatchResidualTooLarge) {
    const RouteEvent* event = &m->route->events[candidate->index];
    probe->primary_id = event->id;
    probe->primary_m = event->position_m - m->route->start_m;
    probe->residual_m = candidate->residual_m;
  }
}

// The crossing log entry of an observation, before it changes the match.
static bool ProbeWanted(const RouteMatchObservation* observation,
                        RouteCrossMatch* probe) {
  if (probe == NULL) {
    return false;
  }
  *probe = (RouteCrossMatch){.reason = kRouteMatchNotCorrection};
  if (observation == NULL || observation->kind != kRouteCrossAnchor ||
      !observation->cross_anchor) {
    return false;
  }
  probe->observation_id = observation->id;
  return true;
}

// One pass: the crossing log shares the candidate search of
// the correction.
static bool Observe(RouteMatch* m, const RouteMatchObservation* observation,
                    RouteCrossMatch* probe) {
  if (m == NULL) {
    return false;
  }
  const bool log = ProbeWanted(observation, probe);
  if (log) {
    probe->observed_m = observation->detected_m + m->anchor_offset_m;
  }
  m->candidates_checked = 0;
  m->held = false;
  RouteMatchReason reason = ObservationReason(m, observation);
  if (reason != kRouteMatchNoRejection) {
    if (log) {
      probe->reason = reason;
    }
    return Reject(m, reason);
  }
  const uint32_t previous_id = m->last_id;
  const uint32_t previous_object_id = m->last_object_id;
  m->last_id = observation->id;
  m->last_object_id = observation->object_id;
  m->reason = kRouteMatchNoRejection;
  const float detected = observation->detected_m;
  const RouteRecord* r = m->route;
  if (observation->kind == kRouteStart && !m->anchored) {
    m->offset_m = m->target_offset_m = -detected;
    m->anchor_offset_m = m->offset_m;
    m->progress_m = m->raw_m + m->offset_m;
    m->anchor_progress_m = m->progress_m;
    m->heading_offset_rad = r->points[r->events[0].row_index].heading_rad -
                            observation->heading_rad;
    m->last_match_raw_m = detected;
    m->anchored = true;
    return true;
  }
  reason = CorrectionReason(m, observation);
  if (reason != kRouteMatchNoRejection) {
    if (log) {
      probe->reason = reason;
    }
    return Reject(m, reason);
  }
  RouteMatchCandidate candidate = {0};
  if (!m->correction_enabled ||
      (m->cross_only && observation->kind != kRouteCrossAnchor &&
       !(m->marker_anchor && observation->kind == kRouteCorner))) {
    if (log) {
      // Log only: what the correction would have matched.
      ++m->candidate_searches;
      FillProbe(m, FindCandidate(m, observation, &candidate), &candidate,
                probe);
    }
    return Reject(m, kRouteMatchDisabled);
  }
  RouteMatchAnchorWait* wait = NULL;
  if (Hold(m, observation, previous_id, previous_object_id)) {
    return false;
  }
  if (m->marker_anchor) {
    // a detection of the same kind inside a waiting marker's range
    // is counted there and decides nothing now; one past it closes it, as do
    // one of the next marker and one after a newer correction.
    wait = &m->anchor_wait[observation->kind == kRouteCrossAnchor];
    const float marker = EventProgress(m, wait->index);
    float predicted = detected + PredictionOffset(m, observation);
    bool wheels_in_range = false;
    if (wait->active && wait->have_path && wait->path_shift_m != 0) {
      // Count reactions in the frame in which the range was opened.
      const float wheel_prediction = detected + wait->path_offset_m;
      wheels_in_range = fabsf(wheel_prediction - marker) <= wait->range_m;
      predicted = OnPath(observation) && isfinite(wait->path_shift_m)
                      ? observation->path_m - wait->path_shift_m
                      : wheel_prediction;
    }
    if (wait->active &&
        (wheels_in_range || fabsf(predicted - marker) <= wait->range_m) &&
        !WaitOvertaken(m, wait) && !NextMarkerSeen(m, wait, observation)) {
      if (wait->count < UINT16_MAX) {
        ++wait->count;
      }
      if (log) {
        probe->reason = kRouteMatchNoRejection;
        probe->predicted_m = predicted;
      }
      m->reason = kRouteMatchNoRejection;
      return false;
    }
    if (wait->active) {
      ResolveWait(m, observation->kind == kRouteCrossAnchor);
      if (Hold(m, observation, previous_id, previous_object_id)) {
        return false;
      }
    }
  }
  ++m->candidate_searches;
  reason = FindCandidate(m, observation, &candidate);
  m->candidates_checked = candidate.count;
  if (reason == kRouteMatchNoRejection) {
    m->heading_error_rad = candidate.heading_error_rad;
  }
  if (reason == kRouteMatchNoRejection && m->cross_only && !m->marker_anchor &&
      m->cross_total_m > 0 &&
      fabsf(m->offset_m + candidate.residual_m - m->anchor_offset_m) >
          m->cross_total_m) {
    ++m->capped;
    reason = kRouteMatchResidualTooLarge;
  }
  if (log) {
    FillProbe(m, reason, &candidate, probe);
  }
  if (reason != kRouteMatchNoRejection) {
    if (reason == kRouteMatchAmbiguous) {
      ++m->ambiguous;
    }
    return Reject(m, reason);
  }
  if (wait != NULL) {
    // the chosen marker waits for the end of its range (Step).
    *wait = (RouteMatchAnchorWait){
        .observation_id = observation->id,
        .detected_m = detected,
        .range_m = candidate.uncertainty_m,
        .path_offset_m = PredictionOffset(m, observation),
        .index = (uint16_t)(candidate.index & kRouteMatchWaitIndexMask),
        .count = 1,
        .active = true,
        .have_path = OnPath(observation)};
    return false;  // Reason NoRejection: counted when the range closes.
  }
  Accept(m, observation->kind, candidate.index, candidate.residual_m, detected,
         candidate.predicted_m);
  return true;
}
// STATUS ANCHOR: the Corner and CrossAnchor observations while
// marker_anchor is on, used or not, so the reasons add up with the totals.
static bool CountAnchor(RouteMatch* m, const RouteMatchObservation* observation,
                        bool used) {
  if (m == NULL || !m->marker_anchor || observation == NULL ||
      (observation->kind != kRouteCorner &&
       observation->kind != kRouteCrossAnchor)) {
    return used;
  }
  RouteMatchAnchorLog* a = &m->anchor_log;
  // A detection waiting in a chosen marker's range (reason NoRejection) is
  // counted when the range closes.
  if (used) {
    Bump16(observation->kind == kRouteCrossAnchor ? &a->cross : &a->corner);
  } else if (m->reason != kRouteMatchNoRejection &&
             (unsigned)m->reason < kRouteMatchReasonCount) {
    Bump16(&a->rejected_by_reason[m->reason]);
  }
  return used;
}
bool RouteMatchObserve(RouteMatch* m,
                       const RouteMatchObservation* observation) {
  return CountAnchor(m, observation, Observe(m, observation, NULL));
}
bool RouteMatchObserveCross(RouteMatch* m,
                            const RouteMatchObservation* observation,
                            RouteCrossMatch* log) {
  return CountAnchor(m, observation, Observe(m, observation, log));
}
static RouteCrossMatch Probe(const RouteMatch* m,
                             const RouteMatchObservation* observation,
                             RouteCrossMatch probe) {
  probe.observed_m = observation->detected_m + m->anchor_offset_m;
  RouteMatchReason reason = ObservationReason(m, observation);
  if (reason == kRouteMatchNoRejection) {
    reason = CorrectionReason(m, observation);
  }
  if (reason != kRouteMatchNoRejection) {
    probe.reason = reason;
    return probe;
  }
  RouteMatchCandidate candidate = {0};
  reason = FindCandidate(m, observation, &candidate);
  FillProbe(m, reason, &candidate, &probe);
  return probe;
}
RouteCrossMatch RouteMatchProbeCross(const RouteMatch* m,
                                     const RouteMatchObservation* observation) {
  RouteCrossMatch probe;
  if (!ProbeWanted(observation, &probe)) {
    return probe;
  }
  return Probe(m, observation, probe);
}
bool RouteMatchMarker(RouteMatch* m, RouteEventKind kind, uint32_t id,
                      float detected, float heading) {
  const RouteMatchObservation observation = {
      .kind = kind,
      .id = id,
      .object_id = id,
      .detected_m = detected,
      .heading_rad = heading,
      .source = kRouteExclusionDedicated,
      .quality = kRouteExclusionObserved,
      .corner_shape = kind == kRouteCorner,
      .cross_anchor = kind == kRouteCrossAnchor};
  return RouteMatchObserve(m, &observation);
}
