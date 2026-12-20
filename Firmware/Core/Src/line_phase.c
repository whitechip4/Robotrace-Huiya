#include "line_phase.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

enum { kAnchor = 1, kSample, kSegments, kFinishSample, kBest, kRange };

static bool Positive(float value) { return isfinite(value) && value > 0.0f; }

static bool ConfigValid(const LinePhaseConfig* c) {
  return c != NULL && Positive(c->association_half_window_m) &&
         Positive(c->sensor_half_width_m) && Positive(c->max_rms_m) &&
         isfinite(c->max_rms_m * c->max_rms_m) &&
         isfinite(c->ambiguity_mse_m2) && c->ambiguity_mse_m2 >= 0.0f &&
         Positive(c->phase_resolution_m) && Positive(c->lateral_resolution_m) &&
         Positive(c->yaw_resolution_rad) && c->max_age_us > 0 &&
         c->max_history_us > 0 && c->max_gap_us > 0 && c->max_solve_us > 0;
}

static bool Stop(LinePhase* j, LinePhaseReason reason) {
  j->active = false;
  j->report.reason = reason;
  j->report.complete = true;
  if (reason == kLinePhaseStale || reason == kLinePhaseInvalid ||
      reason == kLinePhaseMissing) {
    j->report.best_index = UINT8_MAX;
    j->report.best_rms_m = INFINITY;
    j->report.near_count = 0;
  }
  return false;
}

bool LinePhaseBegin(LinePhase* j, const LinePhaseConfig* c,
                    const LinePhaseInput* in, uint64_t now_us) {
  if (j == NULL) {
    return false;
  }
  memset(j, 0, sizeof(*j));
  j->report.best_index = UINT8_MAX;
  j->best_index = UINT8_MAX;
  j->report.best_rms_m = INFINITY;
  j->report.next_mse_m2 = INFINITY;
  j->best_mse_m2 = INFINITY;
  if (!ConfigValid(c) || in == NULL || in->vertices == NULL ||
      in->history == NULL || in->hypotheses == NULL || in->vertex_count < 2 ||
      in->vertex_count > kLinePhaseMaxVertices ||
      in->history_count > kLinePhaseMaxHistory || in->hypothesis_count == 0 ||
      in->hypothesis_count > kLinePhaseMaxCandidates) {
    return Stop(j, kLinePhaseInvalid);
  }
  if (!in->original_line_valid || in->history_count < 3) {
    return Stop(j, kLinePhaseMissing);
  }
  for (uint8_t i = 0; i < in->vertex_count; ++i) {
    const LinePhaseVertex* p = &in->vertices[i];
    if (!isfinite(p->s_m) || !isfinite(p->x_m) || !isfinite(p->y_m)) {
      return Stop(j, kLinePhaseInvalid);
    }
    if (i > 0) {
      const LinePhaseVertex* prev = &in->vertices[i - 1];
      float dx = p->x_m - prev->x_m, dy = p->y_m - prev->y_m;
      float length2 = dx * dx + dy * dy;
      if (!Positive(p->s_m - prev->s_m) || !Positive(length2)) {
        return Stop(j, kLinePhaseInvalid);
      }
    }
  }
  for (uint8_t i = 0; i < in->history_count; ++i) {
    const LinePhaseSample* p = &in->history[i];
    if (!p->valid || !p->main_reliable) {
      return Stop(j, kLinePhaseMissing);
    }
    if (!isfinite(p->x_m) || !isfinite(p->y_m) || !isfinite(p->heading_rad) ||
        !isfinite(p->distance_m) || !isfinite(p->sensor_x_m) ||
        !isfinite(p->observed_y_m) ||
        fabsf(p->observed_y_m) > c->sensor_half_width_m ||
        p->pose_us != p->observed_us) {
      return Stop(j, kLinePhaseInvalid);
    }
    if (p->observed_us > now_us || now_us - p->observed_us > c->max_age_us ||
        (i > 0 &&
         (p->observed_us <= in->history[i - 1].observed_us ||
          p->observed_us - in->history[i - 1].observed_us > c->max_gap_us))) {
      return Stop(j, kLinePhaseStale);
    }
  }
  if (in->history[in->history_count - 1].observed_us -
          in->history[0].observed_us >
      c->max_history_us) {
    return Stop(j, kLinePhaseStale);
  }
  for (uint8_t i = 0; i < in->hypothesis_count; ++i) {
    const LinePhaseHypothesis* h = &in->hypotheses[i];
    if (!isfinite(h->phase_m) || !isfinite(h->lateral_m) ||
        !isfinite(h->yaw_rad)) {
      return Stop(j, kLinePhaseInvalid);
    }
  }
  j->config = *c;
  j->input = *in;
  j->report.observation_start_us = in->history[0].observed_us;
  j->report.observation_end_us = in->history[in->history_count - 1].observed_us;
  j->report.begun_us = now_us;
  j->report.evaluated_at_us = now_us;
  j->active = true;
  j->stage = kAnchor;
  return true;
}

static void NextCandidate(LinePhase* j, LinePhaseCandidateReason reason) {
  j->candidates[j->candidate].reason = reason;
  j->candidates[j->candidate].mse_m2 =
      reason == kLinePhaseScored
          ? j->sum_squared_m2 / (float)j->input.history_count
          : INFINITY;
  if (reason == kLinePhaseOutsideWindow) {
    j->report.window_incomplete = true;
  }
  if (reason == kLinePhaseMultipleIntersections) {
    j->report.branch_ambiguous = true;
  }
  ++j->candidate;
  j->sample = 0;
  j->segment = 0;
  j->sum_squared_m2 = 0.0f;
  j->have_previous = false;
  if (j->candidate == j->input.hypothesis_count) {
    j->stage = kBest;
    j->reduce = 0;
  } else {
    j->stage = kAnchor;
  }
}

static void Anchor(LinePhase* j) {
  const LinePhaseHypothesis* h = &j->input.hypotheses[j->candidate];
  const LinePhaseVertex* a = &j->input.vertices[j->segment];
  const LinePhaseVertex* b = &j->input.vertices[j->segment + 1];
  ++j->report.segment_checks;
  if (h->phase_m < j->input.vertices[0].s_m ||
      h->phase_m > j->input.vertices[j->input.vertex_count - 1].s_m) {
    NextCandidate(j, kLinePhaseOutsideWindow);
    return;
  }
  if (h->phase_m > b->s_m) {
    ++j->segment;
    return;
  }
  float t = (h->phase_m - a->s_m) / (b->s_m - a->s_m);
  float dx = b->x_m - a->x_m, dy = b->y_m - a->y_m;
  float length = sqrtf(dx * dx + dy * dy);
  float tangent = atan2f(dy, dx);
  float yaw = tangent + h->yaw_rad;
  float rotation = yaw - j->input.history[0].heading_rad;
  j->rotation_c = cosf(rotation);
  j->rotation_s = sinf(rotation);
  j->anchor_x_m = a->x_m + t * dx - h->lateral_m * dy / length;
  j->anchor_y_m = a->y_m + t * dy + h->lateral_m * dx / length;
  j->stage = kSample;
}

static void Sample(LinePhase* j) {
  const LinePhaseSample* p = &j->input.history[j->sample];
  const LinePhaseSample* first = &j->input.history[0];
  const LinePhaseHypothesis* h = &j->input.hypotheses[j->candidate];
  float center_s = h->phase_m + (p->distance_m - first->distance_m);
  j->association_min_m = center_s - j->config.association_half_window_m;
  j->association_max_m = center_s + j->config.association_half_window_m;
  if (!isfinite(center_s) || !isfinite(j->association_min_m) ||
      !isfinite(j->association_max_m)) {
    NextCandidate(j, kLinePhaseNumeric);
    return;
  }
  if (j->association_min_m < j->input.vertices[0].s_m ||
      j->association_max_m > j->input.vertices[j->input.vertex_count - 1].s_m) {
    NextCandidate(j, kLinePhaseOutsideWindow);
    return;
  }
  float dx = p->x_m - first->x_m, dy = p->y_m - first->y_m;
  j->body_x_m = j->anchor_x_m + j->rotation_c * dx - j->rotation_s * dy;
  j->body_y_m = j->anchor_y_m + j->rotation_s * dx + j->rotation_c * dy;
  float relative_heading = p->heading_rad - first->heading_rad;
  float rc = cosf(relative_heading), rs = sinf(relative_heading);
  // Reconstruct orientation using the same actual odometry rotation.
  float first_c = cosf(first->heading_rad), first_s = sinf(first->heading_rad);
  float anchor_c = j->rotation_c * first_c - j->rotation_s * first_s;
  float anchor_s = j->rotation_s * first_c + j->rotation_c * first_s;
  j->body_c = anchor_c * rc - anchor_s * rs;
  j->body_s = anchor_s * rc + anchor_c * rs;
  j->intersection_y_m = INFINITY;
  j->intersection_s_m = INFINITY;
  j->segment = 0;
  if (!isfinite(j->body_x_m) || !isfinite(j->body_y_m) ||
      !isfinite(j->body_c) || !isfinite(j->body_s)) {
    NextCandidate(j, kLinePhaseNumeric);
    return;
  }
  j->stage = kSegments;
}

static void Segment(LinePhase* j) {
  const LinePhaseVertex* a = &j->input.vertices[j->segment];
  const LinePhaseVertex* b = &j->input.vertices[j->segment + 1];
  ++j->report.segment_checks;
  ++j->segment;
  if (j->segment + 1 >= j->input.vertex_count) {
    j->stage = kFinishSample;
  }
  if (b->s_m < j->association_min_m || a->s_m > j->association_max_m) {
    return;
  }
  float ax = a->x_m - j->body_x_m, ay = a->y_m - j->body_y_m;
  float bx = b->x_m - j->body_x_m, by = b->y_m - j->body_y_m;
  float body_ax = j->body_c * ax + j->body_s * ay;
  float body_bx = j->body_c * bx + j->body_s * by;
  float denom = body_bx - body_ax;
  if (!isfinite(denom) || !isfinite(body_ax)) {
    NextCandidate(j, kLinePhaseNumeric);
    return;
  }
  // A segment along the sensor row has no unique main-line lateral point.
  float sensor_x = j->input.history[j->sample].sensor_x_m;
  if (fabsf(denom) < 1.0e-7f) {
    if (fabsf(sensor_x - body_ax) < 1.0e-7f) {
      float ya = -j->body_s * ax + j->body_c * ay;
      float yb = -j->body_s * bx + j->body_c * by;
      if (fminf(ya, yb) <= j->config.sensor_half_width_m &&
          fmaxf(ya, yb) >= -j->config.sensor_half_width_m) {
        NextCandidate(j, kLinePhaseMultipleIntersections);
      }
    }
    return;
  }
  float t = (sensor_x - body_ax) / denom;
  if (t < 0.0f || t > 1.0f) {
    return;
  }
  float s = a->s_m + t * (b->s_m - a->s_m);
  if (s < j->association_min_m || s > j->association_max_m) {
    return;
  }
  float y =
      -j->body_s * (ax + t * (bx - ax)) + j->body_c * (ay + t * (by - ay));
  if (!isfinite(y) || !isfinite(s)) {
    NextCandidate(j, kLinePhaseNumeric);
    return;
  }
  if (fabsf(y) > j->config.sensor_half_width_m) {
    return;
  }
  if (isfinite(j->intersection_s_m) &&
      fabsf(s - j->intersection_s_m) > 1.0e-6f) {
    NextCandidate(j, kLinePhaseMultipleIntersections);
    return;
  }
  j->intersection_s_m = s;
  j->intersection_y_m = y;
}

static void FinishSample(LinePhase* j) {
  if (!isfinite(j->intersection_y_m)) {
    NextCandidate(j, kLinePhaseNoIntersection);
    return;
  }
  const LinePhaseSample* p = &j->input.history[j->sample];
  if (j->have_previous) {
    float ds = p->distance_m - j->input.history[j->sample - 1].distance_m;
    // Maintain ordered original association. Do not jump to a reverse branch.
    if ((ds >= 0.0f && j->intersection_s_m < j->previous_s_m - 1.0e-6f) ||
        (ds < 0.0f && j->intersection_s_m > j->previous_s_m + 1.0e-6f)) {
      NextCandidate(j, kLinePhaseMultipleIntersections);
      return;
    }
  }
  float residual = p->observed_y_m - j->intersection_y_m;
  j->sum_squared_m2 += residual * residual;
  if (!isfinite(j->sum_squared_m2)) {
    NextCandidate(j, kLinePhaseNumeric);
    return;
  }
  j->previous_s_m = j->intersection_s_m;
  j->have_previous = true;
  ++j->sample;
  if (j->sample == j->input.history_count) {
    NextCandidate(j, kLinePhaseScored);
  } else {
    j->stage = kSample;
  }
}

static void Best(LinePhase* j) {
  const LinePhaseCandidate* c = &j->candidates[j->reduce];
  if (c->reason == kLinePhaseScored) {
    ++j->report.scored_count;
    if (c->mse_m2 < j->best_mse_m2) {
      j->report.next_mse_m2 = j->best_mse_m2;
      j->best_mse_m2 = c->mse_m2;
      j->best_index = j->reduce;
    } else if (c->mse_m2 < j->report.next_mse_m2) {
      j->report.next_mse_m2 = c->mse_m2;
    }
  }
  if (c->reason == kLinePhaseNumeric) {
    j->numeric_invalid = true;
  }
  ++j->reduce;
  if (j->reduce == j->input.hypothesis_count) {
    j->reduce = 0;
    j->stage = kRange;
    j->report.minimum = (LinePhaseHypothesis){INFINITY, INFINITY, INFINITY};
    j->report.maximum = (LinePhaseHypothesis){-INFINITY, -INFINITY, -INFINITY};
  }
}

static void Range(LinePhase* j) {
  const LinePhaseCandidate* c = &j->candidates[j->reduce];
  const LinePhaseHypothesis* h = &j->input.hypotheses[j->reduce];
  if (c->reason == kLinePhaseScored &&
      c->mse_m2 <= j->best_mse_m2 + j->config.ambiguity_mse_m2) {
    ++j->report.near_count;
    j->report.minimum.phase_m = fminf(j->report.minimum.phase_m, h->phase_m);
    j->report.minimum.lateral_m =
        fminf(j->report.minimum.lateral_m, h->lateral_m);
    j->report.minimum.yaw_rad = fminf(j->report.minimum.yaw_rad, h->yaw_rad);
    j->report.maximum.phase_m = fmaxf(j->report.maximum.phase_m, h->phase_m);
    j->report.maximum.lateral_m =
        fmaxf(j->report.maximum.lateral_m, h->lateral_m);
    j->report.maximum.yaw_rad = fmaxf(j->report.maximum.yaw_rad, h->yaw_rad);
  }
  ++j->reduce;
  if (j->reduce != j->input.hypothesis_count) {
    return;
  }
  j->report.best_rms_m = sqrtf(j->best_mse_m2);
  j->report.best_index = j->best_index;
  if (j->numeric_invalid) {
    (void)Stop(j, kLinePhaseInvalid);
  } else if (j->report.window_incomplete) {
    (void)Stop(j, kLinePhaseWindowIncomplete);
  } else if (j->report.branch_ambiguous) {
    (void)Stop(j, kLinePhaseBranchAmbiguous);
  } else if (j->report.scored_count == 0 ||
             j->report.best_rms_m > j->config.max_rms_m) {
    (void)Stop(j, kLinePhasePoorFit);
  } else if (j->report.maximum.phase_m - j->report.minimum.phase_m >
                 j->config.phase_resolution_m ||
             j->report.maximum.lateral_m - j->report.minimum.lateral_m >
                 j->config.lateral_resolution_m ||
             j->report.maximum.yaw_rad - j->report.minimum.yaw_rad >
                 j->config.yaw_resolution_rad) {
    (void)Stop(j, kLinePhaseAmbiguous);
  } else {
    (void)Stop(j, kLinePhaseCandidateSetFit);
  }
}

bool LinePhaseCurrent(const LinePhase* j, uint64_t now_us) {
  return j != NULL && j->report.complete &&
         j->report.reason != kLinePhaseInvalid &&
         j->report.reason != kLinePhaseMissing &&
         j->report.reason != kLinePhaseStale &&
         now_us >= j->report.evaluated_at_us &&
         now_us >= j->report.observation_end_us &&
         now_us - j->report.observation_start_us <= j->config.max_age_us &&
         j->report.evaluated_at_us - j->report.begun_us <=
             j->config.max_solve_us;
}

bool LinePhaseStep(LinePhase* j, uint8_t budget, uint64_t now_us) {
  if (j == NULL || budget == 0 || budget > kLinePhaseMaxStepWork) {
    return false;
  }
  if (j->report.reason == kLinePhaseStale ||
      j->report.reason == kLinePhaseInvalid ||
      j->report.reason == kLinePhaseMissing) {
    return false;
  }
  if (now_us < j->report.evaluated_at_us) {
    return Stop(j, kLinePhaseInvalid);
  }
  if (now_us - j->report.observation_start_us > j->config.max_age_us ||
      (j->active && now_us - j->report.begun_us > j->config.max_solve_us)) {
    j->report.evaluated_at_us = now_us;
    return Stop(j, kLinePhaseStale);
  }
  if (!j->active) {
    return LinePhaseCurrent(j, now_us);
  }
  j->report.evaluated_at_us = now_us;
  for (uint8_t work = 0; work < budget && j->active; ++work) {
    ++j->report.work_done;
    switch (j->stage) {
      case kAnchor:
        Anchor(j);
        break;
      case kSample:
        Sample(j);
        break;
      case kSegments:
        Segment(j);
        break;
      case kFinishSample:
        FinishSample(j);
        break;
      case kBest:
        Best(j);
        break;
      case kRange:
        Range(j);
        break;
      default:
        return Stop(j, kLinePhaseInvalid);
    }
  }
  return true;
}
