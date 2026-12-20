#include "marker.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

static const uint8_t kLeftMask = 3;
static const uint8_t kRightMask = 12;
static const uint8_t kInnerRight = 4, kOuterRight = 8;  // GI, GO.
static const uint8_t kPairFrames = 2;
static const float kMicroseconds = 1000000;
static const float kCrossNormalBaselineM = .02f;
static const float kCrossMaxNormalAgeM = .12f;
static const float kCrossMaxStepM = .006f;
static const float kCrossMaxAngleRad = .06981317f;
static const uint64_t kCrossMaxDurationUs = 250000;
static const float kCrossRelaxedMaxStepM = .020f;
static const float kCrossRelaxedMaxAngleRad = .17453293f;
static const uint64_t kCrossRelaxedMaxDurationUs = 500000;
static const float kCrossMinPulseM = .006f, kCrossMaxPulseM = .04f;
static const float kCrossMaxWidthSpreadM = .006f;
// At 5 m/s, two normal 1 ms sample steps give 10 mm of width uncertainty.
static const float kCrossMaxWidthSamplingM = .010f;
static const float kCrossMinBaselineXM = .012f;
static const float kCrossMinLineVariance = .0004f,
                   kCrossMinStripeVariance = .004f;
static const float kCrossMaxMainSlope = .6f, kCrossMinDenominator = .5f;
static const float kCrossMaxSkewTan = .22f, kCrossMaxDirectionSlopeError = .08f;
static const float kCrossRelaxedDirectionSlopeError = .20f;
static const float kCrossMaxLineFitM = .003f, kCrossMaxStripeFitM = .004f;
static const float kCrossMaxStationShiftM = .06f;

static void AnchorMove(MarkerAnchorPoint* p, float c, float s, float dx,
                       float dy) {
  const float x = p->x_m - dx, y = p->y_m - dy;
  p->x_m = c * x + s * y;
  p->y_m = -s * x + c * y;
}
static void AnchorAdvance(Marker* m, float distance, float angle) {
  MarkerCrossAnchor* a = &m->cross;
  if (a->normal_count == 0 && !a->active) {
    return;
  }
  const float c = cosf(angle), s = sinf(angle);
  const float dx = distance * cosf(.5f * angle);
  const float dy = distance * sinf(.5f * angle);
  for (uint8_t i = 0; i < a->normal_count; ++i) {
    AnchorMove(&a->normal[i], c, s, dx, dy);
  }
  if (!a->active) {
    return;
  }
  float turn;
  float max_step_m;
  float max_angle_rad;
  if (m->cross_fit_relaxed) {
    // turn_rad is relative to the first reaction. This frame's angle is
    // added to it by MarkerStep after AnchorAdvance returns.
    turn = fabsf(m->turn_rad + angle);
    a->max_step_m = fmaxf(a->max_step_m, distance);
    max_step_m = kCrossRelaxedMaxStepM;
    max_angle_rad = kCrossRelaxedMaxAngleRad;
  } else {
    a->angle_rad += fabsf(angle);
    turn = a->angle_rad;
    max_step_m = kCrossMaxStepM;
    max_angle_rad = kCrossMaxAngleRad;
  }
  if (a->first_failure == kAnchorFitPassed) {
    if (distance > max_step_m) {
      a->first_failure = kAnchorFitStep;
    } else if (!isfinite(turn) || turn > max_angle_rad) {
      a->first_failure = kAnchorFitTurn;
    }
  }
  for (uint8_t i = 0; i < a->post_count; ++i) {
    AnchorMove(&a->post[i], c, s, dx, dy);
  }
  for (unsigned i = 0; i < 4; ++i) {
    if ((a->began_mask & (1U << i)) != 0) {
      AnchorMove(
          (a->ended_mask & (1U << i)) != 0 ? &a->center[i] : &a->entered[i], c,
          s, dx, dy);
    }
  }
}
static bool AnchorLine(const MarkerFrame* f) {
  return f->line_valid && !f->wide_line && isfinite(f->line_x_m) &&
         isfinite(f->line_y_m) && f->line_x_m >= .02f && f->line_x_m <= .25f &&
         fabsf(f->line_y_m) <= .15f;
}
static void AnchorNormal(Marker* m, const MarkerFrame* f, float distance) {
  MarkerCrossAnchor* a = &m->cross;
  if (!AnchorLine(f)) {
    return;
  }
  const MarkerAnchorPoint point = {f->line_x_m, f->line_y_m};
  if (a->normal_count == 0) {
    a->normal[0] = point;
    a->normal_m[0] = distance;
    a->normal_count = 1;
  } else if (distance - a->normal_m[a->normal_count - 1U] >=
             kCrossNormalBaselineM) {
    if (a->normal_count == 2) {
      a->normal[0] = a->normal[1];
      a->normal_m[0] = a->normal_m[1];
    }
    a->normal[1] = point;
    a->normal_m[1] = distance;
    a->normal_count = 2;
  }
}
static void AnchorBegin(Marker* m, float distance) {
  MarkerCrossAnchor* a = &m->cross;
  a->active = true;
  a->first_failure =
      a->normal_count != 2 || distance - a->normal_m[1] > kCrossMaxNormalAgeM
          ? kAnchorFitPreLine
          : kAnchorFitPassed;
  a->began_mask = a->ended_mask = a->post_count = 0;
  if (m->cross_fit_relaxed) {
    a->max_step_m = 0;
  } else {
    a->angle_rad = 0;
  }
}
// The points that can react.: 15 without a missing one.
static uint8_t Present(const Marker* m) {
  return (uint8_t)(15U & ~(unsigned)m->missing_mask);
}
// The line after a crossing whose pulses all ended: from the line array only,
// so a pair without the four's values gives it too.
static void AnchorPost(Marker* m, const MarkerFrame* f, float distance) {
  MarkerCrossAnchor* a = &m->cross;
  if (a->began_mask == Present(m) && a->ended_mask == Present(m) &&
      m->active_mask == 0 && AnchorLine(f)) {
    const MarkerAnchorPoint point = {f->line_x_m, f->line_y_m};
    if (a->post_count == 0) {
      a->post[0] = point;
      a->post_from_m = distance;
      a->post_count = 1;
    } else if (distance - a->post_from_m >= kCrossNormalBaselineM) {
      a->post[1] = point;
      a->post_count = 2;
    }
  }
}
// An edge is at edge_m (edge_us): this pair, or halfway across a stretch
// without the four's values, so that far behind the sensors.
static void AnchorSample(Marker* m, const MarkerFrame* f, float distance,
                         uint8_t previous_mask, float edge_m,
                         uint32_t edge_us) {
  static const float y_m[] = {.060f, .078f, -.060f, -.078f};
  MarkerCrossAnchor* a = &m->cross;
  const float edge_x = m->config.sensor_forward_m - (distance - edge_m);
  for (unsigned i = 0; i < 4; ++i) {
    const uint8_t bit = (uint8_t)(1U << i);
    // channel i came from the sensor across the body.
    const float y = y_m[m->mirror ? i ^ 2U : i];
    if ((m->active_mask & bit) != 0 && (previous_mask & bit) == 0) {
      if ((a->began_mask & bit) != 0) {
        if (a->first_failure == kAnchorFitPassed) {
          a->first_failure = kAnchorFitPulseEdges;
        }
      } else {
        a->began_mask |= bit;
        a->entered[i] = (MarkerAnchorPoint){edge_x, y};
        a->pulse_from_m[i] = edge_m;
        a->entered_us[i] = edge_us;
      }
    }
    if ((m->active_mask & bit) == 0 && (previous_mask & bit) != 0) {
      if ((a->began_mask & bit) == 0 || (a->ended_mask & bit) != 0) {
        if (a->first_failure == kAnchorFitPassed) {
          a->first_failure = kAnchorFitPulseEdges;
        }
      } else {
        a->ended_mask |= bit;
        a->center[i] = (MarkerAnchorPoint){.5f * (a->entered[i].x_m + edge_x),
                                           .5f * (a->entered[i].y_m + y)};
        a->width_m[i] = edge_m - a->pulse_from_m[i];
        a->center_us[i] = a->entered_us[i] + (edge_us - a->entered_us[i]) / 2U;
      }
    }
  }
  AnchorPost(m, f, distance);
}
static MarkerAnchorFitResult AnchorFit(const Marker* m, const MarkerFrame* f,
                                       float* station, uint64_t* detected) {
  const MarkerCrossAnchor* a = &m->cross;
  if (!a->active) {
    return kAnchorFitInactive;
  }
  if (a->first_failure != kAnchorFitPassed) {
    return (MarkerAnchorFitResult)a->first_failure;
  }
  const uint8_t present = Present(m);
  if (a->began_mask != present || a->ended_mask != present) {
    return kAnchorFitPulseEdges;
  }
  if (a->normal_count != 2) {
    return kAnchorFitPreLine;
  }
  if (a->post_count != 2) {
    return kAnchorFitPostLine;
  }
  if (!m->saw_wide) {
    return kAnchorFitWide;
  }
  if (m->left_pairs < 2 || m->right_pairs < 2) {
    return kAnchorFitPairs;
  }
  const uint64_t max_duration =
      m->cross_fit_relaxed ? kCrossRelaxedMaxDurationUs : kCrossMaxDurationUs;
  if (f->captured_us - m->first_us > max_duration) {
    return kAnchorFitTime;
  }
  if (a->normal[1].x_m - a->normal[0].x_m < kCrossMinBaselineXM ||
      a->post[1].x_m - a->post[0].x_m < kCrossMinBaselineXM) {
    return kAnchorFitBaseline;
  }
  const MarkerAnchorPoint line[] = {a->normal[0], a->normal[1], a->post[0],
                                    a->post[1]};
  float lx = 0, ly = 0, cx = 0, cy = 0;
  float min_width = 1, max_width = 0;
  unsigned points = 0;
  for (unsigned i = 0; i < 4; ++i) {
    points += (present >> i) & 1U;
  }
  const float weight = 1.0f / (float)points;  // Both sides: points >= 2.
  for (unsigned i = 0; i < 4; ++i) {
    lx += line[i].x_m * .25f;
    ly += line[i].y_m * .25f;
    if ((present & (1U << i)) == 0) {
      continue;
    }
    cx += a->center[i].x_m * weight;
    cy += a->center[i].y_m * weight;
    min_width = fminf(min_width, a->width_m[i]);
    max_width = fmaxf(max_width, a->width_m[i]);
  }
  if (min_width < kCrossMinPulseM || max_width > kCrossMaxPulseM) {
    return kAnchorFitPulseWidth;
  }
  const float width_sampling =
      m->cross_fit_relaxed ? fminf(2 * a->max_step_m, kCrossMaxWidthSamplingM)
                           : 0;
  const float max_width_spread = kCrossMaxWidthSpreadM + width_sampling;
  if (max_width - min_width > max_width_spread) {
    return kAnchorFitWidthSpread;
  }
  float line_xx = 0, line_xy = 0, cross_yy = 0, cross_xy = 0;
  for (unsigned i = 0; i < 4; ++i) {
    line_xx += (line[i].x_m - lx) * (line[i].x_m - lx);
    line_xy += (line[i].x_m - lx) * (line[i].y_m - ly);
    if ((present & (1U << i)) == 0) {
      continue;
    }
    cross_yy += (a->center[i].y_m - cy) * (a->center[i].y_m - cy);
    cross_xy += (a->center[i].x_m - cx) * (a->center[i].y_m - cy);
  }
  if (line_xx < kCrossMinLineVariance || cross_yy < kCrossMinStripeVariance) {
    return kAnchorFitVariance;
  }
  const float slope_main = line_xy / line_xx;
  const float intercept_main = ly - slope_main * lx;
  const float slope_cross = cross_xy / cross_yy;
  const float intercept_cross = cx - slope_cross * cy;
  const float denominator = 1 - slope_cross * slope_main;
  if (fabsf(slope_main) > kCrossMaxMainSlope) {
    return kAnchorFitMainSlope;
  }
  if (denominator < kCrossMinDenominator ||
      fabsf(slope_cross + slope_main) > kCrossMaxSkewTan * denominator) {
    return kAnchorFitOrthogonal;
  }
  const float pre_dx = a->normal[1].x_m - a->normal[0].x_m;
  const float post_dx = a->post[1].x_m - a->post[0].x_m;
  const float direction_error = m->cross_fit_relaxed
                                    ? kCrossRelaxedDirectionSlopeError
                                    : kCrossMaxDirectionSlopeError;
  if (fabsf(a->normal[1].y_m - a->normal[0].y_m - slope_main * pre_dx) >
          direction_error * pre_dx ||
      fabsf(a->post[1].y_m - a->post[0].y_m - slope_main * post_dx) >
          direction_error * post_dx) {
    return kAnchorFitDirection;
  }
  for (unsigned i = 0; i < 4; ++i) {
    if (fabsf(line[i].y_m - intercept_main - slope_main * line[i].x_m) >
            kCrossMaxLineFitM ||
        ((present & (1U << i)) != 0 &&
         fabsf(a->center[i].x_m - intercept_cross -
               slope_cross * a->center[i].y_m) > kCrossMaxStripeFitM)) {
      return kAnchorFitResidual;
    }
  }
  const float x =
      (intercept_cross + slope_cross * intercept_main) / denominator;
  const float y = intercept_main + slope_main * x;
  *station = f->distance_m + x + slope_main * y;
  const float nominal =
      .5f * (m->first_m + m->last_active_m) + m->config.sensor_forward_m;
  if (!isfinite(*station) ||
      fabsf(*station - nominal) > kCrossMaxStationShiftM) {
    return kAnchorFitStation;
  }
  uint64_t ages = 0;
  for (unsigned i = 0; i < 4; ++i) {
    if ((present & (1U << i)) == 0) {
      continue;
    }
    ages += (uint32_t)((uint32_t)f->captured_us - a->center_us[i]);
  }
  *detected = f->captured_us - ages / points;
  return kAnchorFitPassed;
}

bool MarkerInit(Marker* m, const MarkerConfig* c) {
  // Only a configuration the judging cannot work with is refused.
  if (m == NULL || c == NULL || !isfinite(c->on_threshold) ||
      !isfinite(c->off_threshold) || c->off_threshold < 0 ||
      c->on_threshold <= c->off_threshold || c->on_threshold > 1 ||
      !isfinite(c->min_width_m) || c->min_width_m <= 0 ||
      !isfinite(c->max_width_m) || c->max_width_m <= c->min_width_m ||
      !isfinite(c->clear_m) || c->clear_m <= 0 || !isfinite(c->wide_memory_m) ||
      c->wide_memory_m < 0 || !isfinite(c->sensor_forward_m) ||
      c->sensor_forward_m < 0 || !isfinite(c->max_goal_swing_rad) ||
      c->max_goal_swing_rad <= 0 || c->max_gap_us == 0) {
    if (m != NULL) {
      *m = (Marker){.fault = true};
    }
    return false;
  }
  // No startup block: a marker under the sensors at the first frame opens a
  // candidate at once. Nothing was seen before the first frame, so the left
  // quiet distance and the broad-line memory start empty.
  *m = (Marker){.config = *c,
                .initialized = true,
                .last_left_m = -FLT_MAX,
                .last_wide_m = -FLT_MAX};
  return true;
}

// the longest the one right point left may react, its
// first to its last ON whatever dropped out between, and still be the 19 mm
// Goal marker. The robot's Goals measured 17..24 mm (hw186..hw531); GO alone on
// the neighbouring line of a hairpin, 39 mm.
static const float kLoneGoalMaxM = .032f;

static float Middle(float first, float last) { return .5f * (first + last); }

static void Emit(Marker* m, const MarkerFrame* f, bool too_long, MarkerEvent* e,
                 MarkerGoalCheck goal_check, const void* goal_context) {
  const float reacted = m->config.min_width_m;
  const bool left = m->left_on_m >= reacted;
  const bool right = m->right_on_m >= reacted;
  // 09: the broad line was seen (5 mm unbroken) from wide_memory_m before
  // the first reaction to the end of the candidate.
  const bool wide = m->last_wide_m >= m->first_m - m->config.wide_memory_m;
  MarkerKind kind = kMarkerRejected;
  // the reason is only written down; no branch below reads it.
  MarkerReason reason = kMarkerReasonNone;
  float position = Middle(m->first_m, m->last_active_m);
  const bool inner = m->inner_on_m >= reacted;
  const bool outer = m->outer_on_m >= reacted;
  // with one right point missing the Goal rests on
  // the other, which a neighbouring line can reach alone.
  const bool both_points = inner && outer;
  const bool lone = (m->missing_mask & kRightMask) != 0;
  const MarkerGoalPoints points =
      both_points ? kMarkerGoalBothPoints
      : !lone     ? kMarkerGoalOnePoint
      : m->right_last_m - m->right_first_m > kLoneGoalMaxM ? kMarkerGoalLoneLong
                                                           : kMarkerGoalLone;
  // The shape of a crossing: both sides reacted and the broad line seen. A
  // smudge or a later left marker beside Start gives no broad line, so Start
  // is kept; a crossing with the broad line missed is still taken as Start,
  // as before.
  const bool crossing_shape = left && right && wide;
  // a crossing line runs under both sides at
  // once and under the line array, which leads the marker sensors by
  // 13..30 mm, so a crossing shows broad frames. A Corner (left) and a Goal
  // (right) lie beside the line, outside the line array (49.5 mm > 41.6 mm),
  // at least 100 mm apart (rule: the 100 mm straight before the Goal). Swinging
  // out of a curve, the robot's slant brings them within clear_m (alljapan_2022
  // X, 25 mm). A slanted crossing also puts its sides apart (15 deg: about
  // 12 mm) and its broad line can stay under the 5 mm that counts it, so the shape alone does not tell them apart. With no counted
  // broad line and the sides ON at separate distances, the right part is
  // offered to the second run's Goal check as kMarkerGoalSplit: taken on X
  // only (N and C refuse it, as main), within e_pos of the record's Goal at
  // the candidate's position, never when the acceptance cannot judge, and
  // never where the record has a crossing near its Goal
  // (SecondRunAcceptSplitGoal). Refused, the candidate is a
  // Cross as before. The first run (no check) is unchanged. The heading
  // swing is the right part's: MarkerStep restarts the extremes at the right
  // side's first ON frame when the left had already reacted. Only this branch
  // reads the swing with both sides reacted, so no other judgement changes.
  const bool sides_apart =
      left && right && !m->saw_wide && !wide &&
      (m->left_last_m < m->right_first_m || m->right_last_m < m->left_first_m);
  if (m->gates == 0 && right && !crossing_shape) {
    // Start: the first right marker after launch is Start and lies on a
    // straight; broad line, length, turning and the main line are not
    // looked at. The shape
    // of a crossing is never Start: with Start missed, the first crossing
    // must not become Start.
    kind = kMarkerGate;
    position = Middle(m->right_first_m, m->right_last_m);
  } else if (m->gates == 0) {
    // Before Start only Start is given: a left, crossing,
    // broad or too long candidate is counted in rejected and gives no
    // Corner/Cross.
    reason = crossing_shape ? kMarkerReasonCrossBeforeStart
                            : kMarkerReasonBeforeStart;
  } else if (sides_apart && goal_check != NULL && (inner || outer) &&
             m->turn_max_rad - m->turn_min_rad <=
                 m->config.max_goal_swing_rad &&
             goal_check(goal_context, kMarkerGoalSplit,
                        Middle(m->right_first_m, m->right_last_m) +
                            m->config.sensor_forward_m)) {
    kind = kMarkerGate;
    position = Middle(m->right_first_m, m->right_last_m);
  } else if ((left && right) || wide) {
    kind = kMarkerCross;
  } else if (too_long) {
    kind = kMarkerRejected;
    reason = kMarkerReasonTooLong;
  } else if (right && (inner || outer) &&
             m->turn_max_rad - m->turn_min_rad <=
                 m->config.max_goal_swing_rad) {
    const float goal = Middle(m->right_first_m, m->right_last_m);
    if (goal_check != NULL ? goal_check(goal_context, points,
                                        goal + m->config.sensor_forward_m)
                           : both_points || points == kMarkerGoalLone) {
      kind = kMarkerGate;
      position = goal;
    } else if (both_points) {
      reason = kMarkerReasonGoalEarly;
    } else {
      ++m->one_point;
      reason = kMarkerReasonOnePoint;
    }
  } else if (right && (both_points || (lone && (inner || outer)))) {
    ++m->swung;  // Over the heading swing: counted only.
    reason = kMarkerReasonSwung;
  } else if (right) {
    ++m->one_point;  // A neighbouring or the main line: counted only.
    reason = kMarkerReasonOnePoint;
  } else if (left) {
    // Every left marker, however close to the last.
    kind = kMarkerCorner;
    position = Middle(m->left_first_m, m->left_last_m);
  } else {
    reason = kMarkerReasonShort;
  }
  *e = (MarkerEvent){.kind = kind,
                     .id = ++m->event_id,
                     .position_m = position + m->config.sensor_forward_m,
                     .detected_us = m->first_us,
                     .confirmed_us = f->captured_us,
                     .valid = true,
                     .reason = (uint8_t)reason};
  if (kind == kMarkerCross) {
    float station = 0;
    uint64_t detected = 0;
    const MarkerAnchorFitResult fit = AnchorFit(m, f, &station, &detected);
    ++m->anchor_fit[fit];
    e->cross_anchor = fit == kAnchorFitPassed;
    if (e->cross_anchor) {
      e->position_m = station;
      e->detected_us = detected;
    }
  }
  if (kind == kMarkerRejected) {
    ++m->rejected;
  }
  if (kind == kMarkerGate) {
    ++m->gates;
  }
  m->cross.active = false;
  m->pending = false;
}

static float MedianYaw(float a, float b, float c) {
  return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

static bool Usable(const MarkerFrame* f) {
  if (!f->valid || !isfinite(f->distance_m) || !isfinite(f->yaw_rad_s)) {
    return false;
  }
  for (int i = 0; i < 4; ++i) {
    if (!isfinite(f->reflection[i])) {
      return false;
    }
  }
  return true;
}

bool MarkerSetMirror(Marker* m, bool mirror) {
  if (m == NULL || !m->initialized || m->mirror_fixed) {
    return false;
  }
  m->mirror = mirror;
  return true;
}

bool MarkerSetMissing(Marker* m, uint8_t physical_mask) {
  if (m == NULL || !m->initialized || m->mirror_fixed) {
    return false;
  }
  const unsigned mask = physical_mask & 15U;
  m->missing_mask =
      (uint8_t)(m->mirror ? ((mask & 3U) << 2) | (mask >> 2) : mask);
  return true;
}

bool MarkerStep(Marker* m, const MarkerFrame* f, MarkerEvent* e) {
  return MarkerStepWithGoalCheck(m, f, e, NULL, NULL);
}

bool MarkerStepWithGoalCheck(Marker* m, const MarkerFrame* f, MarkerEvent* e,
                             MarkerGoalCheck goal_check,
                             const void* goal_context) {
  if (e == NULL) {
    return false;
  }
  *e = (MarkerEvent){0};
  if (m == NULL || f == NULL || !m->initialized) {
    return false;
  }
  // the only place the sides are exchanged. CI/CO
  // take GI/GO and back, inner with inner and outer with outer, so a missing
  // value stays with its channel. Everything below sees the swapped frame.
  // The setting is fixed by the first frame, before its usability is
  // judged.
  m->mirror_fixed = true;
  MarkerFrame mirrored;
  if (m->mirror) {
    mirrored = *f;
    for (unsigned i = 0; i < 4; ++i) {
      mirrored.reflection[i] = f->reflection[i ^ 2U];
    }
    f = &mirrored;
  }
  e->valid = true;
  if (m->have_frame && f->generation == m->previous.generation &&
      f->captured_us == m->previous.captured_us) {
    return true;  // The same record again.
  }
  if (!Usable(f)) {
    ++m->skips.invalid;
    return true;
  }
  if (m->have_frame && f->captured_us <= m->previous.captured_us) {
    ++m->skips.disordered;
    return true;
  }
  float travel = 0, angle = 0;
  float distance = f->distance_m;
  const uint8_t previous_mask = m->active_mask;
  if (!m->have_frame) {
    m->yaw_history[0] = m->yaw_history[1] = f->yaw_rad_s;
    m->filtered_yaw_rad_s = f->yaw_rad_s;
  } else {
    if (distance < m->furthest_m) {
      ++m->skips.reversed;
      distance = m->furthest_m;
    }
    travel = distance - m->furthest_m;
  }
  const float filtered_yaw =
      MedianYaw(m->yaw_history[0], m->yaw_history[1], f->yaw_rad_s);
  if (m->have_frame) {
    const float dt =
        (float)(f->captured_us - m->previous.captured_us) / kMicroseconds;
    angle = .5f * (m->filtered_yaw_rad_s + filtered_yaw) * dt;
  }
  AnchorAdvance(m, travel, angle);
  m->yaw_history[0] = m->yaw_history[1];
  m->yaw_history[1] = f->yaw_rad_s;
  m->filtered_yaw_rad_s = filtered_yaw;
  m->previous = *f;
  m->furthest_m = distance;
  m->have_frame = true;

  // The broad line: over usable
  // pairs, an unbroken broad stretch adds the distance travelled; a usable
  // narrow pair resets it. A pair whose line array is unusable is skipped
  // (it neither adds nor resets; the distance across it is added by the next
  // usable broad pair). While the stretch is at least min_width_m long, its
  // position is the one place remembered. Nothing is added up across
  // stretches and nothing extends a memory.
  if (!f->line_unusable) {
    if (!f->wide_line) {
      m->in_wide = false;
      m->wide_run_m = 0;
    } else {
      if (m->in_wide) {
        m->wide_run_m += distance - m->wide_from_m;
      }
      m->in_wide = true;
      m->wide_from_m = distance;
      if (m->wide_run_m >= m->config.min_width_m) {
        m->last_wide_m = distance;
        m->last_wide_len_m = m->wide_run_m;
      }
    }
  }
  if (f->reflection_unknown) {
    // the line array and the motion above count; the
    // four keep their ON/OFF, give no edge and decide nothing this pair.
    if (m->pending) {
      m->turn_rad += angle;
      m->turn_min_rad = fminf(m->turn_min_rad, m->turn_rad);
      m->turn_max_rad = fmaxf(m->turn_max_rad, m->turn_rad);
      m->saw_wide |= f->wide_line && !f->line_unusable;
      m->wide_on_m = fmaxf(m->wide_on_m, m->wide_run_m);  // Display only.
    } else {
      AnchorNormal(m, f, distance);
    }
    m->unseen_gap = true;
    if (!m->pending) {
      return true;
    }
    AnchorPost(m, f, distance);
    // A candidate last seen all OFF closes after clear_m as before (an
    // unseen stretch adds no ON). One last seen ON waits for the values, but
    // not past max_width_m + clear_m from its ON stretch: a real
    // marker is OFF by then, so it closes as seen. The next opens with the
    // first values again, even on a marker.
    const bool seen_off =
        m->active_mask == 0 && distance - m->last_active_m >= m->config.clear_m;
    const bool unseen_long =
        m->active_mask != 0 &&
        distance - m->run_first_m > m->config.max_width_m + m->config.clear_m;
    if (seen_off || unseen_long) {
      Emit(m, f, false, e, goal_check, goal_context);
      m->blocked = false;
      if (unseen_long) {
        m->active_mask = 0;
      }
    }
    return true;
  }
  // ON distance counts only between two frames that both saw the four.
  const bool across_unseen = m->unseen_gap;
  m->unseen_gap = false;
  // A time whose low 32 bits are 0 reads as "none yet": its edge is then at
  // this pair, as before (one microsecond in 71 minutes).
  const uint32_t now_us = (uint32_t)f->captured_us;
  const bool halfway = across_unseen && m->seen_us != 0U;
  const float edge_m = halfway ? Middle(m->seen_m, distance) : distance;
  const uint32_t edge_us =
      halfway ? m->seen_us + (now_us - m->seen_us) / 2U : now_us;
  m->seen_m = distance;
  m->seen_us = now_us;
  for (int i = 0; i < 4; ++i) {
    const uint8_t bit = (uint8_t)(1U << i);
    const float threshold = (m->active_mask & bit) ? m->config.off_threshold
                                                   : m->config.on_threshold;
    if (f->reflection[i] >= threshold && (m->missing_mask & bit) == 0) {
      m->active_mask |= bit;
    } else {
      m->active_mask &= (uint8_t)~bit;
    }
  }
  const bool left_on = (m->active_mask & kLeftMask) != 0;
  const bool right_on = (m->active_mask & kRightMask) != 0;
  // Measured before this frame: a candidate's own reaction is not counted.
  const float left_quiet = distance - m->last_left_m;
  if (left_on) {
    m->last_left_m = distance;
  }
  if (m->pending) {
    // The heading's swing (Goal only): a wobble stays small, a curve or
    // an S-bend joint (left then right) grows it.
    m->turn_rad += angle;
    m->turn_min_rad = fminf(m->turn_min_rad, m->turn_rad);
    m->turn_max_rad = fmaxf(m->turn_max_rad, m->turn_rad);
  } else {
    AnchorNormal(m, f, distance);
  }
  if (m->blocked) {
    // After a too-long span the next candidate opens once every channel is
    // OFF (a marker still under the sensors is not a new one).
    m->blocked = m->active_mask != 0;
    return true;
  }
  const bool opening = !m->pending && m->active_mask != 0;
  if (opening) {
    m->pending = true;
    m->first_m = m->last_active_m = m->run_first_m = distance;
    m->first_us = f->captured_us;
    m->seen_mask = m->left_pairs = m->right_pairs = 0;
    m->right_on_m = m->left_on_m = m->inner_on_m = m->outer_on_m = 0;
    m->turn_rad = m->turn_min_rad = m->turn_max_rad = 0;
    m->pre_corner_quiet_m = left_quiet;
    // The line array is 13..30 mm ahead of the marker sensors: its broad
    // stretch usually ends before the candidate opens.
    const bool recent_wide =
        distance - m->last_wide_m <= m->config.wide_memory_m;
    m->wide_on_m = recent_wide ? m->last_wide_len_m : 0;  // Display only.
    m->saw_wide = recent_wide;
    AnchorBegin(m, distance);
  }
  if (!m->pending) {
    return true;
  }
  AnchorSample(m, f, distance, previous_mask, edge_m, edge_us);
  const uint8_t seen_before = m->seen_mask;
  m->seen_mask |= m->active_mask;
  m->saw_wide |= f->wide_line && !f->line_unusable;
  m->wide_on_m = fmaxf(m->wide_on_m, m->wide_run_m);  // Display only.
  // A side's distance counts only between two frames where it is ON, so one
  // false frame adds nothing.
  if (right_on) {
    if ((seen_before & kRightMask) == 0) {
      m->right_first_m = distance;
      if (m->left_on_m >= m->config.min_width_m) {
        // a Corner before the Goal in the same
        // candidate; the Goal's swing is the right part's (Emit).
        m->turn_min_rad = m->turn_max_rad = m->turn_rad;
      }
    }
    m->right_last_m = distance;
    if (!across_unseen && (previous_mask & kRightMask) != 0) {
      m->right_on_m += travel;
    }
  }
  if (left_on) {
    if ((seen_before & kLeftMask) == 0) {
      m->left_first_m = distance;
    }
    m->left_last_m = distance;
    if (!across_unseen && (previous_mask & kLeftMask) != 0) {
      m->left_on_m += travel;
    }
  }
  // GI and GO each, the same way: test the distance of each point.
  if (!across_unseen && (m->active_mask & previous_mask & kInnerRight) != 0) {
    m->inner_on_m += travel;
  }
  if (!across_unseen && (m->active_mask & previous_mask & kOuterRight) != 0) {
    m->outer_on_m += travel;
  }
  // Every present channel of a side together: CrossAnchor's pulse evidence
  // only. A side with both missing never counts, so it gives no anchor.
  const uint8_t left_need = kLeftMask & Present(m);
  const uint8_t right_need = kRightMask & Present(m);
  if (left_need != 0 && (m->active_mask & kLeftMask) == left_need &&
      m->left_pairs < kPairFrames) {
    ++m->left_pairs;
  }
  if (right_need != 0 && (m->active_mask & kRightMask) == right_need &&
      m->right_pairs < kPairFrames) {
    ++m->right_pairs;
  }
  if (m->active_mask != 0) {
    if (previous_mask == 0) {
      m->run_first_m = distance;  // An unbroken ON stretch begins.
    }
    m->last_active_m = distance;
  }
  // 09: too long is ON continuing past 60 mm; an OFF gap starts over.
  const bool too_long =
      m->active_mask != 0 && distance - m->run_first_m > m->config.max_width_m;
  if (too_long || distance - m->last_active_m >= m->config.clear_m) {
    Emit(m, f, too_long, e, goal_check, goal_context);
    m->blocked = too_long && m->active_mask != 0;
  }
  return true;
}
