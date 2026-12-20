#include "route_plan.h"

#include <math.h>
#include <stdint.h>

const float kRoutePlanMaxSpeed = 5;
const float kRoutePlanQueryMaxUncertaintyM = 1;
const float kRoutePlanMaxLateralAccel = 4 * 9.80665f;
// the slots' accel and decel take up to about 3 G.
const float kRoutePlanMaxLongitudinalAccel = 30;
const float kRoutePlanYawShare = .8f;
// The rows are about 10 mm apart, but the Goal's confirmation can store one
// right after the last: over less than this the rounding, not the path, would
// set the slope.
static const float kSlopeMinDistanceM = .005f;

const RoutePlanConfig kRoutePlanDefaultConfig = {.max_speed_m_s = 2,
                                                 .lateral_accel_m_s2 = 7.84532f,
                                                 .accel_m_s2 = 2,
                                                 .decel_m_s2 = 2,
                                                 .start_speed_m_s = .5f,
                                                 .finish_speed_m_s = 1,
                                                 .curvature_window_m = .04f,
                                                 .position_margin_m = .05f,
                                                 .curvature_factor = 1.15f,
                                                 .stop_clear_m = .15f,
                                                 .stop_limit_m = .85f,
                                                 .stop_margin_m = .15f,
                                                 .stop_delay_s = .05f};

static bool ConfigValid(const RoutePlanConfig* c) {
  return c != NULL && isfinite(c->max_speed_m_s) && c->max_speed_m_s > 0 &&
         c->max_speed_m_s <= kRoutePlanMaxSpeed &&
         isfinite(c->lateral_accel_m_s2) && c->lateral_accel_m_s2 > 0 &&
         c->lateral_accel_m_s2 <= kRoutePlanMaxLateralAccel &&
         isfinite(c->accel_m_s2) && c->accel_m_s2 > 0 &&
         c->accel_m_s2 <= kRoutePlanMaxLongitudinalAccel &&
         isfinite(c->decel_m_s2) && c->decel_m_s2 > 0 &&
         c->decel_m_s2 <= kRoutePlanMaxLongitudinalAccel &&
         isfinite(c->start_speed_m_s) && c->start_speed_m_s > 0 &&
         c->start_speed_m_s <= c->max_speed_m_s &&
         isfinite(c->finish_speed_m_s) && c->finish_speed_m_s > 0 &&
         c->finish_speed_m_s <= c->max_speed_m_s &&
         isfinite(c->curvature_window_m) && c->curvature_window_m >= .005f &&
         c->curvature_window_m <= .2f && isfinite(c->position_margin_m) &&
         c->position_margin_m >= 0 && c->position_margin_m <= .5f &&
         isfinite(c->curvature_factor) && c->curvature_factor >= 1 &&
         c->curvature_factor <= 3 && isfinite(c->motor_force_accel_m_s2) &&
         c->motor_force_accel_m_s2 >= 0 && isfinite(c->motor_drag_per_s) &&
         c->motor_drag_per_s >= 0 && isfinite(c->steering_reserve) &&
         c->steering_reserve >= 0 && c->steering_reserve < 1 &&
         // The model must still accelerate in a curve at the top speed.
         (c->motor_force_accel_m_s2 == 0 ||
          c->motor_force_accel_m_s2 * (1 - c->steering_reserve) -
                  c->motor_drag_per_s * c->max_speed_m_s >
              0) &&
         isfinite(c->response_time_s) && c->response_time_s >= 0 &&
         c->response_time_s <= .5f && isfinite(c->stop_clear_m) &&
         c->stop_clear_m >= 0 && isfinite(c->stop_limit_m) &&
         c->stop_limit_m <= 10 && isfinite(c->stop_margin_m) &&
         c->stop_margin_m > 0 &&
         c->stop_limit_m > c->stop_clear_m + c->stop_margin_m &&
         isfinite(c->stop_delay_s) && c->stop_delay_s >= 0 &&
         c->stop_delay_s <= 1 && isfinite(c->curve_derate) &&
         c->curve_derate >= 0 && c->curve_derate <= .30f &&
         isfinite(c->goal_decel_max_m_s2) && c->goal_decel_max_m_s2 >= 0 &&
         c->goal_decel_max_m_s2 <= kRoutePlanMaxLongitudinalAccel &&
         isfinite(c->yaw_accel_limit_rad_s2) && c->yaw_accel_limit_rad_s2 >= 0;
}

float RouteGoalBrakeDistance(const RoutePlanConfig* c) {
  return (c->stop_limit_m - c->stop_clear_m) * .5f;
}

float RouteGoalDeceleration(float speed, float remaining, float maximum) {
  const float squared = speed * speed;
  const float twice_remaining = 2 * remaining;
  // Test before dividing, including when the centre has already passed.
  return squared >= maximum * twice_remaining ? maximum
                                              : squared / twice_remaining;
}

// Without a derate or a motor model the share changes nothing.
static float LateralShare(const RoutePlanConfig* c, float curvature) {
  return c->curve_derate > 0 || c->motor_force_accel_m_s2 > 0
             ? fminf(1, c->max_speed_m_s * c->max_speed_m_s * fabsf(curvature) /
                            c->lateral_accel_m_s2)
             : 0;
}
static float SegmentCurvature(const RoutePlanPoint* a,
                              const RoutePlanPoint* b) {
  return fmaxf(fabsf(a->curvature_per_m), fabsf(b->curvature_per_m));
}

// Bounds one slope: 40 mm hold about five rows at the 10 mm record interval.
enum { kSlopeMaxRows = 16 };
// Change of curvature per metre across the segment ending at row i (i > 0),
// unsigned: between the mean curvature of the rows within curvature_window_m
// before it and after it. One row alone carries the recorded XY's millimetre,
// several /m of curvature that the body (about 40 mm of delay) never turns
// into; a ramp at least two windows long keeps its slope.
static float SegmentSlope(const RoutePlanConfig* c, const RoutePlanPoint* p,
                          size_t count, size_t i) {
  float left_k = 0, left_m = 0, right_k = 0, right_m = 0;
  size_t left = 0, right = 0;
  // Distances from the segment's end keep their resolution on a long course.
  const float origin = p[i].distance_m;
  const float before = p[i - 1].distance_m - c->curvature_window_m;
  const float after = origin + c->curvature_window_m;
  do {
    const RoutePlanPoint* q = &p[i - 1 - left++];
    left_k += q->curvature_per_m;
    left_m += q->distance_m - origin;
  } while (left < i && left < kSlopeMaxRows &&
           p[i - 1 - left].distance_m >= before);
  do {
    const RoutePlanPoint* q = &p[i + right++];
    right_k += q->curvature_per_m;
    right_m += q->distance_m - origin;
  } while (i + right < count && right < kSlopeMaxRows &&
           p[i + right].distance_m <= after);
  return fabsf(right_k / (float)right - left_k / (float)left) /
         fmaxf(right_m / (float)right - left_m / (float)left,
               kSlopeMinDistanceM);
}

// Motor force left on this segment after reserving steering and after the
// part of the wheel currents the change of the yaw rate takes.
static float MotorForce(const RoutePlanConfig* c, float share, float slope,
                        float speed) {
  const float yaw = c->yaw_accel_limit_rad_s2 > 0
                        ? speed * speed * slope / c->yaw_accel_limit_rad_s2
                        : 0;
  return c->motor_force_accel_m_s2 *
         fmaxf(0, 1 - c->steering_reserve * share - yaw);
}

// -04: following the path turns the body at v·κ, whose change is
// v²·dκ/ds + κ·a. Both at their worst sign within the yaw share the speed
// table keeps (kRoutePlanYawShare), the most a speed may change on this
// segment. Without a yaw limit or on a straight, no bound.
static float YawRoom(const RoutePlanConfig* c, float curvature, float slope,
                     float speed) {
  if (!(c->yaw_accel_limit_rad_s2 > 0) || fabsf(curvature) <= .00001f) {
    return INFINITY;
  }
  return fmaxf(0, kRoutePlanYawShare * c->yaw_accel_limit_rad_s2 -
                      speed * speed * slope) /
         fabsf(curvature);
}

// a speed change a over a segment ds long from speed v
// ends at u, u² = v² + 2·a·ds, the segment's fast side. The yaw demand
// u²·dκ/ds + |κ|·a within the yaw share there:
// a <= (share·α - v²·dκ/ds) / (|κ| + 2·dκ/ds·ds). With ds = 0, YawRoom.
static float YawRoomAcross(const RoutePlanConfig* c, float curvature,
                           float slope, float speed, float ds) {
  if (!(c->yaw_accel_limit_rad_s2 > 0)) {
    return INFINITY;
  }
  const float k = fabsf(curvature) > .00001f ? fabsf(curvature) : 0;
  const float denominator = k + 2 * slope * ds;
  if (!(denominator > 0)) {
    return INFINITY;
  }
  return fmaxf(0, kRoutePlanYawShare * c->yaw_accel_limit_rad_s2 -
                      speed * speed * slope) /
         denominator;
}
// The motors' force at the fast side u, with a <= M·(1 - r·share -
// u²·dκ/ds/α): a <= MotorForce(v) / (1 + 2·M·dκ/ds·ds/α).
static float MotorForceAcross(const RoutePlanConfig* c, float share,
                              float slope, float speed, float ds) {
  const float force = MotorForce(c, share, slope, speed);
  return c->yaw_accel_limit_rad_s2 > 0
             ? force / (1 + 2 * c->motor_force_accel_m_s2 * slope * ds /
                                c->yaw_accel_limit_rad_s2)
             : force;
}
// Acceleration from speed over a segment ds long, its bounds held at the
// fast side; the drag at the most the far end can reach.
static float AccelerationAcross(const RoutePlanConfig* c, float curvature,
                                float slope, float speed, float ds) {
  const float share = LateralShare(c, curvature);
  const float requested = c->accel_m_s2 * (1 - c->curve_derate * share);
  float accel = requested;
  if (c->motor_force_accel_m_s2 > 0) {
    const float motors = MotorForceAcross(c, share, slope, speed, ds);
    const float top =
        sqrtf(speed * speed + 2 * fmaxf(0, fminf(requested, motors)) * ds);
    accel = fmaxf(0, fminf(requested, motors - c->motor_drag_per_s * top));
  }
  accel = fminf(YawRoomAcross(c, curvature, slope, speed, ds), accel);
  if (c->force_model != NULL) {
    const float fast = sqrtf(speed * speed + 2 * accel * ds);
    accel = RouteForceAlong(c->force_model, fast, curvature, slope, accel);
  }
  return accel;
}
float RoutePlanAcceleration(const RoutePlanConfig* c, float curvature,
                            float slope, float speed) {
  return AccelerationAcross(c, curvature, slope, speed, 0);
}

float RoutePlanReach(const RoutePlan* p, size_t i, float before) {
  const RoutePlanPoint* q = &p->points[i];
  if (i == 0) {
    return q->speed_m_s;
  }
  const float ds = q->distance_m - q[-1].distance_m;
  const float accel = AccelerationAcross(
      &p->config, SegmentCurvature(q - 1, q),
      SegmentSlope(&p->config, p->points, p->count, i), before, ds);
  return fminf(q->speed_m_s, sqrtf(before * before + 2 * accel * ds));
}

enum {
  kBuildPoints,
  kBuildEvents,
  kBuildEventEnds,
  kBuildCurveLeft,
  kBuildCurveRight,
  kBuildCurveValue,
  kBuildSpeedLeft,
  kBuildSpeedRight,
  kBuildSpeedScan,
  kBuildSpeedValue,
  kBuildPreview,
  kBuildCaps,
  kBuildGoal,
  kBuildBackward,
  kBuildStart,
  kBuildPublish
};
static bool Begin(RoutePlanBuilder* b, RoutePlan* p, const RoutePlanConfig* c,
                  RoutePlanPoint* out, size_t n) {
  if (p != NULL) {
    *p = (RoutePlan){0};
  }
  if (b == NULL) {
    return false;
  }
  *b = (RoutePlanBuilder){.status = kRoutePlanBuildInvalid};
  if (p == NULL || !ConfigValid(c) || out == NULL || n < 3 ||
      n > kRoutePlanMaxPoints) {
    return false;
  }
  b->output = p;
  b->points = out;
  b->count = n;
  b->config = *c;
  b->status = kRoutePlanBuildRunning;
  return true;
}
bool RoutePlanBegin(RoutePlanBuilder* b, RoutePlan* p, const RouteRecord* r,
                    const RoutePlanConfig* c, RoutePlanPoint* out, size_t cap) {
  if (!Begin(b, p, c, out, r == NULL ? 0 : r->point_count)) {
    return false;
  }
  if (!r->initialized || !r->complete || r->phase != kRouteComplete ||
      r->fault != kRouteNoFault || r->points == NULL || r->events == NULL ||
      r->point_count > r->point_capacity || r->point_count > cap ||
      r->event_count < 2 || r->event_count > r->event_capacity ||
      !isfinite(r->start_m) || !isfinite(r->goal_m) ||
      r->goal_m <= r->start_m) {
    b->status = kRoutePlanBuildInvalid;
    return false;
  }
  b->record = r;
  b->length_m = r->goal_m - r->start_m;
  return true;
}
bool RoutePlanBeginCurve(RoutePlanBuilder* b, RoutePlan* p,
                         const RoutePlanConfig* c, RoutePlanPoint* out,
                         size_t n, float length) {
  if (!Begin(b, p, c, out, n)) {
    return false;
  }
  if (!isfinite(length) || length <= 0) {
    b->status = kRoutePlanBuildInvalid;
    return false;
  }
  b->curve = true;
  b->length_m = length;
  return true;
}
static float GoalEntrySpeed(float decel, float distance, float delay) {
  const float delay_speed = decel * delay;
  return 2 * decel * distance /
         (sqrtf(delay_speed * delay_speed + 2 * decel * distance) +
          delay_speed);
}

static void Caps(RoutePlanBuilder* b) {
  const RoutePlanConfig* c = &b->config;
  const bool motor = c->motor_force_accel_m_s2 > 0;
  const float full = c->motor_force_accel_m_s2;
  const float turn = full * (1 - c->steering_reserve);
  const float accel = motor ? fminf(c->accel_m_s2, full) : c->accel_m_s2;
  const float decel = motor ? fminf(c->decel_m_s2, full) : c->decel_m_s2;
  const float turn_accel =
      motor
          ? fminf(c->accel_m_s2, turn - c->motor_drag_per_s * c->max_speed_m_s)
          : c->accel_m_s2;
  const float turn_decel = motor ? fminf(c->decel_m_s2, turn) : c->decel_m_s2;
  float stop_distance = c->stop_limit_m - c->stop_clear_m - c->stop_margin_m;
  float goal_speed =
      fminf(c->finish_speed_m_s,
            GoalEntrySpeed(turn_decel, stop_distance, c->stop_delay_s));
  if (c->goal_decel_max_m_s2 > 0) {
    // Until the new braking rate is confirmed on the robot, preserve the
    // slot-rate envelope in addition to the new centered-stop envelope.
    stop_distance = RouteGoalBrakeDistance(c);
    const float goal_decel =
        motor ? fminf(c->goal_decel_max_m_s2, turn) : c->goal_decel_max_m_s2;
    goal_speed = fminf(
        goal_speed, GoalEntrySpeed(goal_decel, stop_distance, c->stop_delay_s));
  }
  b->candidate = (RoutePlan){.config = *c,
                             .points = b->points,
                             .count = b->count,
                             .length_m = b->length_m,
                             .effective_accel_m_s2 = accel,
                             .effective_decel_m_s2 = decel,
                             .turn_accel_m_s2 = turn_accel,
                             .turn_decel_m_s2 = turn_decel,
                             .goal_speed_m_s = goal_speed,
                             .stop_distance_m = stop_distance,
                             .source = b->record};
}
RoutePlanBuildStatus RoutePlanStep(RoutePlanBuilder* b, size_t budget) {
  if (b == NULL) {
    return kRoutePlanBuildInvalid;
  }
  b->last_work = 0;
  if (b->status != kRoutePlanBuildRunning) {
    return b->status;
  }
  const RoutePlanConfig* c = &b->config;
  const RouteRecord* r = b->record;
  RoutePlanPoint* out = b->points;
  const size_t n = b->count;
  while (b->last_work < budget && b->status == kRoutePlanBuildRunning) {
    ++b->last_work;
    ++b->total_work;
    const size_t i = b->index;
    switch (b->phase) {
      case kBuildPoints:
        if (b->curve) {
          if (!isfinite(out[i].distance_m) || fabsf(out[i].distance_m) > 1000 ||
              !isfinite(out[i].curvature_per_m) ||
              fabsf(out[i].curvature_per_m) > 1000 ||
              (i && out[i].distance_m <= out[i - 1].distance_m)) {
            b->status = kRoutePlanBuildInvalid;
            break;
          }
        } else {
          const RoutePoint* q = &r->points[i];
          if (!isfinite(q->distance_m) || !isfinite(q->heading_rad) ||
              !isfinite(q->x_m) || !isfinite(q->y_m) ||
              (i && (q->distance_m <= r->points[i - 1].distance_m ||
                     q->distance_m - r->points[i - 1].distance_m > .1f ||
                     q->elapsed_us <= r->points[i - 1].elapsed_us))) {
            b->status = kRoutePlanBuildInvalid;
            break;
          }
          out[i] = (RoutePlanPoint){.distance_m = q->distance_m - r->start_m};
        }
        if (++b->index == n) {
          b->index = 0;
          b->phase = b->curve ? kBuildSpeedLeft : kBuildEvents;
        }
        break;
      case kBuildEvents: {
        const RouteEvent* e = &r->events[i];
        if (e->row_index >= n || !isfinite(e->position_m) ||
            (i && (e->id <= r->events[i - 1].id ||
                   e->position_m < r->events[i - 1].position_m))) {
          b->status = kRoutePlanBuildInvalid;
          break;
        }
        if (++b->index == r->event_count) {
          b->index = 0;
          b->phase = kBuildEventEnds;
        }
        break;
      }
      case kBuildEventEnds:
        if (r->events[0].kind != kRouteStart ||
            r->events[r->event_count - 1].kind != kRouteFinish) {
          b->status = kRoutePlanBuildInvalid;
        } else {
          b->phase = kBuildCurveLeft;
        }
        break;
      case kBuildCurveLeft:
        if (b->left + 1 < i &&
            out[b->left + 1].distance_m <
                out[i].distance_m - c->curvature_window_m * .5f) {
          ++b->left;
        } else {
          b->phase = kBuildCurveRight;
        }
        break;
      case kBuildCurveRight:
        if (b->right + 1 < n &&
            out[b->right].distance_m <
                out[i].distance_m + c->curvature_window_m * .5f) {
          ++b->right;
        } else {
          b->phase = kBuildCurveValue;
        }
        break;
      case kBuildCurveValue: {
        const float ds = out[b->right].distance_m - out[b->left].distance_m;
        const float angle =
            r->points[b->right].heading_rad - r->points[b->left].heading_rad;
        out[i].curvature_per_m =
            atan2f(sinf(angle), cosf(angle)) / ds * c->curvature_factor;
        b->phase = kBuildCurveLeft;
        if (++b->index == n) {
          b->index = b->left = b->right = 0;
          b->phase = kBuildSpeedLeft;
        }
        break;
      }
      case kBuildSpeedLeft:
        if (b->left + 1 < i && out[b->left].distance_m <
                                   out[i].distance_m - c->position_margin_m) {
          ++b->left;
        } else {
          b->phase = kBuildSpeedRight;
        }
        break;
      case kBuildSpeedRight:
        if (b->right + 1 < n && out[b->right].distance_m <
                                    out[i].distance_m + c->position_margin_m) {
          ++b->right;
        } else {
          b->scan = b->left;
          b->peak_curvature = b->peak_slope = 0;
          b->phase = kBuildSpeedScan;
        }
        break;
      case kBuildSpeedScan:
        b->peak_curvature =
            fmaxf(b->peak_curvature, fabsf(out[b->scan].curvature_per_m));
        if (b->scan > b->left) {
          b->peak_slope =
              fmaxf(b->peak_slope, SegmentSlope(c, out, n, b->scan));
        }
        if (++b->scan > b->right) {
          b->phase = kBuildSpeedValue;
        }
        break;
      case kBuildSpeedValue: {
        const float lateral =
            c->force_model != NULL
                ? RoutePlanForceLateral(c, c->max_speed_m_s, 0)
                : c->lateral_accel_m_s2;
        out[i].speed_m_s =
            b->peak_curvature > .00001f
                ? fminf(c->max_speed_m_s, sqrtf(lateral / b->peak_curvature))
                : c->max_speed_m_s;
        // The wheels cannot turn the body into a curve or out of it faster
        // than their current allows.
        if (c->yaw_accel_limit_rad_s2 > 0 && b->peak_slope > .00001f) {
          out[i].speed_m_s =
              fminf(out[i].speed_m_s,
                    sqrtf(kRoutePlanYawShare * c->yaw_accel_limit_rad_s2 /
                          b->peak_slope));
        }
        if (b->preview_curvature && i + 1 < n) {
          b->scan = i + 1;
          b->phase = kBuildPreview;
          break;
        }
      }
      // fall through
      case kBuildPreview:
        if (b->preview_curvature && i + 1 < n) {
          const float target_m = fminf(
              out[n - 1].distance_m,
              out[i].distance_m + RoutePlanAdvancedLookahead(out[i].speed_m_s));
          if (b->scan + 1 < n && out[b->scan].distance_m < target_m) {
            ++b->scan;
            break;
          }
          const float curvature =
              c->curvature_factor *
              fabsf(b->preview_curvature(b->preview_context, out, i, b->scan,
                                         target_m));
          const float speed = out[i].speed_m_s;
          // The lookahead sees the turn before the axle reaches it. At
          // entry reserve the feasible straight-line braking force as the
          // chord starts bending more than the local path. The backward
          // pass carries the resulting limit upstream.
          const float decel =
              curvature > fabsf(out[i].curvature_per_m)
                  ? RouteForceAlong(c->force_model, speed, 0, 0, -c->decel_m_s2)
                  : 0;
          const float lateral = RoutePlanForceLateral(c, speed, -decel);
          if (out[i].speed_m_s * out[i].speed_m_s * curvature > lateral) {
            out[i].speed_m_s = sqrtf(lateral / curvature);
          }
        }
        b->phase = kBuildSpeedLeft;
        if (++b->index == n) {
          b->index = 0;
          b->phase = kBuildCaps;
        }
        break;
      case kBuildCaps:
        Caps(b);
        b->phase = kBuildGoal;
        break;
      case kBuildGoal: {
        const float margin = c->goal_position_margin_m > 0
                                 ? c->goal_position_margin_m
                                 : c->position_margin_m;
        const float remaining =
            fmaxf(0, b->length_m - margin - out[i].distance_m);
        out[i].speed_m_s = fminf(
            out[i].speed_m_s,
            sqrtf(b->candidate.goal_speed_m_s * b->candidate.goal_speed_m_s +
                  2 * b->candidate.turn_decel_m_s2 * remaining));
        if (++b->index == n) {
          b->index = n - 1;
          b->phase = kBuildBackward;
        }
        break;
      }
      case kBuildBackward: {
        const float v = out[i].speed_m_s;
        const float curvature = SegmentCurvature(&out[i - 1], &out[i]);
        const float share = LateralShare(c, curvature);
        const float requested = c->decel_m_s2 * (1 - c->curve_derate * share);
        const float slope = SegmentSlope(c, out, n, i);
        const float ds = out[i].distance_m - out[i - 1].distance_m;
        // held at the segment's entry, its fast side.
        float d = fminf(
            YawRoomAcross(c, curvature, slope, v, ds),
            c->motor_force_accel_m_s2 > 0
                ? fminf(requested, MotorForceAcross(c, share, slope, v, ds))
                : requested);
        if (c->force_model != NULL && d > 0) {
          const float fast = sqrtf(v * v + 2 * d * ds);
          d = RouteForceAlong(c->force_model, fast, curvature, slope, -d);
        }
        out[i - 1].speed_m_s =
            fminf(out[i - 1].speed_m_s, sqrtf(v * v + 2 * d * ds));
        if (--b->index == 0) {
          b->phase = kBuildStart;
        }
        break;
      }
      case kBuildStart:
        // The start speed is the speed at the Start marker (distance 0): a
        // record that begins at the launch has points before it.
        if (i == 0 || out[i].distance_m <= 0) {
          out[i].speed_m_s = fminf(out[i].speed_m_s, c->start_speed_m_s);
        }
        if (++b->index == n) {
          b->phase = kBuildPublish;
        }
        break;
      case kBuildPublish:
        b->candidate.ready = true;
        *b->output = b->candidate;
        b->status = kRoutePlanBuildDone;
        break;
      default:
        b->status = kRoutePlanBuildInvalid;
        break;
    }
  }
  return b->status;
}

bool RoutePlanBuild(RoutePlan* p, const RouteRecord* r,
                    const RoutePlanConfig* c, RoutePlanPoint* out, size_t cap) {
  RoutePlanBuilder builder;
  if (!RoutePlanBegin(&builder, p, r, c, out, cap)) {
    return false;
  }
  while (RoutePlanStep(&builder, 256) == kRoutePlanBuildRunning) {
  }
  return builder.status == kRoutePlanBuildDone;
}
bool RoutePlanBuildCurve(RoutePlan* p, const RoutePlanConfig* c,
                         RoutePlanPoint* out, size_t n, float length) {
  RoutePlanBuilder builder;
  if (!RoutePlanBeginCurve(&builder, p, c, out, n, length)) {
    return false;
  }
  while (RoutePlanStep(&builder, 256) == kRoutePlanBuildRunning) {
  }
  return builder.status == kRoutePlanBuildDone;
}

static size_t Lower(const RoutePlan* p, float s) {
  size_t low = 0, high = p->count - 1;
  while (low < high) {
    const size_t middle = low + (high - low) / 2;
    if (p->points[middle].distance_m < s) {
      low = middle + 1;
    } else {
      high = middle;
    }
  }
  return low;
}
float RoutePlanAccelerationAt(const RoutePlan* p, float distance, float speed) {
  const size_t i = Lower(p, distance);
  const RoutePlanPoint* q = &p->points[i];
  if (i == 0) {
    return RoutePlanAcceleration(&p->config, q->curvature_per_m, 0, speed);
  }
  return RoutePlanAcceleration(&p->config, SegmentCurvature(q - 1, q),
                               SegmentSlope(&p->config, p->points, p->count, i),
                               speed);
}
bool RoutePlanSourceProgress(const RoutePlan* plan, float progress,
                             float* source_progress) {
  if (plan == NULL || !plan->ready || source_progress == NULL ||
      !isfinite(progress) || fabsf(progress) > 1000) {
    return false;
  }
  if (!plan->geometric) {
    *source_progress = progress;
    return true;
  }
  if (plan->source == NULL || plan->count < 2 ||
      plan->count != plan->source->point_count) {
    return false;
  }
  size_t right = Lower(plan, progress);
  if (right == 0) {
    right = 1;
  }
  const float a = plan->points[right - 1].distance_m,
              b = plan->points[right].distance_m;
  const float t = (progress - a) / (b - a);
  const RouteRecord* r = plan->source;
  *source_progress =
      r->points[right - 1].distance_m +
      t * (r->points[right].distance_m - r->points[right - 1].distance_m) -
      r->start_m;
  return isfinite(*source_progress);
}
// Bounds the work of one call: a 2 m window holds about 200 points at the
// 10 mm record interval.
enum { kRecordedSpeedMaxSegments = 512 };
bool RoutePlanRecordedSpeed(const RoutePlan* plan, float progress,
                            float before_m, float after_m, float* speed_m_s) {
  float low, high;
  if (plan == NULL || !plan->ready || plan->source == NULL ||
      speed_m_s == NULL || !isfinite(before_m) || !isfinite(after_m) ||
      before_m < 0 || after_m < 0 ||
      !RoutePlanSourceProgress(plan, progress - before_m, &low) ||
      !RoutePlanSourceProgress(plan, progress + after_m, &high)) {
    return false;
  }
  const RouteRecord* r = plan->source;
  if (r->points == NULL || r->point_count < 2) {
    return false;
  }
  low = r->start_m + fmaxf(0, low);
  high += r->start_m;
  // A range wholly before the Start is empty once cut at it.
  if (low > high || low >= r->points[r->point_count - 1].distance_m) {
    return false;
  }
  size_t first = 0, last = r->point_count - 1;
  while (first < last) {  // The first point at or past low.
    const size_t middle = first + (last - first) / 2;
    if (r->points[middle].distance_m < low) {
      first = middle + 1;
    } else {
      last = middle;
    }
  }
  float lowest = INFINITY;
  // From the segment holding low to the one holding high. Points are stored
  // once the recording interval has been travelled; only the point added at
  // the Goal's confirmation may be nearer (route_record.c). A shorter segment
  // is measured back to the nearest point a whole interval before its end, so
  // a fraction of a millimetre over the Goal's last period does not stand for
  // the first run's speed.
  for (size_t i = first > 0 ? first : 1, n = 0;
       i < r->point_count && n < kRecordedSpeedMaxSegments; ++i, ++n) {
    const RoutePoint* b = &r->points[i];
    if (r->points[i - 1].distance_m > high) {
      break;
    }
    size_t from = i - 1;
    while (from > 0 && n < kRecordedSpeedMaxSegments &&
           b->distance_m - r->points[from].distance_m < r->config.interval_m) {
      --from;
      ++n;
    }
    const RoutePoint* a = &r->points[from];
    const float distance = b->distance_m - a->distance_m;
    if (b->elapsed_us > a->elapsed_us && distance > 0 &&
        distance >= r->config.interval_m) {
      lowest = fminf(lowest,
                     distance * 1e6f / (float)(b->elapsed_us - a->elapsed_us));
    }
  }
  if (!isfinite(lowest)) {
    return false;
  }
  *speed_m_s = lowest;
  return true;
}
static bool Indexed(const RoutePlan* p) {
  return p->query_block_min != NULL &&
         p->query_block_count == (p->count + kRoutePlanQueryBlockPoints - 1) /
                                     kRoutePlanQueryBlockPoints;
}
// The segment ending at row i, as the speed table's ramps take it; row 0
// stands alone.
static float RowCurvature(const RoutePlan* p, size_t i) {
  return i == 0 ? fabsf(p->points[0].curvature_per_m)
                : SegmentCurvature(&p->points[i - 1], &p->points[i]);
}
static float RowSlope(const RoutePlan* p, size_t i) {
  return i == 0 ? 0 : SegmentSlope(&p->config, p->points, p->count, i);
}

bool RoutePlanPrepareQueryIndex(RoutePlan* p, float* block_min,
                                size_t capacity) {
  if (p == NULL) {
    return false;
  }
  p->query_block_min = NULL;
  p->query_block_count = 0;
  if (!p->ready || p->points == NULL || p->count < 3 ||
      p->count > kRoutePlanMaxPoints || block_min == NULL) {
    return false;
  }
  const size_t blocks =
      (p->count + kRoutePlanQueryBlockPoints - 1) / kRoutePlanQueryBlockPoints;
  if (capacity < blocks) {
    return false;
  }
  // Inputs normally come from Build/BuildCurve. Recheck the immutable speed
  // table here before publishing an index, including externally supplied maps.
  for (size_t i = 0; i < p->count; ++i) {
    const RoutePlanPoint* q = &p->points[i];
    if (!isfinite(q->distance_m) || !isfinite(q->speed_m_s) ||
        q->speed_m_s < 0 || !isfinite(q->curvature_per_m) ||
        (i && q->distance_m <= p->points[i - 1].distance_m)) {
      return false;
    }
  }
  // Read only after every row has been checked (SegmentSlope reads ahead).
  float* curvature = block_min + blocks;
  float* slope = curvature + blocks;
  for (size_t i = 0; i < p->count; ++i) {
    const RoutePlanPoint* q = &p->points[i];
    const size_t block = i / kRoutePlanQueryBlockPoints;
    const bool start = i % kRoutePlanQueryBlockPoints == 0;
    block_min[block] =
        start ? q->speed_m_s : fminf(block_min[block], q->speed_m_s);
    curvature[block] = start ? RowCurvature(p, i)
                             : fmaxf(curvature[block], RowCurvature(p, i));
    slope[block] = start ? RowSlope(p, i) : fmaxf(slope[block], RowSlope(p, i));
  }
  p->query_block_min = block_min;
  p->query_block_count = blocks;
  return true;
}

static bool Query(const RoutePlan* p, float s, float uncertainty, float* v,
                  float* k, RoutePlanQueryStats* stats, float* point_speed,
                  size_t* row) {
  if (stats != NULL) {
    *stats = (RoutePlanQueryStats){0};
  }
  if (p == NULL || !p->ready || p->points == NULL || p->count < 3 ||
      p->count > kRoutePlanMaxPoints || v == NULL || k == NULL ||
      !isfinite(s) || !isfinite(uncertainty) || uncertainty < 0 ||
      uncertainty > kRoutePlanQueryMaxUncertaintyM) {
    return false;
  }
  const size_t center = Lower(p, s);
  size_t left = Lower(p, s - uncertainty);
  if (left > 0) {
    --left;
  }
  const size_t right = Lower(p, s + uncertainty);
  *v = INFINITY;
  const bool indexed = Indexed(p);
  // The row of the least speed, or the block that holds it.
  size_t found = left, block = SIZE_MAX;
  size_t i = left;
  while (i <= right) {
    if (indexed && i % kRoutePlanQueryBlockPoints == 0 &&
        right - i + 1 >= kRoutePlanQueryBlockPoints) {
      const float least = p->query_block_min[i / kRoutePlanQueryBlockPoints];
      if (least < *v) {
        *v = least;
        block = i / kRoutePlanQueryBlockPoints;
      }
      i += kRoutePlanQueryBlockPoints;
      if (stats != NULL) {
        ++stats->block_reads;
      }
    } else {
      if (p->points[i].speed_m_s < *v) {
        *v = p->points[i].speed_m_s;
        found = i;
        block = SIZE_MAX;
      }
      ++i;
      if (stats != NULL) {
        ++stats->point_reads;
      }
    }
  }
  if (row != NULL) {
    if (block != SIZE_MAX) {
      found = block * kRoutePlanQueryBlockPoints;
      while (p->points[found].speed_m_s != *v) {
        ++found;
      }
    }
    *row = found;
  }
  *k = p->points[center].curvature_per_m;
  if (point_speed != NULL) {
    *point_speed = p->points[center].speed_m_s;
  }
  return true;
}

bool RoutePlanQueryWithStats(const RoutePlan* p, float s, float uncertainty,
                             float* v, float* k, RoutePlanQueryStats* stats) {
  return Query(p, s, uncertainty, v, k, stats, NULL, NULL);
}

bool RoutePlanQueryWithPointSpeed(const RoutePlan* p, float s,
                                  float uncertainty, float* v, float* k,
                                  float* point_speed) {
  return Query(p, s, uncertainty, v, k, NULL, point_speed, NULL);
}

bool RoutePlanQuery(const RoutePlan* p, float s, float uncertainty, float* v,
                    float* k) {
  return Query(p, s, uncertainty, v, k, NULL, NULL, NULL);
}
bool RoutePlanQueryLimit(const RoutePlan* p, float s, float uncertainty,
                         float* v, float* k, size_t* row) {
  return row != NULL && Query(p, s, uncertainty, v, k, NULL, NULL, row);
}

// What a segment (or a block's summary) leaves for braking.
static float BrakeForce(const RoutePlanConfig* c, float k, float dk,
                        float speed, float drag, bool yaw) {
  const float motors = MotorForce(c, LateralShare(c, k), dk, speed) + drag;
  const float available =
      yaw ? fminf(motors, YawRoom(c, k, dk, speed)) : motors;
  return c->force_model != NULL && available > 0
             ? RouteForceAlong(c->force_model, speed, k, dk, -available)
             : available;
}
// The least braking the body gives on the segments ending at rows first to
// last (MotorForce and the drag, and with yaw YawRoom), never above ceiling.
// An indexed block's summary pairs its largest curvature with its largest
// change, maybe of different rows: it is at most any
// row's force, so it only says which blocks cannot lower the least; the
// others are read row by row, for the pairs the rows really have.
static float LeastForce(const RoutePlan* p, size_t first, size_t last,
                        float speed, float drag, bool yaw, float ceiling) {
  const RoutePlanConfig* c = &p->config;
  const bool indexed = Indexed(p);
  const float* curvature =
      indexed ? p->query_block_min + p->query_block_count : NULL;
  const float* slope = indexed ? curvature + p->query_block_count : NULL;
  float force = ceiling;
  size_t i = first;
  while (i <= last) {
    if (indexed && i % kRoutePlanQueryBlockPoints == 0 &&
        last - i + 1 >= kRoutePlanQueryBlockPoints) {
      const size_t block = i / kRoutePlanQueryBlockPoints;
      if (BrakeForce(c, curvature[block], slope[block], speed, drag, yaw) >=
          force) {
        i += kRoutePlanQueryBlockPoints;
        continue;
      }
    }
    force = fminf(force, BrakeForce(c, RowCurvature(p, i), RowSlope(p, i),
                                    speed, drag, yaw));
    ++i;
  }
  return force;
}
// The table's speed squared at s, along v^2 between its rows.
static float TableSpeedSquared(const RoutePlan* p, float s) {
  const size_t j = Lower(p, s);
  const RoutePlanPoint* b = &p->points[j];
  const float vb = b->speed_m_s * b->speed_m_s;
  if (j == 0 || !(b->distance_m > s)) {
    return vb;
  }
  const RoutePlanPoint* a = &p->points[j - 1];
  const float va = a->speed_m_s * a->speed_m_s;
  const float span = b->distance_m - a->distance_m;
  return span > 0 ? va + (vb - va) * (s - a->distance_m) / span : vb;
}
float RoutePlanCatchUpDecelerationAt(const RoutePlan* p,
                                     const RoutePlanLimitRead* read,
                                     float speed) {
  const RoutePlanConfig* c = &p->config;
  const float plan = p->effective_decel_m_s2;
  if (!(c->motor_force_accel_m_s2 > 0) || read == NULL ||
      read->row >= p->count || !isfinite(speed)) {
    return plan;
  }
  // the speed loop keeps the steering's current first
  // (kVelocityPreserveYaw) and cuts only the longitudinal force, so no more
  // is asked than the motors give with the steering kept, plus the drag that
  // brakes with no force at all. Where the steering takes every wheel's
  // whole current, the drag's alone: a larger command would only run the
  // reference (and the yaw reference v·κ) ahead of the body. The yaw share
  // is not a bound on an ordinary brake: entering a turn, braking lowers the
  // turn's own yaw demand. Where the turn unwinds it adds |κ|·a, at most
  // past the share near the reversal's own speed limit;
  // bounding the brake there would leave the command fast in the reversal.
  const float drag = fmaxf(0, c->motor_drag_per_s * speed);
  const size_t here = Lower(p, read->place_m);
  const size_t reach = Lower(p, read->reach_m);
  const float ordinary = LeastForce(p, here, reach > here ? reach : here, speed,
                                    drag, false, plan);
  // the ramp of the row that set the limit, read
  // from the table at the far end of the windows (never past that row) less
  // one row, between rows along v^2. The target steps down a row at a time
  // as the windows move and an ordinary brake stays within a row above it;
  // the place read moves with the windows, not by whole rows, so a catch-up
  // that has brought the command back does not start again at each row.
  const size_t t = read->row;
  const float row_m =
      t > 0 ? p->points[t].distance_m - p->points[t - 1].distance_m : 0;
  const float limit = p->points[t].speed_m_s;
  const float ramp_sq =
      fmaxf(limit * limit,
            TableSpeedSquared(
                p, fminf(read->far_m, p->points[t].distance_m) - row_m));
  const float excess = speed * speed - ramp_sq;
  if (!(excess > 0)) {
    return ordinary;
  }
  const float way = fmaxf(p->points[t].distance_m - read->reach_m, row_m);
  const float need = way > 0 ? plan + excess / (2 * way) : INFINITY;
  const size_t first = Lower(p, fminf(read->near_m, read->place_m));
  const size_t last = Lower(p, fmaxf(read->far_m, read->place_m));
  return fmaxf(ordinary, LeastForce(p, first, last, speed, drag, true, need));
}
