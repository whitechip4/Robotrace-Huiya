#ifndef HUIYA_CORE_INC_ROUTE_FORCE_H_
#define HUIYA_CORE_INC_ROUTE_FORCE_H_

#include <math.h>

typedef struct {
  float mass_kg, track_m, yaw_inertia_kg_m2;
  float mu, center_m, height_m, support_m, suction_n;
  float voltage_v, resistance_ohm, pole_inductance_h, bemf_v_s_rad;
  float current_a, radius_m[2], force_per_amp[2];
  float drag_n_s_m, rolling_n;
} RouteForceModel;

typedef struct {
  float lower_n[2], upper_n[2];
} RouteWheelForces;

static inline float RouteForceGrip(const RouteForceModel* m, float ax) {
  const float gravity = 9.80665f;
  // Front support carries its share; only the driven axle develops force.
  const float total_n = m->mass_kg * gravity + m->suction_n;
  const float driven_n =
      total_n +
      m->mass_kg * (ax * m->height_m - gravity * m->center_m) / m->support_m;
  return m->mu * fminf(total_n, fmaxf(0, driven_n));
}

static inline float RouteForceOrthogonal(float grip_n, float used_n) {
  const float used = fabsf(used_n);
  return sqrtf(fmaxf(0, (grip_n - used) * (grip_n + used)));
}

// Moving the reference from the CoG to the axle adds d * yaw^2 to the
// measured forward acceleration (BodyPlantStep). The wheels must pull
// back by this force to keep the axle at the same speed during a turn.
static inline float RouteForceAxlePush(const RouteForceModel* m, float yaw) {
  return m->mass_kg * m->center_m * yaw * yaw;
}

static inline float RouteForceLateral(const RouteForceModel* m, float speed,
                                      float ax) {
  const float grip = RouteForceGrip(m, ax);
  const float drive =
      fabsf(m->mass_kg * ax + m->rolling_n + m->drag_n_s_m * speed);
  if (drive >= grip) {
    return 0;
  }
  // The wheel difference has to resist the yaw moment of Fy about the axle.
  // Bound (|Fx| + 2*center*|Fy|/track)^2 + Fy^2 by the grip squared.
  const float ratio = 2 * m->center_m / m->track_m;
  const float remaining = (grip - drive) * (grip + drive);
  const float b = ratio * drive;
  return remaining /
         ((sqrtf(b * b + (1 + ratio * ratio) * remaining) + b) * m->mass_kg);
}

static inline float RouteForceLimitTrackingYaw(const RouteForceModel* m,
                                               float speed, float yaw) {
  // The slot's lateral setting limits the speed table. A steering correction
  // can use the remaining physical grip.
  const float lateral = RouteForceLateral(m, speed, 0);
  return speed * fabsf(yaw) > lateral ? copysignf(lateral / speed, yaw) : yaw;
}

static inline RouteWheelForces RouteForceWheels(const RouteForceModel* m,
                                                float ax, float ay,
                                                const float wheel_rad_s[2]) {
  const float grip = RouteForceGrip(m, ax);
  const float lateral_n = m->mass_kg * ay;
  // The lateral force follows the normal load. Both tyres use the same
  // fraction of their grip for it; transfer changes the two longitudinal
  // limits.
  const float remaining = RouteForceOrthogonal(grip, lateral_n);
  const float transferred = m->mu * lateral_n * m->height_m / m->track_m;
  const float left_share =
      grip > 0 ? fminf(1, fmaxf(0, .5f - transferred / grip)) : .5f;
  const float tyre_n[2] = {remaining * left_share,
                           remaining * (1 - left_share)};
  RouteWheelForces result;
  for (unsigned i = 0; i < 2; ++i) {
    // Drive voltage ellipse at Id=0, as in BodyPlantCurrentRange:
    // (R Iq + Ke w)^2 + (p w L Iq)^2 <= V^2.
    const float w = wheel_rad_s[i];
    const float cross = m->pole_inductance_h * w;
    const float emf = m->bemf_v_s_rad * w;
    const float r = m->resistance_ohm;
    const float a = r * r + cross * cross;
    const float b = r * emf;
    const float root = sqrtf(
        fmaxf(0, a * m->voltage_v * m->voltage_v - cross * cross * emf * emf));
    const float lower_a = fmaxf(-m->current_a, fminf(0, (-b - root) / a));
    const float upper_a = fminf(m->current_a, fmaxf(0, (-b + root) / a));
    result.lower_n[i] = fmaxf(-tyre_n[i], lower_a * m->force_per_amp[i]);
    result.upper_n[i] = fminf(tyre_n[i], upper_a * m->force_per_amp[i]);
  }
  return result;
}

// Available body acceleration in the requested direction at the fast end of
// a segment. Reserve the wheel-force difference for the yaw acceleration.
static inline float RouteForceAlong(const RouteForceModel* m, float speed,
                                    float curvature, float curvature_slope,
                                    float requested_ax) {
  const float yaw = speed * curvature;
  const float half = .5f * m->track_m;
  const float wheel[2] = {(speed - half * yaw) / m->radius_m[0],
                          (speed + half * yaw) / m->radius_m[1]};
  const RouteWheelForces force =
      RouteForceWheels(m, fminf(0, requested_ax), speed * yaw, wheel);
  const float yaw_n =
      (m->yaw_inertia_kg_m2 * (speed * speed * fabsf(curvature_slope) +
                               fabsf(curvature * requested_ax)) +
       m->center_m * m->mass_kg * fabsf(speed * yaw)) /
      m->track_m;
  const float drag = m->rolling_n + m->drag_n_s_m * speed;
  const float available_n =
      requested_ax < 0
          ? 2 * fmaxf(0, fminf(-force.lower_n[0], -force.lower_n[1]) - yaw_n) +
                drag - RouteForceAxlePush(m, yaw)
          : 2 * fmaxf(0, fminf(force.upper_n[0], force.upper_n[1]) - yaw_n) -
                drag;
  return fminf(fabsf(requested_ax), fmaxf(0, available_n / m->mass_kg));
}

static inline float RouteForceTrackingDecel(const RouteForceModel* m,
                                            float speed, float curvature,
                                            float measured_lateral,
                                            float decel) {
  const float demand = speed * speed * fabsf(curvature);
  if (demand > fabsf(measured_lateral)) {
    curvature *= fabsf(measured_lateral) / demand;
  }
  curvature = copysignf(curvature, measured_lateral);
  if (RouteForceAlong(m, speed, curvature, 0, -decel) >= decel) {
    return decel;
  }
  // When the combined demand cannot fit, reduce braking and lateral load
  // together. Use the same tyre loads and motor limits for each trial.
  float lower = 0;
  float upper = 1;
  for (unsigned i = 0; i < 8; ++i) {
    const float share = .5f * (lower + upper);
    const float brake = share * decel;
    if (RouteForceAlong(m, speed, share * curvature, 0, -brake) >= brake) {
      lower = share;
    } else {
      upper = share;
    }
  }
  return lower * decel;
}

#endif
