#include "second_plan.h"

#include <math.h>

const float kSecondPlanSteeringReserve = .3f;
const float kSecondPlanResponseTimeS = .03f;
const float kSecondPlanCurveDerate = .30f;
const float kSecondPlanNominalBusV = 7.8f;

static const float kStandardGravity = 9.80665f;

RouteForceModel SecondPlanForceModel(const VelocityConfig* control,
                                     float bus_v) {
  // mu and support geometry fitted to floor runs. The motor
  // constants and usable PWM span are the calibrated BodyPlant defaults.
  return (RouteForceModel){
      .mass_kg = control->mass_kg > 0 ? control->mass_kg : .176f,
      .track_m = control->track_m,
      .yaw_inertia_kg_m2 = control->yaw_inertia_kg_m2,
      .mu = 1.5f,
      .center_m = .010f,
      .height_m = .0145f,
      .support_m = .070f,
      .voltage_v = bus_v * (.76f - .02f) / sqrtf(3),
      .resistance_ohm = 1.605f,
      .pole_inductance_h = 6 * .0003f,
      .bemf_v_s_rad = .004976f,
      .current_a = control->current_limit_a,
      .radius_m = {control->left_radius_m, control->right_radius_m},
      .force_per_amp = {control->left_kt_nm_a / control->left_radius_m,
                        control->right_kt_nm_a / control->right_radius_m},
      .drag_n_s_m = control->drag_n_s_m,
      .rolling_n = control->friction_n};
}

RoutePlanConfig SecondPlanConfig(const SecondPlanSettings* settings,
                                 const VelocityConfig* control) {
  RoutePlanConfig config = kRoutePlanDefaultConfig;
  if (settings != NULL) {
    config.max_speed_m_s = settings->max_speed_m_s;
    config.accel_m_s2 = settings->accel_m_s2;
    config.decel_m_s2 = settings->decel_m_s2;
    config.lateral_accel_m_s2 = settings->lateral_g * kStandardGravity;
    config.finish_speed_m_s = config.max_speed_m_s;
    config.stop_clear_m = settings->stop_clear_m;
    config.stop_limit_m = settings->stop_limit_m;
    config.stop_margin_m = settings->stop_margin_m;
    config.stop_delay_s = settings->stop_delay_s;
    config.goal_decel_max_m_s2 = settings->goal_decel_max_m_s2;
    config.curve_derate = settings->curve_derate;
    if (settings->curve_scale >= 1.0f) {
      config.curvature_factor = settings->curve_scale;
      const float spread_m = (float)settings->curve_spread_mm / 1000.0f;
      if (spread_m != config.position_margin_m) {
        config.goal_position_margin_m = config.position_margin_m;
        config.position_margin_m = spread_m;
      }
    }
  }
  if (control != NULL && control->mass_kg > 0) {
    config.motor_force_accel_m_s2 = VelocityAccelerationLimit(control, 0, 0);
    config.motor_drag_per_s = control->drag_n_s_m / control->mass_kg;
  }
  if (control != NULL) {
    config.yaw_accel_limit_rad_s2 = VelocityYawAccelerationLimit(control);
  }
  config.steering_reserve = kSecondPlanSteeringReserve;
  config.response_time_s = kSecondPlanResponseTimeS;
  if (settings != NULL) {
    // The run's straight ramp (route_plan.c Caps, effective_accel_m_s2).
    const float accel =
        config.motor_force_accel_m_s2 > 0
            ? fminf(config.accel_m_s2, config.motor_force_accel_m_s2)
            : config.accel_m_s2;
    const float d = settings->start_distance_m;
    const float launch = isfinite(d) && d > 0 && isfinite(accel) && accel > 0
                             ? sqrtf(2 * accel * d)
                             : 0;
    const float recorded_speed =
        fminf(config.max_speed_m_s,
              fmaxf(kRoutePlanDefaultConfig.start_speed_m_s, launch));
    if (settings->planned_start) {
      config.start_speed_m_s = config.max_speed_m_s;
      config.missed_start_speed_m_s = recorded_speed;
    } else {
      config.start_speed_m_s = recorded_speed;
    }
  }
  return config;
}

float SecondPlanDistanceM(const RoutePlan* plan, bool advanced) {
  float length = plan->length_m;
  const RouteRecord* line = plan->source;
  if (advanced && line != NULL) {
    const float recorded = line->goal_m - line->start_m;
    if (isfinite(recorded) && recorded > length) {
      length = recorded;
    }
  }
  return length;
}
