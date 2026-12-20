#ifndef HUIYA_CORE_INC_SECOND_PLAN_H_
#define HUIYA_CORE_INC_SECOND_PLAN_H_
#include "route_plan.h"
#include "velocity.h"

// the one place that turns the second run's
// settings into the RoutePlanConfig given to RoutePlanBuild/RoutePlanBegin,
// so the robot and the Simulator plan with the same values. Where the four
// speed values come from (registry, defaults) is decided elsewhere; any
// values may be passed, and RoutePlanBuild/RoutePlanBegin judge the result.
typedef struct {
  float max_speed_m_s;  // Also the finish speed of the plan.
  float lateral_g;      // Lateral acceleration in G (9.80665 m/s^2).
  float accel_m_s2, decel_m_s2;
  // The run supervisor's goal gate (RunMarkers gate clear_goal_m and
  // stop_limit_m); the plan must stop inside the same window.
  float stop_clear_m, stop_limit_m;
  float stop_margin_m, stop_delay_s;
  float goal_decel_max_m_s2;
  // Recorded launch-to-Start distance for the advanced approach and the
  // missed-Start cap for the planned approach.
  float start_distance_m;
  bool planned_start;
  float curve_derate;
  float curve_scale;  // Zero keeps the default curvature factor and spread.
  uint32_t curve_spread_mm;
} SecondPlanSettings;

// Steering share of the motor force kept by the plan, and the speed-command
// preview for actuation/loop latency. Tuning values until measured.
extern const float kSecondPlanSteeringReserve;
extern const float kSecondPlanResponseTimeS;
extern const float kSecondPlanCurveDerate;
extern const float kSecondPlanNominalBusV;

// Chassis and motor calibration for the X plan. The caller owns the result
// for the lifetime of the plan; simulation may supply plant measurements.
RouteForceModel SecondPlanForceModel(const VelocityConfig* control,
                                     float bus_v);

// kRoutePlanDefaultConfig with the settings and the motor force model of
// `control` (both wheels at its current limit, its drag per mass). A control
// configuration without a positive mass leaves the motor model off.
// Basic and coordinate use the planned Start envelope. Advanced keeps
// the recorded launch speed.
RoutePlanConfig SecondPlanConfig(const SecondPlanSettings* settings,
                                 const VelocityConfig* control);

// -1: the Start-to-Goal length the second run's distance limit
// counts from. An advanced run whose Start alignment missed follows the line
// to the Goal, and the line is longer than the shifted
// path by up to the offset per radian of turn, so an advanced plan takes the
// longer of its own length and the first run's recorded Start-to-Goal (the
// wheels' distance along the line). Other plans keep their own length.
float SecondPlanDistanceM(const RoutePlan* plan, bool advanced);
#endif
