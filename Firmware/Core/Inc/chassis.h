#ifndef HUIYA_CORE_INC_CHASSIS_H_
#define HUIYA_CORE_INC_CHASSIS_H_

#include <stdbool.h>

// Effective rolling geometry; supplied by the caller, no hardware defaults.
// track_m is the lateral distance between the two wheel contact centers.
// All fields must be finite and strictly positive.
typedef struct {
  float track_m;
  float left_radius_m;
  float right_radius_m;
  float max_wheel_rad_s;  // Symmetric magnitude limit for either wheel.
} ChassisConfig;

// Velocity at the axle midpoint. Forward is positive; positive yaw turns left
// (counterclockwise viewed from above). SI units throughout.
typedef struct {
  float linear_m_s;
  float angular_rad_s;
} ChassisCommand;

typedef struct {
  float left_rad_s;   // Wheel mechanical speed, positive rolling forward.
  float right_rad_s;  // Not electrical speed or raw encoder/motor sign.
  float linear_m_s;   // Feasible command after common scaling, not measured.
  float angular_rad_s;
  bool limited;
  bool valid;
} ChassisOutput;

// Stateless differential-drive inverse kinematics. No slip model, feedback,
// acceleration limiting, I/O, allocation, waiting or RTOS dependencies.
// Both wheel commands are scaled together at the limit to preserve curvature.
// Nonfinite inputs, invalid geometry or unrepresentable calculations fail.
// On failure returns false and clears *output if non-NULL; valid=false means
// the caller must reject the command, not assume that the robot has stopped.
// Direction/polarity, gearing, freshness and safe enable belong to the adapter.
bool ChassisToWheels(const ChassisConfig* config, const ChassisCommand* command,
                     ChassisOutput* output);

#endif  // HUIYA_CORE_INC_CHASSIS_H_
