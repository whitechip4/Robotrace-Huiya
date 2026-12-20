#ifndef IMU_BODY_FRAME_H
#define IMU_BODY_FRAME_H

// sensor +Y is body forward, sensor -X is body left, and +Z is
// shared. The mounting axes still need confirmation on the robot.
static inline void ImuSensorToBody(float xyz[3]) {
  const float sensor_x = xyz[0];
  xyz[0] = xyz[1];
  xyz[1] = -sensor_x;
}

#endif
