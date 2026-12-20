#ifndef HUIYA_CORE_INC_IMU_TYPES_H_
#define HUIYA_CORE_INC_IMU_TYPES_H_

#include <stdint.h>

static const int32_t kImuReadyNone = 0;
static const int32_t kImuReadyAccel = 1;
static const int32_t kImuReadyGyro = 2;
static const int32_t kImuReadyAll = 3;

// Sensor-axis raw counts. No mounting transform or bias correction yet.
typedef struct {
  int16_t accel[3];
  int16_t gyro[3];
  uint8_t ready;
} ImuRawSample;

#endif  // HUIYA_CORE_INC_IMU_TYPES_H_
