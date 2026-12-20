#ifndef HUIYA_CORE_INC_IMU_LATEST_H_
#define HUIYA_CORE_INC_IMU_LATEST_H_

#include <stdbool.h>
#include <stdint.h>

#include "imu_types.h"

// Explicit sensitivity from the configured/read-back device range.
// This module does not select a hardware range or perform bias compensation.
typedef struct {
  float accel_mps2_per_lsb;
  float gyro_rad_s_per_lsb;
} ImuConversion;

typedef struct {
  float value[3];
  uint64_t received_us;
  uint32_t generation;  // Unsigned wrapping counter; compare for inequality.
  bool valid;
} ImuVector;

typedef struct {
  ImuVector accel;
  ImuVector gyro;
} ImuSnapshot;

// Caller-owned static storage; one execution context owns all operations.
// Runtime must separately provide bounded, coherent publication to other tasks.
// Never share this mutable struct directly with a preempting control ISR/task.
typedef struct {
  ImuConversion conversion;
  ImuSnapshot latest;
  uint64_t last_receive_us;
  bool configured;
  bool has_received;
} ImuLatest;

typedef int32_t ImuUpdateResult;

static const int32_t kImuInvalidArgument = -1;
static const int32_t kImuNoNewData = 0;
static const int32_t kImuUpdated = 1;

// Valid init resets samples/generations; invalid init leaves state unchanged.
bool ImuLatestInit(ImuLatest* state, const ImuConversion* conversion);

// Call once per successful new acquisition. Equal numeric readings can still
// be new measurements. Updates only the ready sensors, atomically with respect
// to function failure. No allocation, OS, I/O or clock access.
// received_us is an externally extended monotonic microsecond clock (64-bit),
// not physical sensor sample time. Rejects time regression on fresh data.
ImuUpdateResult ImuLatestAccept(ImuLatest* state, const ImuRawSample* sample,
                                uint64_t received_us);

// Per-sensor age check; age == max_age_us is valid. Values remain for diagnosis
// when stale, but callers must honor valid. No implicit freshness threshold.
bool ImuLatestSnapshot(const ImuLatest* state, uint64_t now_us,
                       uint64_t max_age_us, ImuSnapshot* output);

// Communication/reset policy can invalidate both sensors without inventing
// a fresh sample or changing their generation. Next good reads recover them.
void ImuLatestInvalidate(ImuLatest* state);

#endif  // HUIYA_CORE_INC_IMU_LATEST_H_
