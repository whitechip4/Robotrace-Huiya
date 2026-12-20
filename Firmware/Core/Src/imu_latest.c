#include "imu_latest.h"

#include <math.h>
#include <stddef.h>

static bool IsValidScale(float scale) {
  return isfinite(scale) && scale > 0.0f;
}

static bool ConvertVector(ImuVector* target, const int16_t raw[3], float scale,
                          uint64_t received_us) {
  for (size_t i = 0; i < 3; ++i) {
    target->value[i] = (float)raw[i] * scale;
    if (!isfinite(target->value[i])) {
      return false;
    }
  }
  target->received_us = received_us;
  target->generation++;
  target->valid = true;
  return true;
}

static bool IsFresh(const ImuVector* vector, uint64_t now_us,
                    uint64_t max_age_us) {
  return vector->valid && now_us >= vector->received_us &&
         now_us - vector->received_us <= max_age_us;
}

bool ImuLatestInit(ImuLatest* state, const ImuConversion* conversion) {
  if (state == NULL || conversion == NULL ||
      !IsValidScale(conversion->accel_mps2_per_lsb) ||
      !IsValidScale(conversion->gyro_rad_s_per_lsb)) {
    return false;
  }
  const ImuLatest initial = {.conversion = *conversion, .configured = true};
  *state = initial;
  return true;
}

ImuUpdateResult ImuLatestAccept(ImuLatest* state, const ImuRawSample* sample,
                                uint64_t received_us) {
  if (state == NULL || sample == NULL || !state->configured ||
      (sample->ready & (uint8_t)~kImuReadyAll) != 0U) {
    return kImuInvalidArgument;
  }
  if (sample->ready == kImuReadyNone) {
    return kImuNoNewData;
  }
  if (state->has_received && received_us < state->last_receive_us) {
    return kImuInvalidArgument;
  }
  // Stage both conversions so failure never leaves a half-updated snapshot.
  ImuSnapshot next = state->latest;
  if ((sample->ready & kImuReadyAccel) != 0U &&
      !ConvertVector(&next.accel, sample->accel,
                     state->conversion.accel_mps2_per_lsb, received_us)) {
    return kImuInvalidArgument;
  }
  if ((sample->ready & kImuReadyGyro) != 0U &&
      !ConvertVector(&next.gyro, sample->gyro,
                     state->conversion.gyro_rad_s_per_lsb, received_us)) {
    return kImuInvalidArgument;
  }
  state->latest = next;
  state->last_receive_us = received_us;
  state->has_received = true;
  return kImuUpdated;
}

bool ImuLatestSnapshot(const ImuLatest* state, uint64_t now_us,
                       uint64_t max_age_us, ImuSnapshot* output) {
  if (state == NULL || output == NULL || !state->configured) {
    return false;
  }
  ImuSnapshot result = state->latest;
  result.accel.valid = IsFresh(&result.accel, now_us, max_age_us);
  result.gyro.valid = IsFresh(&result.gyro, now_us, max_age_us);
  *output = result;
  return true;
}

void ImuLatestInvalidate(ImuLatest* state) {
  if (state == NULL) {
    return;
  }
  state->latest.accel.valid = false;
  state->latest.gyro.valid = false;
}
