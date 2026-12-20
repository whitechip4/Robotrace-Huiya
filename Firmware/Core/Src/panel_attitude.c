#include "panel_attitude.h"

#include <math.h>
#include <stddef.h>

// Mahony proportional gravity gain: about 0.5 s of leveling time constant at
// the ~100 Hz sample cadence, equivalent to a 0.5 s complementary blend.
static const float kGravityGain = 2.0f;
// Trust gravity only when |a| is within 0.5 g of 1 g (linear acceleration or
// free fall rejected); otherwise propagate gyro only for that sample.
static const float kGravityMinG = 0.5f;
static const float kGravityMaxG = 1.5f;
static const float kDegPerRad = 57.29577951308232f;
static const float kRadPerDeg = 0.017453292519943295f;

typedef struct {
  float w, x, y, z;
} Quat;

static Quat QuatMultiply(Quat a, Quat b) {
  return (Quat){.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                .x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                .y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                .z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

static Quat QuatNormalize(Quat q) {
  const float norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (norm < 1e-6f || !isfinite(norm)) {
    return (Quat){.w = 1.0f, .x = 0, .y = 0, .z = 0};
  }
  return (Quat){
      .w = q.w / norm, .x = q.x / norm, .y = q.y / norm, .z = q.z / norm};
}

// ZYX Euler (yaw-pitch-roll) to unit quaternion.
static Quat EulerToQuat(float roll_deg, float pitch_deg, float yaw_deg) {
  const float r = roll_deg * kRadPerDeg * 0.5f;
  const float p = pitch_deg * kRadPerDeg * 0.5f;
  const float y = yaw_deg * kRadPerDeg * 0.5f;
  const float cr = cosf(r), sr = sinf(r);
  const float cp = cosf(p), sp = sinf(p);
  const float cy = cosf(y), sy = sinf(y);
  return QuatNormalize((Quat){.w = cr * cp * cy + sr * sp * sy,
                              .x = sr * cp * cy - cr * sp * sy,
                              .y = cr * sp * cy + sr * cp * sy,
                              .z = cr * cp * sy - sr * sp * cy});
}

static void QuatToEuler(Quat q, float* roll_deg, float* pitch_deg,
                        float* yaw_deg) {
  q = QuatNormalize(q);
  const float sinp = 2.0f * (q.w * q.y - q.z * q.x);
  *roll_deg = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                     1.0f - 2.0f * (q.x * q.x + q.y * q.y)) *
              kDegPerRad;
  *pitch_deg =
      asinf(sinp < -1.0f ? -1.0f : (sinp > 1.0f ? 1.0f : sinp)) * kDegPerRad;
  *yaw_deg = atan2f(2.0f * (q.w * q.z + q.x * q.y),
                    1.0f - 2.0f * (q.y * q.y + q.z * q.z)) *
             kDegPerRad;
}

// World-frame direction (unit z here) expressed in body frame: q* v q.
static Quat WorldToBody(Quat q, Quat v) {
  const Quat conj = {.w = q.w, .x = -q.x, .y = -q.y, .z = -q.z};
  return QuatMultiply(QuatMultiply(conj, v), q);
}

static Quat LoadQuat(const float q[4]) {
  return (Quat){.w = q[0], .x = q[1], .y = q[2], .z = q[3]};
}

static void StoreQuat(float q[4], Quat value) {
  q[0] = value.w;
  q[1] = value.x;
  q[2] = value.y;
  q[3] = value.z;
}

// Roll/pitch from the gravity direction alone. Returns false (outputs zero)
// when the norm shows the accelerometer is not measuring gravity.
static bool GravityAngles(const float accel_g[3], float* roll_deg,
                          float* pitch_deg) {
  const float ax = accel_g[0];
  const float ay = accel_g[1];
  const float az = accel_g[2];
  *roll_deg = 0;
  *pitch_deg = 0;
  if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) {
    return false;
  }
  const float norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm < kGravityMinG || norm > kGravityMaxG) {
    return false;
  }
  *roll_deg = atan2f(ay, az) * kDegPerRad;
  *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * kDegPerRad;
  return true;
}

static bool Finite6(const float values[6]) {
  for (size_t i = 0; i < 6U; ++i) {
    if (!isfinite(values[i])) {
      return false;
    }
  }
  return true;
}

void PanelAttitudeReset(PanelAttitude* state) {
  if (state != NULL) {
    *state = (PanelAttitude){.q = {1.0f, 0, 0, 0}};
  }
}

void PanelAttitudeUpdate(PanelAttitude* state, const PanelAttitudeInput* input,
                         uint64_t max_gap_us) {
  if (state == NULL) {
    return;
  }
  if (input == NULL || !input->valid ||
      !Finite6((const float[6]){input->accel_g[0], input->accel_g[1],
                                input->accel_g[2], input->gyro_dps[0],
                                input->gyro_dps[1], input->gyro_dps[2]})) {
    state->valid = false;
    return;
  }
  float roll = 0;
  float pitch = 0;
  const bool gravity_ok = GravityAngles(input->accel_g, &roll, &pitch);
  if (!state->valid) {
    if (!gravity_ok) {
      return;
    }
    StoreQuat(state->q, EulerToQuat(roll, pitch, 0));
    state->last_us = input->captured_us;
    state->valid = true;
    return;
  }
  const uint64_t dt_us = input->captured_us - state->last_us;
  // The sample clock is 64-bit, so a huge spacing means a real hole, not a
  // wrap. Stale/backwards/oversized spacing never integrates.
  if (input->captured_us < state->last_us || dt_us == 0 || dt_us > max_gap_us) {
    state->valid = false;
    state->last_us = input->captured_us;
    return;
  }
  const float dt_s = (float)((double)dt_us / 1000000.0);
  Quat q = LoadQuat(state->q);
  float wx = input->gyro_dps[0] * kRadPerDeg;
  float wy = input->gyro_dps[1] * kRadPerDeg;
  float wz = input->gyro_dps[2] * kRadPerDeg;
  if (gravity_ok) {
    // Body-frame gravity error: measured direction cross predicted down.
    const Quat down = WorldToBody(q, (Quat){.w = 0, .x = 0, .y = 0, .z = 1});
    const float ax = input->accel_g[0];
    const float ay = input->accel_g[1];
    const float az = input->accel_g[2];
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm > 1e-6f) {
      wx += kGravityGain * (ay * down.z - az * down.y) / norm;
      wy += kGravityGain * (az * down.x - ax * down.z) / norm;
      wz += kGravityGain * (ax * down.y - ay * down.x) / norm;
    }
  }
  // Body-rate quaternion derivative: q_dot = 0.5 * q ⊗ (0, w).
  const Quat dot = QuatMultiply(q, (Quat){.w = 0, .x = wx, .y = wy, .z = wz});
  q = QuatNormalize((Quat){.w = q.w + dot.w * 0.5f * dt_s,
                           .x = q.x + dot.x * 0.5f * dt_s,
                           .y = q.y + dot.y * 0.5f * dt_s,
                           .z = q.z + dot.z * 0.5f * dt_s});
  StoreQuat(state->q, q);
  state->last_us = input->captured_us;
}

PanelAttitudeOutput PanelAttitudeSnapshot(const PanelAttitude* state) {
  if (state == NULL || !state->valid) {
    return (PanelAttitudeOutput){0};
  }
  float roll = 0;
  float pitch = 0;
  float yaw = 0;
  QuatToEuler(LoadQuat(state->q), &roll, &pitch, &yaw);
  if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
    return (PanelAttitudeOutput){0};
  }
  return (PanelAttitudeOutput){
      .roll_deg = roll, .pitch_deg = pitch, .yaw_deg = yaw, .valid = true};
}
