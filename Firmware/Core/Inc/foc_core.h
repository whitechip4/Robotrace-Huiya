#ifndef HUIYA_CORE_INC_FOC_CORE_H_
#define HUIYA_CORE_INC_FOC_CORE_H_

// The current loop of one FOC step: Clarke, Park, the trip check, the
// reference limit, the current PI with conditional integration, the voltage
// limit, the inverse Park, the min/max common mode and the duty. Shared by
// FocStep (foc.c: validated inputs, the host tools and the diagnostics images)
// and FocRunStep (foc_run.c: the robot's run path). Pure arithmetic on finite
// inputs that the callers have checked; the formulas and their order are those
// of the former FocStep, so both callers compute
// the same voltages from the same currents.

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  float kp_v_per_a;
  float ki_v_per_as;
  float current_limit_a;
  float trip_current_a;
  float min_duty;
  float max_duty;
} FocCoreConfig;

typedef struct {
  float integral_d_v;
  float integral_q_v;
} FocCoreState;

typedef struct {
  float id_a, iq_a;  // Measured, from FocCoreMeasure.
  float sine, cosine;
  float id_ref_a, iq_ref_a;
  float vq_ff_v;
  float bus_v;
  float inverse_bus;  // 1 / bus_v as the caller computed it (may be infinite).
  float dt_s;
} FocCoreInput;

typedef struct {
  float duty[3];
  float vd_v, vq_v;
  float id_ref_a, iq_ref_a;  // After the limit.
  bool saturated;
} FocCoreOutput;

typedef enum {
  kFocCoreInside,    // Clearly or exactly inside the trip current.
  kFocCoreNearTrip,  // Within the sine-table error band of the trip current.
  kFocCoreOverTrip
} FocCoreTrip;

// Squared magnitudes below this share of a squared limit are clearly under it
// (0.1 % on the magnitude), far outside the rounding and sine-table bands that
// the norm and the overcurrent recheck handle, so the exact path would decide
// the same. NaN and infinity compare false and take the exact path.
#define FOC_CORE_CLEARLY_BELOW_SQUARED 0.998f
// Under this squared limit the sum of squares can lose precision or underflow,
// so such limits always take the exact path.
#define FOC_CORE_SMALLEST_CLEAR_LIMIT_SQUARED 1e-20f
// The sine table's error band around the trip current, as a share of it.
#define FOC_CORE_TRIP_BAND 0.000008f
#define FOC_CORE_INV_SQRT3 0.57735026919f
#define FOC_CORE_SQRT3_OVER_2 0.86602540378f
#define FOC_CORE_ONE_THIRD (1.0f / 3.0f)

static inline __attribute__((always_inline)) float FocCoreClamp(float value,
                                                                float low,
                                                                float high) {
  return fminf(high, fmaxf(low, value));
}

// The physical current/voltage range has normal, representable squares and
// maps directly to the MCU's single-precision square root. Keep libm's scaled
// norm for extreme inputs, and near each decision boundary so rounding cannot
// change an overcurrent, limiting, or anti-windup decision.
static inline __attribute__((always_inline)) float FocCoreNorm(float x, float y,
                                                               float boundary) {
  const float squared = x * x + y * y;
  if (squared >= FLT_MIN && squared <= FLT_MAX) {
    const float norm = sqrtf(squared);
    if (fabsf(norm - boundary) > 4.0f * FLT_EPSILON * boundary) {
      return norm;
    }
  }
  return hypotf(x, y);
}

static inline __attribute__((always_inline)) bool FocCoreClearlyBelow(
    float x, float y, float limit_squared) {
  return limit_squared >= FOC_CORE_SMALLEST_CLEAR_LIMIT_SQUARED &&
         x * x + y * y < limit_squared;
}

// Amplitude-invariant three-current Clarke, then rotor d-axis Park.
static inline __attribute__((always_inline)) void FocCoreMeasure(
    const float phase_a[3], float sine, float cosine, float* id_a,
    float* iq_a) {
  const float alpha =
      (2.0f * phase_a[0] - phase_a[1] - phase_a[2]) * FOC_CORE_ONE_THIRD;
  const float beta = (phase_a[1] - phase_a[2]) * FOC_CORE_INV_SQRT3;
  *id_a = alpha * cosine + beta * sine;
  *iq_a = -alpha * sine + beta * cosine;
}

// Whether the measured dq current is inside the trip current. Interpolation
// must not hide an overcurrent close to the threshold: inside a conservative
// band the caller either recomputes with the exact rotation (FocStep) or
// treats the sample as an overcurrent (the run path).
static inline __attribute__((always_inline)) FocCoreTrip FocCoreTripCheck(
    float id_a, float iq_a, float trip_current_a) {
  if (FocCoreClearlyBelow(id_a, iq_a,
                          trip_current_a * trip_current_a *
                              FOC_CORE_CLEARLY_BELOW_SQUARED)) {
    return kFocCoreInside;
  }
  const float norm = FocCoreNorm(id_a, iq_a, trip_current_a);
  if (fabsf(norm - trip_current_a) <= FOC_CORE_TRIP_BAND * trip_current_a) {
    return kFocCoreNearTrip;
  }
  return norm > trip_current_a ? kFocCoreOverTrip : kFocCoreInside;
}

// The regulation after the trip check. False when an intermediate value is
// not finite (the caller reports an invalid input); the state is then left
// for the caller to clear.
static inline __attribute__((always_inline)) bool FocCoreRegulate(
    const FocCoreConfig* config, FocCoreState* state, const FocCoreInput* in,
    FocCoreOutput* out) {
  // Reject an unrepresentable norm before scaling the current reference.
  float id_ref = FocCoreClamp(in->id_ref_a, -config->current_limit_a,
                              config->current_limit_a);
  float iq_ref = FocCoreClamp(in->iq_ref_a, -config->current_limit_a,
                              config->current_limit_a);
  bool current_limited = false;
  if (!FocCoreClearlyBelow(in->id_ref_a, in->iq_ref_a,
                           config->current_limit_a * config->current_limit_a *
                               FOC_CORE_CLEARLY_BELOW_SQUARED)) {
    const float requested_norm =
        FocCoreNorm(in->id_ref_a, in->iq_ref_a, config->current_limit_a);
    if (!isfinite(requested_norm)) {
      return false;
    }
    if (requested_norm > config->current_limit_a) {
      const float scale = config->current_limit_a / requested_norm;
      id_ref = in->id_ref_a * scale;
      iq_ref = in->iq_ref_a * scale;
      current_limited = true;
    }
  }
  out->id_ref_a = id_ref;
  out->iq_ref_a = iq_ref;
  const float error_d = id_ref - in->id_a;
  const float error_q = iq_ref - in->iq_a;
  const float dt = in->dt_s;
  const float voltage_limit =
      in->bus_v * (config->max_duty - config->min_duty) * FOC_CORE_INV_SQRT3;
  const float candidate_d =
      state->integral_d_v + config->ki_v_per_as * error_d * dt;
  const float candidate_q =
      state->integral_q_v + config->ki_v_per_as * error_q * dt;
  const float requested_d = config->kp_v_per_a * error_d + candidate_d;
  const float requested_q =
      config->kp_v_per_a * error_q + candidate_q + in->vq_ff_v;
  if (!isfinite(requested_d) || !isfinite(requested_q)) {
    return false;
  }
  // Conditional integration: reject growth into voltage saturation; permit
  // unwinding. Clamp retained state when the DC bus shrinks.
  const float voltage_clear_squared =
      voltage_limit * voltage_limit * FOC_CORE_CLEARLY_BELOW_SQUARED;
  if (FocCoreClearlyBelow(requested_d, requested_q, voltage_clear_squared) ||
      FocCoreNorm(requested_d, requested_q, voltage_limit) <= voltage_limit ||
      error_d * requested_d + error_q * requested_q <= 0) {
    state->integral_d_v = candidate_d;
    state->integral_q_v = candidate_q;
  }
  state->integral_d_v =
      FocCoreClamp(state->integral_d_v, -voltage_limit, voltage_limit);
  state->integral_q_v =
      FocCoreClamp(state->integral_q_v, -voltage_limit, voltage_limit);
  float vd = config->kp_v_per_a * error_d + state->integral_d_v;
  float vq = config->kp_v_per_a * error_q + state->integral_q_v + in->vq_ff_v;
  bool voltage_limited = false;
  if (!FocCoreClearlyBelow(vd, vq, voltage_clear_squared)) {
    const float norm = FocCoreNorm(vd, vq, voltage_limit);
    if (!isfinite(norm)) {
      return false;
    }
    if (norm > voltage_limit) {
      const float scale = voltage_limit / norm;
      vd *= scale;
      vq *= scale;
      voltage_limited = true;
    }
  }
  out->saturated = voltage_limited || current_limited;
  if (!isfinite(vd) || !isfinite(vq)) {
    return false;
  }
  out->vd_v = vd;
  out->vq_v = vq;
  const float voltage_alpha = vd * in->cosine - vq * in->sine;
  const float voltage_beta = vd * in->sine + vq * in->cosine;
  const float phase_v[3] = {
      voltage_alpha,
      -0.5f * voltage_alpha + FOC_CORE_SQRT3_OVER_2 * voltage_beta,
      -0.5f * voltage_alpha - FOC_CORE_SQRT3_OVER_2 * voltage_beta};
  const float minimum = fminf(phase_v[0], fminf(phase_v[1], phase_v[2]));
  const float maximum = fmaxf(phase_v[0], fmaxf(phase_v[1], phase_v[2]));
  const float common = -0.5f * (minimum + maximum);
  const float center = 0.5f * (config->min_duty + config->max_duty);
  // One division instead of three. A bus so small that its reciprocal overflows
  // keeps the direct division, so a zero voltage still maps to the center.
  const bool inverse_finite = isfinite(in->inverse_bus);
  for (unsigned i = 0; i < 3; ++i) {
    const float voltage = phase_v[i] + common;
    out->duty[i] = FocCoreClamp(
        center + (inverse_finite ? voltage * in->inverse_bus
                                 : voltage / in->bus_v),
        config->min_duty, config->max_duty);
  }
  return true;
}

#endif  // HUIYA_CORE_INC_FOC_CORE_H_
