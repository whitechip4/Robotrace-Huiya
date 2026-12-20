#include "foc_cases.h"

#include <math.h>
#include <stddef.h>

enum { kAngles = 256, kPatterns = 64, kBoundaries = 31 };
static const float kPi = 3.14159265359f;

// Declared synthetic bench envelope, NOT adopted motor tuning or formal WCET:
// 2S bus 5..8.4 V, balanced phase peak <=2 A, dq reference limit 1 A,
// angle [-pi,pi]. Explicit negative tests extend one float beyond limits or
// inject invalid samples. kp={1,8}, ki=100, 50/100 us intervals, duty .05..
// .70. 64 parameter patterns x 256 angles + explicit decision boundaries. No
// table, allocation, I/O or history growth. One FocCase is the entire working
// storage.
uint32_t FocCaseCount(void) { return kAngles * kPatterns + kBoundaries; }

bool FocCasePrepare(uint32_t index, FocCase* test) {
  if (test == NULL || index >= FocCaseCount()) {
    return false;
  }
  *test = (FocCase){.input = {.bus_v = 5.0f,
                              .generation = 2,
                              .sampled_us = 1000,
                              .sample_valid = true,
                              .calibrated = true,
                              .enable = true},
                    .now_us = 1000,
                    .expected_enabled = true,
                    .expected_saturated = -1,
                    .label = "angle-parameter-sweep"};
  FocConfig config = {.period_us = 50,
                      .max_step_us = 100,
                      .max_sample_age_us = 30,
                      .kp_v_per_a = 1,
                      .ki_v_per_as = 100,
                      .current_limit_a = 1,
                      .trip_current_a = 2,
                      .min_bus_v = 5,
                      .max_bus_v = 8.4f,
                      .min_duty = .05f,
                      .max_duty = .70f};
  if (!FocInit(&test->state, &config)) {
    return false;
  }
  Foc* state = &test->state;
  FocInput* in = &test->input;
  if (index < kAngles * kPatterns) {
    const uint32_t pattern = index / kAngles;
    in->electrical_angle_rad = -kPi + 2 * kPi * (float)(index % kAngles) / 255;
    const float current = (pattern & 1) ? 1.9f : .2f;
    in->phase_a[0] = current;
    in->phase_a[1] = in->phase_a[2] = -.5f * current;
    in->bus_v = (pattern & 2) ? 8.4f : 5;
    in->id_ref_a = (pattern & 4) ? -.8f : .1f;
    in->iq_ref_a = (pattern & 8) ? .8f : -.35f;
    state->config.kp_v_per_a = (pattern & 16) ? 8 : 1;
    state->has_sample = (pattern & 32) != 0;
    state->last_generation = 1;
    state->last_us = test->now_us - ((pattern & 1) ? 100 : 50);
    // Valid retained PI values exercise growing and unwinding paths.
    state->integral_d_v = (pattern & 8) ? 1.5f : -1.5f;
    state->integral_q_v = (pattern & 4) ? -1.0f : 1.0f;
    return true;
  }
  const uint32_t boundary = index - kAngles * kPatterns;
  test->expected_saturated = 0;
  // Axis-aligned vectors make one-ULP boundaries independent of trig rounding.
  if (boundary < 3) {
    test->label = "dq-trip-ulp";
    state->config.kp_v_per_a = .5f;
    const float current = boundary == 0   ? nextafterf(2, 0)
                          : boundary == 1 ? 2
                                          : nextafterf(2, INFINITY);
    in->phase_a[0] = current;
    in->phase_a[1] = in->phase_a[2] = -.5f * current;
    if (boundary == 2) {
      test->expected_fault = kFocOvercurrent;
    }
  } else if (boundary < 6) {
    test->label = "reference-limit-ulp";
    in->id_ref_a = boundary == 3   ? nextafterf(1, 0)
                   : boundary == 4 ? 1
                                   : nextafterf(1, INFINITY);
    test->expected_saturated = boundary == 5;
  } else if (boundary < 9) {
    test->label = "voltage-limit-ulp";
    state->config.ki_v_per_as = 0;
    in->id_ref_a = 1;
    const float limit = in->bus_v * (.70f - .05f) * .57735026919f;
    state->config.kp_v_per_a = boundary == 6   ? nextafterf(limit, 0)
                               : boundary == 7 ? limit
                                               : nextafterf(limit, INFINITY);
    test->expected_saturated = boundary == 8;
  } else {
    switch (boundary) {
      case 9:
        test->label = "integral-grow";
        in->id_ref_a = .5f;
        break;
      case 10:
        test->label = "integral-growth-rejected";
        state->config.kp_v_per_a = 8;
        in->id_ref_a = 1;
        test->expected_saturated = 1;
        break;
      case 11:
        test->label = "integral-unwind";
        // Retained from a higher bus: saturated request opposes the error.
        state->integral_d_v = 2.0f;
        in->id_ref_a = -.1f;
        break;
      case 12:
        test->label = "integral-bus-clamp";
        state->integral_d_v = 3;
        test->expected_saturated = -1;
        break;
      case 13:
        test->label = "disabled";
        in->enable = false;
        test->expected_enabled = false;
        break;
      case 14:
        test->label = "normal-max-interval-age";
        state->has_sample = true;
        state->last_us = 900;
        state->last_generation = 1;
        in->sampled_us -= 30;
        break;
      case 15:
        test->label = "uncalibrated";
        in->calibrated = false;
        test->expected_fault = kFocNotCalibrated;
        break;
      case 16:
        test->label = "driver-fault";
        in->driver_fault = true;
        test->expected_fault = kFocDriverFault;
        break;
      case 17:
        test->label = "invalid-sample";
        in->sample_valid = false;
        test->expected_fault = kFocInvalidSample;
        break;
      case 18:
        test->label = "duplicate-generation";
        state->has_sample = true;
        state->last_generation = in->generation;
        state->last_us = 950;
        test->expected_fault = kFocInvalidSample;
        break;
      case 19:
        test->label = "stale-sample";
        in->sampled_us -= 31;
        test->expected_fault = kFocInvalidSample;
        break;
      case 20:
        test->label = "future-sample";
        ++in->sampled_us;
        test->expected_fault = kFocInvalidSample;
        break;
      case 21:
        test->label = "late-step";
        state->has_sample = true;
        state->last_us = 899;
        test->expected_fault = kFocTimingFault;
        break;
      case 22:
        test->label = "bus-below";
        in->bus_v = nextafterf(5, 0);
        test->expected_fault = kFocBusFault;
        break;
      case 23:
        test->label = "bus-above";
        in->bus_v = nextafterf(8.4f, INFINITY);
        test->expected_fault = kFocBusFault;
        break;
      case 24:
        test->label = "invalid-angle";
        in->electrical_angle_rad = NAN;
        test->expected_fault = kFocInvalidInput;
        break;
      case 25:
        test->label = "invalid-phase";
        in->phase_a[2] = NAN;
        test->expected_fault = kFocInvalidSample;
        break;
      case 26:
        test->label = "latched-fault";
        state->fault = kFocDriverFault;
        test->expected_fault = kFocDriverFault;
        break;
      case 27:
        test->label = "first-zero-norm";
        break;
      case 28:
      case 29:
      case 30: {
        test->label = "dq-vector-trip-ulp";
        state->config.kp_v_per_a = .5f;
        const float current = boundary == 28   ? nextafterf(2, 0)
                              : boundary == 29 ? 2
                                               : nextafterf(2, INFINITY);
        in->phase_a[1] = .86602540378f * current;
        in->phase_a[2] = -in->phase_a[1];
        // Independent scaled libm oracle after the same Clarke rounding;
        // all individual phases remain below trip, reaching the dq norm.
        const float beta = (in->phase_a[1] - in->phase_a[2]) * .57735026919f;
        if (hypotf(0, beta) > 2) {
          test->expected_fault = kFocOvercurrent;
        }
        break;
      }
    }
  }
  if (test->expected_fault != kFocNoFault) {
    test->expected_enabled = false;
    test->expected_saturated = 0;
  }
  return true;
}

bool FocCaseCheck(const FocCase* test, bool returned, const FocOutput* out) {
  if (test == NULL || out == NULL ||
      returned != (test->expected_fault == kFocNoFault) ||
      out->fault != test->expected_fault ||
      out->enabled != test->expected_enabled ||
      (test->expected_saturated >= 0 &&
       out->saturated != (test->expected_saturated != 0))) {
    return false;
  }
  for (unsigned i = 0; i < 3; ++i) {
    if (!isfinite(out->duty[i])) {
      return false;
    }
    if (out->enabled) {
      if (out->duty[i] < test->state.config.min_duty ||
          out->duty[i] > test->state.config.max_duty) {
        return false;
      }
    } else if (out->duty[i] != 0) {
      return false;
    }
  }
  return isfinite(out->id_a) && isfinite(out->iq_a) && isfinite(out->vd_v) &&
         isfinite(out->vq_v);
}
