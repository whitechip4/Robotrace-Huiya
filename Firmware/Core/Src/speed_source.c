#include "speed_source.h"

#include <math.h>
#include <stddef.h>

// The 10 mm / 20 ms test pulse is 0.5 m/s. Leave room for that pulse
// and for the brief wheel lock, but bound sustained disagreement.
static const float kWheelDisagreementM_S = .65f;
enum { kWheelDisagreementUs = 30000 };

static bool SpeedValid(float speed, float maximum) {
  return isfinite(speed) && fabsf(speed) <= maximum;
}

static bool ConfigValid(const SpeedSourceConfig* c) {
  return c != NULL &&
         (c->mode == kSpeedSourceRaw || c->mode == kSpeedSourceFused) &&
         c->max_age_us > 0U && c->max_age_us <= 100000U &&
         c->accel_grace_us >= c->max_age_us && c->accel_grace_us <= 100000U &&
         c->max_step_us > 0U && c->max_step_us <= 100000U &&
         isfinite(c->max_speed_m_s) && c->max_speed_m_s > 0 &&
         c->max_speed_m_s <= 100;
}

static bool Fresh(uint32_t now, uint32_t stamp, uint32_t max_age) {
  return now - stamp <= max_age;
}

SpeedSourceConfig SpeedSourceDefaultConfig(void) {
  const SpeedSourceConfig c = {.mode = kSpeedSourceRaw,
                               .max_age_us = 3000U,
                               .accel_grace_us = kSpeedEstimateAccelHoldUs,
                               .max_step_us = 20000U,
                               .max_speed_m_s = 20};
  return c;
}

bool SpeedSourceInit(SpeedSource* state, const SpeedSourceConfig* config,
                     uint32_t timestamp_us, float initial_speed_m_s,
                     double initial_distance_m) {
  if (state == NULL || !ConfigValid(config) ||
      !SpeedValid(initial_speed_m_s, config->max_speed_m_s) ||
      !isfinite(initial_distance_m)) {
    return false;
  }
  *state = (SpeedSource){.config = *config,
                         .distance_m = initial_distance_m,
                         .previous_speed_m_s = initial_speed_m_s,
                         .timestamp_us = timestamp_us,
                         .last_accel_us = timestamp_us,
                         .previous_valid = true,
                         .initialized = true};
  return true;
}

bool SpeedSourceStep(SpeedSource* state, const SpeedSourceInput* input,
                     SpeedSourceOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (SpeedSourceOutput){0};
  if (state == NULL || input == NULL || !state->initialized ||
      !ConfigValid(&state->config)) {
    return false;
  }
  const uint32_t elapsed = input->timestamp_us - state->timestamp_us;
  if (elapsed == 0U || elapsed > state->config.max_step_us) {
    return false;
  }
  SpeedSource next = *state;
  const SpeedSourceConfig* c = &next.config;
  const bool encoder =
      input->encoder_valid &&
      SpeedValid(input->encoder_m_s, c->max_speed_m_s) &&
      Fresh(input->timestamp_us, input->encoder_timestamp_us, c->max_age_us);
  const bool accel =
      input->accel_valid &&
      Fresh(input->timestamp_us, input->accel_timestamp_us, c->max_age_us);
  if (accel && (!next.has_accel ||
                (input->accel_timestamp_us - next.last_accel_us > 0U &&
                 input->accel_timestamp_us - next.last_accel_us <
                     UINT32_C(0x80000000)))) {
    next.last_accel_us = input->accel_timestamp_us;
    next.has_accel = true;
  }
  const SpeedEstimateOutput* estimate = &input->estimate;
  const bool numeric =
      estimate->valid && SpeedValid(estimate->speed_m_s, c->max_speed_m_s);
  const bool has_count =
      c->use_encoder_distance && isfinite(input->encoder_distance_m);
  const bool counted = encoder && has_count;
  SpeedSourceReason reason = kSpeedSourceRawSelected;
  if (c->mode == kSpeedSourceFused && !next.fallback_latched) {
    if (encoder && numeric &&
        fabsf(estimate->speed_m_s - input->encoder_m_s) >
            kWheelDisagreementM_S) {
      if (!next.disagreeing) {
        next.disagreement_since_us = input->timestamp_us;
        next.disagreeing = true;
      }
    } else {
      next.disagreeing = false;
    }
    if (input->imu_wheel_brake) {
      reason = kSpeedSourceImuBrake;
    } else if (!numeric || (estimate->quality != kSpeedEstimateGood &&
                            estimate->quality != kSpeedEstimateDegraded &&
                            estimate->quality != kSpeedEstimateUnavailable)) {
      reason = kSpeedSourceEstimateInvalid;
    } else if (estimate->quality == kSpeedEstimateUnavailable) {
      reason = kSpeedSourceEstimateUnavailable;
    } else if (!Fresh(input->timestamp_us, input->estimate_timestamp_us,
                      c->max_age_us)) {
      reason = kSpeedSourceEstimateStale;
    } else if (input->timestamp_us - next.last_accel_us > c->accel_grace_us) {
      reason = kSpeedSourceAccelExpired;
    } else if (next.disagreeing &&
               input->timestamp_us - next.disagreement_since_us >=
                   kWheelDisagreementUs) {
      reason = kSpeedSourceWheelDisagreement;
    } else {
      reason = accel ? kSpeedSourceFusionSelected : kSpeedSourceAccelGrace;
    }
    if (reason != kSpeedSourceFusionSelected &&
        reason != kSpeedSourceAccelGrace) {
      next.fallback_latched = true;
      next.fallback_reason = reason;
    }
  }
  const bool fused = c->mode == kSpeedSourceFused && !next.fallback_latched;
  const bool wheel_distance = c->use_encoder_distance && next.fallback_latched;
  const bool valid = fused || (encoder && (!wheel_distance || counted));
  const float speed =
      fused ? estimate->speed_m_s : (encoder ? input->encoder_m_s : 0);
  double delta = 0;
  if (wheel_distance && counted) {
    if (!next.encoder_offset_valid) {
      next.encoder_offset_m =
          next.distance_m - (next.has_encoder_distance
                                 ? next.last_encoder_distance_m
                                 : input->encoder_distance_m);
      next.encoder_offset_valid = true;
    }
    const double distance = next.encoder_offset_m + input->encoder_distance_m;
    delta = distance - next.distance_m;
    next.distance_m = distance;
  } else if (valid && next.previous_valid) {
    delta = .5e-6 * (double)elapsed *
            ((double)next.previous_speed_m_s + (double)speed);
    next.distance_m += delta;
  }
  if (fused) {
    // Wheel speed freshness does not tell whether the cumulative count was
    // updated. A repeated count can catch up after fusion covered the gap.
    const bool count_advanced =
        input->encoder_distance_m != next.last_encoder_distance_m;
    next.has_encoder_distance = has_count && count_advanced;
    next.last_encoder_count_finite = has_count;
    if (has_count) {
      next.last_encoder_distance_m = input->encoder_distance_m;
    }
  }
  if (!isfinite(next.distance_m) || !isfinite(delta)) {
    return false;
  }
  next.previous_speed_m_s = speed;
  next.previous_valid = valid;
  next.timestamp_us = input->timestamp_us;
  const bool inertial =
      fused && accel && estimate->accel_used &&
      SpeedValid(estimate->inertial_speed_m_s, c->max_speed_m_s);
  *output = (SpeedSourceOutput){
      .speed_m_s = speed,
      .distance_m = next.distance_m,
      .distance_delta_m = delta,
      .inertial_reference_m_s = inertial ? estimate->inertial_speed_m_s : 0,
      .source = fused ? kSpeedSourceEstimate
                      : (encoder ? kSpeedSourceEncoder : kSpeedSourceNone),
      .reason = !valid                  ? kSpeedSourceEncoderUnavailable
                : next.fallback_latched ? next.fallback_reason
                                        : reason,
      .fallback_reason = next.fallback_reason,
      .quality = !valid           ? kSpeedEstimateUnavailable
                 : fused && accel ? estimate->quality
                                  : kSpeedEstimateDegraded,
      .valid = valid,
      .estimate_numeric_valid = numeric,
      .fallback_latched = next.fallback_latched,
      .inertial_reference_valid = inertial};
  *state = next;
  return true;
}
