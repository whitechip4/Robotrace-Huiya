#include "battery.h"

#include <math.h>
#include <stddef.h>

const BatteryConfig kBatteryWarningConfig = {.low_v = 7.0f,
                                             .hysteresis_v = 0.2f,
                                             .smoothing_alpha = 1.0f,
                                             .low_duration_ms = 2000U,
                                             .settle_ms = 2000U,
                                             .max_sample_age_ms = 300U,
                                             .max_sample_gap_ms = 300U};

bool BatteryActiveAlarmInit(BatteryActiveAlarm* state) {
  if (!state) {
    return false;
  }
  *state = (BatteryActiveAlarm){0};
  BatteryConfig config = kBatteryWarningConfig;
  config.settle_ms = 0;  // The existing settling delay applies after unloading.
  return BatteryInit(&state->evidence, &config);
}
void BatteryActiveAlarmStep(BatteryActiveAlarm* state, bool loaded,
                            uint32_t now_ms, const BatterySample* sample) {
  if (!state) {
    return;
  }
  if (loaded != state->loaded) {
    (void)BatteryActiveAlarmInit(state);
    state->loaded = loaded;
  }
  if (loaded) {
    BatteryStep(&state->evidence, false, false, now_ms, sample);
  }
}

static const uint32_t kHalfClock = UINT32_C(0x80000000);

static bool ValidConfig(const BatteryConfig* c) {
  return c != NULL && isfinite(c->low_v) && c->low_v > 0.0f &&
         isfinite(c->hysteresis_v) && c->hysteresis_v > 0.0f &&
         isfinite(c->low_v + c->hysteresis_v) && isfinite(c->smoothing_alpha) &&
         c->smoothing_alpha > 0.0f && c->smoothing_alpha <= 1.0f &&
         c->low_duration_ms > 0 && c->low_duration_ms < kHalfClock &&
         c->settle_ms < kHalfClock && c->max_sample_age_ms > 0 &&
         c->max_sample_age_ms < kHalfClock && c->max_sample_gap_ms > 0 &&
         c->max_sample_gap_ms < kHalfClock;
}

bool BatteryInit(Battery* state, const BatteryConfig* config) {
  if (state == NULL) {
    return false;
  }
  const bool valid = ValidConfig(config);
  *state = (Battery){0};
  if (valid) {
    state->config = *config;
  }
  state->configured = valid;
  return valid;
}

static void ResetEvidence(Battery* state) {
  state->filtered_valid = false;
  state->low_pending = false;
}

void BatteryStep(Battery* s, bool drive_active, bool suction_active,
                 uint32_t now_ms, const BatterySample* sample) {
  if (s == NULL || !s->configured) {
    return;
  }
  const bool loaded = drive_active || suction_active;
  if (drive_active && !s->drive_active) {
    s->run_min_valid = false;
  }
  if (!s->started || (s->loaded && !loaded)) {
    s->stopped_ms = now_ms;
  }
  if (!s->started || loaded != s->loaded) {
    ResetEvidence(s);
  }
  s->started = true;
  s->drive_active = drive_active;
  s->loaded = loaded;
  if (loaded) {
    s->warning = false;
  }
  const bool eligible =
      !loaded && (uint32_t)(now_ms - s->stopped_ms) >= s->config.settle_ms;
  s->sample_valid =
      sample != NULL && sample->valid && isfinite(sample->voltage_v) &&
      sample->voltage_v > 0.0f &&
      (uint32_t)(now_ms - sample->timestamp_ms) <= s->config.max_sample_age_ms;
  if (!s->sample_valid) {
    ResetEvidence(s);
    return;
  }
  const uint32_t delta = sample->timestamp_ms - s->last_sample_ms;
  if (s->have_sample && delta == 0) {
    return;
  }
  if (s->have_sample && delta >= kHalfClock) {
    s->sample_valid = false;
    ResetEvidence(s);
    return;
  }
  if (s->have_sample && delta > s->config.max_sample_gap_ms) {
    ResetEvidence(s);
  }
  s->last_sample_ms = sample->timestamp_ms;
  s->have_sample = true;
  s->current_v = sample->voltage_v;
  if (drive_active && (!s->run_min_valid || s->current_v < s->run_min_v)) {
    s->run_min_v = s->current_v;
    s->run_min_valid = true;
  }
  if (!eligible ||
      (uint32_t)(sample->timestamp_ms - s->stopped_ms) >= kHalfClock ||
      (uint32_t)(sample->timestamp_ms - s->stopped_ms) < s->config.settle_ms) {
    ResetEvidence(s);
    return;
  }
  if (!s->filtered_valid) {
    s->filtered_v = s->current_v;
  } else {
    s->filtered_v += s->config.smoothing_alpha * (s->current_v - s->filtered_v);
  }
  s->filtered_valid = true;
  if (s->filtered_v >= s->config.low_v + s->config.hysteresis_v) {
    s->warning = false;
  }
  if (s->filtered_v > s->config.low_v) {
    s->low_pending = false;
    return;
  }
  if (!s->low_pending) {
    s->low_pending = true;
    s->low_since_ms = sample->timestamp_ms;
  }
  if ((uint32_t)(sample->timestamp_ms - s->low_since_ms) >=
      s->config.low_duration_ms) {
    s->warning = true;
  }
}
