#include "motor_bench.h"

#include "fast_code.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "foc_trig.h"

static const float kTau = 6.2831853071795864769f;
static bool Positive(float x) { return isfinite(x) && x > 0; }
static bool Fail(MotorBench* s, MotorBenchFault fault) {
  s->output.phase = kMotorBenchFault;
  s->output.fault = fault;
  s->output.enabled = false;
  s->output.speed_ref_rad_s = 0;
  memset(s->output.duty, 0, sizeof(s->output.duty));
  return false;
}
static void Enter(MotorBench* s, MotorBenchPhase phase, uint64_t now) {
  s->output.phase = phase;
  s->entered_us = now;
  s->travel = s->settle_travel = s->settle_min = s->settle_max = 0;
}
bool MotorBenchInit(MotorBench* s, const MotorBenchConfig* c) {
  Foc foc;
  if (s == NULL || c == NULL || !FocInit(&foc, &c->foc) ||
      c->counts_per_rev < 64 || c->counts_per_rev > 65536 ||
      c->offset_min >= c->offset_max || c->offset_max > 4095 ||
      c->offset_samples < 32 || c->offset_samples > 4096 ||
      (c->external_iq && (c->inspection_only || c->open_loop_inspection ||
                          c->run_us > 9000000U)) ||
      !isfinite(c->ff_resistance_ohm) || c->ff_resistance_ohm < 0 ||
      !isfinite(c->ff_bemf_v_s_per_rad) || c->ff_bemf_v_s_per_rad < 0 ||
      c->offset_spread == 0 || c->offset_spread > 200 || c->align_us < 100000 ||
      c->sweep_us < 500000 || c->run_us < 100000 ||
      (uint64_t)c->speed_ramp_us +
              (c->speed_decel_us ? c->speed_decel_us : c->speed_ramp_us) +
              c->speed_zero_hold_us >
          c->run_us ||
      c->timeout_us > (c->inspection_only ? 65000000U : 30000000U) ||
      (c->open_loop_inspection &&
       (!c->inspection_only || c->speed_ramp_us == 0U || c->align_v > .4f ||
        c->min_pole_pairs != 6 || c->max_pole_pairs != 6)) ||
      (c->inspection_only &&
       (c->calibration_only || c->run_us > 62000000U ||
        fabsf(c->target_rad_s) > 1000.0f / 14.0f ||
        c->trip_rad_s > 1250.0f / 14.0f || c->iq_limit_a > .15f)) ||
      (c->inspection_only ? (uint64_t)c->run_us
       : c->calibration_only
           ? (uint64_t)c->align_us + 960000U +
                 25U * (uint64_t)(c->angle_hold_us ? c->angle_hold_us : 160000U)
           : (uint64_t)c->align_us * 2 + (uint64_t)c->sweep_us * 2 +
                 c->run_us) +
              (uint64_t)c->offset_samples * c->foc.period_us >=
          c->timeout_us ||
      !Positive(c->align_v) || c->align_v > c->foc.min_bus_v * 0.1f ||
      !isfinite(c->target_rad_s) || c->target_rad_s == 0 ||
      !Positive(c->trip_rad_s) || fabsf(c->target_rad_s) >= c->trip_rad_s ||
      c->trip_rad_s > 450 || !Positive(c->speed_kp) || !isfinite(c->speed_ki) ||
      c->speed_ki < 0 || !Positive(c->iq_limit_a) ||
      c->iq_limit_a > c->foc.current_limit_a || c->min_pole_pairs == 0 ||
      c->max_pole_pairs < c->min_pole_pairs || c->max_pole_pairs > 64 ||
      !Positive(c->pole_tolerance) || c->pole_tolerance > 0.1f ||
      c->settle_counts == 0 || c->foc.min_duty > 0.02f ||
      c->foc.max_duty < 0.22f) {
    return false;
  }
  for (unsigned i = 0; i < 3; ++i) {
    if (!isfinite(c->amps_per_code[i]) || c->amps_per_code[i] == 0) {
      return false;
    }
  }
  *s = (MotorBench){.config = *c, .initialized = true};
  if (c->calibration_only) {
    const MotorAngleCalConfig angle = {
        .counts_per_rev = c->counts_per_rev,
        .expected_pole_pairs = c->min_pole_pairs,
        .move_us = 40000,
        .hold_us = c->angle_hold_us ? c->angle_hold_us : 160000U,
        .collect_us = c->angle_collect_us ? c->angle_collect_us : 50000U,
        .minimum_samples = 32,
        .maximum_span = c->settle_counts,
        .slope_tolerance = .03f,
        .maximum_rms_rad = .174532925f,
        .maximum_residual_rad = .34906585f,
        .maximum_hysteresis_rad = .34906585f};
    if (!MotorAngleCalInit(&s->angle_cal, &angle, 0, 0)) {
      return false;
    }
  }
  return true;
}
static bool Start(MotorBench* s, uint64_t now, bool explicit_open_loop) {
  if (s == NULL || !s->initialized ||
      (s->config.inspection_only && !explicit_open_loop) ||
      (s->output.phase != kMotorBenchIdle &&
       s->output.phase != kMotorBenchDone)) {
    return false;
  }
  MotorBenchConfig config = s->config;
  if (!MotorBenchInit(s, &config)) {
    return false;
  }
  s->started_us = s->last_us = now;
  CurrentOffsetBegin(&s->offsets);
  Enter(s, kMotorBenchOffsets, now);
  return true;
}
bool MotorBenchStart(MotorBench* s, uint64_t now) {
  return s && s->initialized && !s->config.open_loop_inspection &&
         Start(s, now, false);
}
bool MotorBenchStartOpenLoop(MotorBench* s, uint64_t now) {
  return s && s->initialized && s->config.open_loop_inspection &&
         Start(s, now, true);
}
void MotorBenchStop(MotorBench* s) {
  if (s == NULL || !s->initialized) {
    return;
  }
  if (s->output.phase != kMotorBenchFault) {
    s->output.phase = kMotorBenchDone;
  }
  s->output.enabled = false;
  s->output.speed_ref_rad_s = 0;
  memset(s->output.duty, 0, sizeof(s->output.duty));
}
static void Voltage(MotorBench* s, float angle, float bus) {
  const float ramp =
      fminf(1.0f, (float)(s->last_us - s->entered_us) / 20000.0f);
  const bool aligning = s->output.phase == kMotorBenchAlign;
  const float v = s->config.align_v / bus * (aligning ? ramp : 1.0f);
  float sine, cosine;
  angle = fmodf(angle, kTau);
  if (angle < 0) {
    angle += kTau;
  }
  FocTrigSinCos(angle, &sine, &cosine);
  const float phase[3] = {cosine, -0.5f * cosine + 0.86602540378f * sine,
                          -0.5f * cosine - 0.86602540378f * sine};
  // Restricted low-side sensing PWM. Common mode retains the full shared
  // low-side window; backend rejects any duty outside its measured envelope.
  for (unsigned p = 0; p < 3; ++p) {
    s->output.duty[p] = 0.12f + v * phase[p];
  }
  s->output.enabled = true;
}
HUIYA_FAST_CODE static bool Step(MotorBench* s, const MotorBenchInput* in,
                                 uint64_t now) {
  MotorBenchOutput* out = &s->output;
  const MotorBenchConfig* c = &s->config;
  if (out->phase == kMotorBenchIdle || out->phase == kMotorBenchDone ||
      out->phase == kMotorBenchFault) {
    return out->phase != kMotorBenchFault;
  }
  if (!in->permit) {
    MotorBenchStop(s);
    return true;
  }
  if (in->driver_fault || !in->driver_ready) {
    return Fail(s, kMotorBenchDriverFault);
  }
  if (now < s->started_us || now - s->started_us >= c->timeout_us ||
      now < s->last_us ||
      (s->have_sample &&
       (now == s->last_us || now - s->last_us > c->foc.max_step_us))) {
    return Fail(s, kMotorBenchTimingFault);
  }
  if (!in->raw.adc_valid || !in->raw.encoder_valid || !in->bus_valid ||
      !isfinite(in->bus_v) || in->bus_v < c->foc.min_bus_v ||
      in->bus_v > c->foc.max_bus_v || in->raw.generation == 0 ||
      (s->have_sample &&
       ((uint32_t)(in->raw.generation - s->generation) >= 0x80000000U ||
        in->raw.generation == s->generation ||
        in->raw.sampled_us <= s->sampled_us)) ||
      in->raw.sampled_us > now ||
      now - in->raw.sampled_us > c->foc.max_sample_age_us) {
    return Fail(s, kMotorBenchInputFault);
  }
  int32_t delta = 0;
  if (s->have_sample) {
    const uint16_t d = (uint16_t)(in->raw.encoder_count - s->previous_count);
    if (d == 32768U) {
      return Fail(s, kMotorBenchCalibrationFault);
    }
    delta = d < 32768U ? (int32_t)d : (int32_t)d - 65536;
    if (abs(delta) > 256) {
      return Fail(s, kMotorBenchCalibrationFault);
    }
  }
  s->travel += delta;
  s->speed_count += delta;
  s->previous_count = in->raw.encoder_count;
  s->last_us = now;
  s->generation = in->raw.generation;
  s->sampled_us = in->raw.sampled_us;
  s->have_sample = true;
  const uint64_t elapsed = now - s->entered_us;
  if (out->phase == kMotorBenchOffsets) {
    if (abs(s->travel) > c->settle_counts) {
      return Fail(s, kMotorBenchCalibrationFault);
    }
    if (!CurrentOffsetAccumulate(&s->offsets, in->raw.adc, c->offset_min,
                                 c->offset_max, c->offset_spread)) {
      return Fail(s, kMotorBenchCurrentFault);
    }
    out->enabled = true;
    memset(out->duty, 0, sizeof(out->duty));
    if (s->offsets.count == c->offset_samples) {
      out->calibration =
          (MotorSampleConfig){.counts_per_rev = c->counts_per_rev,
                              .max_age_us = c->foc.max_sample_age_us,
                              .max_encoder_gap_us = c->foc.max_step_us,
                              .current_calibrated = true};
      CurrentOffsetMean(&s->offsets, out->calibration.offset_code);
      for (unsigned p = 0; p < 3; ++p) {
        out->calibration.amps_per_code[p] = c->amps_per_code[p];
      }
      if (c->open_loop_inspection) {
        Enter(s, kMotorBenchRun, now);
        s->speed_us = now;
        s->speed_count = 0;
        s->open_loop_last_us = now;
        s->open_loop_angle_rad = 0;
      } else {
        Enter(s, kMotorBenchAlign, now);
      }
      s->offset_count = 0;
    }
    return true;
  }
  float current[3], sum = 0;
  for (unsigned p = 0; p < 3; ++p) {
    if (in->raw.adc[p] < 16 || in->raw.adc[p] > 4079) {
      return Fail(s, kMotorBenchCurrentFault);
    }
    current[p] = ((float)in->raw.adc[p] - out->calibration.offset_code[p]) *
                 c->amps_per_code[p];
    if (fabsf(current[p]) > c->foc.trip_current_a) {
      return Fail(s, kMotorBenchCurrentFault);
    }
    sum += current[p];
  }
  if (fabsf(sum) > c->foc.trip_current_a * 0.25f) {
    return Fail(s, kMotorBenchCurrentFault);
  }
  if (out->phase == kMotorBenchAlign) {
    Voltage(s, 0, in->bus_v);
    if (elapsed >= (uint64_t)c->align_us * 3 / 4) {
      if (s->offset_count == 0) {
        s->settle_min = s->settle_max = s->travel;
      }
      if (s->travel < s->settle_min) {
        s->settle_min = s->travel;
      }
      if (s->travel > s->settle_max) {
        s->settle_max = s->travel;
      }
      s->settle_travel = s->settle_max - s->settle_min;
      // At stator angle zero a positive d voltage MUST produce positive U
      // current, negative V/W, not merely an ADC magnitude. Verify polarity
      // independently before any angle is claimed.
      if (s->settle_travel > c->settle_counts) {
        return Fail(s, kMotorBenchCalibrationFault);
      }
      for (unsigned p = 0; p < 3; ++p) {
        s->settle_current[p] += current[p];
      }
      ++s->offset_count;
    }
    if (elapsed >= c->align_us) {
      if (s->offset_count < 32 ||
          s->settle_current[0] / (float)s->offset_count < 0.02f ||
          s->settle_current[1] / (float)s->offset_count > -0.005f ||
          s->settle_current[2] / (float)s->offset_count > -0.005f) {
        return Fail(s, kMotorBenchCalibrationFault);
      }
      if (!c->calibration_only ||
          !MotorAngleCalStart(&s->angle_cal, now, in->raw.encoder_count)) {
        return Fail(s, kMotorBenchCalibrationFault);
      }
      Enter(s, kMotorBenchForward, now);
    }
    return true;
  }
  if (out->phase == kMotorBenchForward) {
    if (!MotorAngleCalStep(&s->angle_cal, now, in->raw.encoder_count,
                           in->raw.hall_valid ? in->raw.hall_code : 0, current,
                           &out->angle)) {
      return Fail(s, kMotorBenchCalibrationFault);
    }
    if (out->angle.done) {
      MotorBenchStop(s);
      return true;
    }
    Voltage(s, out->angle.target_rad, in->bus_v);
    return true;
  }
  // Open-loop inspection: a voltage vector rotating at the speed profile.
  if (elapsed >= c->run_us) {
    MotorBenchStop(s);
    return true;
  }
  if (now - s->speed_us >= 1000U) {
    const float dt = (float)(uint32_t)(now - s->speed_us) * .000001f;
    const float speed =
        (float)s->speed_count * kTau / (float)c->counts_per_rev / dt;
    if (fabsf(speed) > c->trip_rad_s) {
      return Fail(s, kMotorBenchSpeedFault);
    }
    out->speed_rad_s += dt / (.01f + dt) * (speed - out->speed_rad_s);
    const uint32_t t = (uint32_t)elapsed;
    float factor = fminf(1.0f, (float)t / (float)c->speed_ramp_us);
    factor = fminf(factor, (float)(c->run_us - t) / (float)c->speed_ramp_us);
    out->speed_ref_rad_s = c->target_rad_s * factor;
    s->speed_count = 0;
    s->speed_us = now;
  }
  s->open_loop_angle_rad += out->speed_ref_rad_s * 6.0f *
                            (float)(now - s->open_loop_last_us) * .000001f;
  if (s->open_loop_angle_rad >= kTau) {
    s->open_loop_angle_rad -= kTau;
  }
  if (s->open_loop_angle_rad < 0) {
    s->open_loop_angle_rad += kTau;
  }
  s->open_loop_last_us = now;
  Voltage(s, s->open_loop_angle_rad, in->bus_v);
  return true;
}
HUIYA_FAST_CODE bool MotorBenchStep(MotorBench* s, const MotorBenchInput* in,
                                    uint64_t now, MotorBenchOutput* out) {
  if (out == NULL) {
    return false;
  }
  if (s == NULL || !s->initialized) {
    *out = (MotorBenchOutput){0};
    return false;
  }
  const bool ok =
      in != NULL ? Step(s, in, now) : Fail(s, kMotorBenchInputFault);
  // The motor board passes the bench's own output: no copy on the FOC path.
  if (out != &s->output) {
    *out = s->output;
  }
  return ok;
}

const MotorAngleCalReport* MotorBenchCalibration(const MotorBench* s) {
  return s && s->initialized ? &s->angle_cal.report : NULL;
}
bool MotorBenchAnalyzeCalibration(MotorBench* s) {
  if (!s || !s->initialized || s->output.enabled ||
      !s->config.calibration_only || s->output.phase != kMotorBenchDone ||
      !MotorAngleCalAnalyze(&s->angle_cal)) {
    return false;
  }
  s->output.angle = s->angle_cal.progress;
  const MotorAngleCalReport* r = &s->angle_cal.report;
  if (r->passed) {
    s->output.calibration.reference_count = r->reference_count;
    s->output.calibration.encoder_sign = r->encoder_sign;
    s->output.calibration.pole_pairs = s->config.min_pole_pairs;
    s->output.calibration.electrical_offset_rad = r->electrical_offset_rad;
    s->output.calibration.angle_calibrated = true;
  }
  return true;
}
