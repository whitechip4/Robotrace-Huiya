#include "foc_run.h"

#include <math.h>
#include <stddef.h>

#include "fast_code.h"
#include "foc_trig.h"

static const float kTau = 6.2831853071795864769f;

static bool Positive(float x) { return isfinite(x) && x > 0; }

HUIYA_FAST_CODE static void Quiet(FocRun* s) {
  FocRunOutput* out = &s->output;
  out->enabled = false;
  out->saturated = false;
  for (unsigned p = 0; p < 3; ++p) {
    out->compare[p] = 0;
  }
  out->iq_ref_a = out->id_ref_a = 0;
  out->speed_ref_rad_s = 0;
  s->iq_ref = s->speed_integral = 0;
}
HUIYA_FAST_CODE static bool Fail(FocRun* s, FocRunFault fault) {
  s->output.phase = kFocRunFault;
  s->output.fault = fault;
  Quiet(s);
  return false;
}

_Static_assert(kFocRunSpeedCapUs <= kFocRunAbsoluteUs &&
                   kFocRunTuneCapUs <= kFocRunAbsoluteUs &&
                   kFocRunFirstCapUs <= kFocRunAbsoluteUs &&
                   kFocRunSecondCapUs <= kFocRunAbsoluteUs,
               "every kind ends by the absolute 180 s");
_Static_assert(FOC_RUN_SPEED_TRIP_MAX_A <= FOC_RUN_ANY_TRIP_MAX_A &&
                   FOC_RUN_TUNE_TRIP_MAX_A <= FOC_RUN_ANY_TRIP_MAX_A,
               "no amplitude trip above 1.5 A");

uint32_t FocRunKindCapUs(FocRunKind kind) {
  switch (kind) {
    case kFocRunKindSpeed:
      return kFocRunSpeedCapUs;
    case kFocRunKindTune:
      return kFocRunTuneCapUs;
    case kFocRunKindFirst:
      return kFocRunFirstCapUs;
    case kFocRunKindSecond:
      return kFocRunSecondCapUs;
    case kFocRunKindNone:
    default:
      return 0;
  }
}

// Only the runs with the amplitude trip: the speed and the tune kinds.
static float TripCeiling(FocRunKind kind) {
  return kind == kFocRunKindSpeed ? FOC_RUN_SPEED_TRIP_MAX_A
                                  : FOC_RUN_TUNE_TRIP_MAX_A;
}

FocRunConfigError FocRunConfigCheck(const FocRunConfig* c) {
  if (c == NULL) {
    return kFocRunConfigNull;
  }
  if (c->run_us > (uint32_t)kFocRunAbsoluteUs) {
    return kFocRunConfigRunAbsolute;
  }
  const uint32_t cap = FocRunKindCapUs(c->kind);
  if (cap == 0U || c->external_iq != (c->kind != kFocRunKindSpeed)) {
    return kFocRunConfigKind;
  }
  if (c->run_us < (uint32_t)kFocRunMinimumUs || c->run_us > cap) {
    return kFocRunConfigRunKind;
  }
  // The first and second runs are the floor runs: no
  // amplitude trip, so their trip_current_a is not looked at.
  const bool production =
      c->kind == kFocRunKindFirst || c->kind == kFocRunKindSecond;
  if (!production && !(c->trip_current_a <= TripCeiling(c->kind))) {
    return isfinite(c->trip_current_a) ? kFocRunConfigTrip : kFocRunConfigValue;
  }
  if (production && !(c->iq_limit_a <= FOC_RUN_FLOOR_IQ_MAX_A)) {
    return isfinite(c->iq_limit_a) ? kFocRunConfigIq : kFocRunConfigValue;
  }
  if (c->kind == kFocRunKindTune &&
      !(c->current_limit_a <= FOC_RUN_TUNE_CURRENT_MAX_A &&
        c->iq_limit_a <= FOC_RUN_TUNE_IQ_MAX_A)) {
    return isfinite(c->current_limit_a) && isfinite(c->iq_limit_a)
               ? kFocRunConfigIq
               : kFocRunConfigValue;
  }
  if (!production && (!Positive(c->trip_current_a) ||
                      c->trip_current_a < c->current_limit_a)) {
    return kFocRunConfigValue;
  }
  if (!Positive(c->kp_v_per_a) || !isfinite(c->ki_v_per_as) ||
      c->ki_v_per_as < 0 || !Positive(c->current_limit_a) ||
      !Positive(c->min_bus_v) || !Positive(c->max_bus_v) ||
      c->max_bus_v <= c->min_bus_v || !isfinite(c->min_duty) ||
      !isfinite(c->max_duty) || c->min_duty < 0 || c->max_duty > 1 ||
      c->min_duty >= c->max_duty || c->counts_per_rev < 64 ||
      c->counts_per_rev > 65536 || 65536U % c->counts_per_rev != 0 ||
      c->offset_min >= c->offset_max || c->offset_max > 4095 ||
      c->offset_samples < 32 || c->offset_samples > 4096 ||
      c->offset_spread == 0 || c->offset_spread > 200 ||
      c->settle_counts == 0 || c->cycles_per_us == 0 ||
      c->cycles_per_us > 1000 || c->pwm_period_ticks == 0 ||
      c->pwm_period_ticks > 65535 ||
      (uint64_t)c->speed_ramp_us +
              (c->speed_decel_us ? c->speed_decel_us : c->speed_ramp_us) +
              c->speed_zero_hold_us >
          c->run_us ||
      !isfinite(c->target_rad_s) || c->target_rad_s == 0 ||
      !Positive(c->trip_rad_s) || fabsf(c->target_rad_s) >= c->trip_rad_s ||
      c->trip_rad_s > 450 || !Positive(c->speed_kp) || !isfinite(c->speed_ki) ||
      c->speed_ki < 0 || !Positive(c->iq_limit_a) ||
      c->iq_limit_a > c->current_limit_a || !isfinite(c->ff_resistance_ohm) ||
      c->ff_resistance_ohm < 0 || !isfinite(c->ff_bemf_v_s_per_rad) ||
      c->ff_bemf_v_s_per_rad < 0) {
    return kFocRunConfigValue;
  }
  for (unsigned p = 0; p < 3; ++p) {
    if (!isfinite(c->amps_per_code[p]) || c->amps_per_code[p] == 0) {
      return kFocRunConfigValue;
    }
  }
  return kFocRunConfigOk;
}

bool FocRunInit(FocRun* s, const FocRunConfig* c) {
  if (s == NULL || FocRunConfigCheck(c) != kFocRunConfigOk) {
    return false;
  }
  *s = (FocRun){.config = *c,
                .core = {.kp_v_per_a = c->kp_v_per_a,
                         .ki_v_per_as = c->ki_v_per_as,
                         .current_limit_a = c->current_limit_a,
                         .trip_current_a = c->trip_current_a,
                         .min_duty = c->min_duty,
                         .max_duty = c->max_duty},
                .ms_cycles = c->cycles_per_us * 1000U,
                .cycles_to_seconds = 1e-6f / (float)c->cycles_per_us,
                .tau_over_cpr = kTau / (float)c->counts_per_rev,
                .initialized = true};
  return true;
}

bool FocRunStart(FocRun* s, const MotorSampleConfig* angle, uint32_t generation,
                 uint16_t encoder_count) {
  if (s == NULL || !s->initialized || angle == NULL || generation == 0U ||
      !angle->angle_calibrated ||
      angle->counts_per_rev != s->config.counts_per_rev ||
      angle->pole_pairs == 0U || angle->pole_pairs > 64U ||
      // The advance per count must be representable as a signed turn.
      (uint64_t)angle->pole_pairs * (4294967296ULL / angle->counts_per_rev) >
          INT32_MAX ||
      (angle->encoder_sign != 1 && angle->encoder_sign != -1) ||
      !isfinite(angle->electrical_offset_rad) ||
      (s->output.phase != kFocRunIdle && s->output.phase != kFocRunDone)) {
    return false;
  }
  // Copied before the state is cleared: the caller may pass the previous
  // run's own calibration.
  MotorSampleConfig calibrated = *angle;
  const FocRunConfig config = s->config;
  if (!FocRunInit(s, &config)) {
    return false;
  }
  // The rotor may have been turned while inhibited: the electrical offset
  // moves with the displacement from the calibration reference count.
  const uint32_t displacement =
      (uint16_t)(encoder_count - calibrated.reference_count) %
      calibrated.counts_per_rev;
  float offset = fmodf(
      calibrated.electrical_offset_rad +
          (float)calibrated.encoder_sign * (float)calibrated.pole_pairs *
              (float)displacement * kTau / (float)calibrated.counts_per_rev,
      kTau);
  if (offset < 0) {
    offset += kTau;
  }
  double turn = (double)offset / (double)kTau;
  if (turn >= 1.0) {
    turn -= 1.0;
  }
  if (turn < 0.0) {
    turn = 0.0;
  }
  s->theta = (uint32_t)(turn * 4294967296.0);
  const uint32_t per_count =
      (uint32_t)(4294967296ULL / calibrated.counts_per_rev);
  s->theta_per_count = per_count * (uint32_t)calibrated.pole_pairs;
  if (calibrated.encoder_sign < 0) {
    s->theta_per_count = 0U - s->theta_per_count;
  }
  s->encoder_sign = (float)calibrated.encoder_sign;
  s->previous_count = encoder_count;
  calibrated.reference_count = encoder_count;
  calibrated.electrical_offset_rad = offset;
  calibrated.current_calibrated = false;
  s->output.calibration = calibrated;
  s->output.calibration_generation = generation;
  CurrentOffsetBegin(&s->offsets);
  s->output.phase = kFocRunOffsets;
  return true;
}

HUIYA_FAST_CODE void FocRunStop(FocRun* s) {
  if (s == NULL || !s->initialized) {
    return;
  }
  if (s->output.phase != kFocRunFault) {
    s->output.phase = kFocRunDone;
  }
  Quiet(s);
}

// Once per millisecond: the speed, its trip, the profile and the speed PI.
// False stopped the run with a fault.
HUIYA_FAST_CODE static bool Millisecond(FocRun* s) {
  FocRunOutput* out = &s->output;
  const FocRunConfig* c = &s->config;
  const float dt = (float)s->speed_cycles * s->cycles_to_seconds;
  const float speed =
      (float)s->speed_count * s->encoder_sign * s->tau_over_cpr / dt;
  // one millisecond above the trip is not
  // used, the last speed, reference and Iq command stand; FOC_RUN_SPEED_STOP
  // in a row (about 3 ms) stop as before.
  if (fabsf(speed) > c->trip_rad_s) {
    if (++s->speed_run >= FOC_RUN_SPEED_STOP) {
      return Fail(s, kFocRunSpeedFault);
    }
    ++out->stats.speeds_held;
    s->speed_count = 0;
    s->speed_cycles = 0;
    return true;
  }
  s->speed_run = 0;
  // A 10 ms low-pass suppresses the encoder quantization at low speed.
  out->speed_rad_s += dt / (0.01f + dt) * (speed - out->speed_rad_s);
  if (!c->external_iq) {
    const uint32_t elapsed_us = out->elapsed_us;
    const uint32_t decel_us =
        c->speed_decel_us ? c->speed_decel_us : c->speed_ramp_us;
    const uint32_t zero_at = c->run_us - c->speed_zero_hold_us;
    float factor =
        c->speed_ramp_us
            ? fminf(1.0f, (float)elapsed_us / (float)c->speed_ramp_us)
            : 1;
    if (elapsed_us >= zero_at) {
      factor = 0;
    } else if (decel_us) {
      factor = fminf(factor, (float)(zero_at - elapsed_us) / (float)decel_us);
    }
    out->speed_ref_rad_s = s->external_target_valid ? s->external_target_rad_s
                                                    : c->target_rad_s * factor;
    if (s->terminal_stop_requested && fabsf(out->speed_ref_rad_s) <= .5f &&
        fabsf(out->speed_rad_s) <= 1.42857143f) {
      s->terminal_latched = true;
    }
    if (s->terminal_latched && !out->terminal_latched) {
      // The current PI starts over and regulates id = iq = 0 from here.
      s->pi.integral_d_v = s->pi.integral_q_v = 0;
      out->terminal_latched = true;
    }
    const float error = out->speed_ref_rad_s - out->speed_rad_s;
    const float candidate = s->speed_integral + c->speed_ki * error * dt;
    const float requested = c->speed_kp * error + candidate;
    if (fabsf(requested) <= c->iq_limit_a || error * requested <= 0) {
      s->speed_integral =
          FocCoreClamp(candidate, -c->iq_limit_a, c->iq_limit_a);
    }
    s->iq_ref = FocCoreClamp(c->speed_kp * error + s->speed_integral,
                             -c->iq_limit_a, c->iq_limit_a);
    if (s->terminal_latched) {
      // A zero-torque command for the rest of this request, not a claim that
      // the bridge is Hi-Z.
      s->speed_integral = s->iq_ref = 0;
      out->speed_ref_rad_s = 0;
    }
  }
  s->speed_count = 0;
  s->speed_cycles = 0;
  return true;
}

HUIYA_FAST_CODE bool FocRunStep(FocRun* s, const FocRunInput* in) {
  if (s == NULL || in == NULL || !s->initialized) {
    return false;
  }
  FocRunOutput* out = &s->output;
  const FocRunConfig* c = &s->config;
  if (out->phase == kFocRunIdle || out->phase == kFocRunDone ||
      out->phase == kFocRunFault) {
    return out->phase != kFocRunFault;
  }
  // The step since the last accepted count, less the counts carried in place
  // of refused reads (0 outside 's carry).
  const uint16_t difference = (uint16_t)(in->encoder_count - s->previous_count -
                                         (uint16_t)s->carried_counts);
  int32_t delta =
      difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536;
  // A half turn is ambiguous, more than 256 counts is beyond any wheel speed.
  // Before the run (the offsets) it fails at once, as before. In the run
  // the read is refused and the last accepted
  // step stands in, so the angle keeps its advance. The reference stays at
  // the last accepted count, so a refused read never enters the angle and a
  // read that stays off is refused again. While counts are carried the reach
  // narrows by them, so a read stuck just past the limit is not
  // let in by the carried advance, and a read back on the wheel still is.
  // FOC_RUN_COUNT_JUMP_STOP in a row stop as before.
  const bool running = out->phase == kFocRunRun;
  const int32_t reach =
      256 - (s->carried_counts < 0 ? -s->carried_counts : s->carried_counts);
  if (difference == 32768U || (running && (delta > reach || delta < -reach))) {
    if (!running || ++s->count_jump_run >= FOC_RUN_COUNT_JUMP_STOP) {
      return Fail(s, kFocRunCalibrationFault);
    }
    ++out->stats.count_jumps_held;
    delta = s->last_delta;
    s->carried_counts += delta;
  } else {
    s->previous_count = in->encoder_count;
    s->carried_counts = 0;
    if (running) {
      s->count_jump_run = 0;
      s->last_delta = delta;
    }
  }
  if (!in->bus_ok) {
    return Fail(s, kFocRunInputFault);
  }
  // Unsigned products wrap like the angle itself: no overflow for any delta.
  // The tolerated motion during the offsets moves the angle as well, so the
  // run starts from the rotor's actual position.
  s->theta += (uint32_t)delta * s->theta_per_count;
  if (out->phase == kFocRunOffsets) {
    s->travel += delta;
    if (s->travel > (int32_t)c->settle_counts ||
        s->travel < -(int32_t)c->settle_counts) {
      return Fail(s, kFocRunCalibrationFault);
    }
    if (!CurrentOffsetAccumulate(&s->offsets, in->adc, c->offset_min,
                                 c->offset_max, c->offset_spread)) {
      return Fail(s, kFocRunCurrentFault);
    }
    out->enabled = true;
    if (s->offsets.count == c->offset_samples) {
      CurrentOffsetMean(&s->offsets, out->calibration.offset_code);
      for (unsigned p = 0; p < 3; ++p) {
        out->calibration.amps_per_code[p] = c->amps_per_code[p];
      }
      out->calibration.current_calibrated = true;
      out->phase = kFocRunRun;
      out->elapsed_us = 0;
      out->frames = 0;
      s->elapsed_remainder_cycles = 0;
      s->speed_count = 0;
      s->speed_cycles = 0;
    }
    return true;
  }
  // The run: one conversion, one check of each quantity (the count step is
  // checked above).
  // The amplitude trip (phase and dq magnitude) is off on a floor run, the
  // first and second kinds; the records come before any check,
  // so the sample that stops a run is in them.
  FocRunStats* stats = &out->stats;
  const bool floor_run =
      c->kind == kFocRunKindFirst || c->kind == kFocRunKindSecond;
  const bool amplitude_trip = !floor_run;
  // Two-phase mode: the phase above the window is computed from the
  // two measured ones; with two_phase false the mark is ignored.
  const unsigned computed =
      c->two_phase && in->computed_phase <= 3U ? in->computed_phase : 0U;
  float sum = 0;
  for (unsigned p = 0; p < 3; ++p) {
    if (p + 1U == computed) {
      continue;
    }
    const float current =
        ((float)in->adc[p] - out->calibration.offset_code[p]) *
        c->amps_per_code[p];
    out->phase_a[p] = current;
    sum += current;
  }
  if (computed != 0U) {
    out->phase_a[computed - 1U] = -sum;
    ++stats->computed_samples[computed - 1U];
    if (++stats->computed_run > stats->computed_run_max) {
      stats->computed_run_max = stats->computed_run;
    }
  } else {
    stats->computed_run = 0;
  }
  bool over_record = false;
  bool over_trip = false;
  for (unsigned p = 0; p < 3; ++p) {
    const float magnitude = fabsf(out->phase_a[p]);
    if (magnitude > stats->phase_abs_max_a) {
      stats->phase_abs_max_a = magnitude;
    }
    over_record = over_record || magnitude > FOC_RUN_RECORD_PHASE_A;
    over_trip = over_trip || magnitude > c->trip_current_a;
  }
  // A computed sample's sum is zero by construction: not a measurement.
  const float sum_magnitude = fabsf(sum);
  if (computed == 0U && sum_magnitude > stats->sum_abs_max_a) {
    stats->sum_abs_max_a = sum_magnitude;
  }
  if (over_record) {
    ++stats->over_record_samples;
  }
  if (amplitude_trip && over_trip) {
    return Fail(s, kFocRunCurrentFault);
  }
  // The three-phase sum: a broken measurement, checked on every kind; the
  // floor runs at their own 0.30 A, the others at 0.25 x trip as before.
  // one such conversion is not used, the
  // last compares stand for its period; FOC_RUN_SUM_STOP in a row stop as
  // before. It counts toward FOC_RUN_STALE_STOP with dropped windows too.
  // A computed sample (two-phase mode) is not checked and leaves sum_run as
  // it was: the run of bad sums continues at the next measured sample.
  const bool sum_held =
      computed == 0U && (floor_run ? sum_magnitude > FOC_RUN_PRODUCTION_SUM_A
                                   : sum_magnitude > c->trip_current_a * 0.25f);
  if (computed == 0U) {
    if (!sum_held) {
      s->sum_run = 0;
    } else if (++s->sum_run >= FOC_RUN_SUM_STOP || !FocRunCompareKept(s)) {
      return Fail(s, kFocRunCurrentFault);
    } else {
      ++stats->sums_held;
    }
  }
  if (in->external_target_valid &&
      (!isfinite(in->external_target_rad_s) ||
       fabsf(in->external_target_rad_s) > fabsf(c->target_rad_s))) {
    return Fail(s, kFocRunInputFault);
  }
  if (in->terminal_stop_requested && !in->external_target_valid) {
    return Fail(s, kFocRunInputFault);
  }
  if (in->external_iq_valid != c->external_iq ||
      (c->external_iq &&
       (in->external_target_valid || !isfinite(in->external_iq_a)))) {
    return Fail(s, kFocRunInputFault);
  }
  s->external_target_valid = in->external_target_valid;
  s->external_target_rad_s = in->external_target_rad_s;
  s->terminal_stop_requested = in->terminal_stop_requested;
  // The elapsed time in microseconds, the remainder carried: one integer
  // division per sample.
  const uint32_t carried = s->elapsed_remainder_cycles + in->gap_cycles;
  out->elapsed_us += carried / c->cycles_per_us;
  s->elapsed_remainder_cycles = carried % c->cycles_per_us;
  if (out->elapsed_us >= c->run_us) {
    FocRunStop(s);
    return true;
  }
  s->speed_count += delta;
  s->speed_cycles += in->gap_cycles;
  if (s->speed_cycles >= s->ms_cycles && !Millisecond(s)) {
    return false;
  }
  // While a millisecond speed is held the Iq command stands, the external one
  // as well; its check above and the adapter's freshness
  // watch go on. A conversion held for its sum does not take it either, so
  // the Iq standing in a speed hold is the one the last compares were
  // computed with.
  if (c->external_iq && s->speed_run == 0U && !sum_held) {
    s->iq_ref = FocCoreClamp(in->external_iq_a, -c->iq_limit_a, c->iq_limit_a);
    out->external_iq_clamped = fabsf(in->external_iq_a) > c->iq_limit_a;
    if (out->external_iq_clamped) {
      ++stats->clamp_samples;
      if (++stats->clamp_run > stats->clamp_run_max) {
        stats->clamp_run_max = stats->clamp_run;
      }
    } else {
      stats->clamp_run = 0;
    }
  }
  FocCoreInput core;
  FocTrigSinCosTurn(s->theta, &core.sine, &core.cosine);
  float id_a, iq_a;
  FocCoreMeasure(out->phase_a, core.sine, core.cosine, &id_a, &iq_a);
  const float iq_magnitude = fabsf(iq_a);
  if (iq_magnitude > stats->iq_abs_max_a) {
    stats->iq_abs_max_a = iq_magnitude;
  }
  // Inside the table's error band the run path does not recompute the exact
  // rotation: it stops, which errs on the safe side of the trip current.
  // A conversion held for its sum is checked as well.
  if (amplitude_trip &&
      FocCoreTripCheck(id_a, iq_a, c->trip_current_a) != kFocCoreInside) {
    return Fail(s, kFocRunFocFault);
  }
  if (sum_held) {
    // The time, the angle and the speed went on; the currents of this
    // conversion are not regulated on or put out.
    return true;
  }
  out->id_a = id_a;
  out->iq_a = iq_a;
  core.id_a = id_a;
  core.iq_a = iq_a;
  core.id_ref_a = 0;
  core.iq_ref_a = s->iq_ref;
  core.vq_ff_v = c->external_iq ? c->ff_resistance_ohm * s->iq_ref +
                                      c->ff_bemf_v_s_per_rad * out->speed_rad_s
                                : 0;
  core.bus_v = in->bus_v;
  core.inverse_bus = in->inverse_bus;
  core.dt_s = (float)in->gap_cycles * s->cycles_to_seconds;
  FocCoreOutput result;
  if (!FocCoreRegulate(&s->core, &s->pi, &core, &result)) {
    s->pi.integral_d_v = s->pi.integral_q_v = 0;
    return Fail(s, kFocRunFocFault);
  }
  out->vd_v = result.vd_v;
  out->vq_v = result.vq_v;
  out->id_ref_a = result.id_ref_a;
  out->iq_ref_a = result.iq_ref_a;
  out->saturated = result.saturated;
  if (result.saturated) {
    ++stats->saturated_samples;
  }
  const float ticks = (float)c->pwm_period_ticks;
  for (unsigned p = 0; p < 3; ++p) {
    out->compare[p] = (uint32_t)(ticks * result.duty[p]);
  }
  out->enabled = true;
  ++out->frames;
  s->stale_run = 0;
  return true;
}
