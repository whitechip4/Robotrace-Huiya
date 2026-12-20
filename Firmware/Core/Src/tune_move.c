#include "tune_move.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "crc32.h"
#include "line_config.h"
#include "run_stop.h"

static const uint32_t kMaxPeriodUs = 2000;  // VelocityConfig.max_step_us.
static const float kKtNmPerA = .00746378438f;
static const float kTwoPi = 6.283185307179586f;
static const float kCountsPerRev = 4096.0f;
static const float kBrakeMarginM = .02f;
static const float kReverseLimitM = .02f;
static const float kDifferenceLimitM = .10f;  // Forward.
static const float kDifferenceBandM = .05f;   // Against the expected rotation.
static const float kYawCenterLimitM = .05f;
// T:Line's follow cap is line.max_yaw up to 0.8 m/s
// (the F0b floor speed it was tuned at) and grows in proportion above it, so a
// 1 m/s run turns the curves the 0.8 m/s run did, up to the steering's final
// yaw.max_yaw (20 rad/s, reached at 1.6 m/s from 10 rad/s). The course runs
// keep the fixed cap (kLineSteerConfig) until the second-run plan is matched.
static const float kTuneLineYawSpeedMS = .8f;
static const float kYawExtraRad = .5f;
static const float kSettleS = .5f;
static const float kStartGraceS = .1f;  // DRV setup and offsets before Run.
static const uint32_t kSettleUs = 500000;
static const uint32_t kPostUs = 500000;
static const float kSpeedFilterS = .01f;  // Same LPF as MotorBench's speed.
static const float kStopSettleM_S = .08f;
// Run kind 4, "T:Line".
static const uint64_t kLineClockBaseUs = 1000000;
static const uint32_t kLineCaptureUs = 100000;  // Pre-launch capture window.
static const float kLineCaptureS = .1f;
static const uint8_t kLineCaptureFrames = 2;  // Consecutive, following.
static const int32_t kLineMaxAgeUs = 2000;
static const uint32_t kLineStaleUs = 20000;
static const float kLineLogMarginS = .5f;      // Post-stop record of 0.5 s.
static const float kLineOverrunM = .30f;       // Late braking and re-capture.
static const float kLineWheelReverseM = .10f;  // Inner wheel in re-capture.
static const float kMaxWheelM_S = 3.0f;        // MotorBoardRequestTune limit.
// the line run stays at the 0.8 A of the floor tuning, although the
// registry allows 1.2 A for short T:Fwd/T:Yaw runs.
static const float kLineIqLimitA = .8f;
// the controlled stop after a non-fault end, with the
// still test, delay and margin of run_stop.
static const float kStillWheelM_S = .005f;
static const float kStillYawRad_S = .02f;
static const uint32_t kBrakeDelayUs = kRunStopBrakeDelayUs;
static const uint32_t kBrakeMarginUs = kRunStopMarginUs;
static const uint32_t kStillHoldUs = kRunStopFaultHoldUs;
// The still deadline ends this far before the hardware-side total stop, so
// the run's own Off and its record come first.
static const uint32_t kDeadlineGuardUs = 200000;
static const uint32_t kDeadlineCapMs = 9000;  // MotorBoard's tuning limit.

static bool Positive(float value) { return isfinite(value) && value > 0; }

bool TuneMoveVelocityConfig(const TuneParams* p, VelocityConfig* c) {
  if (p == NULL || c == NULL) {
    return false;
  }
  *c = (VelocityConfig){.track_m = p->track,
                        .left_radius_m = p->wheel_radius,
                        .right_radius_m = p->wheel_radius,
                        .left_kt_nm_a = kKtNmPerA,
                        .right_kt_nm_a = kKtNmPerA,
                        .speed_kp = p->speed_kp,
                        .speed_ki = p->speed_ki,
                        .yaw_kp = p->yaw_kp,
                        .yaw_ki = p->yaw_ki,
                        .antiwindup_per_s = 30,
                        .current_limit_a = p->iq_limit_a,
                        .period_us = 1000,
                        .max_step_us = 2000,
                        .max_sample_age_us = 2000,
                        .allocation = kVelocityPreserveYaw,
                        .mass_kg = p->ff_mass,
                        .drag_n_s_m = p->ff_drag,
                        .feedforward_gain = p->ff_gain,
                        .friction_n = p->ff_friction,
                        .yaw_inertia_kg_m2 = p->ff_yaw_inertia,
                        .stop_settle_m_s = kStopSettleM_S,
                        .stop_hold_m_s = .003f,
                        .stop_hold_rad_s = .03f};
  Velocity probe;
  return VelocityInit(&probe, c);
}

static bool ParamsOk(const TuneParams* p) {
  VelocityConfig config;
  return Positive(p->accel) && Positive(p->decel) && Positive(p->distance) &&
         Positive(p->distance_limit) && Positive(p->speed) &&
         Positive(p->time_limit) && Positive(p->track) &&
         Positive(p->yaw_accel) && Positive(p->yaw_rate) &&
         Positive(p->yaw_time) && Positive(p->iq_limit_a) &&
         p->time_limit <= 8.0f && TuneMoveVelocityConfig(p, &config);
}

// Trapezoid to tune.speed, or a triangle when the ramps alone are longer than
// the distance (never a rejection). Returns the cruise length.
static float Trapezoid(const TuneParams* p, float distance, float* peak,
                       float* duration) {
  const float both = 1 / (2 * p->accel) + 1 / (2 * p->decel);
  float v = p->speed;
  float cruise_m = distance - v * v * both;
  if (cruise_m < 0) {
    v = sqrtf(distance / both);
    cruise_m = 0;
  }
  *peak = v;
  *duration = v / p->accel + v / p->decel + cruise_m / v;
  return cruise_m;
}

// The longest brake from the plan's peaks: the larger of the wheel speed and
// the yaw rate ramps, plus run_stop's delay and margin.
static float BrakeTimeS(const TuneParams* p, float wheel_m_s, float yaw_rad_s) {
  return fmaxf(fmaxf(wheel_m_s, 0) / p->decel, fabsf(yaw_rad_s) / p->yaw_accel);
}

// T:Line brakes from the follow cap at tune.speed, which grows above
// follow.max_yaw_speed_m_s, not from line.max_yaw.
static uint32_t DeadlineMs(const TuneParams* p, const TunePlan* plan) {
  const float line_yaw =
      plan->kind == kTuneRunLine
          ? LineFollowYawLimit(&plan->line.follow, fmaxf(p->speed, 0))
          : 0;
  // Never below the old line.max_yaw estimate. A non-finite cap is not
  // reached with a validated config; it saturates the deadline at 9000 ms
  // rather than braking from tune.yaw_rate, so the deadline errs long.
  // 
  const float yaw =
      isfinite(line_yaw) ? fmaxf(p->yaw_rate, fabsf(line_yaw)) : INFINITY;
  const float brake_ms =
      ceilf(BrakeTimeS(p, plan->peak_wheel_m_s, yaw) * 1000.0f) +
      (float)((kBrakeDelayUs + kBrakeMarginUs) / 1000U);
  const float ms = p->time_limit * 1000.0f + 1000.0f + brake_ms;
  return ms >= (float)kDeadlineCapMs ? kDeadlineCapMs : (uint32_t)(ms + .5f);
}

TuneReject TuneMovePlan(const TuneParams* p, TuneRunKind kind, float scale,
                        TunePlan* plan) {
  if (p == NULL || plan == NULL || !Positive(scale) || kind < kTuneRunForward ||
      kind > kTuneRunForwardYaw) {
    return kTuneRejectParams;
  }
  if (!ParamsOk(p)) {
    return kTuneRejectParams;
  }
  memset(plan, 0, sizeof(*plan));
  plan->params = *p;
  plan->kind = kind;
  const float yaw_ramp = p->yaw_rate / p->yaw_accel;
  const float yaw_duration = p->yaw_time + 2 * yaw_ramp;
  const float yaw_wheel = p->yaw_rate * p->track * .5f;
  float duration;
  if (kind == kTuneRunYawStep) {
    plan->distance_m = 0;
    plan->peak_m_s = 0;
    duration = yaw_duration;
    plan->peak_wheel_m_s = yaw_wheel;
  } else {
    const float distance = p->distance * scale;
    if (!Positive(distance) || distance > p->distance_limit) {
      return kTuneRejectDistance;
    }
    float peak;
    const float cruise_m = Trapezoid(p, distance, &peak, &duration);
    plan->distance_m = distance;
    plan->peak_m_s = peak;
    plan->peak_wheel_m_s = peak;
    if (kind == kTuneRunForwardYaw) {
      // The yaw rectangle rides on the cruise; without one it could not start.
      if (cruise_m / peak < 2 * yaw_ramp) {
        return kTuneRejectDistance;
      }
      plan->peak_wheel_m_s += yaw_wheel;
    }
  }
  plan->duration_s = duration;
  if (duration + kSettleS + kStartGraceS > p->time_limit) {
    return kTuneRejectTime;
  }
  plan->deadline_ms = DeadlineMs(p, plan);
  return kTuneRejectNone;
}

TuneReject TuneMovePlanLine(const TuneParams* p,
                            const TuneLineCalibration* calibration,
                            TunePlan* plan) {
  if (p == NULL || calibration == NULL || plan == NULL || !ParamsOk(p) ||
      !Positive(p->line_distance)) {
    return kTuneRejectParams;
  }
  if (p->iq_limit_a > kLineIqLimitA) {
    return kTuneRejectLineIq;
  }
  // Written in place: the plan is large and the caller's stack is not.
  memset(plan, 0, sizeof(*plan));
  LineSteerConfig* line = &plan->line;
  *line = kLineSteerConfig;
  line->follow.min_lookahead_m = p->line_lookahead_min;
  line->follow.max_curvature_per_m = p->line_max_curvature;
  line->follow.max_yaw_rad_s = p->line_max_yaw;
  line->follow.max_yaw_speed_m_s = kTuneLineYawSpeedMS;
  line->follow.max_grown_yaw_rad_s = line->yaw.max_yaw_rad_s;
  line->response.lead_time_s = p->line_lead_time;
  line->response.filter_time_s = p->line_filter_time;
  line->response.max_lead_per_m = p->line_lead_limit;
  LineFollower probe;
  if (!LineFollowInit(&probe, &line->follow, &line->response)) {
    return kTuneRejectParams;
  }
  if (!calibration->calibrated) {
    return kTuneRejectLineCal;
  }
  for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    const float black = calibration->black_delta[i];
    const float white = calibration->white_delta[i];
    if (!isfinite(black) || !isfinite(white) || !(white - black > 0)) {
      return kTuneRejectLineCal;
    }
    line->track.process.channel[i].black_delta = black;
    line->track.process.channel[i].white_delta = white;
  }
  line->track.process.black_line = calibration->black_line;
  plan->params = *p;
  plan->kind = kTuneRunLine;
  float peak, duration;
  (void)Trapezoid(p, p->line_distance, &peak, &duration);
  plan->distance_m = p->line_distance;
  plan->peak_m_s = peak;
  plan->duration_s = duration;
  // Steering adds to the outer wheel up to the follow curvature limit.
  plan->peak_wheel_m_s = fminf(
      kMaxWheelM_S, p->speed * (1 + p->track * .5f * p->line_max_curvature));
  if (duration + kSettleS + kStartGraceS + kLineCaptureS >
      p->time_limit - kLineLogMarginS) {
    return kTuneRejectTime;
  }
  plan->deadline_ms = DeadlineMs(p, plan);
  return kTuneRejectNone;
}

bool TuneMoveStart(TuneMove* m, const TunePlan* plan) {
  if (m == NULL || plan == NULL) {
    return false;
  }
  VelocityConfig config;
  if (!TuneMoveVelocityConfig(&plan->params, &config)) {
    return false;
  }
  // Field by field: a whole-struct literal could take a stack temporary of the
  // size of TuneMove in the 4 KiB control task.
  memset(m, 0, sizeof(*m));
  m->plan = *plan;
  m->state = kTuneStateRun;
  m->phase = plan->kind == kTuneRunYawStep ? kTunePhaseCruise
             : plan->kind == kTuneRunLine  ? kTunePhaseIdle
                                           : kTunePhaseAccel;
  if (plan->kind == kTuneRunLine) {
    if (!LineSteerInit(&m->steer, &plan->line)) {
      return false;
    }
    m->line_accepted_us = kLineClockBaseUs;  // The 20 ms watch starts now.
  }
  return VelocityInit(&m->velocity, &config);
}

uint64_t TuneMoveLineClockUs(const TuneMove* m) {
  return m != NULL ? kLineClockBaseUs + m->elapsed_us : 0;
}

// Average travel and the left-right difference come from raw counters only.
static void Odometry(TuneMove* m, const TuneMoveInput* in, float delta_m[2]) {
  const float meters = kTwoPi * m->plan.params.wheel_radius / kCountsPerRev;
  for (unsigned i = 0; i < 2; ++i) {
    int32_t delta = 0;
    if (m->have_counts) {
      const uint16_t d =
          (uint16_t)(in->encoder_count[i] - m->previous_count[i]);
      delta = d < 32768U ? (int32_t)d : (int32_t)d - 65536;
    }
    m->previous_count[i] = in->encoder_count[i];
    delta_m[i] = (float)delta * (float)in->body_sign[i] * meters;
    m->distance_m[i] += delta_m[i];
    if (m->distance_m[i] > m->peak_m[i]) {
      m->peak_m[i] = m->distance_m[i];
    }
  }
  m->have_counts = true;
}

static void Finish(TuneMove* m, TuneMoveOutput* out, TuneEndReason reason,
                   bool abnormal) {
  m->reason = reason;
  m->abnormal = abnormal;
  m->state = abnormal ? kTuneStatePost : kTuneStateDone;
  out->inhibit = true;
  out->done = !abnormal;
  out->abnormal = abnormal;
  out->reason = reason;
  out->drive = false;
}

// The wheels and the control period can still carry a brake; without them
// the only safe stop is Off.
static bool WheelsUsable(const TuneMoveInput* in, uint32_t period_us) {
  return period_us <= kMaxPeriodUs && in->wheels_fresh &&
         isfinite(in->left_rad_s) && isfinite(in->right_rad_s);
}

static bool GyroUsable(const TuneMoveInput* in) {
  return in->gyro_fresh && isfinite(in->gyro_rad_s);
}

// a non-fault end brakes on wheel-speed control to 0 instead
// of coasting. The speed reference starts from the larger of the reference
// and the measured average and falls at tune.decel; the yaw reference falls
// to 0 at tune.yaw_accel, so a lost line or yaw input still gets an equal
// left/right brake. Not still by the deadline (run_stop's ramp time, delay
// and margin, and never past the hardware total stop) -> Off.
static void StartBrake(TuneMove* m, const TuneMoveInput* in,
                       TuneEndReason reason) {
  const TuneParams* p = &m->plan.params;
  const float left = in->left_rad_s * m->plan.params.wheel_radius;
  const float right = in->right_rad_s * m->plan.params.wheel_radius;
  const float measured = .5f * (left + right);
  if (isfinite(measured) && measured > m->speed_ref) {
    m->speed_ref = measured;
  }
  if (!(m->speed_ref > 0)) {
    m->speed_ref = 0;
  }
  const float wheel =
      isfinite(left) && isfinite(right) ? fmaxf(fabsf(left), fabsf(right)) : 0;
  const float t = BrakeTimeS(p, fmaxf(m->speed_ref, wheel), m->yaw_ref);
  const uint64_t deadline = m->elapsed_us + (uint64_t)ceilf(t * 1e6f) +
                            kBrakeDelayUs + kBrakeMarginUs;
  const uint64_t cap = (uint64_t)m->plan.deadline_ms * 1000U;
  const uint64_t latest = cap > kDeadlineGuardUs ? cap - kDeadlineGuardUs : 0;
  m->braking = true;
  m->brake_reason = reason;
  m->still_deadline_us = deadline < latest ? deadline : latest;
  const uint64_t off =
      deadline + kStillHoldUs + kRunStopOffDelayUs + kBrakeMarginUs;
  m->off_deadline_us = off < latest ? off : latest;
  m->brake_held = false;
  m->still_us = 0;
  m->settled_us = 0;
  m->phase = kTunePhaseDecel;
}

// Yaw rectangle with yaw_accel edges. Starting, it runs for the plan's hold
// time and ramps down; a Fwd+Yaw run also ramps down when braking begins.
static void YawRectangle(TuneMove* m, bool active, float dt) {
  const TuneParams* p = &m->plan.params;
  float target = 0;
  if (active && !m->yaw_finished) {
    m->yaw_started = true;
    const float ramp = p->yaw_rate / p->yaw_accel;
    m->yaw_elapsed_s += dt;
    if (m->yaw_elapsed_s < ramp + p->yaw_time) {
      target = p->yaw_rate;
    } else {
      m->yaw_finished = true;
    }
  } else if (!active && m->yaw_started) {
    m->yaw_finished = true;
  }
  const float step = p->yaw_accel * dt;
  const float previous = m->yaw_ref;
  m->yaw_ref = fminf(previous + step, fmaxf(previous - step, target));
  m->yaw_accel_ref = (m->yaw_ref - previous) / dt;
  m->yaw_expected_rad += m->yaw_ref * dt;
}

// The forward trapezoid's braking rule: the larger of reference and measured
// speed decides, so a wheel running ahead brakes no later (as ground_move).
static void BrakeCheck(TuneMove* m, const TuneMoveInput* in, float travel_m) {
  if (m->phase == kTunePhaseAccel || m->phase == kTunePhaseCruise) {
    const float speed =
        fmaxf(m->speed_ref, fmaxf(in->left_rad_s, in->right_rad_s) *
                                m->plan.params.wheel_radius);
    const float remaining = m->plan.distance_m - travel_m;
    if (remaining <=
        speed * speed / (2 * m->plan.params.decel) + kBrakeMarginM) {
      m->phase = kTunePhaseDecel;
    }
  }
}

static void Decelerate(TuneMove* m, float previous, float dt) {
  m->speed_ref = fmaxf(0, previous - m->plan.params.decel * dt);
  if (m->speed_ref == 0) {
    m->phase = kTunePhaseSettle;
  }
}

static void Reference(TuneMove* m, const TuneMoveInput* in, float travel_m,
                      float dt) {
  const TuneParams* p = &m->plan.params;
  const float previous = m->speed_ref;
  if (m->plan.kind == kTuneRunYawStep) {
    YawRectangle(m, true, dt);
    if (m->yaw_finished && m->yaw_ref == 0) {
      m->phase = kTunePhaseSettle;
    }
    return;
  }
  BrakeCheck(m, in, travel_m);
  if (m->phase == kTunePhaseAccel || m->phase == kTunePhaseCruise) {
    m->speed_ref = fminf(m->plan.peak_m_s, previous + p->accel * dt);
    if (m->speed_ref >= m->plan.peak_m_s) {
      m->phase = kTunePhaseCruise;
    }
  } else if (m->phase == kTunePhaseDecel) {
    Decelerate(m, previous, dt);
  }
  m->accel_ref = (m->speed_ref - previous) / dt;
  if (m->plan.kind == kTuneRunForwardYaw) {
    YawRectangle(m, m->phase == kTunePhaseCruise, dt);
  }
}

// Run kind 4: the same trapezoid toward the peak, capped while re-capturing
// (LineSteerSpeedLimit) and reached through the same ramps. Braking to the
// distance never re-accelerates. Before launch the reference stays 0.
static void LineReference(TuneMove* m, const TuneMoveInput* in, float travel_m,
                          float dt) {
  const TuneParams* p = &m->plan.params;
  const float previous = m->speed_ref;
  BrakeCheck(m, in, travel_m);
  if (m->phase == kTunePhaseAccel || m->phase == kTunePhaseCruise) {
    const float target = LineSteerSpeedLimit(&m->steer, m->plan.peak_m_s);
    if (previous > target) {
      m->speed_ref = fmaxf(target, previous - p->decel * dt);
      m->phase = kTunePhaseCruise;
    } else {
      m->speed_ref = fminf(target, previous + p->accel * dt);
      m->phase = m->speed_ref >= target ? kTunePhaseCruise : kTunePhaseAccel;
    }
  } else if (m->phase == kTunePhaseDecel) {
    Decelerate(m, previous, dt);
  }
  m->accel_ref = (m->speed_ref - previous) / dt;
}

// Distance, reverse and left-right monitors per run kind.
static bool GeometryOk(const TuneMove* m) {
  const TuneParams* p = &m->plan.params;
  const float average = .5f * (m->distance_m[0] + m->distance_m[1]);
  const float difference = m->distance_m[1] - m->distance_m[0];
  if (m->plan.kind == kTuneRunYawStep) {
    return fabsf(average) <= kYawCenterLimitM &&
           fabsf(difference - p->track * m->yaw_expected_rad) <=
               kDifferenceBandM &&
           fabsf(difference) / p->track <=
               p->yaw_rate * (p->yaw_time + p->yaw_rate / p->yaw_accel) +
                   kYawExtraRad;
  }
  if (m->plan.kind == kTuneRunLine) {
    // The left-right difference against the turn the gyro measured, not the
    // command: steering is free, slip and a bad encoder are not. The body
    // keeps the 0.02 m reverse limit; a re-capturing inner wheel may back up.
    return average <= m->plan.distance_m + kLineOverrunM &&
           fabsf(difference - p->track * m->gyro_heading_rad) <
               kDifferenceBandM &&
           m->peak_average_m - average <= kReverseLimitM &&
           m->peak_m[0] - m->distance_m[0] <= kLineWheelReverseM &&
           m->peak_m[1] - m->distance_m[1] <= kLineWheelReverseM;
  }
  if (average > p->distance_limit ||
      m->peak_m[0] - m->distance_m[0] > kReverseLimitM ||
      m->peak_m[1] - m->distance_m[1] > kReverseLimitM) {
    return false;
  }
  return m->plan.kind == kTuneRunForward
             ? fabsf(difference) <= kDifferenceLimitM
             : fabsf(difference - p->track * m->yaw_expected_rad) <=
                   kDifferenceBandM;
}

static void Record(const TuneMove* m, const TuneMoveInput* in, float left_m_s,
                   float right_m_s, const VelocityOutput* v,
                   TuneMoveOutput* out) {
  // Real time, so a late period shows in the log as a jump of t_ms.
  const uint64_t t = (m->elapsed_us + m->post_us + 500U) / 1000U;
  uint16_t flags = (uint16_t)((unsigned)out->phase << kTuneFlagPhaseShift);
  if (v != NULL) {
    flags |= v->saturated || in->actuator_limited ? kTuneFlagSaturated : 0U;
    flags |= v->slip_limited ? kTuneFlagSlipLimited : 0U;
    flags |= v->holding ? kTuneFlagHolding : 0U;
  }
  if (m->abnormal || (v != NULL && v->fault != kVelocityNoFault)) {
    flags |= kTuneFlagFault;
  }
  // Braking records, up to and including the period that ended the brake;
  // the coasting record after a cut brake does not carry it.
  if (m->braking && (m->state != kTuneStatePost || out->inhibit)) {
    flags |= kTuneFlagBraking;
  }
  int16_t ff = TuneLogScale(v != NULL ? v->feedforward_force_n : 0, 100);
  int16_t fb = TuneLogScale(v != NULL ? v->feedback_force_n : 0, 100);
  if (m->plan.kind == kTuneRunLine) {
    // The fields of a line run: the measured line (none once stopped) and the
    // curvature the steering last used.
    const LineObservation* seen = &m->steer.tracked.observation;
    const bool live = m->state == kTuneStateRun;
    ff = live && seen->valid ? TuneLogScale(seen->y_m, 10000) : INT16_MIN;
    fb = live ? TuneLogScale(m->line_curvature_per_m, 100) : 0;
    flags |= (uint16_t)(((unsigned)m->steer.tracked.status & 0xFU)
                        << kTuneFlagTrackShift);
    flags |= out->line_accepted ? kTuneFlagLineFrame : 0U;
  }
  out->record = (TuneLogRecord){
      .t_ms = t > UINT16_MAX ? UINT16_MAX : (uint16_t)t,
      .speed_ref_mm_s = TuneLogScale(m->speed_ref, 1000),
      .speed_meas_mm_s = TuneLogScale(.5f * (left_m_s + right_m_s), 1000),
      .left_speed_mm_s = TuneLogScale(left_m_s, 1000),
      .right_speed_mm_s = TuneLogScale(right_m_s, 1000),
      .yaw_ref_mrad_s = TuneLogScale(m->yaw_ref, 1000),
      .yaw_meas_mrad_s = TuneLogScale(in->gyro_rad_s, 1000),
      .left_iq_ma = TuneLogScale(v != NULL ? v->left_iq_a : 0, 1000),
      .right_iq_ma = TuneLogScale(v != NULL ? v->right_iq_a : 0, 1000),
      .ff_force_cn = ff,
      .fb_force_cn = fb,
      // Only a driving step has a current sample: once the bridges are off the
      // ADC stops, and the last value must not read as current still flowing.
      .left_iq_meas_ma = v != NULL ? TuneLogScale(in->left_iq_meas_a, 1000) : 0,
      .right_iq_meas_ma =
          v != NULL ? TuneLogScale(in->right_iq_meas_a, 1000) : 0,
      .bus_mv = TuneLogScale(in->bus_v, 1000),
      .flags = flags};
}

// After an abnormal stop the bridges are off: speed comes from the counters.
static void PostStep(TuneMove* m, const TuneMoveInput* in,
                     TuneMoveOutput* out) {
  float delta[2];
  Odometry(m, in, delta);
  const uint32_t period_us = in->period_us ? in->period_us : 1U;
  const float dt = (float)period_us * 1e-6f;
  const float alpha = dt / (kSpeedFilterS + dt);
  for (unsigned i = 0; i < 2; ++i) {
    m->post_speed_m_s[i] += alpha * (delta[i] / dt - m->post_speed_m_s[i]);
  }
  ++m->post_steps;
  m->post_us += period_us;
  m->speed_ref = m->accel_ref = m->yaw_ref = m->yaw_accel_ref = 0;
  out->phase = kTunePhaseSettle;
  out->reason = m->reason;
  out->abnormal = true;
  Record(m, in, m->post_speed_m_s[0], m->post_speed_m_s[1], NULL, out);
  if (m->post_us >= kPostUs) {
    m->state = kTuneStateDone;
    out->done = true;
  }
}

// acceptance: a newer pair number, age 0 to 2 ms, every channel, and a
// completion time after the last accepted one. Pair numbers and times pass to
// LineTrack unchanged; a refused pair is never used, only marked as seen.
static bool LineAccept(TuneMove* m, const TuneLineInput* in, uint64_t now,
                       LineFrame* frame) {
  if (!in->present ||
      (m->line_seen && (uint32_t)(in->generation - m->line_generation - 1U) >=
                           UINT32_MAX / 2)) {
    return false;  // Nothing new: the same pair again, or an older one.
  }
  m->line_seen = true;
  m->line_generation = in->generation;
  const uint64_t captured = now - (uint64_t)(int64_t)in->age_us;
  if (in->age_us < 0 || in->age_us > kLineMaxAgeUs || !in->complete ||
      (m->line_have_pair && captured <= m->line_captured_us)) {
    ++m->line_refused;
    return false;
  }
  *frame = (LineFrame){.off_mask = UINT16_MAX,
                       .on_mask = UINT16_MAX,
                       .off_id = in->generation,
                       .on_id = in->generation,
                       .captured_us = captured,
                       .off_before_on = true,
                       .all_channels_complete = true};
  memcpy(frame->off, in->off, sizeof(frame->off));
  memcpy(frame->on, in->on, sizeof(frame->on));
  m->line_have_pair = true;
  m->line_captured_us = captured;
  m->line_accepted_us = now;
  ++m->line_pairs;
  return true;
}

// Line supervision before the references: the loss deadline
// first, every period, then a new pair, then the 20 ms watch. False once it
// has started the brake (a line end brakes, it does not coast).
static bool LineSupervise(TuneMove* m, const TuneMoveInput* in,
                          TuneMoveOutput* out) {
  const uint64_t now = TuneMoveLineClockUs(m);
  if (LineSteerLossExpired(&m->steer, now)) {
    StartBrake(m, in, kTuneEndLineLost);
    return false;
  }
  LineFrame frame;
  if (LineAccept(m, &in->line, now, &frame)) {
    out->line_accepted = true;
    (void)LineSteerTrack(&m->steer, &frame, now, m->travelled_m, kTrackCrossNone);
    m->travelled_m = 0;
    const LineTrackOutput* t = &m->steer.tracked;
    // A genuine ordering/input error here is defensive: LineAccept filters
    // normal handover errors. Saturation can hold steering until it expires.
    if (t->status == kTrackBadFrame && !t->held_uncertain) {
      StartBrake(m, in, kTuneEndLineStale);  // Inconsistent pair.
      return false;
    }
    if (m->phase == kTunePhaseIdle) {
      // Before launch, a frame without the line is not yet a loss.
      m->line_following =
          t->status == kTrackFollowing ? (uint8_t)(m->line_following + 1U) : 0U;
      if (m->line_following >= kLineCaptureFrames) {
        m->phase = kTunePhaseAccel;
      }
    } else if (t->stop_required) {
      StartBrake(m, in, kTuneEndLineLost);
      return false;
    }
  } else if (now - m->line_accepted_us >= kLineStaleUs) {
    StartBrake(m, in, kTuneEndLineStale);
    return false;
  }
  if (m->phase == kTunePhaseIdle && m->elapsed_us >= kLineCaptureUs) {
    StartBrake(m, in, kTuneEndLineNotFound);
    return false;
  }
  return true;
}

// The yaw reference of a line run: steered on each accepted pair once
// launched, held between pairs, zero before launch and while settling.
static bool LineSteerStep(TuneMove* m, bool accepted, float dt) {
  if (m->phase == kTunePhaseIdle) {
    m->yaw_ref = 0;
    m->line_curvature_per_m = 0;
    return true;
  }
  const bool settling = m->phase == kTunePhaseSettle;
  if (!accepted && !settling) {
    return true;  // Hold the previous steering output.
  }
  const uint64_t age_us =
      TuneMoveLineClockUs(m) - m->steer.tracked.observation.captured_us;
  const LineSteerCommandInput request = {
      .speed_m_s = m->speed_ref,
      .drive_permitted = true,
      .settling = settling,
      .line_fresh = age_us <= m->steer.config.track.process.max_age_us};
  LineSteerCommandOutput steered;
  if (!LineSteerCommand(&m->steer, &request, dt, &steered)) {
    return false;
  }
  m->yaw_ref = steered.yaw_rad_s;
  m->line_curvature_per_m = settling ? 0 : steered.steering.curvature_per_m;
  return true;
}

// One braking period. The bridges go Off at once on a second
// press, at the still deadline, on a lost permit or with unusable wheels; a
// reverse or a controller fault while braking is the same Off as in the run.
// Still for 200 ms ends the run with the reason that started the brake.
static void BrakeStep(TuneMove* m, const TuneMoveInput* in, float left_m_s,
                      float right_m_s, uint32_t period_us,
                      TuneMoveOutput* out) {
  const float dt = (float)period_us * 1e-6f;
  const bool line = m->plan.kind == kTuneRunLine;
  TuneEndReason cut = kTuneEndDistance;
  bool off = true;
  if (!in->permit) {
    cut = kTuneEndPermitLost;
  } else if (!WheelsUsable(in, period_us)) {
    cut = kTuneEndInputStale;
  } else if (in->stop_presses >= 2U) {
    cut = kTuneEndButton;
  } else if ((!m->brake_held && m->elapsed_us >= m->still_deadline_us) ||
             m->elapsed_us >= m->off_deadline_us) {
    cut = m->brake_reason;
  } else {
    off = false;
  }
  if (off) {
    Finish(m, out, cut, true);
    Record(m, in, left_m_s, right_m_s, NULL, out);
    return;
  }
  // Once the gyro fails, the encoders give the yaw to the end of the brake:
  // an equal left/right brake, no longer a turn held on the gyro.
  if (!GyroUsable(in)) {
    m->brake_encoder_yaw = true;
  }
  const float yaw = m->brake_encoder_yaw
                        ? (right_m_s - left_m_s) / m->plan.params.track
                        : in->gyro_rad_s;
  if (line) {
    m->gyro_heading_rad += yaw * dt;
  }
  const float previous = m->speed_ref;
  if (m->phase != kTunePhaseSettle) {
    m->phase = kTunePhaseDecel;
    Decelerate(m, previous, dt);
  }
  m->accel_ref = (m->speed_ref - previous) / dt;
  if (line) {
    // 一次の制動と同じく、失った線の操舵は直ちに捨てる。
    m->yaw_ref = m->yaw_accel_ref = 0;
  } else {
    YawRectangle(m, false, dt);
  }
  out->phase = m->phase;
  if (!GeometryOk(m)) {
    Finish(m, out, kTuneEndReverse, true);
    Record(m, in, left_m_s, right_m_s, NULL, out);
    return;
  }
  const uint64_t now_us = m->elapsed_us;
  const VelocityInput input = {
      .speed_ref_m_s = m->speed_ref,
      .acceleration_ref_m_s2 = m->accel_ref,
      .yaw_ref_rad_s = m->yaw_ref,
      .yaw_acceleration_ref_rad_s2 = line ? 0 : m->yaw_accel_ref,
      .left_rad_s = in->left_rad_s,
      .right_rad_s = in->right_rad_s,
      .gyro_rad_s = yaw,
      .command_us = now_us,
      .encoder_us = now_us,
      .gyro_us = now_us,
      .command_valid = true,
      .encoder_valid = true,
      .gyro_valid = true,
      .actuator_limited = in->actuator_limited,
      .drive_permitted = true,
      .enable = true,
      .stopping = true};
  VelocityOutput v;
  if (!VelocityStep(&m->velocity, &input, now_us, &v) ||
      !isfinite(v.left_iq_a) || !isfinite(v.right_iq_a)) {
    Finish(m, out, kTuneEndBodyFault, true);
    Record(m, in, left_m_s, right_m_s, &v, out);
    return;
  }
  const float error = fabsf(v.speed_error_m_s);
  if (error > m->max_speed_error_m_s) {
    m->max_speed_error_m_s = error;
  }
  m->final_speed_m_s = v.speed_m_s;
  const bool still = m->speed_ref == 0 && m->yaw_ref == 0 &&
                     fabsf(left_m_s) < kStillWheelM_S &&
                     fabsf(right_m_s) < kStillWheelM_S &&
                     fabsf(yaw) < kStillYawRad_S;
  m->still_us = still ? m->still_us + period_us : 0U;
  m->brake_held = m->brake_held || still;
  if (m->still_us >= kStillHoldUs) {
    // Still: the bridges go Off with the brake's reason. The run ends here,
    // without the coasting record (the wheels are already still).
    m->reason = m->brake_reason;
    m->abnormal = true;
    m->state = kTuneStateDone;
    out->inhibit = out->done = out->abnormal = true;
    out->drive = false;
    out->reason = m->brake_reason;
    Record(m, in, left_m_s, right_m_s, NULL, out);
    out->record.flags |= kTuneFlagBrakedStop;
    return;
  }
  out->drive = true;
  out->left_iq_a = v.left_iq_a;
  out->right_iq_a = v.right_iq_a;
  Record(m, in, left_m_s, right_m_s, &v, out);
}

void TuneMoveStep(TuneMove* m, const TuneMoveInput* in, TuneMoveOutput* out) {
  if (out == NULL) {
    return;
  }
  *out = (TuneMoveOutput){.reason = kTuneEndBodyFault};
  if (m == NULL || in == NULL) {
    out->inhibit = out->abnormal = out->done = true;
    return;
  }
  out->phase = m->phase;
  out->reason = m->reason;
  out->abnormal = m->abnormal;
  if (m->state == kTuneStatePost) {
    PostStep(m, in, out);
    return;
  }
  if (m->state != kTuneStateRun) {
    out->done = true;
    return;
  }
  ++m->steps;
  const uint32_t period_us = in->period_us ? in->period_us : 1U;
  m->elapsed_us += period_us;
  const float dt = (float)period_us * 1e-6f;
  float delta[2];
  Odometry(m, in, delta);
  const bool line = m->plan.kind == kTuneRunLine;
  if (line) {
    m->travelled_m += fabsf(.5f * (delta[0] + delta[1]));
    const float average = .5f * (m->distance_m[0] + m->distance_m[1]);
    if (average > m->peak_average_m) {
      m->peak_average_m = average;
    }
  }
  const float left_m_s = in->left_rad_s * m->plan.params.wheel_radius;
  const float right_m_s = in->right_rad_s * m->plan.params.wheel_radius;
  // The coasting record after an abnormal stop continues from the last speed
  // measured while driving, not from zero.
  if (in->wheels_fresh && isfinite(left_m_s) && isfinite(right_m_s)) {
    m->post_speed_m_s[0] = left_m_s;
    m->post_speed_m_s[1] = right_m_s;
  }
  const TuneParams* p = &m->plan.params;
  // Stops in the design's priority order. A fault, a
  // trip, a lost permit or unusable wheels turn the bridges Off at once and
  // latch; the record of this period still shows the measured values with
  // zero current. The button, the time limit, a stale gyro and the line ends
  // start the brake, which BrakeStep carries to still.
  bool stopped = false;
  if (!in->output_active) {
    Finish(m, out, in->output_end, true);
    stopped = true;
  } else if (!m->braking) {
    if (in->stop_request) {
      StartBrake(m, in, kTuneEndButton);
    } else if ((float)m->elapsed_us * 1e-6f > p->time_limit) {
      StartBrake(m, in, kTuneEndTimeLimit);
    } else if (!in->permit) {
      Finish(m, out, kTuneEndPermitLost, true);
      stopped = true;
    } else if (!WheelsUsable(in, period_us)) {
      Finish(m, out, kTuneEndInputStale, true);
      stopped = true;
    } else if (!GyroUsable(in)) {
      StartBrake(m, in, kTuneEndInputStale);
    } else if (line) {
      (void)LineSupervise(m, in, out);
    }
  }
  if (stopped) {
    Record(m, in, left_m_s, right_m_s, NULL, out);
    return;
  }
  if (m->braking) {
    BrakeStep(m, in, left_m_s, right_m_s, period_us, out);
    return;
  }
  if (line) {
    // The turn the gyro measured, as one continuous angle (no wrap).
    m->gyro_heading_rad += in->gyro_rad_s * dt;
  }
  const float travel = .5f * (m->distance_m[0] + m->distance_m[1]);
  if (line) {
    LineReference(m, in, travel, dt);
  } else {
    Reference(m, in, travel, dt);
  }
  out->phase = m->phase;
  if (!GeometryOk(m)) {
    Finish(m, out, kTuneEndReverse, true);
    Record(m, in, left_m_s, right_m_s, NULL, out);
    return;
  }
  if (line && !LineSteerStep(m, out->line_accepted, dt)) {
    Finish(m, out, kTuneEndBodyFault, true);
    Record(m, in, left_m_s, right_m_s, NULL, out);
    return;
  }
  const uint64_t now_us = m->elapsed_us;
  const bool settle = m->phase == kTunePhaseSettle;
  // A line run feeds no yaw acceleration: its steering steps between pairs,
  // and the Course Lab primary run it is checked against feeds none either.
  const VelocityInput input = {
      .speed_ref_m_s = m->speed_ref,
      .acceleration_ref_m_s2 = m->accel_ref,
      .yaw_ref_rad_s = m->yaw_ref,
      .yaw_acceleration_ref_rad_s2 = line ? 0 : m->yaw_accel_ref,
      .left_rad_s = in->left_rad_s,
      .right_rad_s = in->right_rad_s,
      .gyro_rad_s = in->gyro_rad_s,
      .command_us = now_us,
      .encoder_us = now_us,
      .gyro_us = now_us,
      .command_valid = true,
      .encoder_valid = true,
      .gyro_valid = true,
      .actuator_limited = in->actuator_limited,
      .drive_permitted = true,
      .enable = true,
      .stopping = settle};
  VelocityOutput v;
  if (!VelocityStep(&m->velocity, &input, now_us, &v) ||
      !isfinite(v.left_iq_a) || !isfinite(v.right_iq_a)) {
    Finish(m, out, kTuneEndBodyFault, true);
    Record(m, in, left_m_s, right_m_s, &v, out);
    return;
  }
  const float error = fabsf(v.speed_error_m_s);
  if (error > m->max_speed_error_m_s) {
    m->max_speed_error_m_s = error;
  }
  m->final_speed_m_s = v.speed_m_s;
  out->drive = true;
  out->left_iq_a = v.left_iq_a;
  out->right_iq_a = v.right_iq_a;
  Record(m, in, left_m_s, right_m_s, &v, out);
  if (settle) {
    const bool quiet = m->speed_ref == 0 && m->yaw_ref == 0 &&
                       fabsf(left_m_s) < kStillWheelM_S &&
                       fabsf(right_m_s) < kStillWheelM_S &&
                       fabsf(in->gyro_rad_s) < kStillYawRad_S;
    m->settled_us = quiet ? m->settled_us + period_us : 0U;
    if (m->settled_us >= kSettleUs) {
      Finish(m, out, kTuneEndDistance, false);
      out->record.flags |= kTuneFlagBrakedStop;  // Braked to still at the end.
    }
  }
}

bool TuneParamsPack(const TuneParams* p, uint8_t out[TUNE_LOG_PARAM_BYTES]) {
  if (p == NULL || out == NULL) {
    return false;
  }
  // Registry name order: body.*, line.*, tune.* (tune.line_distance sorts
  // between tune.distance_limit and tune.speed), as tune_log.py PARAM_NAMES.
  const float values[] = {p->ff_drag,
                          p->ff_friction,
                          p->ff_gain,
                          p->ff_mass,
                          p->ff_yaw_inertia,
                          p->speed_ki,
                          p->speed_kp,
                          p->yaw_ki,
                          p->yaw_kp,
                          p->line_filter_time,
                          p->line_lead_limit,
                          p->line_lead_time,
                          p->line_lookahead_min,
                          p->line_max_curvature,
                          p->line_max_yaw,
                          p->accel,
                          p->decel,
                          p->distance,
                          p->distance_limit,
                          p->line_distance,
                          p->speed,
                          p->time_limit,
                          p->track,
                          p->yaw_accel,
                          p->yaw_rate,
                          p->yaw_time};
  _Static_assert(sizeof(values) == TUNE_LOG_PARAM_BYTES,
                 "the log's parameter block holds every value");
  for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
    uint32_t bits;
    memcpy(&bits, &values[i], sizeof(bits));
    out[4 * i] = (uint8_t)bits;
    out[4 * i + 1] = (uint8_t)(bits >> 8);
    out[4 * i + 2] = (uint8_t)(bits >> 16);
    out[4 * i + 3] = (uint8_t)(bits >> 24);
  }
  return true;
}

uint32_t TuneParamsCrc(const TuneParams* p) {
  uint8_t block[TUNE_LOG_PARAM_BYTES];
  return TuneParamsPack(p, block) ? Crc32(block, sizeof(block)) : 0U;
}
