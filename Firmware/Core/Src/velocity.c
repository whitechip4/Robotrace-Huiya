#include "velocity.h"

#include <math.h>
#include <stddef.h>
static bool Positive(float value) { return isfinite(value) && value > 0; }
static bool Nonnegative(float value) { return isfinite(value) && value >= 0; }
float VelocityAccelerationLimit(const VelocityConfig* config,
                                float max_speed_m_s, float steering_reserve) {
  if (config == NULL || !Positive(config->mass_kg) ||
      !Positive(config->left_radius_m) || !Positive(config->right_radius_m) ||
      !Positive(config->left_kt_nm_a) || !Positive(config->right_kt_nm_a) ||
      !Positive(config->current_limit_a) || !Nonnegative(config->drag_n_s_m) ||
      !Nonnegative(max_speed_m_s) || !Nonnegative(steering_reserve) ||
      steering_reserve >= 1) {
    return 0;
  }
  const float wheel_force =
      config->current_limit_a *
      fminf(config->left_kt_nm_a / config->left_radius_m,
            config->right_kt_nm_a / config->right_radius_m);
  const float acceleration = (2 * wheel_force * (1 - steering_reserve) -
                              config->drag_n_s_m * max_speed_m_s) /
                             config->mass_kg;
  return isfinite(acceleration) ? fmaxf(0, acceleration) : 0;
}
float VelocityYawAccelerationLimit(const VelocityConfig* config) {
  if (config == NULL || !Positive(config->track_m) ||
      !Positive(config->left_radius_m) || !Positive(config->right_radius_m) ||
      !Positive(config->left_kt_nm_a) || !Positive(config->right_kt_nm_a) ||
      !Positive(config->current_limit_a) ||
      !Positive(config->yaw_inertia_kg_m2)) {
    return 0;
  }
  const float wheel_force =
      config->current_limit_a *
      fminf(config->left_kt_nm_a / config->left_radius_m,
            config->right_kt_nm_a / config->right_radius_m);
  const float acceleration =
      wheel_force * config->track_m / config->yaw_inertia_kg_m2;
  return isfinite(acceleration) ? acceleration : 0;
}
static float Clamp(float value, float limit) {
  return fminf(limit, fmaxf(-limit, value));
}
static float ForceLimit(const VelocityConfig* cfg) {
  return cfg->current_limit_a * (cfg->left_kt_nm_a / cfg->left_radius_m +
                                 cfg->right_kt_nm_a / cfg->right_radius_m);
}
static void PreserveYaw(const VelocityConfig* cfg, VelocityOutput* output) {
  const float left_max =
      cfg->current_limit_a * (cfg->left_kt_nm_a / cfg->left_radius_m);
  const float right_max =
      cfg->current_limit_a * (cfg->right_kt_nm_a / cfg->right_radius_m);
  // First preserve the feasible force difference (yaw torque). Then choose
  // the closest common force within BOTH wheel limits, including braking.
  const float difference = Clamp(
      output->requested_yaw_nm / (cfg->track_m * .5f), left_max + right_max);
  const float lower = fmaxf(-left_max, -right_max - difference);
  const float upper = fminf(left_max, right_max - difference);
  const float left = fmaxf(
      lower, fminf(upper, (output->requested_force_n - difference) * .5f));
  output->left_iq_a =
      Clamp((left / left_max) * cfg->current_limit_a, cfg->current_limit_a);
  output->right_iq_a =
      Clamp(((left + difference) / right_max) * cfg->current_limit_a,
            cfg->current_limit_a);
}
static void AllocateRouteForces(const VelocityConfig* cfg,
                                const VelocityInput* input,
                                VelocityOutput* result) {
  const float wheel[2] = {input->left_rad_s, input->right_rad_s};
  // The new yaw command has not turned the body yet.
  RouteWheelForces force =
      RouteForceWheels(input->force_model, input->acceleration_ref_m_s2,
                       result->speed_m_s * input->gyro_rad_s, wheel);
  const float moment = result->requested_yaw_nm / (cfg->track_m * .5f);
  if (result->requested_force_n < 0 &&
      (input->acceleration_ref_m_s2 < 0 || result->speed_error_m_s < 0)) {
    // Keep the planned braking before assigning a difference to yaw.
    // A late entry may already use the whole circle laterally. In that
    // case trade lateral force for braking, within the axle load and
    // electrical limits. The speed table aims to stay out of this case.
    if (result->requested_force_n < force.lower_n[0] + force.lower_n[1]) {
      force = RouteForceWheels(
          input->force_model, fminf(0, input->acceleration_ref_m_s2), 0, wheel);
    }
    const float requested_sum =
        fmaxf(result->requested_force_n, force.lower_n[0] + force.lower_n[1]);
    // The speed plan budgets steering alongside its braking. Extra braking
    // from the speed loop can use the remaining grip after the yaw request.
    const float planned_sum =
        cfg->feedforward_gain > 0
            ? fmaxf(requested_sum, fminf(0, result->feedforward_force_n))
            : requested_sum;
    const float min_difference =
        fmaxf(force.lower_n[1] - force.upper_n[0],
              fmaxf(2 * force.lower_n[1] - planned_sum,
                    requested_sum - 2 * force.upper_n[0]));
    const float max_difference =
        fminf(force.upper_n[1] - force.lower_n[0],
              fminf(planned_sum - 2 * force.lower_n[0],
                    2 * force.upper_n[1] - requested_sum));
    const float difference =
        fmaxf(min_difference, fminf(max_difference, moment));
    const float sum =
        fmaxf(requested_sum, fmaxf(2 * force.lower_n[0] + difference,
                                   2 * force.lower_n[1] - difference));
    const float lower = fmaxf(force.lower_n[0], sum - force.upper_n[1]);
    const float upper = fminf(force.upper_n[0], sum - force.lower_n[1]);
    const float request = .5f * (sum - moment);
    const float left = fmaxf(lower, fminf(upper, request));
    result->left_iq_a = left * cfg->left_radius_m / cfg->left_kt_nm_a;
    result->right_iq_a =
        (sum - left) * cfg->right_radius_m / cfg->right_kt_nm_a;
    result->saturated = sum != result->requested_force_n || left != request;
    return;
  }
  // While driving out of a curve, keep the difference first and spend
  // what remains on propulsion.
  const float difference =
      fmaxf(force.lower_n[1] - force.upper_n[0],
            fminf(force.upper_n[1] - force.lower_n[0], moment));
  const float lower = fmaxf(force.lower_n[0], force.lower_n[1] - difference);
  const float upper = fminf(force.upper_n[0], force.upper_n[1] - difference);
  const float requested = .5f * (result->requested_force_n - difference);
  float left_n = fmaxf(lower, fminf(upper, requested));
  float right_n = left_n + difference;
  const float yaw_error = result->yaw_error_rad_s;
  if (difference != moment || (left_n == 0 && right_n == 0)) {
    // The current cornering load can consume the whole tyre circle.
    // Give up common thrust and trade lateral force for a corrective
    // couple. Limit that couple by the driven axle grip and both motors'
    // voltage/current bounds. Keeping the old lateral load as a hard
    // reservation here would deny the torque that can release it.
    // During a reversal, the integral can still request the old direction.
    // In this allocation use the present error if the full PI opposes it.
    const float restoring = moment * yaw_error > 0
                                ? moment
                                : cfg->yaw_kp * yaw_error * 2 / cfg->track_m;
    if (restoring != 0) {
      const RouteWheelForces unloaded =
          RouteForceWheels(input->force_model, 0, 0, wheel);
      const float lo = fmaxf(-unloaded.upper_n[0], unloaded.lower_n[1]);
      const float hi = fminf(-unloaded.lower_n[0], unloaded.upper_n[1]);
      const float turn = fmaxf(lo, fminf(hi, restoring * .5f));
      if (turn * yaw_error > 0 && (difference * yaw_error <= 0 ||
                                   2 * fabsf(turn) > fabsf(difference))) {
        left_n = -turn;
        right_n = turn;
      }
    }
  }
  result->left_iq_a = left_n * cfg->left_radius_m / cfg->left_kt_nm_a;
  result->right_iq_a = right_n * cfg->right_radius_m / cfg->right_kt_nm_a;
  result->saturated = difference != moment || left_n != requested;
}
static void PreserveBrakeForce(const VelocityConfig* cfg,
                               VelocityOutput* output) {
  const float left_max =
      cfg->current_limit_a * (cfg->left_kt_nm_a / cfg->left_radius_m);
  const float right_max =
      cfg->current_limit_a * (cfg->right_kt_nm_a / cfg->right_radius_m);
  // Keep the feasible sum before assigning a difference for steering.
  const float force = Clamp(output->requested_force_n, left_max + right_max);
  const float difference = output->requested_yaw_nm / (cfg->track_m * .5f);
  const float lower = fmaxf(-left_max, force - right_max);
  const float upper = fminf(left_max, force + right_max);
  const float left = fmaxf(lower, fminf(upper, (force - difference) * .5f));
  output->left_iq_a =
      Clamp((left / left_max) * cfg->current_limit_a, cfg->current_limit_a);
  output->right_iq_a =
      Clamp(((force - left) / right_max) * cfg->current_limit_a,
            cfg->current_limit_a);
}
bool VelocityInit(Velocity* state, const VelocityConfig* config) {
  if (state == NULL || config == NULL || !Positive(config->track_m) ||
      !Positive(config->left_radius_m) || !Positive(config->right_radius_m) ||
      !Positive(config->left_kt_nm_a) || !Positive(config->right_kt_nm_a) ||
      !Positive(config->current_limit_a) || !Nonnegative(config->speed_kp) ||
      !Nonnegative(config->speed_ki) || !Nonnegative(config->yaw_kp) ||
      !Nonnegative(config->yaw_ki) || !Positive(config->antiwindup_per_s) ||
      !Nonnegative(config->mass_kg) || !Nonnegative(config->drag_n_s_m) ||
      !Nonnegative(config->feedforward_gain) ||
      !Nonnegative(config->friction_n) ||
      !Nonnegative(config->yaw_inertia_kg_m2) ||
      !Positive(config->stop_settle_m_s) || !Positive(config->stop_hold_m_s) ||
      config->stop_hold_m_s >= config->stop_settle_m_s ||
      !Positive(config->stop_hold_rad_s) ||
      (config->feedforward_gain > 0 && !Positive(config->mass_kg)) ||
      config->period_us == 0 || config->max_step_us < config->period_us ||
      config->max_step_us > 1000000 || config->max_sample_age_us == 0 ||
      config->max_sample_age_us > 1000000 ||
      (config->allocation != kVelocityScaleBoth &&
       config->allocation != kVelocityPreserveYaw) ||
      config->antiwindup_per_s * ((float)config->max_step_us / 1000000.0f) >
          1 ||
      !Positive(ForceLimit(config)) ||
      !Positive(ForceLimit(config) * config->track_m * .5f)) {
    return false;
  }
  *state = (Velocity){.config = *config, .initialized = true};
  return true;
}
static bool Fail(Velocity* state, VelocityOutput* output, VelocityFault fault) {
  state->fault = fault;
  state->force_integral_n = 0;
  state->yaw_integral_nm = 0;
  *output = (VelocityOutput){.fault = fault};
  return false;
}
static bool Fresh(uint64_t sample, uint64_t now, uint32_t max_age) {
  return sample <= now && now - sample <= max_age;
}
// a late period, an old or future
// sample or a sample clock that went back is no fault. The first such
// period after a good one repeats that one's output; from the second in a
// row the currents are zero (no drive on old data). Nothing latches and
// nothing integrates; the next good period controls again. A late period
// moves the period clock on, so the next good one has a normal dt.
static bool Hold(Velocity* state, uint64_t now_us, VelocityOutput* output) {
  ++state->held_steps;
  if (state->has_step && !state->held_last) {
    *output = state->last_output;
  } else {
    *output = (VelocityOutput){.enabled = true};
  }
  if (state->has_step && now_us > state->last_us) {
    state->last_us = now_us;
  }
  state->held_last = true;
  return true;
}
bool VelocityStopSettling(const Velocity* state, float ref, float left,
                          float right) {
  if (state == NULL || !state->initialized || !isfinite(ref) ||
      !isfinite(left) || !isfinite(right)) {
    return false;
  }
  const VelocityConfig* cfg = &state->config;
  return state->stop_held ||
         (fabsf(ref) < cfg->stop_settle_m_s &&
          fabsf(left * cfg->left_radius_m) < cfg->stop_settle_m_s &&
          fabsf(right * cfg->right_radius_m) < cfg->stop_settle_m_s);
}
// Below this reference a wheel counts as not commanded to move.
static const float kFrictionSpeedM_S = .001f;
static float Direction(float speed) {
  return speed > kFrictionSpeedM_S ? 1.0f
         : speed < -kFrictionSpeedM_S ? -1.0f
                                      : 0.0f;
}
static float BrakingCurrent(float current, float speed, float quiet) {
  if (fabsf(speed) < quiet) {
    return 0;
  }
  return speed > 0 ? fminf(0, current) : fmaxf(0, current);
}
static bool Step(Velocity* state, const VelocityInput* input, uint64_t now_us,
                 const VelocitySlipControl* slip, VelocityOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (VelocityOutput){.fault = kVelocityInvalidInput};
  if (state == NULL || !state->initialized) {
    return false;
  }
  if (state->fault != kVelocityNoFault) {
    return Fail(state, output, state->fault);
  }
  if (input == NULL) {
    return Fail(state, output, kVelocityInvalidInput);
  }
  if (!input->enable) {
    state->force_integral_n = 0;
    state->yaw_integral_nm = 0;
    state->has_step = false;
    state->has_body_speed = false;
    state->stop_held = false;
    state->was_stopping = false;
    state->had_brake_force_priority = false;
    *output = (VelocityOutput){0};
    return true;
  }
  if (!input->drive_permitted) {
    return Fail(state, output, kVelocityNotReady);
  }
  const VelocityConfig* cfg = &state->config;
  if (slip != NULL &&
      (slip->config == NULL || slip->state == NULL || slip->evidence == NULL ||
       slip->output == NULL || slip->config->track_m != cfg->track_m ||
       slip->config->max_torque_nm >
           cfg->current_limit_a *
               fminf(cfg->left_kt_nm_a, cfg->right_kt_nm_a))) {
    return Fail(state, output, kVelocityInvalidInput);
  }
  if (!input->command_valid || !input->encoder_valid || !input->gyro_valid) {
    return Fail(state, output, kVelocityInvalidSample);
  }
  if (!isfinite(input->speed_ref_m_s) ||
      !isfinite(input->acceleration_ref_m_s2) ||
      !isfinite(input->yaw_ref_rad_s) ||
      !isfinite(input->yaw_acceleration_ref_rad_s2) ||
      !isfinite(input->left_rad_s) ||
      !isfinite(input->right_rad_s) || !isfinite(input->gyro_rad_s) ||
      (input->use_body_speed && !isfinite(input->body_speed_m_s))) {
    return Fail(state, output, kVelocityInvalidInput);
  }
  const bool brake_force_priority =
      input->stopping && input->brake_force_priority;
  if (state->had_brake_force_priority && !brake_force_priority) {
    // Do not carry the steering integral into heading hold. Hold() can
    // still repeat the previous output for one late period.
    state->yaw_integral_nm = 0;
  }
  state->had_brake_force_priority = brake_force_priority;
  if ((state->has_step && (now_us <= state->last_us ||
                           now_us - state->last_us > cfg->max_step_us)) ||
      !Fresh(input->command_us, now_us, cfg->max_sample_age_us) ||
      !Fresh(input->encoder_us, now_us, cfg->max_sample_age_us) ||
      !Fresh(input->gyro_us, now_us, cfg->max_sample_age_us) ||
      (state->has_step && (input->command_us < state->command_us ||
                           input->encoder_us < state->encoder_us ||
                           input->gyro_us < state->gyro_us)) ||
      (input->use_body_speed &&
       (!Fresh(input->body_speed_us, now_us, cfg->max_sample_age_us) ||
        (state->has_body_speed &&
         input->body_speed_us < state->body_speed_us)))) {
    return Hold(state, now_us, output);
  }
  const float dt =
      (float)(state->has_step ? now_us - state->last_us : cfg->period_us) /
      1000000.0f;
  VelocityOutput result = {.enabled = true};
  result.speed_m_s = .5f * (input->left_rad_s * cfg->left_radius_m +
                            input->right_rad_s * cfg->right_radius_m);
  if (input->use_body_speed) {
    result.speed_m_s = input->body_speed_m_s;
  }
  // A terminal stop is dissipative near zero. Do not integrate encoder/gyro
  // quantization or continue an optical steering command while stationary.
  const bool settling =
      input->stopping &&
      (!input->use_body_speed ||
       fabsf(input->body_speed_m_s) < cfg->stop_settle_m_s) &&
      VelocityStopSettling(state, input->speed_ref_m_s, input->left_rad_s,
                           input->right_rad_s);
  const bool body_quiet = !input->use_body_speed ||
                          fabsf(input->body_speed_m_s) < cfg->stop_hold_m_s;
  if (!input->stopping || !body_quiet) {
    state->stop_held = false;
  }
  if (settling || (input->stopping && !state->was_stopping)) {
    state->force_integral_n = state->yaw_integral_nm = 0;
  }
  if (settling && body_quiet &&
      fabsf(input->left_rad_s * cfg->left_radius_m) < cfg->stop_hold_m_s &&
      fabsf(input->right_rad_s * cfg->right_radius_m) < cfg->stop_hold_m_s &&
      fabsf(input->gyro_rad_s) < cfg->stop_hold_rad_s) {
    state->stop_held = true;
  }
  result.holding = state->stop_held;
  result.speed_error_m_s =
      (settling ? 0 : input->speed_ref_m_s) - result.speed_m_s;
  result.yaw_error_rad_s =
      (settling ? 0 : input->yaw_ref_rad_s) - input->gyro_rad_s;
  const bool route_forces = input->force_model != NULL && !input->stopping;
  if (settling && fabsf(input->gyro_rad_s) < cfg->stop_hold_rad_s * .5f) {
    result.yaw_error_rad_s = 0;
  }
  if (cfg->feedforward_gain != 0 && !settling) {
    // Friction opposes each wheel's own direction: straight it is a force,
    // turning in place it is a torque, and a mix is some of each.
    const float half_track = cfg->track_m * .5f;
    const float left_direction =
        Direction(input->speed_ref_m_s - input->yaw_ref_rad_s * half_track);
    const float right_direction =
        Direction(input->speed_ref_m_s + input->yaw_ref_rad_s * half_track);
    result.feedforward_force_n =
        cfg->feedforward_gain *
        (cfg->mass_kg * input->acceleration_ref_m_s2 +
         cfg->drag_n_s_m * input->speed_ref_m_s +
         cfg->friction_n * .5f * (left_direction + right_direction));
    if (route_forces) {
      result.feedforward_force_n -=
          cfg->feedforward_gain *
          RouteForceAxlePush(input->force_model, input->gyro_rad_s);
    }
    result.feedforward_yaw_nm =
        cfg->feedforward_gain *
        (cfg->yaw_inertia_kg_m2 * input->yaw_acceleration_ref_rad_s2 +
         cfg->friction_n * .5f * (right_direction - left_direction) *
             half_track);
  }
  result.feedback_force_n =
      cfg->speed_kp * result.speed_error_m_s + state->force_integral_n;
  result.requested_force_n =
      result.feedforward_force_n + result.feedback_force_n;
  result.requested_yaw_nm = result.feedforward_yaw_nm +
                            cfg->yaw_kp * result.yaw_error_rad_s +
                            state->yaw_integral_nm;
  if (input->stopping && result.speed_m_s >= 0) {
    result.requested_force_n = fminf(0, result.requested_force_n);
  }
  if (result.holding) {
    result.requested_force_n = result.requested_yaw_nm = 0;
    result.feedforward_force_n = result.feedback_force_n = 0;
    result.feedforward_yaw_nm = 0;
  }
  if (!isfinite(result.speed_m_s) || !isfinite(result.speed_error_m_s) ||
      !isfinite(result.yaw_error_rad_s) ||
      !isfinite(result.requested_force_n) ||
      !isfinite(result.requested_yaw_nm)) {
    return Fail(state, output, kVelocityInvalidInput);
  }
  const float left = (result.requested_force_n * .5f -
                      result.requested_yaw_nm / cfg->track_m) *
                     cfg->left_radius_m / cfg->left_kt_nm_a;
  const float right = (result.requested_force_n * .5f +
                       result.requested_yaw_nm / cfg->track_m) *
                      cfg->right_radius_m / cfg->right_kt_nm_a;
  if (!isfinite(left) || !isfinite(right)) {
    return Fail(state, output, kVelocityInvalidInput);
  }
  const float peak = fmaxf(fabsf(left), fabsf(right));
  result.saturated = peak > cfg->current_limit_a;
  result.left_iq_a =
      peak > cfg->current_limit_a ? (left / peak) * cfg->current_limit_a : left;
  result.right_iq_a = peak > cfg->current_limit_a
                          ? (right / peak) * cfg->current_limit_a
                          : right;
  if (route_forces) {
    AllocateRouteForces(cfg, input, &result);
  } else if (peak > cfg->current_limit_a) {
    if (brake_force_priority && !settling) {
      PreserveBrakeForce(cfg, &result);
    } else if (cfg->allocation == kVelocityPreserveYaw) {
      PreserveYaw(cfg, &result);
    }
  }
  if (settling) {
    result.left_iq_a =
        BrakingCurrent(result.left_iq_a, input->left_rad_s * cfg->left_radius_m,
                       cfg->stop_hold_m_s);
    result.right_iq_a = BrakingCurrent(result.right_iq_a,
                                       input->right_rad_s * cfg->right_radius_m,
                                       cfg->stop_hold_m_s);
  }
  if (slip != NULL) {
    SlipLimitInput evidence = *slip->evidence;
    evidence.now_us = (uint32_t)now_us;
    evidence.gyro_us = (uint32_t)input->gyro_us;
    evidence.wheel_us[kSlipLeft] = (uint32_t)input->encoder_us;
    evidence.wheel_us[kSlipRight] = (uint32_t)input->encoder_us;
    evidence.wheel_m_s[kSlipLeft] = input->left_rad_s * cfg->left_radius_m;
    evidence.wheel_m_s[kSlipRight] = input->right_rad_s * cfg->right_radius_m;
    evidence.gyro_rad_s = input->gyro_rad_s;
    evidence.gyro_valid = input->gyro_valid;
    evidence.wheel_valid[kSlipLeft] = input->encoder_valid;
    evidence.wheel_valid[kSlipRight] = input->encoder_valid;
    evidence.requested_nm[kSlipLeft] = result.left_iq_a * cfg->left_kt_nm_a;
    evidence.requested_nm[kSlipRight] = result.right_iq_a * cfg->right_kt_nm_a;
    if (!SlipLimitStep(slip->config, slip->state, &evidence, slip->output)) {
      return Fail(state, output, kVelocityInvalidInput);
    }
    if (slip->output->wheel[kSlipLeft].limited) {
      result.left_iq_a =
          slip->output->wheel[kSlipLeft].limited_nm / cfg->left_kt_nm_a;
      result.slip_limited = true;
    }
    if (slip->output->wheel[kSlipRight].limited) {
      result.right_iq_a =
          slip->output->wheel[kSlipRight].limited_nm / cfg->right_kt_nm_a;
      result.slip_limited = true;
    }
    result.saturated = result.saturated || result.slip_limited;
  }
  const float left_force =
      result.left_iq_a * cfg->left_kt_nm_a / cfg->left_radius_m;
  const float right_force =
      result.right_iq_a * cfg->right_kt_nm_a / cfg->right_radius_m;
  result.applied_force_n = left_force + right_force;
  result.applied_yaw_nm = (right_force - left_force) * (cfg->track_m * .5f);
  const float speed_i = input->actuator_limited || result.slip_limited
                            ? 0
                            : cfg->speed_ki * result.speed_error_m_s;
  const float yaw_i = input->actuator_limited || result.slip_limited
                          ? 0
                          : cfg->yaw_ki * result.yaw_error_rad_s;
  // Avoid feeding allocation roundoff into an otherwise unsaturated PI.
  const bool tracking_limited =
      result.slip_limited ||
      (route_forces ? result.saturated : peak > cfg->current_limit_a);
  const float force_tracking =
      tracking_limited ? result.applied_force_n - result.requested_force_n : 0;
  const float yaw_tracking =
      tracking_limited ? result.applied_yaw_nm - result.requested_yaw_nm : 0;
  const float force_integral =
      state->force_integral_n +
      dt * (speed_i + cfg->antiwindup_per_s * force_tracking);
  const float yaw_integral =
      state->yaw_integral_nm +
      dt * (yaw_i + cfg->antiwindup_per_s * yaw_tracking);
  if (!isfinite(result.applied_force_n) || !isfinite(result.applied_yaw_nm) ||
      !isfinite(force_integral) || !isfinite(yaw_integral)) {
    return Fail(state, output, kVelocityInvalidInput);
  }
  state->force_integral_n = Clamp(force_integral, ForceLimit(cfg));
  state->yaw_integral_nm =
      Clamp(yaw_integral, ForceLimit(cfg) * cfg->track_m * .5f);
  if (settling) {
    state->force_integral_n = state->yaw_integral_nm = 0;
  }
  state->was_stopping = input->stopping;
  state->last_us = now_us;
  state->command_us = input->command_us;
  state->encoder_us = input->encoder_us;
  state->gyro_us = input->gyro_us;
  if (input->use_body_speed) {
    state->body_speed_us = input->body_speed_us;
    state->has_body_speed = true;
  }
  state->has_step = true;
  state->held_last = false;
  state->last_output = result;
  *output = result;
  return true;
}

bool VelocityStep(Velocity* state, const VelocityInput* input, uint64_t now_us,
                  VelocityOutput* output) {
  return Step(state, input, now_us, NULL, output);
}

bool VelocityStepWithSlip(Velocity* state, const VelocityInput* input,
                          uint64_t now_us, const VelocitySlipControl* slip,
                          VelocityOutput* output) {
  return Step(state, input, now_us, slip, output);
}
