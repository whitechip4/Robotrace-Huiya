#include "line_follow.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

// Single precision in the 1 ms path. A product that
// overflows becomes infinite and is refused, as the double result above
// FLT_MAX was. Only the derivative filter's state stays double.
static bool Positive(float value) { return isfinite(value) && value > 0; }
static float Clamp(float value, float limit) {
  return fminf(limit, fmaxf(-limit, value));
}
static bool ConfigOk(const LineFollowConfig* c) {
  return Positive(c->min_lookahead_m) && Positive(c->max_curvature_per_m) &&
         Positive(c->max_yaw_rad_s) && isfinite(c->max_yaw_speed_m_s) &&
         c->max_yaw_speed_m_s >= 0 && isfinite(c->max_grown_yaw_rad_s) &&
         c->max_grown_yaw_rad_s >= 0 &&
         (c->max_yaw_speed_m_s == 0 || c->max_grown_yaw_rad_s > 0) &&
         isfinite(c->lookahead_speed_m_s) && c->lookahead_speed_m_s >= 0;
}
// The yaw cap at this speed. speed_m_s is finite and >= 0.
// Single precision when it stays finite (every registry value does). Only an
// extreme config whose ratio or product overflows takes the double form, saturated at FLT_MAX, so the cap is
// never infinite and never lost to an intermediate overflow. The grown cap
// stops at max_grown_yaw_rad_s and never drops below max_yaw_rad_s.
float LineFollowYawLimit(const LineFollowConfig* c, float speed_m_s) {
  if (!(c->max_yaw_speed_m_s > 0 && speed_m_s > c->max_yaw_speed_m_s)) {
    return c->max_yaw_rad_s;
  }
  float grown = c->max_yaw_rad_s * (speed_m_s / c->max_yaw_speed_m_s);
  if (!isfinite(grown)) {
    const double exact = (double)c->max_yaw_rad_s * (double)speed_m_s /
                         (double)c->max_yaw_speed_m_s;
    grown = exact < (double)FLT_MAX ? (float)exact : FLT_MAX;
  }
  return fmaxf(c->max_yaw_rad_s, fminf(grown, c->max_grown_yaw_rad_s));
}
// Pure pursuit turns with 2 * y / L^2. With the
// sensor's fixed distance r the yaw per line offset, speed * 2 / r^2, grows
// with speed into the yaw loop's bandwidth. Above v0 the aim point moves out to
// L = r * sqrt(speed / v0): the offset part becomes v0 / speed of the sensor's
// curvature, and the line at L is the measured point plus its slope over
// L - r, which is its rate times (L - r) / speed. At v0 and below nothing is
// computed and the output keeps the caller's command bit for bit. The caller's
// derivative is taken before the scale, so a speed change is never read as a
// line movement. geometric is the bounded sensor curvature. A lead time of 0
// turns the lead off, and the lower gain needs it: the caller's command stays.
// A measured rate says nothing about the line once its sample is old: then
// (fresh false) only the configured lead remains.
static bool GrowLookahead(const LineFollower* s, float radius2_m2,
                          float geometric_per_m, bool fresh, float speed_m_s,
                          LineFollowOutput* output) {
  const LineFollowConfig* c = &s->geometry;
  if (!(c->lookahead_speed_m_s > 0 && speed_m_s > c->lookahead_speed_m_s &&
        s->response.lead_time_s > 0)) {
    return true;
  }
  const float growth = sqrtf(speed_m_s / c->lookahead_speed_m_s);
  const float extra_s =
      fresh ? sqrtf(radius2_m2) * (growth - 1) / speed_m_s : 0;
  const float raw_lead =
      (s->response.lead_time_s + extra_s) * (float)s->rate_per_m_s;
  const float lead = Clamp(raw_lead, s->response.max_lead_per_m);
  const float raw_curvature = geometric_per_m + lead;
  const float curvature = Clamp(raw_curvature, c->max_curvature_per_m);
  const float raw_yaw = c->lookahead_speed_m_s * curvature;
  const float yaw = Clamp(raw_yaw, LineFollowYawLimit(c, speed_m_s));
  if (!isfinite(raw_lead)) {
    return false;
  }
  output->primary_rad_s = yaw;
  output->limited |=
      raw_lead != lead || raw_curvature != curvature || raw_yaw != yaw;
  return true;
}
bool LineFollow(const LineFollowConfig* config, float x_m, float y_m,
                bool point_valid, float speed_m_s, float path_curvature_per_m,
                LineFollowOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (LineFollowOutput){0};
  if (config == NULL || !ConfigOk(config) || !point_valid || !Positive(x_m) ||
      !isfinite(y_m) || !isfinite(speed_m_s) || speed_m_s < 0 ||
      !isfinite(path_curvature_per_m)) {
    return false;
  }
  const float radius2 = x_m * x_m + y_m * y_m;
  if (radius2 < config->min_lookahead_m * config->min_lookahead_m) {
    return false;
  }
  const float raw_curvature = 2 * y_m / radius2;
  const float curvature = Clamp(raw_curvature, config->max_curvature_per_m);
  const float raw_yaw = speed_m_s * curvature;
  const float yaw = Clamp(raw_yaw, LineFollowYawLimit(config, speed_m_s));
  const float residual = yaw - speed_m_s * path_curvature_per_m;
  if (!isfinite(residual)) {
    return false;
  }
  *output = (LineFollowOutput){
      .curvature_per_m = curvature,
      .geometric_per_m = curvature,
      .primary_rad_s = yaw,
      .correction_rad_s = residual,
      .limited = raw_curvature != curvature || raw_yaw != yaw,
      .valid = true};
  return true;
}

bool LineFollowInit(LineFollower* state, const LineFollowConfig* geometry,
                    const LineResponseConfig* response) {
  if (state == NULL || geometry == NULL || response == NULL ||
      !ConfigOk(geometry) || !isfinite(response->lead_time_s) ||
      response->lead_time_s < 0 || !Positive(response->filter_time_s) ||
      !Positive(response->max_lead_per_m) || response->max_gap_us == 0 ||
      response->max_gap_us > 1000000) {
    return false;
  }
  *state = (LineFollower){
      .geometry = *geometry, .response = *response, .initialized = true};
  return true;
}
static bool InvalidStep(LineFollower* state, LineFollowOutput* output) {
  if (state != NULL) {
    state->have_sample = false;
    state->rate_per_m_s = 0;
  }
  if (output != NULL) {
    *output = (LineFollowOutput){0};
  }
  return false;
}
bool LineFollowStep(LineFollower* state, float x_m, float y_m, bool point_valid,
                    bool measured, float speed_m_s, float path_curvature_per_m,
                    uint64_t sample_us, bool fresh, LineFollowOutput* output) {
  if (state == NULL || !state->initialized || output == NULL ||
      !LineFollow(&state->geometry, x_m, y_m, point_valid, speed_m_s,
                  path_curvature_per_m, output)) {
    return InvalidStep(state, output);
  }
  const float geometric = output->geometric_per_m;
  const float radius2 = x_m * x_m + y_m * y_m;
  if (!measured) {
    state->have_sample = false;
    state->rate_per_m_s = 0;
    return GrowLookahead(state, radius2, geometric, false, speed_m_s, output) ||
           InvalidStep(state, output);
  }
  if (state->have_sample &&
      (sample_us < state->sample_us ||
       (sample_us == state->sample_us && geometric != state->previous_per_m))) {
    return InvalidStep(state, output);
  }
  if (!state->have_sample ||
      sample_us - state->sample_us > state->response.max_gap_us) {
    state->rate_per_m_s = 0;
  } else if (sample_us != state->sample_us) {
    // The gap is at most max_gap_us (1 s), exact in a float.
    const float dt = (float)(sample_us - state->sample_us) / 1000000;
    const float derivative = (geometric - state->previous_per_m) / dt;
    const float gain = dt / (state->response.filter_time_s + dt);
    state->rate_per_m_s +=
        (double)gain * ((double)derivative - state->rate_per_m_s);
  }
  const float raw_lead =
      (float)((double)state->response.lead_time_s * state->rate_per_m_s);
  const float lead = Clamp(raw_lead, state->response.max_lead_per_m);
  const float raw_curvature = geometric + lead;
  const float curvature =
      Clamp(raw_curvature, state->geometry.max_curvature_per_m);
  const float raw_yaw = speed_m_s * curvature;
  const float yaw =
      Clamp(raw_yaw, LineFollowYawLimit(&state->geometry, speed_m_s));
  const float residual = yaw - speed_m_s * path_curvature_per_m;
  if (!isfinite(raw_lead) || !isfinite(residual)) {
    return InvalidStep(state, output);
  }
  output->curvature_per_m = curvature;
  output->lead_per_m = lead;
  output->primary_rad_s = yaw;
  output->correction_rad_s = residual;
  output->limited |=
      raw_lead != lead || raw_curvature != curvature || raw_yaw != yaw;
  if (!GrowLookahead(state, radius2, geometric, fresh, speed_m_s, output)) {
    return InvalidStep(state, output);
  }
  state->previous_per_m = geometric;
  state->sample_us = sample_us;
  state->have_sample = true;
  return true;
}
