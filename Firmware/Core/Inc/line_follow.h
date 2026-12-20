#ifndef HUIYA_CORE_INC_LINE_FOLLOW_H_
#define HUIYA_CORE_INC_LINE_FOLLOW_H_
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  float min_lookahead_m;
  float max_curvature_per_m;
  float max_yaw_rad_s;
  // above this speed the yaw cap grows in proportion
  // to speed, max_yaw_rad_s * speed / max_yaw_speed_m_s, so the cap keeps the
  // same yaw per metre (lateral margin over the tightest turn) it has here.
  // 0 keeps the fixed cap. Finite and >= 0.
  float max_yaw_speed_m_s;
  // The grown cap never exceeds this (the steering's final yaw.max_yaw: a
  // follow command above it is cut there anyway), nor drops below
  // max_yaw_rad_s. Positive when max_yaw_speed_m_s > 0; otherwise finite and
  // >= 0 and unused.
  float max_grown_yaw_rad_s;
  // above this speed v0 the primary command aims at
  // a point sqrt(speed / v0) times as far away, so the yaw per metre of line
  // offset stays what it is at v0 instead of growing with speed. The line
  // beyond the sensor is extrapolated with the measured rate, as extra lead
  // time, while the sample is fresh. 0 keeps the sensor's own distance, and so
  // does a lead time of 0. Only LineFollowStep uses it. Finite and >= 0.
  float lookahead_speed_m_s;
} LineFollowConfig;
typedef struct {
  // The line's bend at the sensor, with the configured lead. primary_rad_s is
  // speed times this only up to lookahead_speed_m_s.
  float curvature_per_m;
  float geometric_per_m;
  float lead_per_m;  // Bounded filtered derivative contribution, before clamp.
  float primary_rad_s;
  // Speed times curvature_per_m (capped) minus the path yaw, for the secondary
  // mixer. Not scaled by lookahead_speed_m_s: the path already takes the turn,
  // so a scaled line would be a false correction on every curve.
  float correction_rad_s;
  bool limited;
  bool valid;
} LineFollowOutput;
typedef struct {
  float lead_time_s;
  float filter_time_s;
  float max_lead_per_m;
  uint32_t max_gap_us;
} LineResponseConfig;
typedef struct {
  LineFollowConfig geometry;
  LineResponseConfig response;
  float previous_per_m;
  double rate_per_m_s;
  uint64_t sample_us;
  bool initialized;
  bool have_sample;
} LineFollower;
// Forward-only geometric pursuit: curvature = 2*y/(x*x+y*y).
// point_valid must include freshness/quality. A single observed point is not
// an independent measurement of heading or axle offset. Reverse policy remains
// upstream; negative speed is rejected rather than reusing forward pursuit.
bool LineFollow(const LineFollowConfig* config, float x_m, float y_m,
                bool point_valid, float speed_m_s, float path_curvature_per_m,
                LineFollowOutput* output);
// The follow yaw cap at speed_m_s: max_yaw_rad_s up to
// max_yaw_speed_m_s, then in proportion to speed up to max_grown_yaw_rad_s
// (never below max_yaw_rad_s). For a validated config and a finite speed >= 0;
// the stop deadline of T:Line uses it for its brake.
float LineFollowYawLimit(const LineFollowConfig* config, float speed_m_s);
bool LineFollowInit(LineFollower* state, const LineFollowConfig* geometry,
                    const LineResponseConfig* response);
// Same geometry with a bounded, low-pass filtered curvature derivative.
// measured must be false during disable, loss, inferred steering, crossing hold
// and reacquisition. Those conditions discard derivative history; geometric
// steering remains available when point_valid is true. First/new-after-gap
// samples have zero lead. Repeated sample times never differentiate again.
// Caller checks freshness and passes the actual acquisition timestamp; fresh
// false keeps the held point and its lead, without the extrapolation beyond the
// sensor (lookahead_speed_m_s). Errors
// clear the output/history and return false; the driving adapter must disable.
bool LineFollowStep(LineFollower* state, float x_m, float y_m, bool point_valid,
                    bool measured, float speed_m_s, float path_curvature_per_m,
                    uint64_t sample_us, bool fresh, LineFollowOutput* output);
#endif  // HUIYA_CORE_INC_LINE_FOLLOW_H_
