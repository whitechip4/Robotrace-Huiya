#include "line_steer.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

bool LineSteerInit(LineSteer* s, const LineSteerConfig* config) {
  if (s == NULL || config == NULL || !isfinite(config->recovery_speed_m_s) ||
      config->recovery_speed_m_s <= 0) {
    return false;
  }
  // In place, not through a local LineSteer: that would put about 1 KB on the
  // control task's stack. A failed init leaves the steering uninitialized.
  const LineSteerConfig c = *config;  // config may point into *s.
  memset(s, 0, sizeof(*s));
  s->config = c;
  if (!LineTrackInit(&s->track, &c.track) ||
      !LineFollowInit(&s->follower, &c.follow, &c.response) ||
      !YawReferenceInit(&s->reference, &c.yaw)) {
    return false;
  }
  s->initialized = true;
  return true;
}

bool LineSteerTrack(LineSteer* s, const LineFrame* frame, uint64_t now_us,
                    float travelled_m, LineTrackCrossing crossing) {
  if (s == NULL || !s->initialized) {
    return false;
  }
  return LineTrackStep(&s->track, frame, now_us, travelled_m, crossing,
                       &s->tracked);
}

bool LineSteerLossExpired(const LineSteer* s, uint64_t now_us) {
  // loss_active, not recovering: edge following keeps a valid steering point
  // and is never a loss.
  return s != NULL && s->initialized && s->track.loss_active &&
         now_us >= s->track.recovery_started_us &&
         now_us - s->track.recovery_started_us >= s->track.config.recovery_us;
}

float LineSteerSpeedLimit(const LineSteer* s, float requested_m_s) {
  if (s == NULL || !s->initialized || !s->tracked.recovering) {
    return requested_m_s;
  }
  return fminf(requested_m_s, s->config.recovery_speed_m_s);
}

bool LineSteerCommand(LineSteer* s, const LineSteerCommandInput* in, float dt_s,
                      LineSteerCommandOutput* out) {
  if (out == NULL) {
    return false;
  }
  *out = (LineSteerCommandOutput){0};
  if (s == NULL || !s->initialized || in == NULL) {
    return false;
  }
  const LineTrackOutput* t = &s->tracked;
  // The Course Lab primary order: measured excludes inferred points,
  // re-capture and crossing hold; settling switches to the secondary mix with
  // no line so the yaw reference returns to the zero path curvature.
  const bool measured = in->drive_permitted && t->observation.valid &&
                        !t->recovering && !in->crossing;
  (void)LineFollowStep(&s->follower, t->x_m, t->y_m, t->valid, measured,
                       in->speed_m_s, in->path_curvature_per_m,
                       t->observation.captured_us, in->line_fresh,
                       &out->steering);
  const bool no_line = in->no_line && !in->settling;
  const bool crossing = in->crossing && !no_line;
  const float line_request = crossing       ? in->crossing_yaw_rad_s
                             : in->settling ? out->steering.correction_rad_s
                                            : out->steering.primary_rad_s;
  const YawReferenceInput request = {
      .speed_ref_m_s = in->speed_m_s,
      .curvature_per_m = in->settling ? 0 : in->path_curvature_per_m,
      .line_rad_s = line_request + in->line_bias_rad_s,
      .mode = in->settling || no_line ? kYawSecondary : kYawPrimary,
      .line_valid = !in->settling && !no_line &&
                    (crossing || (t->valid && out->steering.valid)),
      .enable = in->drive_permitted};
  const bool ok = YawReferenceStep(&s->reference, &request, dt_s, &out->yaw);
  out->valid = ok && out->yaw.valid;
  out->yaw_rad_s = out->valid ? out->yaw.yaw_rad_s : 0;
  return out->valid;
}
