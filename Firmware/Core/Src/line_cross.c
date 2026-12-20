#include "line_cross.h"

#include <math.h>
#include <stddef.h>

static const float kMicroseconds = 1000000;
static const uint8_t kReacquireFrames = 2;

bool LineCrossInit(LineCross* s, const LineCrossConfig* c) {
  if (s == NULL || c == NULL || !isfinite(c->straight_m) ||
      c->straight_m <= 0 || !isfinite(c->clear_m) || c->clear_m <= 0 ||
      !isfinite(c->max_distance_m) || c->max_distance_m <= c->clear_m ||
      !isfinite(c->max_entry_yaw_rad_s) || c->max_entry_yaw_rad_s <= 0 ||
      !isfinite(c->heading_kp) || c->heading_kp <= 0 ||
      !isfinite(c->max_yaw_rad_s) || c->max_yaw_rad_s <= 0 ||
      !isfinite(c->distance_tolerance_m) || c->distance_tolerance_m < 0 ||
      c->distance_tolerance_m >= c->clear_m || c->max_duration_us == 0 ||
      c->max_gap_us == 0) {
    return false;
  }
  *s = (LineCross){.config = *c, .initialized = true};
  return true;
}

// The hold's time limit. A clock gone back before the hold began also ends
// it: the time since the hold began can no longer be measured.
static bool TimedOut(const LineCross* s, uint64_t now) {
  return now < s->began_us || now - s->began_us >= s->config.max_duration_us;
}

static void Expire(LineCross* s) {
  s->active = false;
  s->expired = true;
  s->good_frames = 0;
  s->yaw_rad_s = 0;
}

// fresh=false: the control step has no new optical pair. Time, distance, gyro
// and the hold still advance; the old pair is not counted again as line
// evidence and cannot open a hold.
static bool Step(LineCross* s, bool fresh, bool wide, bool line_valid,
                 bool acquisition_valid, float distance, float yaw,
                 uint64_t now) {
  if (s == NULL || !s->initialized) {
    return false;
  }
  // data integrity is counted, never a fault.
  // An invalid acquisition is no line evidence; a step whose motion is not
  // finite changes nothing but the end of a hold by time; a step whose time
  // does not move forward is used with no time passing; a long step and a
  // reversal continue (the furthest distance is kept).: a hold always
  // ends by its time limit, whatever the steps are.
  if (!acquisition_valid) {
    ++s->invalid_steps;
    fresh = false;
    wide = false;
    line_valid = false;
  }
  if (!isfinite(distance) || !isfinite(yaw)) {
    ++s->invalid_steps;
    if (s->active && TimedOut(s, now)) {
      Expire(s);
    }
    return true;
  }
  const bool in_order = !s->have_frame || now > s->now_us;
  if (!in_order) {
    ++s->disordered_steps;
  } else if (s->have_frame && now - s->now_us > s->config.max_gap_us) {
    ++s->late_steps;
  }
  const float dt =
      s->have_frame && in_order ? (float)(now - s->now_us) / kMicroseconds : 0;
  if (!s->have_frame) {
    s->yaw_history[0] = s->yaw_history[1] = yaw;
  }
  const float a = s->yaw_history[0], b = s->yaw_history[1];
  const float entry_yaw = fmaxf(fminf(a, b), fminf(fmaxf(a, b), yaw));
  s->yaw_history[0] = b;
  s->yaw_history[1] = yaw;
  if (!s->have_frame || fabsf(entry_yaw) > s->config.max_entry_yaw_rad_s ||
      distance + s->config.distance_tolerance_m < s->previous_m) {
    s->quiet_from_m = distance;
  }
  s->previous_m = s->have_frame ? fmaxf(distance, s->previous_m) : distance;
  s->have_frame = true;
  if (in_order) {
    // A pair whose time went back is used with no time passing; the base
    // stays at the last forward time so the next pair does not integrate
    // the same span twice.
    s->now_us = now;
  }
  if (fresh && s->expired && !wide && line_valid) {
    if (++s->good_frames >= kReacquireFrames) {
      s->expired = false;
    }
  } else if (fresh && s->expired) {
    s->good_frames = 0;
  }
  if (fresh && !s->active && !s->expired && wide &&
      distance - s->quiet_from_m >= s->config.straight_m) {
    s->active = true;
    s->began_m = distance;
    s->began_us = now;
    s->angle_rad = 0;
    s->good_frames = 0;
    ++s->count;
  } else if (s->active) {
    s->angle_rad += yaw * dt;
  }
  if (s->active) {
    if (!isfinite(s->angle_rad) || TimedOut(s, now) ||
        distance - s->began_m >= s->config.max_distance_m) {
      Expire(s);
      return true;
    }
    if (fresh && !wide && line_valid) {
      if (s->good_frames < kReacquireFrames) {
        ++s->good_frames;
      }
    } else if (fresh) {
      s->good_frames = 0;
    }
    if (distance - s->began_m >= s->config.clear_m &&
        s->good_frames >= kReacquireFrames) {
      s->active = false;
    }
  }
  s->yaw_rad_s = s->active ? fmaxf(-s->config.max_yaw_rad_s,
                                   fminf(s->config.max_yaw_rad_s,
                                         -s->config.heading_kp * s->angle_rad))
                           : 0;
  return true;
}

bool LineCrossStep(LineCross* s, bool wide, bool line_valid,
                   bool acquisition_valid, float distance, float yaw,
                   uint64_t now) {
  return Step(s, true, wide, line_valid, acquisition_valid, distance, yaw, now);
}

bool LineCrossHold(LineCross* s, bool acquisition_valid, float distance,
                   float yaw, uint64_t now) {
  return Step(s, false, false, false, acquisition_valid, distance, yaw, now);
}

bool LineCrossDiscardObservation(LineCross* s) {
  if (s == NULL || !s->initialized) {
    return false;
  }
  s->good_frames = 0;
  return true;
}

bool LineCrossPastStripe(const LineCross* s) {
  return s != NULL && s->initialized && s->active &&
         s->previous_m - s->began_m >= s->config.clear_m;
}
