#ifndef HUIYA_CORE_INC_PANEL_ATTITUDE_H_
#define HUIYA_CORE_INC_PANEL_ATTITUDE_H_

#include <stdbool.h>
#include <stdint.h>

// Relative attitude for the OLED panel sample. A quaternion propagates
// bias-corrected gyro rates (body frame) and is leveled toward the
// accelerometer gravity direction with a Mahony-style proportional feedback,
// so there is no Euler singularity to clamp at handheld orientations. Yaw is
// unobservable by gravity: it stays a relative heading from the run's seed
// orientation, never a compass heading.
typedef struct {
  float accel_g[3];   // sensor axes, gravity ~1 g when stationary
  float gyro_dps[3];  // sensor axes, bias already subtracted by the caller
  uint64_t captured_us;
  bool valid;  // false for a failed/missing acquisition
} PanelAttitudeInput;

typedef struct {
  float roll_deg, pitch_deg, yaw_deg;
  bool valid;  // false until the first accepted sample; reset on bad input
} PanelAttitudeOutput;

// Private state; treat all fields as opaque.
typedef struct {
  float q[4];  // w, x, y, z; body-to-world rotation
  uint64_t last_us;
  bool valid;
} PanelAttitude;

void PanelAttitudeReset(PanelAttitude* state);

// One sample per call; dt comes from the actual captured_us spacing.
// Contract: invalid data or any nonfinite component clears valid until a
// later accepted sample re-seeds from gravity (yaw restarts at 0 then). A
// stale, backwards, or over-max_gap_us spacing invalidates the snapshot;
// the next accepted sample re-seeds gravity and yaw without bridging the hole.
void PanelAttitudeUpdate(PanelAttitude* state, const PanelAttitudeInput* input,
                         uint64_t max_gap_us);

PanelAttitudeOutput PanelAttitudeSnapshot(const PanelAttitude* state);

#endif  // HUIYA_CORE_INC_PANEL_ATTITUDE_H_
