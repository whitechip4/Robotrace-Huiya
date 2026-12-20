#ifndef HUIYA_CORE_INC_LINE_CROSS_H_
#define HUIYA_CORE_INC_LINE_CROSS_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  float straight_m, clear_m, max_distance_m;
  float max_entry_yaw_rad_s, heading_kp, max_yaw_rad_s;
  float distance_tolerance_m;
  // max_gap_us: checked at Init only; a later step is no fault since Issue
  // (RunBoard counts late periods). Kept so the config stays the same.
  uint32_t max_duration_us, max_gap_us;
} LineCrossConfig;

typedef struct {
  LineCrossConfig config;
  float previous_m, quiet_from_m, began_m, angle_rad, yaw_rad_s;
  float yaw_history[2];
  uint64_t now_us, began_us;
  uint8_t good_frames;
  uint32_t count;
  bool initialized, have_frame, active, fault, expired;
  // counted only, never a fault (`fault` is no longer
  // set). invalid: acquisition invalid or distance/yaw not finite (only the
  // hold's time limit is checked); disordered: time not after the last step
  // (used with no time passing); late: a step over max_gap_us.
  uint32_t invalid_steps, disordered_steps, late_steps;
} LineCross;

bool LineCrossInit(LineCross* crossing, const LineCrossConfig* config);
// Fast control-side crossing guard. Integrates only measured gyro while active
// to hold entry heading. No map or ground-truth pose. Release requires encoder
// clearance AND two fresh normal line observations. Expiry releases the
// override without reacquisition; the owner's existing continuous-loss clock
// still runs. No reentry is allowed until a normal line has actually been
// reacquired.
// Entry qualification uses a causal three-record median to reject isolated
// gyro outliers. Heading hold continues integrating the measured gyro.
bool LineCrossStep(LineCross* crossing, bool wide, bool line_valid,
                   bool acquisition_valid, float distance_m, float yaw_rad_s,
                   uint64_t captured_us);
// Same control-clock step when no new optical pair arrived (a repeat): time,
// gyro integration, expiry and the encoder clearance advance, but the old
// pair is not counted again toward the two fresh normal observations and
// cannot open a hold.
bool LineCrossHold(LineCross* crossing, bool acquisition_valid,
                   float distance_m, float yaw_rad_s, uint64_t now_us);
// The optical context is unknown: the fresh normal observations counted so far are dropped,
// so release and re-entry again need two new ones. A hold in progress, its
// heading and the control-clock state stay (the hold is the safe side).
// false: not initialized.
bool LineCrossDiscardObservation(LineCross* crossing);
// True while a hold is active and the last step was clear_m or more past its
// start: computed from the existing state only. false: not initialized.
bool LineCrossPastStripe(const LineCross* crossing);

#endif  // HUIYA_CORE_INC_LINE_CROSS_H_
