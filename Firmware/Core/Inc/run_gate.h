#ifndef HUIYA_CORE_INC_RUN_GATE_H_
#define HUIYA_CORE_INC_RUN_GATE_H_

#include "marker.h"

typedef enum {
  kGateSeekingStart,
  kGateRunning,
  kGateClearing,
  kGateBraking,
  kGateHolding,
  kGateDone,
  kGateFault
} RunGatePhase;

typedef enum {
  kGateNoFault,
  kGateInvalidInput,
  kGateTimingFault,
  kGateReverseFault,
  kGateEventFault,
  kGateOverrun,
  kGateRollback,
  // and (a), the section 4.2 latch of
  // a braking stop before the Goal is taken.
  kGateEventExpired,  // A Gate event older than max_event_age_us.
  kGateSequenceGap,   // An event ID that is not the previous one + 1.
  kGateCaptureLost    // A dropped marker group (RunGateCaptureLost).
} RunGateFault;

// the 6.523 m shared-marker course permits 16 laps
// at k = 0.05, so at most 15 candidates may be passed.
enum { kRunGoalSkipMax = 15 };

typedef struct {
  float min_gate_spacing_m;
  float clear_goal_m;  // Rear body extent + position margin, from marker plane.
  float stop_limit_m;  // Area length - front body extent - position margin.
  float stopped_speed_m_s, stopped_yaw_rad_s;
  float distance_tolerance_m;
  uint32_t hold_us, max_step_us, max_event_age_us;
} RunGateConfig;

typedef struct {
  RunGateConfig config;
  RunGatePhase phase;
  RunGateFault fault;
  float start_m, goal_m, previous_m;
  float stop_yaw_rad_s;  // 20ms low-pass, stop evidence ONLY; raw yaw
                         // unchanged.
  uint64_t now_us, hold_us;
  uint32_t last_event_id, gates;
  // correction events (Corner, Cross, Rejected) taken past
  // max_event_age_us, and any expired event once the Goal is taken.
  // (a): capture losses after the Goal is taken. Counted only.
  uint32_t expired_events, losses_after_goal;
  uint8_t goal_skip_remaining;
  bool initialized : 1;
  bool have_step : 1;
  bool stop_requested : 1;
  bool have_stop_yaw : 1;
  bool last_event_passed_gate : 1;  // Classification of last_event_id.
  bool hold_from_first_still : 1; // on the advanced path.
  bool brake_now : 1;               // Second-run practice setting.
  // data integrity, counted only (none
  // of these stops). invalid: the caller's valid false or an invalid event;
  // nonfinite: distance/speed/yaw not finite (that step's motion unused);
  // disordered: now not after the last step (unused); late: a step later
  // than max_step_us; reversals: distance behind the furthest by more than
  // distance_tolerance_m before braking (the furthest is kept); sequence
  // gaps: an event ID other than the previous + 1 (still used); malformed:
  // an event of unknown kind or position (not used) or with odd times (used).
  uint32_t invalid_steps, nonfinite_steps, disordered_steps, late_steps;
  uint32_t reversals, sequence_gaps, malformed_events;
  // losses_before_goal: RunGateCaptureLost before the Goal; rollbacks:
  // braking steps whose distance went back below clear_goal_m past the Goal.
  uint32_t losses_before_goal, rollbacks;
} RunGate;

typedef struct {
  uint32_t gates;  // 0: neither, 1: Start only, 2: both.
  int32_t start_mm, goal_mm;
} RunGateDistances;

// For the result log: positions adopted by the gate, before course progress
// correction. The caller reads them at the end of the run.
RunGateDistances RunGateDistancesMm(const RunGate* run);

extern const float kRunGateStopYawTimeConstantS;

bool RunGateInit(RunGate* run, const RunGateConfig* config);
// Geometry-free run segment supervisor. Only accepted right marker events
// advance start/goal. Caller applies stop_requested through a deceleration
// profile, keeps line following, and must check real body/area constraints.
// Abort/drive disable belongs to the owner; never reuse this state for a new
// run.
// Stop confirmation uses a 20ms gyro low-pass seeded by the first usable
// sample, updated with actual Step dt. This does not alter control/marker yaw,
// or the speed/distance limits. With hold_from_first_still the speed input
// is the larger absolute wheel speed, and the hold runs from first stillness.
// After an overrun, only the yaw evidence and its clock keep updating for
// the stop owner, with the same finite motion requirements. The step keeps
// reporting the latched gate fault.
//
// missing/invalid data, timing errors, reversals, an ID
// that skips, and a late event never fail (kGateInvalidInput,
// kGateTimingFault, kGateReverseFault, kGateEventFault, kGateSequenceGap and
// kGateEventExpired are no longer produced); they are counted (see the
// counters above) and the step continues. A late or out-of-sequence Gate is
// still adopted (Start and Goal lean toward not missing). A dropped marker
// group and a rollback after the Goal are counted too (kGateCaptureLost and
// kGateRollback are no longer produced). The only fault left is
// kGateOverrun.
bool RunGateStep(RunGate* run, const MarkerEvent* event, float distance_m,
                 float speed_m_s, float yaw_rad_s, uint64_t now_us, bool valid);
// (a): a marker group was dropped, so a Gate may be
// missing. `id` is the event ID the drop notice consumed (the background's
// drop result), or 0 when it consumed none (the control's full forward
// queue drops before IDs are given).: it never stops the
// run; before the Goal it is counted in losses_before_goal, after it in
// losses_after_goal, and it only consumes its ID (a later one than the
// last). Call it in the period the drop is known, before that period's
// RunGateStep (called after, a loss in a Goal period counts as after the
// Goal). false: not initialized, or an Overrun fault before.
bool RunGateCaptureLost(RunGate* run, uint32_t id);

#endif  // HUIYA_CORE_INC_RUN_GATE_H_
