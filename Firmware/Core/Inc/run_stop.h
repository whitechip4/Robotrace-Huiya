#ifndef HUIYA_CORE_INC_RUN_STOP_H_
#define HUIYA_CORE_INC_RUN_STOP_H_

// The stop state machine of a run: Running -> Braking -> Holding -> Off
// with a normal or abnormal result. The first braking reason latches t_req
// and v_req once and fixes D_still and D_off; later reasons only change the
// result. The advanced Core can supply stillness and hold for a normal Goal.
// RunStop owns all protections and deadlines. Pure; no I/O.
//
// a normal Goal stop is done once it is
// fully still. The hold keeps the wheels braked (excited) for t_hold from the
// FIRST stillness so the buzzer can sound before the output goes off; moving
// again in that time never restarts the count. An abnormal stop still needs
// t_hold of continuous stillness.

#include <stdbool.h>
#include <stdint.h>

#include "run_policy.h"

typedef enum {
  kRunStopRunning,
  kRunStopBraking,  // Speed target 0, not yet still once.
  kRunStopHolding,  // Still at least once; counts the hold.
  kRunStopOff       // Output off. Only the next RunStopInit leaves it.
} RunStopState;

typedef enum {
  kRunStopNone,
  // Reason values are wire-stable. The masks in run_stop.c classify them;
  // Reverse cuts and ImuStale brakes. Goal alone is normal.
  kRunStopGoal,
  // Not judged again while braking or holding (a stop causes them); counted.
  kRunStopLineLost,
  kRunStopOptics,  // No accepted optical pair for 500 ms.
  kRunStopNoProgress,
  // Not raised since (without Start the run goes on); the
  // value is kept so the reason numbers stay the same.
  kRunStopNoStart,
  kRunStopDistanceLimit,
  kRunStopTimeLimit,
  kRunStopReverse,  // cannot trust wheel control; immediate Off.
  kRunStopButton,
  kRunStopSupervisorBrake,  // The supervisor's Abort that may brake.
  kRunStopMarkerLatch,      // The section 4.2 latch, capture failures too.
  kRunStopGateFault,        // RunGate's own faults (overrun, rollback, ...).
  // Motor/feedback reasons (ImuStale is brakeable using wheel feedback).
  kRunStopWheelStale,
  kRunStopImuStale,       // No IMU sample this run: wheel yaw.
  kRunStopControlLate,    // Unused: late is counted.
  kRunStopSupervisorCut,  // The supervisor's Abort that cannot brake.
  kRunStopFocProtection,  // Current and drive protection, the FOC trip.
  kRunStopFocDeadline,    // FocRun's run_us.
  kRunStopInvalidInput,   // Non-finite input or the clock going back.
  // How a stop ended (off_reason only).
  kRunStopStillMissed,  // D_still passed before the first stillness.
  kRunStopHoldMissed,   // D_off passed before the hold completed.
  kRunStopHoldDone,     // The hold of the result's class completed.
  kRunStopReasonCount
} RunStopReason;

#define RUN_STOP_BIT(reason) ((uint32_t)1U << (unsigned)(reason))

enum {
  // D_off's allowance after D_still (kept from the former 2 s Goal hold, so
  // the brake budget B and FocRun's run_us do not change). Not a hold time.
  kRunStopGoalHoldUs = 2000000,
  // t_hold of every stop: a normal Goal from its first stillness (the buzzer
  // sounds in it, the wheels braked), an abnormal one continuous.
  kRunStopFaultHoldUs = 200000,
  kRunStopBrakeDelayUs = 50000,
  kRunStopMarginUs = 500000,
  kRunStopOffDelayUs = 50000,
  // Not advancing: under 10 mm in 2 s while the speed target is at least
  // 0.2 m/s, not judged in the first 100 ms (the capture window).
  kRunStopProgressWindowUs = 2000000,
  kRunStopCaptureWindowUs = 100000,
};
// the control task (run_board) alone counts an IMU
// gap into a brake. It opens at a gyro receipt 5 ms old (or no usable sample)
// and closes only after kRunStopImuBackUs of good samples in a row. A gap that
// lasts kRunStopImuGraceUs ('s window, unchanged) brakes the run
// on wheel speed. The motor side cuts only after that grace and the brake
// budget's ceiling without one Ready, and closes its gap on one Ready.
enum {
  kRunStopImuGraceUs = kRunStopBrakeDelayUs + kRunStopMarginUs +
                       kRunStopFaultHoldUs + kRunStopOffDelayUs +
                       kRunStopMarginUs,
  kRunStopImuBackUs = 100000,
};
// B's fixed part (RunPolicyFocLimits) is exactly these terms.
_Static_assert(kRunStopBrakeDelayUs + kRunStopMarginUs + kRunStopGoalHoldUs +
                       kRunStopOffDelayUs + kRunStopMarginUs ==
                   kRunPolicyBrakeFixedUs,
               "B's fixed part");
_Static_assert(kRunStopReasonCount <= 32, "reasons fit a 32-bit mask");

extern const float kRunStopProgressM;         // 10 mm.
extern const float kRunStopProgressTargetMS;  // 0.2 m/s.
extern const float kRunStopStillWheelMS;      // 5 mm/s, each wheel.
extern const float kRunStopStillYawRadS;      // 0.02 rad/s.

typedef struct {
  uint64_t now_us;         // The run clock from T0.
  float wheel_m_s[2];      // Left and right wheel speeds.
  float yaw_rad_s;         // Stop evidence (RunGate's 20 ms low-pass).
  float distance_m;        // Left-right mean distance from T0.
  float speed_target_m_s;  // SpeedProfile's output.
  float goal_brake_time_s;  // Expected moving time at a normal second Goal.
  float start_m;           // Distance of Start, read when start_seen.
  bool start_seen;
  bool second_press;  // Second button press of this run: Off while stopping.
  bool core_still, core_done;  // Only for the advanced normal Goal.
  uint32_t reasons;   // RUN_STOP_BIT of each reason found outside.
  RunStopReason core_reason;  // Advanced Goal, route guard or line loss.
} RunStopInput;

typedef struct {
  RunPolicy policy;
  RunStopState state;
  bool initialized, have_step;
  bool normal;            // The result's class once braking has started.
  bool still;             // Holding: the stillness holds in this period.
  bool have_first_still;  // first_still_us is set (Holding was entered).
  bool progress_armed;
  bool core_stop;  // Core owns braking; for a normal Goal it also owns hold.
  RunStopReason request_reason;  // The reason that started braking.
  RunStopReason fault_reason;    // The first abnormal reason, if any.
  RunStopReason off_reason;      // What turned the output off.
  uint32_t fault_reasons;  // All abnormal reasons, including concurrent ones.
  float v_req_m_s;
  float progress_m;
  uint64_t now_us, t_req_us, still_deadline_us, off_deadline_us, off_us;
  uint64_t still_since_us, first_still_us, progress_us;
  uint32_t ignored;  // Periods with a reason not judged while stopping.
} RunStop;

// False for a missing or unusable policy. The policy is copied and fixed.
bool RunStopInit(RunStop* stop, const RunPolicy* policy);
// Longest normal Goal ramp, leaving the existing response, hold and Off
// margins.
float RunStopGoalBrakeTimeLimit(const RunPolicy* policy, float entry_m_s);
// One control period, judged in the order of section 1.3: (1) a reason that
// cannot brake, (2) D_still and D_off, (3) new braking reasons, (4) the hold.
// A missing input is invalid input. Returns the state after the period.
RunStopState RunStopStep(RunStop* stop, const RunStopInput* input);

#endif  // HUIYA_CORE_INC_RUN_STOP_H_
