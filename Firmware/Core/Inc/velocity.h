#ifndef HUIYA_CORE_INC_VELOCITY_H_
#define HUIYA_CORE_INC_VELOCITY_H_
#include <stdbool.h>
#include <stdint.h>

#include "route_force.h"
#include "slip_limit.h"

typedef enum {
  kVelocityNoFault,
  kVelocityInvalidInput,
  kVelocityInvalidSample,
  kVelocityTimingFault,
  kVelocityNotReady
} VelocityFault;
typedef enum {
  // Preserve the requested force/yaw ratio when either wheel saturates.
  kVelocityScaleBoth,
  // Keep feasible yaw torque; use remaining wheel force for translation.
  kVelocityPreserveYaw
} VelocityAllocation;
typedef struct {
  float track_m;
  float left_radius_m;
  float right_radius_m;
  float left_kt_nm_a;  // Wheel torque per phase-peak Iq; direct drive.
  float right_kt_nm_a;
  float speed_kp;  // N / (m/s).
  float speed_ki;  // N / m.
  float yaw_kp;    // N m / (rad/s).
  float yaw_ki;    // N m / rad.
  float antiwindup_per_s;
  float current_limit_a;
  uint32_t period_us;
  uint32_t max_step_us;
  uint32_t max_sample_age_us;
  VelocityAllocation allocation;  // Zero keeps the original ratio policy.
  float mass_kg;  // Model estimate, independent of measured velocity.
  float drag_n_s_m;
  float feedforward_gain;  // 0 disables FF; 1 applies the whole model below.
  // Force independent of speed, whole body, opposing each wheel's direction
  // (N). Half per wheel, so turning in place also needs a torque.
  float friction_n;
  float yaw_inertia_kg_m2;  // Yaw FF: inertia * yaw acceleration reference.
  float stop_settle_m_s;   // Both wheels and reference below this: no steering.
  float stop_hold_m_s, stop_hold_rad_s;  // Quiet thresholds; tune on hardware.
} VelocityConfig;
typedef struct {
  float speed_ref_m_s;
  float
      acceleration_ref_m_s2;  // Signed command ramp; never encoder derivative.
  float yaw_ref_rad_s;
  float yaw_acceleration_ref_rad_s2;  // Signed command ramp, like the force one.
  float left_rad_s;  // Encoder-derived mechanical wheel speed, forward +.
  float right_rad_s;
  float gyro_rad_s;  // Body yaw, left turn +; mount/bias corrected.
  uint64_t command_us;
  uint64_t encoder_us;
  uint64_t gyro_us;
  bool command_valid;
  bool encoder_valid;
  bool gyro_valid;
  bool actuator_limited;  // Inner-loop voltage/current saturation; freeze Ki.
  bool drive_permitted;   // Current-boot calibration and external safety gate.
  bool enable;
  bool stopping;  // Final stop; steering stays active during normal braking.
  bool brake_force_priority;  // Goal braking with line steering only.
  // Optional body-speed estimate; raw wheels remain required for wheel safety
  // and terminal stop. Its timestamp is independent of encoder freshness and
  // cannot regress among accepted estimates until control is disabled.
  float body_speed_m_s;
  uint64_t body_speed_us;
  bool use_body_speed;
  const RouteForceModel* force_model;  // Optional normal X tracking envelope.
} VelocityInput;
typedef struct {
  float speed_m_s;
  float speed_error_m_s;
  float yaw_error_rad_s;
  float requested_force_n;
  float feedforward_force_n;
  float feedforward_yaw_nm;
  float feedback_force_n;
  float requested_yaw_nm;
  float applied_force_n;  // Feasible allocation, not measured force.
  float applied_yaw_nm;
  float left_iq_a;
  float right_iq_a;
  bool saturated;  // Current allocation or slip limiting by the body PI.
  // Final torque cap applied; both PI tracking terms use it.
  bool slip_limited;
  bool enabled;
  bool holding;
  VelocityFault fault;
} VelocityOutput;
typedef struct {
  VelocityConfig config;
  float force_integral_n;
  float yaw_integral_nm;
  uint64_t last_us;
  uint64_t command_us;
  uint64_t encoder_us;
  uint64_t gyro_us;
  uint64_t body_speed_us;
  bool has_step;
  bool has_body_speed;
  bool stop_held;
  bool was_stopping;
  bool had_brake_force_priority;
  bool initialized;
  VelocityFault fault;
  // the last good output, repeated for one held period.
  VelocityOutput last_output;
  bool held_last;       // The last enabled period was held.
  uint32_t held_steps;  // Held periods since Init (record only).
} Velocity;

typedef struct {
  const SlipLimitConfig* config;
  SlipLimitState* state;
  const SlipLimitInput* evidence;
  SlipLimitOutput* output;
} VelocitySlipControl;

// Caller owns state. No heap, hardware or RTOS dependency. Init clears fault;
// only reinitialize when drive outputs are confirmed disabled.
bool VelocityInit(Velocity* state, const VelocityConfig* config);
// Wheel portion of terminal settling. Adapters using a body estimate must
// additionally require its magnitude below stop_settle_m_s, as Step does.
// Uses measured wheel speeds. Quiet output is not a parked brake.
bool VelocityStopSettling(const Velocity* state, float speed_ref_m_s,
                          float left_rad_s, float right_rad_s);
// Conservative straight acceleration/braking envelope after reserving a
// fraction of each wheel's force for steering. Ignores braking drag assistance.
// A nonpositive result means this model cannot support the requested envelope.
float VelocityAccelerationLimit(const VelocityConfig* config,
                                float max_speed_m_s, float steering_reserve);
// Yaw acceleration with each wheel at the current limit in opposite
// directions, rad/s^2. Zero when the model (inertia included) is incomplete.
float VelocityYawAccelerationLimit(const VelocityConfig* config);
// First step uses configured period; later steps use monotonic elapsed time.
// A period later than max_step_us, a sample older than max_sample_age_us, a
// future sample or a sample clock that went back is held, not a fault:
// one held period repeats the last good output, a longer run
// gives zero currents (still enabled), and the next good period controls.
// Only the timing checks hold; the other failures still latch and return
// disabled zero currents: a non-finite value or a broken slip contract
// (InvalidInput), a command, encoder or gyro marked invalid (InvalidSample),
// and no drive permission (NotReady). Disable resets integrals
// but never clears a fault. Adapter MUST honor enabled, not just zero Iq.
// Feed one coherent left/right pair to FOC. This API provides no IRQ locking.
bool VelocityStep(Velocity* state, const VelocityInput* input, uint64_t now_us,
                  VelocityOutput* output);
// Explicit opt-in, same-step post-allocation slip cap. The adapter supplies an
// independently qualified body prediction in evidence; wheel/gyro/request/time
// fields are replaced with this validated Velocity sample and allocated torque.
// Config track must exactly match Velocity geometry, and its maximum torque
// cannot exceed either wheel's Kt*current_limit. Invalid limiter contracts
// are invalid inputs; mere slip suspicion/missing prediction never faults.
// Final Iq, applied force/yaw and BOTH PI anti-windup tracking terms agree.
// Ordinary Ki freezes only when a cap actually reduces allocated torque.
// Disabled limiter preserves original Velocity behavior exactly. Caller owns
// limiter Init and resets it only with drive inhibited, including each run.
bool VelocityStepWithSlip(Velocity* state, const VelocityInput* input,
                          uint64_t now_us, const VelocitySlipControl* slip,
                          VelocityOutput* output);
#endif  // HUIYA_CORE_INC_VELOCITY_H_
