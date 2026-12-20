// Tuning run: reference generation, the
// VelocityStep connection, end decisions and the log record for one control
// period. Portable C with no hardware, RTOS or clock: the adapter owns time and
// supplies inputs. Only compiled into the TUNING=1 image.
#ifndef HUIYA_CORE_INC_TUNE_MOVE_H_
#define HUIYA_CORE_INC_TUNE_MOVE_H_
#include <stdbool.h>
#include <stdint.h>

#include "line_steer.h"
#include "tune_log.h"
#include "velocity.h"

typedef struct {
  float ff_drag, ff_friction, ff_gain, ff_mass, ff_yaw_inertia;  // body.*
  float speed_ki, speed_kp, yaw_ki, yaw_kp;                      // body.*
  float accel, decel, distance, distance_limit, line_distance, speed,
      time_limit, track, yaw_accel, yaw_rate, yaw_time;  // tune.*
  float iq_limit_a;                                      // motor.iq_limit
  // line.*, run kind 4 only.
  float line_filter_time, line_lead_limit, line_lead_time, line_lookahead_min,
      line_max_curvature, line_max_yaw;
  // wheel.radius, both wheels. Not in the log's parameter block
  // (TuneParamsPack keeps its 26 values and the tune_log.py format).
  float wheel_radius;
} TuneParams;
// TuneParams has wheel_radius; Tests/tune_ab_test.c also builds the
// older tree, whose fixed radius was 0.014 m.
#define TUNE_PARAMS_WHEEL_RADIUS 1

// The operator's line calibration (UI LineCal, RAM only) for run kind 4,
// copied once when the run is requested: physical ON-OFF deltas of the 16
// line channels, CH0 at the right, and the line colour of the course.
typedef struct {
  float black_delta[HUIYA_LINE_CHANNELS], white_delta[HUIYA_LINE_CHANNELS];
  bool calibrated;
  bool black_line;
} TuneLineCalibration;

typedef enum {
  kTuneRejectNone = 0,
  kTuneRejectParams,    // Non-finite or outside what the controller accepts.
  kTuneRejectDistance,  // Above tune.distance_limit, or no cruise for Fwd+Yaw.
  kTuneRejectTime,      // Planned duration does not fit tune.time_limit.
  kTuneRejectBusy,      // A run in progress, or a READ holding the log.
  kTuneRejectLineCal,   // Run kind 4 without a completed line calibration.
  kTuneRejectLineIq,    // Run kind 4 with motor.iq_limit above 0.8 A.
} TuneReject;

// Validated plan for one run; the adapter passes it to TuneMoveStart.
typedef struct {
  TuneParams params;
  TuneRunKind kind;
  float distance_m;      // Forward kinds: effective distance after scaling.
  float peak_m_s;        // Forward kinds: trapezoid or triangle peak.
  float duration_s;      // Reference duration, without settle.
  float peak_wheel_m_s;  // Largest commanded wheel speed, for the speed trip.
  // Hardware-side total stop: time_limit + 1 s + the longest brake from the
  // peak wheel speed, at most 9 s.
  uint32_t deadline_ms;
  LineSteerConfig line;  // Run kind 4: calibrated sensors and line.* values.
} TunePlan;

// Kinds 1 to 3; scale multiplies tune.distance (the 0.60 m menu entry uses 2).
// Kind 4 needs the calibration: TuneMovePlanLine. Pure.
TuneReject TuneMovePlan(const TuneParams* params, TuneRunKind kind, float scale,
                        TunePlan* plan);
// Kind 4, "T:Line": tune.line_distance at tune.speed. The
// plan, its 0.1 s capture window and the settle must fit tune.time_limit less
// 0.5 s, so the 0.5 s record after an abnormal stop still fits the log. Pure.
TuneReject TuneMovePlanLine(const TuneParams* params,
                            const TuneLineCalibration* calibration,
                            TunePlan* plan);
// The fixed model values plus these parameters; false never drives.
bool TuneMoveVelocityConfig(const TuneParams* params, VelocityConfig* config);

// The newest completed optical pair the sensor task published, as the control
// step read it this period (possibly the same pair as before). Run kind 4.
typedef struct {
  uint32_t generation;  // Pair number; a new pair has a larger one.
  int32_t age_us;       // Control step time minus completion; < 0 is future.
  uint16_t off[HUIYA_LINE_CHANNELS], on[HUIYA_LINE_CHANNELS];
  bool present;   // A pair has been published since boot.
  bool complete;  // All 20 channels of both phases finished.
} TuneLineInput;

typedef struct {
  float left_rad_s, right_rad_s;  // Mechanical wheel speed, vehicle forward +.
  float gyro_rad_s;               // Body yaw, left turn +, bias corrected.
  uint32_t period_us;             // Real time since the previous step.
  float left_iq_meas_a, right_iq_meas_a;  // Vehicle frame, FOC's measured Iq.
  float bus_v;                            // Latest battery sample FOC used.
  uint16_t encoder_count[2];              // Raw counters, read this period.
  int8_t body_sign[2];            // Encoder count direction to vehicle forward.
  bool wheels_fresh, gyro_fresh;  // Adapter's raw-cycle age checks.
  bool actuator_limited;          // FOC saturation or Iq clamp since last step.
  bool permit;                    // drive_permitted of the input table.
  bool stop_request;              // Local button or UI stop.
  uint8_t stop_presses;           // Presses so far; a new one while braking
                                  // turns the bridges Off.
  bool output_active;             // Bridge still driving; false after a trip.
  TuneEndReason output_end;       // Why output stopped, when !output_active.
  TuneLineInput line;             // Run kind 4 only.
} TuneMoveInput;

typedef struct {
  TuneLogRecord record;
  float left_iq_a, right_iq_a;  // Vehicle frame; meaningful when drive is true.
  TunePhase phase;
  TuneEndReason reason;  // Valid once inhibit or done is set.
  bool drive;            // Publish these currents this period.
  bool inhibit;          // Stop both bridges now (normal or abnormal end).
  bool done;             // Run and post-record finished: finish the log.
  bool abnormal;
  bool line_accepted;  // Kind 4: this period accepted a new pair.
} TuneMoveOutput;

typedef enum {
  kTuneStateIdle = 0,
  kTuneStateRun,
  kTuneStatePost,
  kTuneStateDone,
} TuneMoveState;

typedef struct {
  TunePlan plan;
  Velocity velocity;
  TuneMoveState state;
  TunePhase phase;
  TuneEndReason reason;
  bool abnormal;
  uint32_t steps, post_steps;
  uint64_t elapsed_us;  // Real run time; also the controller's clock.
  uint32_t settled_us, post_us;
  float speed_ref, accel_ref, yaw_ref, yaw_accel_ref;
  float yaw_expected_rad;  // Integral of yaw_ref.
  float yaw_elapsed_s;     // Time the yaw rectangle has run.
  bool yaw_started, yaw_finished;
  float distance_m[2], peak_m[2];
  uint16_t previous_count[2];
  float post_speed_m_s[2];
  bool have_counts;
  // Run kind 4.
  LineSteer steer;
  float gyro_heading_rad;      // Integral of the measured yaw rate since start.
  float peak_average_m;        // Largest average travel, for the body reverse.
  float travelled_m;           // Encoder travel since the last LineSteerTrack.
  float line_curvature_per_m;  // Held between accepted pairs, for the log.
  uint64_t line_accepted_us, line_captured_us;  // Run clock of the last pair.
  uint32_t line_generation;           // Newest pair seen, accepted or not.
  uint32_t line_pairs, line_refused;  // Accepted and refused new pairs.
  uint8_t line_following;             // Consecutive pre-launch pairs following.
  bool line_seen, line_have_pair;
  // a controlled stop after a non-fault end. brake_reason is
  // the end reason reported once still (or at the deadline, then Off).
  bool braking, brake_encoder_yaw, brake_held;
  uint64_t still_deadline_us,
      off_deadline_us;  // Same two deadlines as RunStop.
  uint32_t still_us;    // Time still so far.
  TuneEndReason brake_reason;
  // Result page values.
  float max_speed_error_m_s, final_speed_m_s;
} TuneMove;

// Velocity reinitialized here, with the bridges confirmed not yet driven by it.
bool TuneMoveStart(TuneMove* move, const TunePlan* plan);
// One control period, nominally every 1 ms. period_us reports the real gap:
// time limits, references and the log follow it, and a gap above the
// controller's 2 ms step limit stops the run as stale. Always fills output.
void TuneMoveStep(TuneMove* move, const TuneMoveInput* input,
                  TuneMoveOutput* output);
// The log's parameter block: the body.*, line.* and tune.* values in registry
// name order, f32 little-endian. False (out untouched) for a null argument.
bool TuneParamsPack(const TuneParams* params,
                    uint8_t out[TUNE_LOG_PARAM_BYTES]);
// CRC-32 of that block, as Software/tools/tune_log.py param_crc recomputes it
// from the registry; 0 for a null argument.
uint32_t TuneParamsCrc(const TuneParams* params);
// Real run time to the line clock: the first period is 1 s on it, so a pair
// completed up to 2 ms before the start still has a positive time.
uint64_t TuneMoveLineClockUs(const TuneMove* move);
#endif  // HUIYA_CORE_INC_TUNE_MOVE_H_
