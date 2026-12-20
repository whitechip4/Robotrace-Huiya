#ifndef HUIYA_CORE_INC_MOTOR_ANGLE_CAL_H_
#define HUIYA_CORE_INC_MOTOR_ANGLE_CAL_H_
#include <stdbool.h>
#include <stdint.h>

#include "motor_hall_edge.h"
enum { kMotorAngleCalPoints = 25 };
enum {
  kMotorAngleCalMotion = 1,
  kMotorAngleCalHall = 2,
  kMotorAngleCalSlope = 4,
  kMotorAngleCalResidual = 8,
  kMotorAngleCalHysteresis = 16,
  kMotorAngleCalSamples = 32
};
typedef struct {
  float target_rad, encoder_mean, residual_rad, hall_vote_fraction;
  float phase_mean_a[3], field_mean_rad, field_magnitude_a,
      field_angle_error_rad;
  uint16_t encoder_span;
  int8_t approach;
  uint8_t hall_code, hall_mask;
  uint32_t samples, invalid_hall_samples;
  bool persistent_invalid_hall;
} MotorAngleCalPoint;
typedef struct {
  int32_t encoder;
  uint32_t elapsed_us;
  uint8_t from_code, to_code;
  int8_t approach;
  bool direction_uncertain;
} MotorAngleCalTransition;
typedef struct {
  uint32_t count, quality_flags, capture_revision;
  uint32_t transition_count, hall_sequence_errors, hall_period_errors;
  MotorAngleCalTransition transitions[96];
  uint16_t reference_count;
  int8_t encoder_sign;
  float pole_pairs_estimate, electrical_offset_rad, rms_rad, max_residual_rad,
      max_hysteresis_rad, closure_rad;
  uint8_t hall_mask;
  bool passed;
  MotorAngleCalPoint points[kMotorAngleCalPoints];
} MotorAngleCalReport;
typedef struct {
  uint32_t point_index, completed;
  float target_rad;
  bool done, passed;
  uint32_t quality_flags;
} MotorAngleCalProgress;
typedef struct {
  uint32_t counts_per_rev, move_us, hold_us, collect_us, minimum_samples;
  uint16_t expected_pole_pairs, maximum_span;
  float slope_tolerance, maximum_rms_rad, maximum_residual_rad,
      maximum_hysteresis_rad;
} MotorAngleCalConfig;
typedef struct {
  MotorAngleCalConfig config;
  MotorAngleCalReport report;
  MotorAngleCalProgress progress;
  MotorHallEdge hall_edge;
  uint64_t entered_us, previous_us, invalid_since_us;
  int32_t encoder, minimum_encoder, maximum_encoder, last_hall_encoder;
  int64_t encoder_sum;
  float phase_sum[3];
  uint32_t phase_samples;
  uint32_t votes[8], invalid_total, sample_count;
  uint8_t hall_candidate, stable_hall, forward_next[8], forward_previous[8];
  uint64_t hall_candidate_us, started_us;
  uint16_t previous_count;
  bool initialized, moving, invalid_active, persistent_invalid;
} MotorAngleCal;
// Quality gates are supplied validation criteria, not claimed motor accuracy.
bool MotorAngleCalInit(MotorAngleCal* state, const MotorAngleCalConfig* config,
                       uint64_t now_us, uint16_t encoder_count);
// Bounded ISR start on a freshly initialized state; no report clear/copy.
bool MotorAngleCalStart(MotorAngleCal* state, uint64_t now_us,
                        uint16_t encoder_count);
// Hall is an independent coarse check. No assumed Hall wiring permutation.
// Quality failures collect all points; invalid arguments/tracking fail at once.
bool MotorAngleCalStep(MotorAngleCal* state, uint64_t now_us,
                       uint16_t encoder_count, uint8_t hall_code,
                       const float phase_a[3], MotorAngleCalProgress* progress);
// Task context only, after the adapter inhibits outputs.
bool MotorAngleCalAnalyze(MotorAngleCal* state);
#endif
