#ifndef HUIYA_CORE_INC_MOTOR_SAMPLE_H_
#define HUIYA_CORE_INC_MOTOR_SAMPLE_H_
#include <stdbool.h>
#include <stdint.h>

// All calibration is caller supplied, valid for this boot. No motor defaults.
typedef struct {
  float offset_code[3];
  float amps_per_code[3];   // Signed gain includes sensor polarity.
  uint32_t counts_per_rev;  // Quadrature counts, not encoder pulses.
  uint16_t pole_pairs;
  int8_t encoder_sign;       // Exactly +1 or -1.
  uint16_t reference_count;  // Timer count at calibrated electrical offset.
  float electrical_offset_rad;
  uint32_t max_age_us;
  uint32_t max_encoder_gap_us;  // Caller guarantees <32768 counts per gap.
  bool current_calibrated;
  bool angle_calibrated;
} MotorSampleConfig;
typedef struct {
  uint16_t adc[3];
  uint16_t encoder_count;
  uint8_t hall_code;
  uint64_t sampled_us;
  uint32_t generation;
  bool adc_valid;
  bool encoder_valid;
  bool hall_valid;
} MotorSampleInput;
typedef struct {
  float phase_a[3];
  float electrical_angle_rad;  // [0,2*pi), only meaningful if angle_valid.
  int32_t encoder_delta;       // Signed shortest timer delta, never -32768.
  uint8_t hall_code;
  uint64_t sampled_us;
  uint32_t generation;
  bool fresh;
  bool current_valid;
  bool angle_valid;
  bool delta_valid;
  bool hall_valid;  // Code 1..6 only; no sector/sequence calibration implied.
} MotorSampleOutput;
typedef struct {
  MotorSampleConfig config;
  uint32_t mechanical_count;
  uint32_t electrical_count;
  float radians_per_count;
  float normalized_offset_rad;
  uint16_t previous_count;
  uint32_t last_generation;
  uint64_t last_us;
  bool has_sample;
  bool tracking_valid;
  bool initialized;
} MotorSampleState;
// Call at the reference capture, before movement. Changing calibration requires
// reinitialization. An encoder discontinuity requires a new calibrated
// reference.
bool MotorSampleInit(MotorSampleState* state, const MotorSampleConfig* config);
// Pure bounded conversion, no outputs/HAL/RTOS. False means bad arguments or
// stale/replayed input; individual measurement validity is reported separately.
bool MotorSampleStep(MotorSampleState* state, const MotorSampleInput* raw,
                     uint64_t now_us, MotorSampleOutput* output);
#endif
