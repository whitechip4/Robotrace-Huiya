#ifndef HUIYA_CORE_INC_MOTOR_CAL_H_
#define HUIYA_CORE_INC_MOTOR_CAL_H_
#include "motor_angle_cal.h"
#include "motor_hall_edge.h"
#include "motor_sample.h"
enum {
  kMotorCalWords = 32,
  kMotorCalDirections = 2,
  kMotorCalEdges = 6,
  kMotorCalRestoreTimeoutUs = 30000000
};
typedef struct {
  uint32_t side, counts_per_rev, pole_pairs, wiring_revision, profile_crc;
} MotorCalIdentity;
typedef struct {
  float angle_rad, width_rad;
  uint8_t to_code;
  uint16_t samples;
} MotorCalEdge;
typedef struct {
  MotorCalIdentity identity;
  uint32_t generation, capture_revision;
  int8_t encoder_sign;
  float rms_rad, max_residual_rad, hysteresis_rad;
  MotorCalEdge edges[2][6];  // direction0=positive motor axis;1=negative.
                             // from_code=index+1.
} MotorCalRecord;
// Task-only builder/codec. Failure leaves destination unchanged. No old encoder
// reference is persisted. Journal CRC/atomicity and registry merge belong to
// owner.
bool MotorCalBuild(MotorCalRecord* record, const MotorAngleCalReport* report,
                   const MotorCalIdentity* identity, uint32_t generation);
bool MotorCalValidate(const MotorCalRecord* record,
                      const MotorCalIdentity* expected);
bool MotorCalEncode(const MotorCalRecord* record,
                    uint32_t words[kMotorCalWords]);
bool MotorCalDecode(MotorCalRecord* record,
                    const uint32_t words[kMotorCalWords],
                    const MotorCalIdentity* expected);
typedef enum {
  kMotorCalRestoreEmpty,
  kMotorCalRestoreCollecting,
  kMotorCalRestoreReady,
  kMotorCalRestoreFault
} MotorCalRestorePhase;
typedef enum {
  kMotorCalRestoreOk,
  kMotorCalRestoreInvalidRecord,
  kMotorCalRestoreInput,
  kMotorCalRestoreStale,
  kMotorCalRestoreTracking,
  kMotorCalRestoreTimeout,
  kMotorCalRestoreInvalidHall,
  kMotorCalRestoreUncertain,
  kMotorCalRestoreReversed,
  kMotorCalRestoreWrongEdge,
  kMotorCalRestoreInconsistent
} MotorCalRestoreReason;
typedef struct {
  uint64_t sampled_us;
  uint32_t generation;
  uint16_t encoder_count;
  uint8_t hall_code;
  bool valid;
} MotorCalRestoreInput;
typedef struct {
  MotorCalRestorePhase phase;
  MotorCalRestoreReason reason;
  uint32_t accepted_edges, distinct_edges;
  int8_t direction;
  float span_rad, residual_rad;
  MotorSampleConfig calibration;
} MotorCalRestoreOutput;
typedef struct {
  MotorCalRecord record;
  MotorCalRestoreOutput output;
  MotorHallEdge hall;
  uint64_t started_us, last_us, last_sample_us;
  uint32_t generation;
  int32_t encoder;
  uint16_t previous_count;
  float first_offset, min_offset, max_offset;
  double sine_sum, cosine_sum;
  bool initialized;
} MotorCalRestore;
// No output enable is exposed. Three distinct consistent edges in one direction
// are required. Reversal/error resets collection; tracking/time faults latch.
bool MotorCalRestoreInit(MotorCalRestore* state, const MotorCalRecord* record,
                         const MotorCalIdentity* expected,
                         const MotorCalRestoreInput* input, uint64_t now_us);
bool MotorCalRestoreStep(MotorCalRestore* state,
                         const MotorCalRestoreInput* input, uint64_t now_us,
                         MotorCalRestoreOutput* output);
#endif
