#ifndef HUIYA_CORE_INC_GROUND_MOVE_H_
#define HUIYA_CORE_INC_GROUND_MOVE_H_
#include <stdbool.h>
#include <stdint.h>
typedef enum {
  kGroundMoveIdle,
  kGroundMoveDrive,
  kGroundMoveBrake,
  kGroundMoveDone,
  kGroundMoveFault
} GroundMovePhase;
typedef enum {
  kGroundMoveNoReason,
  kGroundMoveStopped,
  kGroundMoveDistanceLimit,
  kGroundMovePermit,
  kGroundMoveInvalidInput,
  kGroundMoveStale,
  kGroundMoveTiming,
  kGroundMoveMismatch,
  kGroundMoveReverse
} GroundMoveReason;
typedef struct {
  uint32_t counts_per_rev, timeout_us, max_age_us, quiet_us;
  float radius_m, max_speed_m_s, accel_m_s2, decel_m_s2, limit_m,
      brake_margin_m;
  float correction_gain_s, correction_limit_m_s, difference_limit_m,
      reverse_limit_m;
  float terminal_reference_m_s, quiet_speed_m_s;
  int8_t encoder_sign[2];  // Raw encoder to BODY-forward sign, includes angle
                           // calibration sign.
} GroundMoveConfig;
extern const GroundMoveConfig kGroundMoveDefaultConfig;
typedef struct {
  uint16_t encoder_count[2];
  float speed_m_s[2];  // BODY-forward speed from actual motor samples.
  uint64_t sampled_us;
  uint32_t generation;
  bool valid, permit;
} GroundMoveInput;
typedef struct {
  GroundMovePhase phase;
  GroundMoveReason reason;
  float reference_m_s[2], distance_m[2], remaining_m, base_reference_m_s,
      correction_m_s;
  bool off, terminal_stop;
} GroundMoveOutput;
typedef struct {
  GroundMoveConfig config;
  GroundMoveOutput output;
  uint64_t started_us, last_us, last_sample_us, quiet_since_us;
  uint16_t previous_count[2];
  int32_t counts[2];
  uint32_t generation;
  float meters_per_count, stop_distance_factor;
  bool initialized, quiet;
} GroundMove;
bool GroundMoveInit(GroundMove* state, const GroundMoveConfig* config);
bool GroundMoveStart(GroundMove* state, const GroundMoveInput* input,
                     uint64_t now_us);
// Common1kHz owner reads both encoders freshly, then applies both signed
// references through MotorBench external-target input. off MUST inhibit BOTH.
bool GroundMoveStep(GroundMove* state, const GroundMoveInput* input,
                    uint64_t now_us, GroundMoveOutput* output);
#endif
