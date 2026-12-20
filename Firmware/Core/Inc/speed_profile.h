#ifndef HUIYA_CORE_INC_SPEED_PROFILE_H_
#define HUIYA_CORE_INC_SPEED_PROFILE_H_
#include <stdbool.h>

typedef struct {
  float accel_m_s2;  // Increasing speed magnitude, both directions.
  float decel_m_s2;  // Decreasing magnitude, including reversal to zero.
  float max_step_s;
} SpeedProfileConfig;
typedef struct {
  SpeedProfileConfig config;
  double speed_m_s;  // Retain sub-float increments between updates.
  bool initialized;
} SpeedProfile;
typedef struct {
  float speed_m_s;
  float acceleration_m_s2;  // Mean reference acceleration over this step.
  bool limited;
  bool reversing;  // This step is braking toward zero for a sign change.
  bool valid;
} SpeedProfileOutput;

// Initialize only while the caller has inhibited drive. Seed with a valid
// measured speed at enable; reinitialization is an explicit discontinuity.
bool SpeedProfileInit(SpeedProfile* state, const SpeedProfileConfig* config,
                      float initial_speed_m_s);
// One nonblocking step. Reversal reaches zero before accelerating in the next
// call (remaining time in the zero-crossing step is discarded). Invalid input
// leaves state unchanged and clears output; caller must inhibit drive on false.
// No stop-distance planning, actual-acceleration guarantee or fault latch.
bool SpeedProfileStep(SpeedProfile* state, float target_m_s, float dt_s,
                      SpeedProfileOutput* output);
#endif  // HUIYA_CORE_INC_SPEED_PROFILE_H_
