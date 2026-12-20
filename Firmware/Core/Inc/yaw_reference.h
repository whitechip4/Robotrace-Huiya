#ifndef HUIYA_CORE_INC_YAW_REFERENCE_H_
#define HUIYA_CORE_INC_YAW_REFERENCE_H_
#include <stdbool.h>

typedef enum { kYawPrimary, kYawSecondary } YawMode;
typedef struct {
  float line_gain;         // Secondary correction multiplier, >= 0.
  float line_limit_rad_s;  // Secondary correction magnitude, >= 0.
  float line_slew_rad_s2;  // Secondary correction slew, > 0.
  float max_yaw_rad_s;     // Final command magnitude, > 0.
  float max_step_s;
} YawReferenceConfig;
typedef struct {
  float speed_ref_m_s;
  float curvature_per_m;
  float line_rad_s;  // Primary: complete yaw command; secondary: residual only.
  YawMode mode;
  bool line_valid;  // Primary requires usable steering. Secondary false removes
                    // correction and retains path yaw; no course-out detection.
  bool enable;
} YawReferenceInput;
typedef struct {
  float path_rad_s;
  float line_requested_rad_s;  // After gain, before limits.
  float line_rad_s;            // After magnitude and slew limits.
  float yaw_rad_s;             // Final bounded sum.
  bool limited;
  bool valid;
} YawReferenceOutput;
typedef struct {
  YawReferenceConfig config;
  float correction_rad_s;
  YawMode mode;
  bool initialized;
} YawReference;

// Invalid configuration leaves state unchanged. Configure while drive is off.
bool YawReferenceInit(YawReference* state, const YawReferenceConfig* config);
// No I/O or waits. Disable/failure clears correction and output validity.
// A mode change starts secondary correction from zero. Failure is not latched
// here; the supervising controller must revoke drive and manage recovery.
bool YawReferenceStep(YawReference* state, const YawReferenceInput* input,
                      float dt_s, YawReferenceOutput* output);
#endif  // HUIYA_CORE_INC_YAW_REFERENCE_H_
