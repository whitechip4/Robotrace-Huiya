#ifndef HUIYA_CORE_INC_ODOMETRY_H_
#define HUIYA_CORE_INC_ODOMETRY_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kOdometryNoFault,
  kOdometryInvalidInput,
  kOdometryInvalidSample,
  kOdometryTimingFault,
  kOdometrySequenceFault,
  kOdometryNumericFault,
  kOdometryStaleSample  // Record only: ordered input, too old to record.
} OdometryFault;

typedef struct {
  float
      gyro_bias_rad_s;  // Known calibration; this module does not estimate it.
  uint32_t max_step_us;
  uint32_t max_sample_age_us;
  // (the coordinate pose only; false keeps the latch): a stale,
  // invalid or non-finite sample is not integrated and does not latch, and
  // a long step is integrated over its actual interval. The pose is held
  // and the next good sample continues it from the last good one.
  bool skip_bad_samples;
} OdometryConfig;

typedef struct {
  float encoder_distance_m;  // Cumulative signed axle-center encoder distance.
  float gyro_rad_s;          // Measured body Z; left turn positive.
  uint64_t captured_us;      // Coherent snapshot time, not recorder call time.
  uint64_t encoder_us;
  uint64_t gyro_us;
  uint32_t generation;  // Every snapshot, modulo 2^32; no skipped frames.
  bool encoder_valid;
  bool gyro_valid;
} OdometryInput;

typedef struct {
  float distance_m;
  float x_m;          // Local axle frame: first pose is (0, 0, 0).
  float y_m;          // Forward X, left Y; no course/global coordinates.
  float heading_rad;  // Unwrapped measured heading.
  float gyro_rad_s;   // Bias-corrected measurement at this snapshot.
  uint64_t captured_us;
  uint32_t generation;
  bool valid;
  OdometryFault fault;
} OdometryOutput;

typedef struct {
  OdometryConfig config;
  OdometryInput previous;
  OdometryOutput output;
  double x_m;
  double y_m;
  double heading_rad;
  uint64_t last_call_us;
  bool initialized;
  bool have_sample;
  bool have_call;
  OdometryFault fault;
  // skip_bad_samples (record only): the skipped calls, the last one's kind,
  // and the skipped calls since the last good sample (its generation step).
  uint32_t skipped_samples;
  uint32_t gap_calls;
  OdometryFault last_skip;
} Odometry;

// Caller-owned state, no hardware, allocation, waiting or I/O. Failed Init
// leaves state untouched. Reinitialize explicitly to discard a broken route.
bool OdometryInit(Odometry* state, const OdometryConfig* config);
// Feed each ordered coherent snapshot once. Fresh held sensor values are
// allowed; exact duplicate snapshots are no-ops. Missing/backward snapshots,
// stale/future/invalid measurements and arithmetic overflow latch failure
// (with skip_bad_samples, a stale, invalid or non-finite sample and a long
// step do not: see OdometryConfig).
// Integrates gyro by trapezoid over snapshot time and encoder displacement by
// midpoint heading with sinc arc correction. Latest-value snapshot alignment
// is an approximation: the adapter owns timestamp coherence and calibration.
bool OdometryStep(Odometry* state, const OdometryInput* input, uint64_t now_us,
                  OdometryOutput* output);
// The recorder skips missing or late samples. Other faults still latch.
bool OdometryRecordStep(Odometry* state, const OdometryInput* input,
                        uint64_t now_us, OdometryOutput* output);

#endif  // HUIYA_CORE_INC_ODOMETRY_H_
