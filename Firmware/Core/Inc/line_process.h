#ifndef HUIYA_CORE_INC_LINE_PROCESS_H_
#define HUIYA_CORE_INC_LINE_PROCESS_H_
#include <stdbool.h>
#include <stdint.h>

#define HUIYA_LINE_CHANNELS 16
typedef struct {
  float x_m;
  float y_m;  // Body frame: forward X, left Y. CH0..15, ascending Y.
  float black_delta;
  float white_delta;  // Calibrated ON-OFF ADC counts, white > black.
} LineChannel;
typedef struct {
  LineChannel channel[HUIYA_LINE_CHANNELS];
  float threshold;  // Subtract from normalized reflection before weighting.
  float min_peak;
  float min_weight;
  float max_width_m;
  uint16_t saturation_count;  // Detect raw ADC saturation before calibration.
  uint32_t max_age_us;        // Age of a pair at its use.
  // Black line on a white floor: black_delta/white_delta stay the physical
  // calibration, and the clipped reflection r becomes 1 - r once, so every
  // consumer of the reflection reads line strength in either polarity.
  bool black_line;
} LineProcessConfig;
// Longest capture-time gap between two consecutive pairs that keeps the
// temporal evidence of LineMarker:
// up to two missing pairs at 1 kHz with the period jitter. Provisional until
// the robot's repeat and skip rate is measured (F5). Separate from
// max_age_us, which bounds a pair's age at its use and is part of the line
// calibration identity.
enum { kLineMaxPairGapUs = 4000 };
typedef struct {
  uint16_t off[HUIYA_LINE_CHANNELS];
  uint16_t on[HUIYA_LINE_CHANNELS];
  uint16_t off_mask;
  uint16_t on_mask;
  uint32_t off_id;
  uint32_t on_id;
  uint64_t
      captured_us;     // Completed pair's acquisition timestamp, not read time.
  bool off_before_on;  // Acquisition layer verified OFF/settle/ON sequence.
  bool all_channels_complete;  // Includes the four marker channels upstream.
} LineFrame;
typedef enum {
  kLineOk,
  kLineBadInput,
  kLineBadCalibration,
  kLineIncomplete,
  kLineStale,
  kLineSaturated,  // Saturated points prevent a position measurement.
  kLineLost,
  kLineAmbiguous,
  kLineEdge
} LineStatus;
typedef struct {
  float reflection[HUIYA_LINE_CHANNELS];
  float x_m;
  float y_m;  // Observed forward line point; NOT axle lateral error.
  float weight;
  float peak;
  float width_m;
  uint16_t saturation_mask;  // Either phase at/above the rail.
  uint16_t unknown_mask;     // Saturation leaves the reflection uncertain.
  uint16_t bridged_mask;     // Unknown points between above-threshold points.
  uint32_t generation;
  uint64_t captured_us;
  LineStatus status;
  bool valid;
} LineObservation;
static inline bool LinePointConnected(const LineObservation* raw, unsigned i,
                                      float threshold) {
  return raw->reflection[i] > threshold || (raw->bridged_mask & (1U << i));
}

// Unknown points out to the physical edge cannot establish a measured end.
static inline int LineGroupEdge(uint16_t unknown, int first, int last) {
  const unsigned right = (1U << first) - 1U;
  const unsigned left = UINT16_MAX & ~((1U << (last + 1)) - 1U);
  const bool at_right = (unknown & right) == right;
  const bool at_left = (unknown & left) == left;
  return (int)at_left - (int)at_right;
}

// Stateless, portable processing of one completed pair. No ADC/LED control.
// False invalidates position; diagnostics may remain. Never invent a center
// for lost, clipped or multiple lines. Markers are excluded from the centroid.
bool LineProcess(const LineProcessConfig* config, const LineFrame* frame,
                 uint64_t now_us, LineObservation* output);
#endif  // HUIYA_CORE_INC_LINE_PROCESS_H_
