#ifndef HUIYA_CORE_INC_ROUTE_EXCLUSION_H_
#define HUIYA_CORE_INC_ROUTE_EXCLUSION_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { kRouteExclusionMaxIntervals = 128 };
enum {
  kRouteExclusionIgnored = 1u << 0,
  kRouteExclusionDense = 1u << 1,  // Older records only.
  // driven without a marker observation (a missed left reaction
  // would be an unknown Corner candidate to the second run, a missed crossing
  // an unknown neighbour of a recorded one). The only reason matching reads.
  kRouteExclusionAcquisitionGap = 1u << 2,
  // two intervals joined because the table was full; the stretch
  // between them held no reaction.
  kRouteExclusionUnknown = 1u << 3,
  // display only: why the candidate that closed with a left
  // reaction gave no Corner. Merged intervals carry the union of their
  // candidates' bits.
  kRouteExclusionTooLong = 1u << 4,       // An ON span over 60 mm.
  kRouteExclusionShort = 1u << 5,         // No side reached 5 mm.
  kRouteExclusionRightReacted = 1u << 6,  // Right reacted (one point/swing).
  kRouteExclusionCross = 1u << 7,         // The candidate was a Cross.
  kRouteExclusionBeforeStart = 1u << 8,   // Before Start.
  kRouteExclusionReasonMask = (1u << 9) - 1u
};
// Acquisition contract marker_quiet_mm. 0: no left thinning, every left
// marker is a Corner. 300: older records thinned at
// 300 mm; still accepted, their exclusions cover the
// thinned markers. No other value is known.
enum { kRouteMarkerQuietMm = 0, kRouteMarkerQuietOldMm = 300 };
static inline bool RouteMarkerQuietKnown(uint32_t mm) {
  return mm == kRouteMarkerQuietMm || mm == kRouteMarkerQuietOldMm;
}
enum {
  kRouteExclusionDedicated = 1u << 0,
  kRouteExclusionLine = 1u << 1,
  kRouteExclusionObserved = 1u << 0,
  kRouteExclusionUncertain = 1u << 1
};
typedef struct {
  // Absolute primary odometer coordinates, including sensor/width/pose/time
  // uncertainty. Never substitute axle detection distance or plan arc length.
  float begin_m, end_m;
  uint32_t first_row, last_row;  // Primary record correspondence, inclusive.
  uint16_t reasons;
  uint8_t sources, quality;
} RouteExclusionInterval;
typedef struct {
  RouteExclusionInterval* intervals;
  size_t count, capacity;
  uint32_t version, geometry_version, marker_quiet_mm;
  bool complete, sealed;
} RouteExclusion;
typedef enum {
  kRouteExclusionClear,
  kRouteExclusionBlocked,
  kRouteExclusionIncomplete,
  kRouteExclusionInvalid
} RouteExclusionResult;
// what the first run drove without a marker observation, display
// only. Zero it before a run. A gap is one run of consecutive periods without
// a valid acquisition; its distance is the one between the classifier frames
// around it.
typedef struct {
  uint32_t count;           // Gaps.
  float distance_m, max_m;  // All gaps together, and the longest one.
  // Capture state.
  float gap_m;        // Of the present (or latest) gap.
  float last_m;       // Of the last classifier frame.
  uint64_t last_us;   // Its capture time.
  bool open, missed;  // In a gap; a period was missed since that frame.
  bool have_last;
} RouteExclusionGaps;

// Caller owns fixed memory. No I/O, heap, waits, raw waveforms or correction
// events. Add is bounded by 128 intervals; Finalize sorts/merges while stopped.
bool RouteExclusionInit(RouteExclusion* exclusion,
                        RouteExclusionInterval* intervals, size_t capacity);
// Invalid inputs latch incomplete, even if the caller ignores the return
// value; a later successful Add/Finalize does not repair it. A full table does
// not: the two closest intervals are joined to make room, so
// every reaction stays covered and the rest of the course keeps its
// corrections.
bool RouteExclusionAdd(RouteExclusion* exclusion,
                       const RouteExclusionInterval* interval);
void RouteExclusionInvalidate(RouteExclusion* exclusion);
bool RouteExclusionFinalize(RouteExclusion* exclusion, bool capture_complete);
// Full preparation/import validation, including sorted disjoint intervals.
// Completeness is separate: valid incomplete records remain viewable.
bool RouteExclusionValidate(const RouteExclusion* exclusion);
// O(log N), inclusive uncertainty bounds in SOURCE coordinates. Input must
// have passed Validate and remain immutable throughout matching.
RouteExclusionResult RouteExclusionCheck(const RouteExclusion* exclusion,
                                         float source_begin_m,
                                         float source_end_m);
// The same, for the intervals with any of these reasons only. Also steps over
// the intervals inside the range that have none of them.
RouteExclusionResult RouteExclusionCheckReasons(const RouteExclusion* exclusion,
                                                float source_begin_m,
                                                float source_end_m,
                                                uint16_t reasons);

#endif  // HUIYA_CORE_INC_ROUTE_EXCLUSION_H_
