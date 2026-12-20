#ifndef HUIYA_CORE_INC_ROUTE_RECORD_H_
#define HUIYA_CORE_INC_ROUTE_RECORD_H_

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "odometry.h"

// Compile-time allocation limits of the primary record. Every later capacity (plan, path, shifts, visibility, width
// work, query index, guard) is tied to these by _Static_assert in
// route_memory.c, so only the record itself can run out of room.
#define HUIYA_ROUTE_POINTS 8192
#define HUIYA_ROUTE_EVENTS 512
// Event rows are stored in 16 bits by the transport formats.
_Static_assert(HUIYA_ROUTE_POINTS <= 65535, "Record rows must fit 16 bits");

static const uint32_t kRouteLineMeasured = 1u << 0;
static const uint32_t kRouteLineAmbiguous = 1u << 1;
static const uint32_t kRouteLineRecovering = 1u << 2;
static const uint32_t kRouteLineHeld = 1u << 3;
static const uint32_t kRouteLineMissing = 1u << 4;
static const uint32_t kRouteLineStale = 1u << 5;
static const uint32_t kRouteLineRepeated = 1u << 6;
static const uint32_t kRouteLineInvalid = 1u << 7;

// Recording interval floor: keeps the follow (64 segments, +-0.12 m) and guard
// (128 segments, +-0.24 m) windows at about half of their limit. The actual
// points are checked again by RouteRecordAcceptable.
static const float kRouteRecordMinIntervalM = .0075f;
static const float kRouteRecordMaxIntervalM = .01f;
// Largest distance between neighbouring points, the same at record time,
// load time and in the path builder.
static const float kRouteRecordMaxGapM = .1f;

// Line-point encoding contract. The line point is stored as the angle on the R60 sensor circle about
// the axle origin and the inward offset of the weighted centre from it:
//   angle code a: int16 -32767..32767, phi = a * (pi/2)/32767; -32768 unused.
//   inset code u: u8 0..255, delta = u * 0.02 mm (0..5.10 mm).
//   decode: x = (R - delta) cos(phi), y = (R - delta) sin(phi).
// Every point whose Measured bit is set (0x01, 0x41 included) is encoded; the
// raw angle must lie in [-pi/2, pi/2] and the raw inset in [-0.02, 5.10] mm,
// checked BEFORE rounding. Anything else (non-finite, out of range) clears
// Measured and sets kRouteLineInvalid, with zero codes. Points without
// Measured store zero codes.
static const double kRouteLineRadiusM = .06;
static const double kRouteLineHalfPi = 1.5707963267948966;
static const int16_t kRouteLineAngleCodeMax = 32767;
static const double kRouteLineInsetStepM = 2e-5;
static const double kRouteLineInsetMinM = -2e-5;
static const double kRouteLineInsetMaxM = 255 * 2e-5;

static inline double RouteLineAngleStepRad(void) {
  return kRouteLineHalfPi / kRouteLineAngleCodeMax;
}
// false: not representable (non-finite or out of range); codes untouched.
static inline bool RouteLineEncode(float x_m, float y_m, int16_t* angle_code,
                                   uint8_t* inset_code) {
  if (!isfinite(x_m) || !isfinite(y_m)) {
    return false;
  }
  const double angle = atan2((double)y_m, (double)x_m);
  const double inset = kRouteLineRadiusM - hypot((double)x_m, (double)y_m);
  if (!(fabs(angle) <= kRouteLineHalfPi) || !(inset >= kRouteLineInsetMinM) ||
      !(inset <= kRouteLineInsetMaxM)) {
    return false;
  }
  // The checks above bound the rounded codes to -32767..32767 and 0..255.
  *angle_code = (int16_t)round(angle / RouteLineAngleStepRad());
  *inset_code = (uint8_t)round(fmax(inset, 0) / kRouteLineInsetStepM);
  return true;
}
static inline void RouteLineDecode(int16_t angle_code, uint8_t inset_code,
                                   float* x_m, float* y_m) {
  const float radius =
      (float)(kRouteLineRadiusM - (double)inset_code * kRouteLineInsetStepM);
  const float angle = (float)((double)angle_code * RouteLineAngleStepRad());
  *x_m = radius * cosf(angle);
  *y_m = radius * sinf(angle);
}

typedef enum {
  kRouteArmed,
  kRouteRunning,
  kRouteGoal,
  kRouteComplete,
  kRouteInvalid
} RouteRecordPhase;

typedef enum {
  kRouteNoFault,
  kRouteInvalidInput,
  kRouteOdometryFault,
  kRouteTimingFault,
  kRouteReversed,  // Kept for the numbering; no longer raised.
  kRoutePointOverflow,
  kRouteEventOverflow,
  kRouteEventFault,
  kRouteAborted,
  kRoutePointGap,     // Neighbouring points farther than kRouteRecordMaxGapM.
  kRouteNotAccepted,  // RouteRecordAcceptable refused the finished record.
} RouteRecordFault;

typedef enum {
  kRouteStart,
  kRouteCorner,
  kRouteCross,
  kRouteFinish,
  // Same physical Cross, qualified by the shared four-pulse/main-line anchor
  // model. Legacy Cross events are never promoted during load or matching.
  kRouteCrossAnchor,
  kRoutePassedGate  // Position recorded for practice; not a correction anchor.
} RouteEventKind;

typedef struct {
  float interval_m;            // From LAST ACTUAL stored point, never a grid.
  float distance_tolerance_m;  // Encoder roundoff only, not reverse travel.
  uint32_t max_pose_age_us;
  uint32_t max_line_age_us;
} RouteRecordConfig;

typedef struct {
  OdometryOutput pose;
  float line_x_m;  // Front sensor point relative to axle, not global X/Y.
  float line_y_m;
  uint64_t line_us;
  uint32_t line_generation;
  uint32_t line_flags;  // Measured/ambiguous/recovering/held/missing/invalid.
} RouteFrame;

// 24 bytes, no padding. A transport/Flash format must
// serialize fields explicitly; this struct is not a packed binary persistence
// format. The line point is encoded by the contract above.
typedef struct {
  uint32_t elapsed_us;
  float distance_m;
  float x_m;
  float y_m;
  float heading_rad;
  int16_t line_angle_code;
  uint8_t line_inset_code;
  uint8_t flags;
} RoutePoint;

// Decoded line point of a stored point (sensor frame, relative to the axle).
static inline void RoutePointLine(const RoutePoint* point, float* x_m,
                                  float* y_m) {
  RouteLineDecode(point->line_angle_code, point->line_inset_code, x_m, y_m);
}
// Store a line point by the contract: false (Measured cleared, Invalid set,
// zero codes) when it is not representable. Test fixtures and host tools.
static inline bool RoutePointSetLine(RoutePoint* point, float x_m, float y_m) {
  if (RouteLineEncode(x_m, y_m, &point->line_angle_code,
                      &point->line_inset_code)) {
    return true;
  }
  point->line_angle_code = 0;
  point->line_inset_code = 0;
  point->flags =
      (uint8_t)((point->flags & ~kRouteLineMeasured) | kRouteLineInvalid);
  return false;
}

typedef struct {
  RouteEventKind kind;
  uint32_t id;       // Accepted marker ID, strictly increasing.
  float position_m;  // Marker plane incl. sensor offset; NOT axle.
  uint64_t detected_us;
  uint64_t confirmed_us;
} RouteEventInput;

typedef struct {
  RouteEventKind kind;
  uint32_t id;
  float position_m;
  float
      snapshot_distance_m;  // Latest pose when event was linked, not detection.
  uint32_t detected_elapsed_us;
  uint32_t confirmed_elapsed_us;
  uint32_t snapshot_elapsed_us;
  uint32_t row_index;  // Latest recorded pose at/before detection time.
} RouteEvent;

// Why RouteRecordAcceptable refused a record (first failed item).
typedef enum {
  kRouteAcceptOk,
  kRouteAcceptInput,         // NULL record or arrays.
  kRouteAcceptConfig,        // Interval 7.5..10 mm, tolerance, ages, contract.
  kRouteAcceptPointCount,    // 3..HUIYA_ROUTE_POINTS, within capacity.
  kRouteAcceptPoint,         // Bounds, time order, distance order, origin.
  kRouteAcceptGap,           // Neighbour distance above kRouteRecordMaxGapM.
  kRouteAcceptLine,          // Line-point encoding contract.
  kRouteAcceptEventCount,    // 2..HUIYA_ROUTE_EVENTS, within capacity.
  kRouteAcceptEvent,         // Kinds, IDs, rows, times, positions, goal.
  kRouteAcceptFollowWindow,  // An actual follow window above 64 segments.
  kRouteAcceptGuardWindow,   // An actual guard window above 128 segments.
} RouteAcceptReason;

typedef struct {
  RouteRecordConfig config;
  RoutePoint* points;
  RouteEvent* events;
  size_t point_capacity;
  size_t event_capacity;
  size_t point_count;
  size_t event_count;
  uint64_t origin_us;
  uint64_t last_call_us;
  RouteFrame latest;
  float start_m;
  float goal_m;
  float furthest_m;
  uint64_t start_detected_us;
  uint64_t goal_detected_us;
  uint32_t last_event_id;
  uint32_t last_line_generation;
  uint32_t pose_skips;  // Missing or late observations before the Goal.
  RouteRecordPhase phase;
  RouteRecordFault fault;
  // The acceptance item that refused the record (kRouteNotAccepted at
  // RouteRecordFinalize, or a refused RouteLoad); kRouteAcceptOk otherwise.
  RouteAcceptReason accept_reason;
  bool initialized;
  bool have_frame;
  bool have_call;
  bool have_line_record;
  bool complete;  // Eligible RAM candidate, not proof of Flash persistence.
} RouteRecord;

// Fixed upper-case token of a reason for the status text ("POINT", "GAP").
const char* RouteAcceptReasonName(RouteAcceptReason reason);

// Initialize/arm BEFORE driving to retain approach data before delayed start
// confirmation. Caller owns separate fixed buffers; neither is overwritten.
// No hardware, I/O, allocation or waits. Failed Init leaves state untouched.
// Refuses an interval outside 7.5..10 mm and capacities above
// HUIYA_ROUTE_POINTS / HUIYA_ROUTE_EVENTS.
bool RouteRecordInit(RouteRecord* record, const RouteRecordConfig* config,
                     RoutePoint* points, size_t point_capacity,
                     RouteEvent* events, size_t event_capacity);
// Store first point, then once when distance >= interval since last stored
// point. Late calls never interpolate or backfill. Duplicate latest line data
// is permitted and flagged. Invalid/stale line data never becomes measured 0.
// A pose behind the furthest by more than the tolerance is skipped like a
// stale one; kRouteReversed is no longer raised. Invalid
// odometry, a gap above kRouteRecordMaxGapM or overflow invalidates the whole
// RAM candidate. The line point is encoded by the
// contract above when it is stored.
bool RouteRecordStep(RouteRecord* record, const RouteFrame* frame,
                     uint64_t now_us);
// Start/finish must be accepted RunGate transitions, corner/cross accepted
// Marker events. No geometry may synthesize them. Detection and confirmation
// retain distinct times/distances; snapshot fields expose background delay.
// Finish forces the latest ACTUAL pose as a
// bracket beyond the detected goal and freezes point acquisition.
bool RouteRecordAddEvent(RouteRecord* record, const RouteEventInput* event,
                         uint64_t now_us);
// Normal finish is eligible only after RunGate done AND actual drive disable,
// and only when RouteRecordAcceptable accepts the record (otherwise the
// record is invalidated with kRouteNotAccepted). Incomplete/faulted/aborted
// routes cannot be sealed for Flash or planning.
bool RouteRecordFinalize(RouteRecord* record, bool run_done,
                         bool drive_disabled);
void RouteRecordAbort(RouteRecord* record);

// The record acceptance contract, checked before a
// record is published as complete at every entry: RouteRecordFinalize and
// RouteLoad (Flash, the diagnostic upload, the plan bench, the Simulator and
// CSV imports). An accepted record never fails a later stage for capacity:
// point count, events and 16-bit rows, neighbour gaps, the line-point
// encoding, the configuration, and the follow and guard windows counted on
// the ACTUAL points the way route_follow.c and route_guard.c count them. O(n)
// over the points, no writes. reason may be NULL.
bool RouteRecordAcceptable(const RouteRecord* record,
                           RouteAcceptReason* reason);

// Capacity status for the first-run result and the UART status:
// used/capacity every run, a warning above 90 %,
// and full when the record was invalidated by an overflow.
typedef struct {
  uint32_t points, point_capacity, events, event_capacity;
  uint32_t point_percent, event_percent;  // floor(100 * used / capacity).
  bool points_warning, events_warning;    // Used above 90 % of capacity.
  bool points_full, events_full;          // Overflowed: record invalid.
  RouteAcceptReason accept_reason;        // Refused by the contract: why.
} RouteRecordStatus;
bool RouteRecordGetStatus(const RouteRecord* record, RouteRecordStatus* status);
// Fixed one-line text of the status, e.g. "REC P 6105/8192 74% E 120/512 23%
// OK" (WARN above 90 %, FULL after an overflow), followed by " REFUSED
// <reason>" when the acceptance contract refused the record (e.g. "... OK
// REFUSED POINT"). Returns the length written without the terminator, 0 if it
// does not fit.
size_t RouteRecordStatusText(const RouteRecordStatus* status, char* text,
                             size_t size);

#endif  // HUIYA_CORE_INC_ROUTE_RECORD_H_
