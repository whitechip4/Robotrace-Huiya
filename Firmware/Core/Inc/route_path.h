#ifndef HUIYA_CORE_INC_ROUTE_PATH_H_
#define HUIYA_CORE_INC_ROUTE_PATH_H_
#include "route_record.h"

typedef struct {
  float x_m, y_m;
} RoutePathPoint;
typedef struct {
  int16_t x_units, y_units;  // Scale belongs to RoutePath; 4 bytes per point.
} RoutePathShift;
typedef struct {
  const RouteRecord* source;
  RoutePathPoint* points;
  const RoutePathShift* shifts;
  float shift_unit_m;  // Zero means legacy 1 um; width planning uses 10 um.
  size_t count;
  float max_observation_gap_m;
  bool ready;
} RoutePath;
typedef enum {
  kRoutePathIdle,
  kRoutePathRunning,
  kRoutePathDone,
  kRoutePathInvalid
} RoutePathStatus;
typedef struct {
  RoutePath* output;
  const RouteRecord* source;
  RoutePathPoint* points;
  RoutePathPoint left, right;
  float left_m, right_m, max_gap_m;
  size_t index, cursor, last_work, total_work;
  unsigned phase;
  RoutePathStatus status;
} RoutePathBuilder;
// The record stores a row every 10 mm, and one more row when Goal is
// confirmed: that last row can be any distance, down to one 1 ms poll of
// travel, past the row before it. A last row that would lie closer than this
// to the row before goes this far along the row before's direction instead,
// so the later stages (.1 mm and .11 mm step checks) never fail on it. Its
// record distance and index are unchanged. It is the .11 mm check and 10 um
// more, above the float rounding of a step up to 100 m from the origin (8 um);
// a last row this far or farther from the row before is never moved.
static const float kRoutePathEndStepM = .00012f;
// One record row's line point and its distance along the line. False when the
// row measured no line or lies at or before after_m.
bool RoutePathObservation(const RoutePoint* row, float after_m,
                          float* distance_m, RoutePathPoint* point);
// Same optical reconstruction as Build. Invalid/absent optical rows are
// examined individually, so even a long hole yields to the work budget.
bool RoutePathBegin(RoutePathBuilder* builder, RoutePath* path,
                    const RouteRecord* source, RoutePathPoint* points,
                    size_t capacity);
RoutePathStatus RoutePathStep(RoutePathBuilder* builder, size_t budget);
// Stopped work: resample observed line points at the original distance grid.
// Excludes held/repeated/ambiguous observations; a long gap fails preparation.
// Source and output buffers stay owned by the caller and must not overlap.
bool RoutePathBuild(RoutePath* path, const RouteRecord* source,
                    RoutePathPoint* points, size_t capacity);
// Distance is relative to the primary START plane, like RouteMatch progress.
bool RoutePathQuery(const RoutePath* path, float distance_m,
                    RoutePathPoint* point, float* heading_rad);
// Caller must provide a ready path and index < count.
RoutePathPoint RoutePathAt(const RoutePath* path, size_t index);
bool RoutePathReference(const RoutePath* path, float distance_m,
                        RoutePathPoint* point, float* heading_rad);
#endif  // HUIYA_CORE_INC_ROUTE_PATH_H_
