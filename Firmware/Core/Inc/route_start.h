#ifndef HUIYA_CORE_INC_ROUTE_START_H_
#define HUIYA_CORE_INC_ROUTE_START_H_
#include "route_follow.h"

enum {
  kRouteStartShortFit = 6,  // About 40 mm: decides whether to align.
  kRouteStartLongFit = 12   // About 88 mm: gives the heading when straight.
};
typedef struct {
  RoutePathPoint observations[kRouteStartLongFit];
  RoutePathPoint reference;
  float reference_heading_rad, angle_rad, x_m, y_m;
  // Largest distance of a point from its line: the record's (0 without a
  // fit; kept when refused) and the used observations'.
  float reference_residual_m, observation_residual_m;
  uint64_t last_line_us;
  size_t count;
  uint8_t fitted;  // Observations in the used line; 0 before alignment.
  bool reference_fitted, ready, aligned;
} RouteStart;
// Start alignment from measured odometry and recent optical points on the
// start straight. Does not assume the same placement as the primary run.
// Init takes the record's Start heading from a line over the line points it
// measured within 80 mm of Start, or from the one segment at Start when those
// bend or are too few.
bool RouteStartInit(RouteStart* state, const RoutePath* path);
bool RouteStartObserve(RouteStart* state, const RouteFollowInput* input);
// Call after Start has anchored longitudinal progress. Insufficient/curved
// observations return false; the caller keeps line steering until aligned.
bool RouteStartAlign(RouteStart* state, const RouteFollowInput* input);
bool RouteStartTransform(const RouteStart* state, const RouteFollowInput* input,
                         RouteFollowInput* output);
#endif  // HUIYA_CORE_INC_ROUTE_START_H_
