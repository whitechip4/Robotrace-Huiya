#include "route_load.h"

#include <math.h>

bool RouteLoad(RouteRecord* record, const RouteRecordConfig* config,
               const RouteContract* contract, RoutePoint* points,
               size_t point_count, size_t point_capacity, RouteEvent* events,
               size_t event_count, size_t event_capacity) {
  if (record == NULL) {
    return false;
  }
  // A refused load leaves an invalid record that says why (accept_reason).
  *record = (RouteRecord){.phase = kRouteInvalid,
                          .fault = kRouteInvalidInput,
                          .accept_reason = kRouteAcceptInput};
  if (config == NULL || contract == NULL || points == NULL || events == NULL) {
    return false;
  }
  if (contract->version != 1 || contract->geometry_version != 1 ||
      !RouteMarkerQuietKnown(contract->marker_quiet_mm)) {
    record->accept_reason = kRouteAcceptConfig;
    return false;
  }
  if (point_count > point_capacity || point_capacity > HUIYA_ROUTE_POINTS) {
    record->accept_reason = kRouteAcceptPointCount;
    return false;
  }
  if (event_count > event_capacity || event_capacity > HUIYA_ROUTE_EVENTS) {
    record->accept_reason = kRouteAcceptEventCount;
    return false;
  }
  RouteRecord candidate = {.config = *config,
                           .points = points,
                           .events = events,
                           .point_count = point_count,
                           .point_capacity = point_capacity,
                           .event_count = event_count,
                           .event_capacity = event_capacity};
  // The same acceptance contract as RouteRecordFinalize: every point, the
  // line-point codes, every event, the goal and the actual follow and guard
  // windows.
  RouteAcceptReason reason = kRouteAcceptOk;
  if (!RouteRecordAcceptable(&candidate, &reason)) {
    record->accept_reason = reason;
    return false;
  }
  const RouteEvent* goal = &events[event_count - 1];
  candidate.start_m = events[0].position_m;
  candidate.goal_m = goal->position_m;
  candidate.furthest_m = points[point_count - 1].distance_m;
  candidate.phase = kRouteComplete;
  candidate.fault = kRouteNoFault;
  candidate.initialized = true;
  candidate.complete = true;
  *record = candidate;
  return true;
}
