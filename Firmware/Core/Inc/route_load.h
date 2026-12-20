#ifndef HUIYA_CORE_INC_ROUTE_LOAD_H_
#define HUIYA_CORE_INC_ROUTE_LOAD_H_

#include "route_exclusion.h"
#include "route_record.h"

typedef struct {
  uint32_t version;  // Acquisition contract, independent of CSV syntax version.
  uint32_t geometry_version;
  uint32_t marker_quiet_mm;  // RouteMarkerQuietKnown (route_exclusion.h).
} RouteContract;

// Called while stopped, after transport/CRC checks and field decoding. Caller
// owns exclusive fixed buffers and must invalidate old plans BEFORE overwriting
// them. No CSV parsing, Flash I/O, or heap allocation is performed here.
// Failure invalidates destination; partial data is never eligible for driving.
// The record must pass RouteRecordAcceptable (the same contract as a finished
// primary), including the line-point codes and the actual window density.
bool RouteLoad(RouteRecord* record, const RouteRecordConfig* config,
               const RouteContract* contract, RoutePoint* points,
               size_t point_count, size_t point_capacity, RouteEvent* events,
               size_t event_count, size_t event_capacity);

#endif  // HUIYA_CORE_INC_ROUTE_LOAD_H_
