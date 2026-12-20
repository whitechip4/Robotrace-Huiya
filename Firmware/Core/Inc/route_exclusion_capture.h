#ifndef HUIYA_CORE_INC_ROUTE_EXCLUSION_CAPTURE_H_
#define HUIYA_CORE_INC_ROUTE_EXCLUSION_CAPTURE_H_

#include "marker.h"
#include "route_exclusion.h"
#include "route_record.h"

// Call after MarkerStep and the latest RouteRecordStep, from their single
// owner. event/last_sides retain the classifier's most recent emitted event;
// fresh_event means it has not previously been consumed by this owner.
// acquisition_valid includes timestamp freshness, queue loss and upstream
// sensor validity. A missing acquisition is temporary: it is
// counted in `gaps` and the exclusions stay complete. Only when the classifier
// frames around it are further apart than the narrowest reaction it accepts
// (min_width_m) could a whole left reaction have been missed; then exactly
// that stretch is excluded (kRouteExclusionAcquisitionGap). sides_measured
// false: the classifier got this pair with its four channels at zero (a raw
// value at the rail), so the frame ends no such stretch. What the period
// still observed (a rejected candidate, left activity) is captured as usual.
// Broken records and arguments still latch incomplete. Nothing here changes
// the route, marker, RunGate or driving state.
// Caller owns fixed interval memory; no simulator geometry, heap or I/O.
bool RouteExclusionCapture(RouteExclusion* exclusions, RouteExclusionGaps* gaps,
                           const RouteRecord* record, const Marker* marker,
                           const MarkerEvent* event, uint8_t last_sides,
                           bool fresh_event, bool acquisition_valid,
                           bool sides_measured);

#endif  // HUIYA_CORE_INC_ROUTE_EXCLUSION_CAPTURE_H_
