#ifndef HUIYA_CORE_INC_MARKER_OBJECT_H_
#define HUIYA_CORE_INC_MARKER_OBJECT_H_

#include "route_record.h"

typedef struct {
  uint32_t next_id, object_id;
  float station_m;
  uint64_t detected_us;
  RouteEventKind kind;
  bool have_object;
} MarkerObjectOwner;

typedef struct {
  uint32_t object_id;
  bool emit_once;
} MarkerObjectIdentity;

// Single input owner assigns IDs to the dedicated sensors' qualified events.
// Same-kind station within 40 mm is the same object, which is how
// the same event delivered again in later periods gives emit_once false.
// A Corner close to the previous Corner object is a new object. This API does not classify shapes.
// New observations must move forward; ID exhaustion/invalid/out-of-order input
// fails closed. Time is retained for diagnostics, never used as guessed speed.
// Reset ONLY on a new run; never substitute primary-record or per-sensor IDs.
void MarkerObjectInit(MarkerObjectOwner* owner);
bool MarkerObjectIdentify(MarkerObjectOwner* owner, RouteEventKind kind,
                          float station_m, uint64_t detected_us,
                          MarkerObjectIdentity* identity);

#endif  // HUIYA_CORE_INC_MARKER_OBJECT_H_
