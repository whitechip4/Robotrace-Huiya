#include "marker_object.h"

#include <math.h>

void MarkerObjectInit(MarkerObjectOwner* owner) {
  if (owner != NULL) {
    *owner = (MarkerObjectOwner){0};
  }
}

bool MarkerObjectIdentify(MarkerObjectOwner* owner, RouteEventKind kind,
                          float station_m, uint64_t detected_us,
                          MarkerObjectIdentity* identity) {
  if (identity == NULL) {
    return false;
  }
  *identity = (MarkerObjectIdentity){0};
  if (owner == NULL || !isfinite(station_m) ||
      (kind != kRouteStart && kind != kRouteCorner && kind != kRouteCross &&
       kind != kRouteFinish && kind != kRouteCrossAnchor)) {
    return false;
  }
  if (owner->have_object && owner->kind == kind &&
      fabsf(station_m - owner->station_m) <= .04f) {
    identity->object_id = owner->object_id;
    return true;
  }
  if (owner->have_object &&
      (station_m <= owner->station_m || detected_us < owner->detected_us)) {
    return false;
  }
  if (owner->next_id == UINT32_MAX) {
    return false;
  }
  owner->object_id = ++owner->next_id;
  owner->station_m = station_m;
  owner->detected_us = detected_us;
  owner->kind = kind;
  owner->have_object = true;
  *identity =
      (MarkerObjectIdentity){.object_id = owner->object_id, .emit_once = true};
  return true;
}
