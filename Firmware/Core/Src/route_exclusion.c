#include "route_exclusion.h"

#include <math.h>

static bool MetadataValid(const RouteExclusion* e) {
  return e != NULL && e->intervals != NULL && e->capacity > 0 &&
         e->capacity <= kRouteExclusionMaxIntervals &&
         e->count <= e->capacity && e->version == 1 &&
         e->geometry_version == 1 && RouteMarkerQuietKnown(e->marker_quiet_mm);
}
static bool IntervalValid(const RouteExclusionInterval* i) {
  return i != NULL && isfinite(i->begin_m) && isfinite(i->end_m) &&
         fabsf(i->begin_m) <= 10000 && fabsf(i->end_m) <= 10000 &&
         i->begin_m <= i->end_m && i->first_row <= i->last_row &&
         i->reasons != 0 &&
         (i->reasons & ~(unsigned)kRouteExclusionReasonMask) == 0 &&
         i->sources != 0 && (i->sources & ~3u) == 0 && i->quality != 0 &&
         (i->quality & ~3u) == 0;
}
bool RouteExclusionInit(RouteExclusion* e, RouteExclusionInterval* intervals,
                        size_t capacity) {
  if (e == NULL) {
    return false;
  }
  *e = (RouteExclusion){0};
  if (intervals == NULL || capacity == 0 ||
      capacity > kRouteExclusionMaxIntervals) {
    return false;
  }
  *e = (RouteExclusion){.intervals = intervals,
                        .capacity = capacity,
                        .version = 1,
                        .geometry_version = 1,
                        .marker_quiet_mm = kRouteMarkerQuietMm,
                        .complete = true};
  return true;
}
void RouteExclusionInvalidate(RouteExclusion* e) {
  if (e != NULL) {
    e->complete = false;
  }
}
static void Join(RouteExclusionInterval* into,
                 const RouteExclusionInterval* from) {
  into->begin_m = fminf(into->begin_m, from->begin_m);
  into->end_m = fmaxf(into->end_m, from->end_m);
  if (from->first_row < into->first_row) {
    into->first_row = from->first_row;
  }
  if (from->last_row > into->last_row) {
    into->last_row = from->last_row;
  }
  into->reasons |= from->reasons;
  into->sources |= from->sources;
  into->quality |= from->quality;
}
// Insertion sort, stable: capture order is nearly sorted already.
static void SortByBegin(RouteExclusion* e) {
  for (size_t i = 1; i < e->count; ++i) {
    const RouteExclusionInterval item = e->intervals[i];
    size_t j = i;
    while (j > 0 && e->intervals[j - 1].begin_m > item.begin_m) {
      e->intervals[j] = e->intervals[j - 1];
      --j;
    }
    e->intervals[j] = item;
  }
}
static float Between(const RouteExclusionInterval* a,
                     const RouteExclusionInterval* b) {
  return fmaxf(0, fmaxf(b->begin_m - a->end_m, a->begin_m - b->end_m));
}
// The table is full: joins the two closest of the stored
// intervals and the new one, so every reaction stays covered and only the
// shortest stretch between two of them is excluded too. The joined interval
// carries Unknown and Uncertain.
static void AddToFull(RouteExclusion* e, const RouteExclusionInterval* added) {
  SortByBegin(e);
  size_t nearest = 0, pair = 0;
  float nearest_m = Between(&e->intervals[0], added), pair_m = INFINITY;
  for (size_t i = 1; i < e->count; ++i) {
    const float to_added = Between(&e->intervals[i], added);
    if (to_added < nearest_m) {
      nearest = i;
      nearest_m = to_added;
    }
    const float to_before = Between(&e->intervals[i - 1], &e->intervals[i]);
    if (to_before < pair_m) {
      pair = i - 1;
      pair_m = to_before;
    }
  }
  RouteExclusionInterval* joined;
  if (nearest_m <= pair_m) {
    joined = &e->intervals[nearest];
    Join(joined, added);
  } else {
    joined = &e->intervals[pair];
    Join(joined, &e->intervals[pair + 1]);
    for (size_t i = pair + 1; i + 1 < e->count; ++i) {
      e->intervals[i] = e->intervals[i + 1];
    }
    e->intervals[e->count - 1] = *added;
  }
  joined->reasons |= kRouteExclusionUnknown;
  joined->quality |= kRouteExclusionUncertain;
  SortByBegin(e);
}
bool RouteExclusionAdd(RouteExclusion* e,
                       const RouteExclusionInterval* interval) {
  if (!MetadataValid(e) || e->sealed || !IntervalValid(interval)) {
    RouteExclusionInvalidate(e);
    return false;
  }
  // Coalesce an overlapping interval immediately so a long continuous dense
  // group does not consume one slot per sensor sample. Unsorted imported
  // intervals are normalized completely by Finalize.
  if (e->count > 0) {
    RouteExclusionInterval* last = &e->intervals[e->count - 1];
    if (interval->begin_m <= last->end_m && interval->end_m >= last->begin_m) {
      Join(last, interval);
      return true;
    }
  }
  if (e->count == e->capacity) {
    AddToFull(e, interval);
    return true;
  }
  e->intervals[e->count++] = *interval;
  return true;
}
bool RouteExclusionFinalize(RouteExclusion* e, bool capture_complete) {
  if (!MetadataValid(e) || e->sealed) {
    RouteExclusionInvalidate(e);
    return false;
  }
  e->complete = e->complete && capture_complete;
  for (size_t i = 0; i < e->count; ++i) {
    if (!IntervalValid(&e->intervals[i])) {
      RouteExclusionInvalidate(e);
      return false;
    }
  }
  SortByBegin(e);
  const size_t count = e->count;
  e->count = 0;
  for (size_t i = 0; i < count; ++i) {
    const RouteExclusionInterval item = e->intervals[i];
    if (!RouteExclusionAdd(e, &item)) {
      return false;
    }
  }
  e->sealed = true;
  return e->complete && RouteExclusionValidate(e);
}
bool RouteExclusionValidate(const RouteExclusion* e) {
  if (!MetadataValid(e) || !e->sealed) {
    return false;
  }
  for (size_t i = 0; i < e->count; ++i) {
    if (!IntervalValid(&e->intervals[i]) ||
        (i > 0 && e->intervals[i - 1].end_m >= e->intervals[i].begin_m)) {
      return false;
    }
  }
  return true;
}
RouteExclusionResult RouteExclusionCheck(const RouteExclusion* e, float begin,
                                         float end) {
  return RouteExclusionCheckReasons(e, begin, end, kRouteExclusionReasonMask);
}
RouteExclusionResult RouteExclusionCheckReasons(const RouteExclusion* e,
                                                float begin, float end,
                                                uint16_t reasons) {
  if (e == NULL) {
    return kRouteExclusionIncomplete;
  }
  if (!MetadataValid(e) || !isfinite(begin) || !isfinite(end) || begin > end) {
    return kRouteExclusionInvalid;
  }
  if (!e->complete || !e->sealed) {
    return kRouteExclusionIncomplete;
  }
  size_t left = 0, right = e->count;
  while (left < right) {
    const size_t middle = left + (right - left) / 2;
    if (e->intervals[middle].end_m < begin) {
      left = middle + 1;
    } else {
      right = middle;
    }
  }
  for (; left < e->count && e->intervals[left].begin_m <= end; ++left) {
    if ((e->intervals[left].reasons & reasons) != 0) {
      return kRouteExclusionBlocked;
    }
  }
  return kRouteExclusionClear;
}
