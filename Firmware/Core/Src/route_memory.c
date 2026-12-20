#include "route_memory.h"

#include "motion_memory.h"

const uint32_t kRouteRecordIntervalMm = 10;
RouteRecordMemory gRouteRecordMemory
    __attribute__((section(".route_record"), used, aligned(32)));
RoutePlanMemory gRoutePlanMemory
    __attribute__((section(".route_plan"), used, aligned(32)));
_Static_assert(sizeof(RoutePoint) == 24, "Primary point RAM contract");
_Static_assert(sizeof(RouteEvent) == 32, "Primary event RAM contract");
_Static_assert(sizeof(RoutePlanPoint) == 12, "Speed table RAM contract");
_Static_assert(sizeof(RoutePathShift) == 4, "Displacement RAM contract");
_Static_assert(sizeof(RoutePathPoint) == 8, "Coordinate path RAM contract");
_Static_assert(sizeof(RouteRecordMemory) == 212992,
               "Primary 8192 x 24 B + events 512 x 32 B = 208 KiB");
_Static_assert(sizeof(RoutePlanMemory) == 206848,
               "Speed + path + shifts + events + visibility fit 202 KiB");
// every capacity after the record holds at least the
// record's, so an accepted record is never refused later for capacity.
_Static_assert(HUIYA_ROUTE_POINTS <= 65535, "Event rows are 16-bit");
_Static_assert(kRoutePlanMaxPoints >= HUIYA_ROUTE_POINTS,
               "Speed table holds every recorded point");
_Static_assert((size_t)kRoutePlanQueryMaxBlocks* kRoutePlanQueryBlockPoints >=
                   HUIYA_ROUTE_POINTS,
               "Speed query index covers every recorded point");
_Static_assert(sizeof(gRoutePlanMemory.plan) / sizeof(RoutePlanPoint) >=
                       HUIYA_ROUTE_POINTS &&
                   sizeof(gRoutePlanMemory.path) / sizeof(RoutePathPoint) >=
                       HUIYA_ROUTE_POINTS &&
                   sizeof(gRoutePlanMemory.shifts) / sizeof(RoutePathShift) >=
                       HUIYA_ROUTE_POINTS &&
                   sizeof(gRoutePlanMemory.visibility) >= HUIYA_ROUTE_POINTS,
               "Plan, path, shifts and visibility hold every recorded point");
_Static_assert(sizeof(gRoutePlanMemory.event_progress_m) / sizeof(float) >=
                   HUIYA_ROUTE_EVENTS,
               "Event positions hold every recorded event");
_Static_assert(sizeof(gRouteRecordMemory.primary) / sizeof(RoutePoint) ==
                       HUIYA_ROUTE_POINTS &&
                   sizeof(gRouteRecordMemory.events) / sizeof(RouteEvent) ==
                       HUIYA_ROUTE_EVENTS,
               "Record arrays are the acceptance limits");
