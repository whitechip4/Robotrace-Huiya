#ifndef HUIYA_CORE_INC_ROUTE_MEMORY_H_
#define HUIYA_CORE_INC_ROUTE_MEMORY_H_
#include "route_path.h"
#include "route_plan.h"

// Compile-time allocation limits HUIYA_ROUTE_POINTS / HUIYA_ROUTE_EVENTS are
// defined with the record (route_record.h); tuning values remain typed
// const/config.
typedef struct {
  RoutePoint primary[HUIYA_ROUTE_POINTS];
  RouteEvent events[HUIYA_ROUTE_EVENTS];
} RouteRecordMemory;
typedef struct {
  RoutePlanPoint plan[HUIYA_ROUTE_POINTS];
  RoutePathPoint path[HUIYA_ROUTE_POINTS];
  RoutePathShift shifts[HUIYA_ROUTE_POINTS];
  float event_progress_m[HUIYA_ROUTE_EVENTS];
  uint8_t visibility[HUIYA_ROUTE_POINTS];
} RoutePlanMemory;
extern RouteRecordMemory gRouteRecordMemory;
extern RoutePlanMemory gRoutePlanMemory;
extern const uint32_t kRouteRecordIntervalMm;
// AXI SRAM, NOLOAD. Explicit module Init/counts establish validity; power-up
// RAM bytes are never assumed initialized. Only CPU access, no DMA buffers.
// Recording remains live during secondary runs; never overlay it with plans.
#endif  // HUIYA_CORE_INC_ROUTE_MEMORY_H_
