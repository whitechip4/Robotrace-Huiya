#ifndef HUIYA_CORE_INC_BATTERY_NOTICE_H_
#define HUIYA_CORE_INC_BATTERY_NOTICE_H_
#include "battery.h"
#include "operation.h"
typedef struct {
  uint32_t updated_ms;
  uint32_t centivolts;
  bool valid;
} BatteryNoticeView;
// Informational display only. Always fills the rightmost six footer columns
// with voltage held for up to one second, or --.--V immediately on invalid
// input. Initialize view to zero. Returns true only when the blinking warning
// replaces the left footer. Does not alter OperationResult or outputs.
bool BatteryNoticeInit(Battery* battery);
bool BatteryNoticeOverlay(BatteryNoticeView* view, const Battery* battery,
                          OperationState state, uint32_t now_ms,
                          char rows[2][17]);
#endif
