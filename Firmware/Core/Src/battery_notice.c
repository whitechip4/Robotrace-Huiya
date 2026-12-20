#include "battery_notice.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
static const uint32_t kDisplayPeriodMs = 1000U;
bool BatteryNoticeInit(Battery* battery) {
  return BatteryInit(battery, &kBatteryWarningConfig);
}
bool BatteryNoticeOverlay(BatteryNoticeView* view, const Battery* battery,
                          OperationState state, uint32_t now_ms,
                          char rows[2][17]) {
  if (!view || !battery || !rows) {
    return false;
  }
  // Hold only the displayed number; acquisition and warning use fresh data.
  // Warning eligibility below affects only the left part of this footer.
  bool ended = false;
  for (size_t i = 0; i < 10U; ++i) {
    ended = ended || rows[1][i] == '\0';
    if (ended) {
      rows[1][i] = ' ';
    }
  }
  memcpy(&rows[1][10], "--.--V", 7U);
  bool valid = false;
  if (battery->sample_valid && isfinite(battery->current_v) &&
      battery->current_v > 0.0f && battery->current_v < 100.0f) {
    const unsigned int centivolts =
        (unsigned int)(battery->current_v * 100.0f + 0.5f);
    if (centivolts < 10000U) {
      valid = true;
      if (!view->valid ||
          (uint32_t)(now_ms - view->updated_ms) >= kDisplayPeriodMs) {
        view->centivolts = centivolts;
        view->updated_ms = now_ms;
      }
      (void)snprintf(&rows[1][10], 7U, "%2u.%02uV",
                     (unsigned int)((view->centivolts / 100U) % 100U),
                     (unsigned int)(view->centivolts % 100U));
    }
  }
  view->valid = valid;
  if (!battery->warning || battery->loaded || (now_ms / 1000U) % 2U == 0U) {
    return false;
  }
  switch (state) {
    case kOperationLineWait:
    case kOperationLineLow:
    case kOperationMotorWait:
    case kOperationMenu:
    // the start is not refused; warn before it.
    case kOperationPrepare:
    case kOperationStartWait:
    case kOperationNoData:
    case kOperationFunctionMenu:
    case kOperationSensorTest:
    case kOperationFanTest:
    case kOperationCourseLogDummy:
    case kOperationRecord:
    case kOperationRecordConfirm:
    case kOperationStopDummy:
    case kOperationSaveDummy:
      break;
    default:
      return false;
  }
  memcpy(rows[1], "Low bat   ", 10U);
  return true;
}
