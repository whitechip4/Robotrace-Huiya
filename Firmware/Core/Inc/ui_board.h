#ifndef HUIYA_CORE_INC_UI_BOARD_H_
#define HUIYA_CORE_INC_UI_BOARD_H_
#include "ui.h"
#include "watchdog.h"

#ifndef HUIYA_FIRST_RUN_OUTPUT
#define HUIYA_FIRST_RUN_OUTPUT 0
#endif
#if HUIYA_FIRST_RUN_OUTPUT != 0 && HUIYA_FIRST_RUN_OUTPUT != 1
#error HUIYA_FIRST_RUN_OUTPUT must be 0 or 1
#endif

typedef struct {
  uint32_t sequence;
  OperationResult operation;
  LineCal calibration;
  float
      reflection[kSensorChannels];  // Physical black=0/white=1; never inverted.
  float line_strength[kSensorChannels];  // Selected polarity; line=1.
  bool line_strength_valid;
  bool reflection_valid;
  bool fan_running, fan_fault;
  bool battery_active_alarm;
  bool battery_warning, battery_sample_valid, battery_run_min_valid;
  float battery_v, battery_run_min_v;
  uint32_t reset_flags;
  bool watchdog_previous_valid;
  WatchdogResetRecord watchdog_previous;
} UiBoardStatus;
// SWD only: equal even sequence before/after means one complete publication.
extern volatile UiBoardStatus gUiBoardStatus;
bool UiBoardInit(uint32_t now_ms);
void UiBoardStep(uint32_t now_ms);
// Background task while the UART gate holds the UI; no state/input step.
void UiBoardUartBlocked(void);
// defaultTask only (same owner as UiBoardStep); one immutable arm snapshot.
bool UiBoardRunCalibration(LineCal* calibration, bool* black_line);
bool UiBoardCalibrationSummary(LineCalSummary* summary);
#endif
