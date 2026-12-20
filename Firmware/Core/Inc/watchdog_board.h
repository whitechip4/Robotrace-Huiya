#ifndef HUIYA_WATCHDOG_BOARD_H_
#define HUIYA_WATCHDOG_BOARD_H_

#include "watchdog.h"

// Single writer per counter, called only after a bounded service pass.
void WatchdogBoardProgress(WatchdogTask task);
bool WatchdogBoardInit(void);  // Before scheduler start; starts IWDG once.
typedef struct {
  uint32_t reset_flags, checks, expired, period_max_cycles;
  uint32_t stack_free_words;
  uint32_t boot;  // WatchdogBootAdvance at this boot; 0 before init.
  bool previous_valid;
  WatchdogResetRecord previous;
} WatchdogBoardStatus;
extern volatile WatchdogBoardStatus gWatchdogBoard;
// Immutable for this boot. No hardware I/O, suitable for UI/UART readers.
bool WatchdogBoardPrevious(WatchdogResetRecord* record, uint32_t* flags);
#ifdef HUIYA_TIMING_PROFILE
// Measurement image: no IWDG, task or progress machinery, including at boot.
#define WatchdogBoardProgress(task) ((void)0)
#endif
#if HUIYA_TUNING_ENABLED && HUIYA_FOC_TIMELINE
// Tuning image only: suppress selected completion bits, not real output guards.
// Bits use WatchdogTask. Zero after every reset; never stored in parameters.
extern volatile uint32_t gWatchdogInjectNoProgress;
#endif

#endif
