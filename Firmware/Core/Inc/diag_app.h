#ifndef HUIYA_CORE_INC_DIAG_APP_H_
#define HUIYA_CORE_INC_DIAG_APP_H_

#include <stdint.h>

#include "diag.h"

// SWD input: write command bytes including LF, then length, then publish a new
// request number last. Wait for acknowledged == request before overwriting.
typedef struct {
  volatile uint32_t request;
  volatile uint32_t acknowledged;
  volatile uint32_t length;
  volatile uint32_t rejected;
  volatile uint8_t command[kDiagCommandCapacity];
} DiagMailbox;
typedef struct {
  volatile uint32_t uart_pending;
  volatile uint32_t trace_pending;
  volatile uint32_t uart_dropped_lines;
  volatile uint32_t trace_dropped_lines;
  volatile uint32_t both_dropped_lines;
  volatile uint32_t uart_rx_errors;
} DiagTransportStats;
typedef struct {
  // A live SWD reader accepts only an unchanged even sequence around its
  // payload read. Odd means the superloop is publishing a new result.
  volatile uint32_t sequence;
  volatile uint32_t length;
  volatile char line[kDiagReplyCapacity + 1];
} DiagLastResult;

extern DiagMailbox gDiagMailbox;
extern DiagTransportStats gDiagTransportStats;
extern DiagLastResult gDiagLastResult;

// Only the separate diagnostic main calls these. Poll never waits for either
// UART or a debugger; a disconnected transport cannot prevent deadline stops.
void DiagAppInit(void);
void DiagAppPoll(uint32_t now_ms);
_Noreturn void DiagAppRun(void);

#endif  // HUIYA_CORE_INC_DIAG_APP_H_
