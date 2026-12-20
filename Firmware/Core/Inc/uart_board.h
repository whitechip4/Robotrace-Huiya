#ifndef HUIYA_CORE_INC_UART_BOARD_H_
#define HUIYA_CORE_INC_UART_BOARD_H_
#include "uart_transport.h"
typedef struct {
  uint32_t resets, rx_errors, tx_errors, tx_timeouts, maintenance_drops;
  uint32_t rx_drops, tx_drops, rejected_tx, framing_errors, stack_free_words;
  // Wakes on which a requested stop had not completed yet.
  uint32_t stop_waits;
  bool paused;
  uint32_t line_overruns, line_framing, line_noise, line_parity;
  uint32_t rx_dma_faults, rx_backlogs;
} UartBoardStatus;
extern volatile UartBoardStatus gUartBoardStatus;
// Called before scheduler start. Failure disables transport only.
bool UartBoardInit(void);
// Task-context producers, wait0. No Core controller should call hardware I/O.
bool UartBoardTryEnqueue(const uint8_t* wire, size_t size);
// One consumer, complete opaque delimiter-ended packets; no v1 service wired.
bool UartBoardTryReceive(uint8_t* wire, size_t capacity, size_t* size);
// Sensor owner requests pause; returns true only once both DMA streams stopped.
bool UartBoardSetMaintenance(bool paused);
void UartBoardRxIrq(void);
void UartBoardTxIrq(void);
void UartBoardUsartIrq(void);
// The transport task's handle (NULL before Init), for the load meter's numbering.
void* UartBoardThread(void);
// Actual static stack size, in 32-bit words, for the F5 observation.
uint32_t UartBoardStackWords(void);
#endif
