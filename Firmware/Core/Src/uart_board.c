#include "uart_board.h"
#include "watchdog_board.h"

#include <string.h>

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "fast_code.h"
#include "main.h"
#include "stm32h7xx_ll_dma.h"
#include "stm32h7xx_ll_usart.h"
#include "task.h"
enum {
  kRxBytes = 16384,
  kTxBytes = 544,
  kByteBudget = 1024,
  kBacklogBudget = 4096
};
static uint8_t rx_dma[kRxBytes]
    __attribute__((section(".dma_ram"), aligned(32)));
static uint8_t tx_dma[kTxBytes]
    __attribute__((section(".dma_ram"), aligned(32)));
static UartQueue tx HUIYA_SLOW_BSS;
static UartTransportRx rx HUIYA_SLOW_BSS;
static atomic_bool initialized, pause_request, paused;
static atomic_uint events, rejected_tx;
static osThreadId_t thread;
static StaticTask_t task_control;
static uint32_t task_stack[512];
uint32_t UartBoardStackWords(void) {
  return sizeof(task_stack) / sizeof(task_stack[0]);
}
static uint32_t read_at, last_poll, tx_started;
static uint32_t last_stack_check;
static uint8_t rx_copy[kByteBudget] HUIYA_SLOW_BSS;
static bool running, tx_active, stop_pending, stop_fault;
volatile UartBoardStatus gUartBoardStatus;
enum {
  kRxFault = 1,
  kTxFault = 2,
  kTxDone = 4,
  kLineOverrun = 8,
  kLineFraming = 16,
  kLineNoise = 32,
  kLineParity = 64
};
static void Notify(unsigned event) {
  atomic_fetch_or(&events, event);
  if (thread) {
    (void)osThreadFlagsSet(thread, 1);
  }
}
void UartBoardRxIrq(void) {
  unsigned fault = 0;
  if (LL_DMA_IsActiveFlag_TE2(DMA1) || LL_DMA_IsActiveFlag_DME2(DMA1) ||
      LL_DMA_IsActiveFlag_FE2(DMA1)) {
    fault = kRxFault;
  }
  // Pending HT and TC together means service was late: discard ambiguous data.
  if (LL_DMA_IsActiveFlag_HT2(DMA1) && LL_DMA_IsActiveFlag_TC2(DMA1)) {
    fault = kRxFault;
  }
  LL_DMA_ClearFlag_HT2(DMA1);
  LL_DMA_ClearFlag_TC2(DMA1);
  LL_DMA_ClearFlag_TE2(DMA1);
  LL_DMA_ClearFlag_DME2(DMA1);
  LL_DMA_ClearFlag_FE2(DMA1);
  Notify(fault);
}
void UartBoardTxIrq(void) {
  unsigned event = LL_DMA_IsActiveFlag_TC3(DMA1) ? kTxDone : 0;
  if (LL_DMA_IsActiveFlag_TE3(DMA1) || LL_DMA_IsActiveFlag_DME3(DMA1) ||
      LL_DMA_IsActiveFlag_FE3(DMA1)) {
    event |= kTxFault;
  }
  LL_DMA_ClearFlag_TC3(DMA1);
  LL_DMA_ClearFlag_TE3(DMA1);
  LL_DMA_ClearFlag_DME3(DMA1);
  LL_DMA_ClearFlag_FE3(DMA1);
  Notify(event);
}
void UartBoardUsartIrq(void) {
  const uint32_t status = USART1->ISR;
  const bool enabled = LL_USART_IsEnabledIT_ERROR(USART1) != 0U;
  LL_USART_DisableIT_ERROR(USART1);
  USART1->ICR = USART_ICR_IDLECF | USART_ICR_ORECF | USART_ICR_FECF |
                USART_ICR_NECF | USART_ICR_PECF;
  unsigned event = 0;
  if (status & USART_ISR_ORE) {
    event |= kLineOverrun;
  }
  if (status & USART_ISR_FE) {
    event |= kLineFraming;
  }
  if (status & USART_ISR_NE) {
    event |= kLineNoise;
  }
  if (status & USART_ISR_PE) {
    event |= kLineParity;
  }
  if (enabled && event != 0U) {
    // Poll collects line errors on its next wake. Avoid an RTOS call here:
    // repeated line errors would briefly mask the higher-priority sensor DMA.
    atomic_fetch_or(&events, event);
  } else if (enabled) {
    LL_USART_EnableIT_ERROR(USART1);
  }
}
static const unsigned kRxErrors =
    kRxFault | kLineOverrun | kLineFraming | kLineNoise | kLineParity;
// Request disables only. Never spin waiting for a stream; next wake retries,
// and the caller keeps the stop requested until this returns true.
// The streams are disabled while the USART requests are still
// on, so a stream that holds a fetched byte can finish it; the requests go
// off only once both streams read disabled.
static bool Stop(void) {
  LL_USART_DisableIT_ERROR(USART1);
  LL_DMA_DisableStream(DMA1, LL_DMA_STREAM_2);
  LL_DMA_DisableStream(DMA1, LL_DMA_STREAM_3);
  if (LL_DMA_IsEnabledStream(DMA1, LL_DMA_STREAM_2) ||
      LL_DMA_IsEnabledStream(DMA1, LL_DMA_STREAM_3)) {
    return false;
  }
  LL_USART_DisableDMAReq_RX(USART1);
  LL_USART_DisableDMAReq_TX(USART1);
  return true;
}
static void Start(uint32_t now) {
  LL_DMA_ClearFlag_HT2(DMA1);
  LL_DMA_ClearFlag_TC2(DMA1);
  LL_DMA_ClearFlag_TE2(DMA1);
  LL_DMA_ClearFlag_DME2(DMA1);
  LL_DMA_ClearFlag_FE2(DMA1);
  LL_DMA_ClearFlag_TC3(DMA1);
  LL_DMA_ClearFlag_TE3(DMA1);
  LL_DMA_ClearFlag_DME3(DMA1);
  LL_DMA_ClearFlag_FE3(DMA1);
  // The aligned RX ring is NOLOAD and only DMA writes it. Restart resets
  // NDTR and read_at; Poll invalidates the new DMA-written span before any
  // CPU read, so there are no dirty lines or old bytes to flush here.
  LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_2, (uint32_t)&USART1->RDR);
  LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_2, (uint32_t)rx_dma);
  LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_2, kRxBytes);
  LL_DMA_EnableIT_HT(DMA1, LL_DMA_STREAM_2);
  LL_DMA_EnableIT_TC(DMA1, LL_DMA_STREAM_2);
  LL_DMA_EnableIT_TE(DMA1, LL_DMA_STREAM_2);
  LL_DMA_EnableIT_DME(DMA1, LL_DMA_STREAM_2);
  LL_DMA_EnableIT_TC(DMA1, LL_DMA_STREAM_3);
  LL_DMA_EnableIT_TE(DMA1, LL_DMA_STREAM_3);
  LL_DMA_EnableIT_DME(DMA1, LL_DMA_STREAM_3);
  USART1->RQR = USART_RQR_RXFRQ;
  USART1->ICR = USART_ICR_IDLECF | USART_ICR_ORECF | USART_ICR_FECF |
                USART_ICR_NECF | USART_ICR_PECF;
  read_at = 0;
  last_poll = now;
  UartTransportRxResync(&rx);
  LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_2);
  LL_USART_EnableDMAReq_RX(USART1);
  // NDTR is sampled every wake, including short packets. IDLE could cause an
  // interrupt per noise burst, independently of the error interrupt mask.
  LL_USART_EnableIT_ERROR(USART1);
  running = true;
}
static void Poll(uint32_t now) {
  const unsigned event = atomic_exchange(&events, 0);
  // A stop may take several wakes. Once begun it continues until both streams
  // read disabled, even if the pause that asked for it is withdrawn, and a
  // fault stays latched with it; dropping either left the receiver off until
  // power-off.
  bool fault = stop_fault || (event & (kRxErrors | kTxFault)) != 0;
  if (event & kRxErrors) {
    ++gUartBoardStatus.rx_errors;
  }
  if (event & kRxFault) {
    ++gUartBoardStatus.rx_dma_faults;
  }
  if (event & kLineOverrun) {
    ++gUartBoardStatus.line_overruns;
  }
  if (event & kLineFraming) {
    ++gUartBoardStatus.line_framing;
  }
  if (event & kLineNoise) {
    ++gUartBoardStatus.line_noise;
  }
  if (event & kLineParity) {
    ++gUartBoardStatus.line_parity;
  }
  if (event & kTxFault) {
    ++gUartBoardStatus.tx_errors;
  }
  // Half the ring takes 81.92 ms at 1 Mbit/s (40.96 ms at 2 Mbit/s).
  // Preserve the existing service deadline and bound the amount copied.
  if (running && now - last_poll > 40) {
    fault = true;
    ++gUartBoardStatus.rx_errors;
  }
  if (tx_active && !stop_pending && now - tx_started >= 100) {
    fault = true;
    ++gUartBoardStatus.tx_timeouts;
  }
  last_poll = now;
  if (stop_pending || atomic_load(&pause_request) || fault || !running) {
    stop_pending = true;
    stop_fault = fault;
    if (!Stop()) {
      ++gUartBoardStatus.stop_waits;
      return;
    }
    stop_pending = stop_fault = false;
    running = false;
    if (tx_active) {
      UartQueueRelease(&tx);
      tx_active = false;
      ++gUartBoardStatus.maintenance_drops;
    }
    if (fault) {
      ++gUartBoardStatus.resets;
    }
    if (fault) {
      UartTransportRxFault(&rx);
    } else {
      UartTransportRxResync(&rx);
    }
    atomic_store(&paused, true);
    if (atomic_load(&pause_request)) {
      return;
    }
    // Revoke the old stop acknowledgment before touching DMA on resume.
    atomic_store(&paused, false);
    if (atomic_load(&pause_request)) {
      return;
    }
    Start(now);
  }
  // A complete interrupt raised by stopping the previous transfer can arrive
  // after this one started: only a stream that really ended completes it.
  // Otherwise the mark waits for a later wake (the 100 ms deadline remains).
  if (tx_active && (event & kTxDone)) {
    if (LL_DMA_IsEnabledStream(DMA1, LL_DMA_STREAM_3)) {
      atomic_fetch_or(&events, kTxDone);
    } else {
      LL_USART_DisableDMAReq_TX(USART1);
      UartQueueRelease(&tx);
      tx_active = false;
    }
  }
  // Snapshot producer offset once. Leave a bounded backlog for the next wake.
  const uint32_t end =
      (kRxBytes - LL_DMA_GetDataLength(DMA1, LL_DMA_STREAM_2)) % kRxBytes;
  uint32_t available = (end + kRxBytes - read_at) % kRxBytes;
  if (available > kBacklogBudget) {
    UartTransportRxFault(&rx);
    read_at = end;
    ++gUartBoardStatus.rx_errors;
    ++gUartBoardStatus.rx_backlogs;
    available = 0;
  }
  if (available > kByteBudget) {
    available = kByteBudget;
  }
  if (available != 0) {
    // CMSIS rounds each span out to whole cache lines. Split at the aligned
    // ring boundary and invalidate both spans before copying either one.
    const uint32_t first =
        available < kRxBytes - read_at ? available : kRxBytes - read_at;
    SCB_InvalidateDCache_by_Addr(rx_dma + read_at, (int32_t)first);
    if (available > first) {
      SCB_InvalidateDCache_by_Addr(rx_dma, (int32_t)(available - first));
    }
  }
  for (uint32_t i = 0; i < available; ++i) {
    rx_copy[i] = rx_dma[(read_at + i) % kRxBytes];
  }
  // Never publish bytes copied across an unbounded preemption/possible wrap.
  if (osKernelGetTickCount() - now > 40 || (atomic_load(&events) & kRxErrors)) {
    UartTransportRxFault(&rx);
    read_at = end;
    ++gUartBoardStatus.rx_errors;
    return;
  }
  unsigned frames = 0;
  for (uint32_t i = 0; i < available; ++i) {
    if (UartTransportRxByte(&rx, rx_copy[i])) {
      ++frames;
    }
    read_at = (read_at + 1) % kRxBytes;
    if (frames == 4) {
      break;
    }
  }
  if (!tx_active && !LL_DMA_IsEnabledStream(DMA1, LL_DMA_STREAM_3)) {
    const UartPacket* packet = UartQueuePeek(&tx);
    if (packet) {
      memcpy(tx_dma, packet->bytes, packet->size);
      SCB_CleanDCache_by_Addr((uint32_t*)tx_dma, sizeof(tx_dma));
      LL_DMA_SetPeriphAddress(DMA1, LL_DMA_STREAM_3, (uint32_t)&USART1->TDR);
      LL_DMA_SetMemoryAddress(DMA1, LL_DMA_STREAM_3, (uint32_t)tx_dma);
      LL_DMA_SetDataLength(DMA1, LL_DMA_STREAM_3, packet->size);
      tx_active = true;
      tx_started = now;
      LL_DMA_EnableStream(DMA1, LL_DMA_STREAM_3);
      LL_USART_EnableDMAReq_TX(USART1);
    }
  }
}
static void Run(void* argument) {
  (void)argument;
  for (;;) {
    Poll(osKernelGetTickCount());
    gUartBoardStatus.rejected_tx = atomic_load(&rejected_tx);
    gUartBoardStatus.framing_errors = rx.errors;
    gUartBoardStatus.rx_drops = atomic_load(&rx.queue.drops);
    gUartBoardStatus.tx_drops = atomic_load(&tx.drops);
    gUartBoardStatus.paused = atomic_load(&paused);
    const uint32_t now = osKernelGetTickCount();
    if (now - last_stack_check >= 1000) {
      gUartBoardStatus.stack_free_words = uxTaskGetStackHighWaterMark(NULL);
      last_stack_check = now;
    }
    WatchdogBoardProgress(kWatchdogUart);
    (void)osThreadFlagsWait(1, osFlagsWaitAny, 2);
    // Unconditional2tick delay ensures sustained IRQ/traffic cannot spin low
    // priority CPU. No UART event changes motor state or feeds the watchdog.
    (void)osDelay(2);
  }
}
bool UartBoardInit(void) {
  UartQueueInit(&tx);
  UartTransportRxInit(&rx);
  atomic_init(&pause_request, false);
  atomic_init(&paused, true);
  atomic_init(&events, 0);
  atomic_init(&rejected_tx, 0);
  const osThreadAttr_t attributes = {.name = "uartTask",
                                     .cb_mem = &task_control,
                                     .cb_size = sizeof(task_control),
                                     .stack_mem = task_stack,
                                     .stack_size = sizeof(task_stack),
                                     .priority = osPriorityLow};
  thread = osThreadNew(Run, NULL, &attributes);
  atomic_store(&initialized, thread != NULL);
  return thread != NULL;
}
void* UartBoardThread(void) { return thread; }
bool UartBoardTryEnqueue(const uint8_t* wire, size_t size) {
  if (!atomic_load(&initialized) || atomic_load(&pause_request)) {
    atomic_fetch_add(&rejected_tx, 1);
    return false;
  }
  return UartQueueTry(&tx, wire, size);
}
bool UartBoardTryReceive(uint8_t* wire, size_t capacity, size_t* size) {
  if (!size) {
    return false;
  }
  *size = 0;
  if (!atomic_load(&initialized)) {
    return false;
  }
  const UartPacket* packet = UartQueuePeek(&rx.queue);
  if (!packet || !wire || capacity < packet->size) {
    return false;
  }
  memcpy(wire, packet->bytes, packet->size);
  *size = packet->size;
  UartQueueRelease(&rx.queue);
  return true;
}
bool UartBoardSetMaintenance(bool value) {
  atomic_store(&pause_request, value);
  return !atomic_load(&initialized) || atomic_load(&paused) == value;
}
