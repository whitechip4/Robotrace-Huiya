#include "watchdog_board.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "main.h"
#include "motor_bench.h"
#include "motor_board.h"
#include "task.h"
#include "uart_board.h"
#include "ui_board.h"
#if HUIYA_TUNING_ENABLED
#include "tune_run.h"
#else
#include "run_board.h"
#endif

volatile WatchdogBoardStatus gWatchdogBoard;
bool WatchdogBoardPrevious(WatchdogResetRecord* record, uint32_t* flags) {
  *record = gWatchdogBoard.previous;
  *flags = gWatchdogBoard.reset_flags;
  return gWatchdogBoard.previous_valid;
}

#ifndef HUIYA_TIMING_PROFILE
enum { kPeriodMs = 10, kDeadlineCycles = 280000U * 250U };
static StaticTask_t task_control;
static uint32_t task_stack[256];
static volatile uint32_t completed[kWatchdogTasks];
static Watchdog watchdog;
// DTCM, outside startup's zeroed BSS and outside cacheable AXI RAM. Never used
// as motor authorization. Only an IWDG reset plus magic/version/CRC accepts it.
static volatile WatchdogResetRecord retained
    __attribute__((section(".noinit")));
// Same region. Lets the PC tool see a reset without reading at its instant.
static WatchdogBootCount retained_boot __attribute__((section(".noinit")));
#if HUIYA_TUNING_ENABLED && HUIYA_FOC_TIMELINE
volatile uint32_t gWatchdogInjectNoProgress;
#endif

void WatchdogBoardProgress(WatchdogTask task) {
  if ((unsigned)task < kWatchdogFocLeft) {
#if HUIYA_TUNING_ENABLED && HUIYA_FOC_TIMELINE
    if (gWatchdogInjectNoProgress & (1U << (unsigned)task)) {
      return;
    }
#endif
    ++completed[task];
  }
}

static void Remember(uint32_t now, uint32_t tick, uint32_t motor_mask) {
  WatchdogResetRecord record = {.expired = watchdog.expired,
                                .cycles = now,
                                .tick = tick,
                                .ui_state = gUiBoardStatus.operation.state,
                                .reset_flags = gWatchdogBoard.reset_flags,
                                .motor_mask = motor_mask,
                                .late_cycles = watchdog.late,
                                .boot = gWatchdogBoard.boot};
#if HUIYA_TUNING_ENABLED
  TuneRunStatus view;
  TuneRunRead(&view);
  record.tune_state = view.state;
#else
  RunBoardView view;
  RunBoardRead(&view);
  record.run_state = view.state;
#endif
  WatchdogRecordSeal(&record);
  const uint32_t magic = record.magic;
  record.magic = 0U;
  retained.magic = 0U;
  __DMB();
  retained = record;
  __DMB();
  retained.magic = magic;
  __DSB();
}

static void Run(void* argument) {
  (void)argument;
  uint32_t next = osKernelGetTickCount();
  for (;;) {
    next += kPeriodMs;
    if (osDelayUntil(next) != osOK) {
      (void)osDelay(kPeriodMs);
      next = osKernelGetTickCount();
    }
    // Stack scan uses RTOS and runs outside the short masked verdict section.
    gWatchdogBoard.stack_free_words = uxTaskGetStackHighWaterMark(NULL);
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = DWT->CYCCNT;
    const uint32_t tick = osKernelGetTickCount();
    uint32_t snapshot[kWatchdogTasks];
    for (unsigned i = 0; i < kWatchdogFocLeft; ++i) {
      snapshot[i] = completed[i];
    }
    const uint32_t motor_mask =
        MotorBoardWatchdogRead(&snapshot[kWatchdogFocLeft]);
    const uint32_t period = now - watchdog.checked;
    if (period > gWatchdogBoard.period_max_cycles) {
      gWatchdogBoard.period_max_cycles = period;
    }
    WatchdogFocDemand(&watchdog, now, motor_mask, snapshot);
    const bool clock_ok = WatchdogClockStep(
        &watchdog, now, tick,
        (CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U &&
            (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U);
    if (!clock_ok || !WatchdogStep(&watchdog, now, snapshot)) {
      gWatchdogBoard.expired = watchdog.expired;
      // Mask is already held: no pending arm may run before destructive stop.
      MotorBoardSupervisorStop(kBackendSupervisor);
      Remember(now, tick, motor_mask);  // Outputs off before CRC/snapshot work.
      Error_Handler();
      for (;;) {
      }
    }
    ++gWatchdogBoard.checks;
    IWDG1->KR = 0xAAAAU;  // The only periodic hardware refresh owner.
    __set_PRIMASK(mask);
  }
}

bool WatchdogBoardInit(void) {
  if (SystemCoreClock != 280000000U) {
    return false;
  }
  gWatchdogBoard = (WatchdogBoardStatus){0};
  gWatchdogBoard.reset_flags = RCC->RSR;
  gWatchdogBoard.boot = WatchdogBootAdvance(&retained_boot);
  const WatchdogResetRecord previous = retained;
  if ((RCC->RSR & RCC_RSR_IWDG1RSTF) && WatchdogRecordValid(&previous)) {
    gWatchdogBoard.previous = previous;
    gWatchdogBoard.previous_valid = true;
  }
  retained.magic = 0U;
  __DSB();
  RCC->RSR |= RCC_RSR_RMVF;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uint32_t required = (1U << kWatchdogControl) | (1U << kWatchdogSensor) |
                      (1U << kWatchdogBackground) | (1U << kWatchdogDoctor);
  if (UartBoardThread() != NULL) {
    required |= 1U << kWatchdogUart;
  }
  WatchdogInit(&watchdog, DWT->CYCCNT, kDeadlineCycles, required);
  watchdog.clock_tick = osKernelGetTickCount();
  const osThreadAttr_t attributes = {.name = "watchdogTask",
                                     .cb_mem = &task_control,
                                     .cb_size = sizeof(task_control),
                                     .stack_mem = task_stack,
                                     .stack_size = sizeof(task_stack),
                                     .priority = osPriorityNormal};
  if (osThreadNew(Run, NULL, &attributes) == NULL) {
    return false;
  }
  // Debug attach may change this later; the hardware test checks it again.
  DBGMCU->APB4FZ1 &= ~DBGMCU_APB4FZ1_DBG_IWDG1;
  IWDG1->KR = 0xCCCCU;
  IWDG1->KR = 0x5555U;
  IWDG1->PR = 3U;
  IWDG1->RLR = 999U;
  const uint32_t began = DWT->CYCCNT;
  unsigned attempts = 0;
  while (IWDG1->SR != 0U) {
    // Independent iteration bound also terminates if DWT never starts.
    if (DWT->CYCCNT - began >= 2800000U || ++attempts >= 1000000U) {
      return false;
    }
  }
  IWDG1->KR = 0xAAAAU;  // Initial reload after configuration, before RTOS.
  return true;
}
#endif
