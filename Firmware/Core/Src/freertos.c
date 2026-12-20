/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"

#include "cmsis_os2.h"
#include "main.h"
#include "task.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#ifdef HUIYA_PRODUCTION
#include "app_board.h"
#include "doctor_board.h"
#include "foc_timeline.h"
#include "load_board.h"
#include "load_probe.h"
#include "motor_board.h"
#include "rtos_status.h"
#include "runtime_board.h"
#include "sensor_board.h"
#include "trace_board.h"
#include "uart_board.h"
#include "uart_runtime.h"
#include "ui_board.h"
#include "watchdog_board.h"
#if HUIYA_TUNING_ENABLED
#include "tune_board.h"
#include "tune_run.h"
#else
#include "run_board.h"
#endif
#ifdef HUIYA_TIMING_PROFILE
#include "timing_profile.h"
#if HUIYA_TIMING_MOTOR
#include "timing_work.h"
#endif
#endif
#endif

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CONTROL_PERIOD_TICKS 1U
#define BACKGROUND_WORK_FLAG (1UL << 0)
#ifdef HUIYA_PRODUCTION
static const uint32_t kBackgroundPeriodTicks = 10;
// The sensor task's bounded wait: above the 1 ms longest sleep
// even when the first tick comes at once.
enum { kSensorWakeBackstopTicks = 3 };
#endif

_Static_assert(configTICK_RATE_HZ == 1000U,
               "Control period requires a 1 kHz RTOS tick");
_Static_assert(configMAX_PRIORITIES > osPriorityHigh,
               "CMSIS task priority out of range");
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* Record only. Not a complete control deadline monitor.
 * One writer each, so a plain increment never loses a count. */
static volatile uint32_t controlLateWakeCount;
static volatile uint32_t controlWaitErrorCount;
static volatile uint32_t sensorWaitErrorCount;
#ifdef HUIYA_PRODUCTION
static volatile uint32_t backgroundLateWakeCount;
static volatile uint32_t backgroundWaitErrorCount;
static volatile uint32_t sensorNotifyFailCount;    // TIM7
static volatile uint32_t imuSpiNotifyFailCount;    // SPI3
static volatile uint32_t imuTimerNotifyFailCount;  // TIM12
static volatile uint32_t opticsNotifyFailCount;    // SPI4 (optical set)
#endif
/* USER CODE END Variables */
/* Definitions for sensorTask */
osThreadId_t sensorTaskHandle;
uint32_t sensorTaskBuffer[1024];
osStaticThreadDef_t sensorTaskControlBlock;
const osThreadAttr_t sensorTask_attributes = {
    .name = "sensorTask",
    .cb_mem = &sensorTaskControlBlock,
    .cb_size = sizeof(sensorTaskControlBlock),
    .stack_mem = &sensorTaskBuffer[0],
    .stack_size = sizeof(sensorTaskBuffer),
    .priority = (osPriority_t)osPriorityAboveNormal,
};
/* Definitions for controlTask */
osThreadId_t controlTaskHandle;
uint32_t controlTaskBuffer[1024];
osStaticThreadDef_t controlTaskControlBlock;
const osThreadAttr_t controlTask_attributes = {
    .name = "controlTask",
    .cb_mem = &controlTaskControlBlock,
    .cb_size = sizeof(controlTaskControlBlock),
    .stack_mem = &controlTaskBuffer[0],
    .stack_size = sizeof(controlTaskBuffer),
    .priority = (osPriority_t)osPriorityHigh,
};
/* Definitions for backgroundTask */
osThreadId_t backgroundTaskHandle;
uint32_t backgroundTaskBuffer[1024];
osStaticThreadDef_t backgroundTaskControlBlock;
const osThreadAttr_t backgroundTask_attributes = {
    .name = "backgroundTask",
    .cb_mem = &backgroundTaskControlBlock,
    .cb_size = sizeof(backgroundTaskControlBlock),
    .stack_mem = &backgroundTaskBuffer[0],
    .stack_size = sizeof(backgroundTaskBuffer),
    .priority = (osPriority_t)osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartControlTask(void* argument);
void StartBackgroundTask(void* argument);
void StartSensorTask(void* argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, char* pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
/* osDelayUntil did not block: the deadline had passed (osErrorParameter), or
 * the tick landed after it read the count, so the deadline passed inside the
 * call (osError). Both are late releases, not faults. Any other error is a
 * wait error: counted, never fatal. */
static int DelayWasMissed(osStatus_t status) {
  return (status == osErrorParameter) || (status == osError);
}

/* osErrorISR from a task means it called the wait with PRIMASK or BASEPRI
 * still masked; osDelay would then also return at once, so the task would
 * spin until the IWDG. A task never waits inside a critical section, so close
 * the application sections left open (the port's nesting would otherwise
 * re-mask inside osDelay), drop the mask, and let the one-tick block below
 * really block. Interrupts stay off until the
 * nesting is 0; the count is only touched with interrupts masked. */
static volatile uint32_t criticalOpen;

void RtosCriticalEnter(void) {
  taskENTER_CRITICAL();
  ++criticalOpen;
}

void RtosCriticalExit(void) {
  --criticalOpen;
  taskEXIT_CRITICAL();
}

static void TaskWaitErrorUnmask(void) {
  __disable_irq();
  while (criticalOpen != 0U) {
    --criticalOpen;
    taskEXIT_CRITICAL();
  }
  __set_BASEPRI(0U);
  __enable_irq();
}

#if defined(HUIYA_PRODUCTION) && HUIYA_LOAD_PROBE
_Static_assert(portTICK_TYPE_IS_ATOMIC == 1 && configUSE_TICKLESS_IDLE == 0,
               "Probe clock requires an atomic tick and periodic SysTick");
// Do not read CTRL (COUNTFLAG is clear-on-read), or mask FOC interrupts.
// Reject a tick update, a pending-state change, or a downcounter reload
// anywhere across the sample. A pending SysTick belongs to the next tick.
static uint32_t ProbeKernelTimer(void) {
  for (;;) {
    const uint32_t tick = osKernelGetTickCount();
    const uint32_t pending = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
    const uint32_t before = SysTick->VAL;
    const uint32_t phase = SysTick->VAL;
    const uint32_t after = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
    if (osKernelGetTickCount() == tick && pending == after && phase <= before) {
      return (tick + (pending != 0U ? 1U : 0U)) * (SysTick->LOAD + 1U) +
             SysTick->LOAD - phase;
    }
  }
}
#endif

void vApplicationStackOverflowHook(xTaskHandle xTask, char* pcTaskName) {
  (void)xTask;
  (void)pcTaskName;
  /* No allocation, printf or RTOS calls in a failure hook. */
  Error_Handler();
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void) { Error_Handler(); }
/* USER CODE END 5 */

/**
 * @brief  FreeRTOS initialization
 * @param  None
 * @retval None
 */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  if ((osKernelGetState() != osKernelReady) ||
      (osKernelGetTickFreq() != 1000U)) {
    Error_Handler();
  }
#ifdef HUIYA_PRODUCTION
  LoadBoardInit();
  AppBoardInit();
  if (!UiBoardInit(osKernelGetTickCount())) {
    Error_Handler();
  }
#if HUIYA_TUNING_ENABLED
  TuneBoardInit();
#else
  RunBoardInit();
#endif
#endif
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of controlTask */
  controlTaskHandle =
      osThreadNew(StartControlTask, NULL, &controlTask_attributes);

  /* creation of backgroundTask */
  backgroundTaskHandle =
      osThreadNew(StartBackgroundTask, NULL, &backgroundTask_attributes);

  /* creation of sensorTask */
  sensorTaskHandle = osThreadNew(StartSensorTask, NULL, &sensorTask_attributes);
  /* USER CODE BEGIN RTOS_THREADS */
#ifdef HUIYA_PRODUCTION
  (void)
      UartBoardInit();  // Transport failure is diagnostic, never a motor fault.
#ifndef HUIYA_TIMING_PROFILE
  if (!DoctorBoardInit()) {
    Error_Handler();
  }
  if (!WatchdogBoardInit()) {
    Error_Handler();
  }
#endif
#endif
  if ((controlTaskHandle == NULL) || (backgroundTaskHandle == NULL) ||
      (sensorTaskHandle == NULL)) {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
 * @brief  Function implementing the controlTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void* argument) {
  /* USER CODE BEGIN StartControlTask */
  (void)argument;
  uint32_t nextWake = osKernelGetTickCount();
#ifdef HUIYA_PRODUCTION
  /* Every task exists once the scheduler runs this, the first task. */
  LoadBoardAssignTasks(sensorTaskHandle, controlTaskHandle,
                       backgroundTaskHandle, UartBoardThread());
  uint32_t load_last_begin = LoadBoardCycles();
#if HUIYA_LOAD_PROBE
  bool probe_have_begin = false;
  uint32_t probe_last_begin = 0;
#endif
#endif

  for (;;) {
    nextWake += CONTROL_PERIOD_TICKS;
#if defined(HUIYA_PRODUCTION) && HUIYA_LOAD_PROBE
    const uint32_t probe_release_tick = nextWake;
#endif
    osStatus_t status = osDelayUntil(nextWake);
    if (status != osOK) {
      /* Resync instead of spinning through expired releases. Unsigned ticks
       * also wrap normally. Never fatal: a late release
       * is counted as late, any other delay error as a wait error. */
      if (DelayWasMissed(status)) {
        ++controlLateWakeCount;
      } else {
        ++controlWaitErrorCount;
        TaskWaitErrorUnmask();
      }
      (void)osDelay(CONTROL_PERIOD_TICKS);
      nextWake = osKernelGetTickCount();
    }
#ifdef HUIYA_PRODUCTION
#if !HUIYA_TUNING_ENABLED && !defined(HUIYA_TIMING_PROFILE)
    const LoadProbeStamp probe_stamp = LoadProbeStampRead(&DWT->CYCCNT);
    const uint32_t probe_begin = probe_stamp.cycles;
    const uint32_t probe_timer = ProbeKernelTimer();
    const uint32_t probe_release_delay = LoadProbeReleaseDelay(
        probe_timer, probe_release_tick, SysTick->LOAD + 1U);
    gLoadProbeReleaseCycles = probe_begin - probe_release_delay;
#endif
    const bool load_late = status != osOK;
    const uint32_t load_begin = LoadBoardCycles();
    const uint64_t load_own_begin = LoadBoardOwnCycles();
    const uint32_t timeline_begin = FocTimelineControlBegin(load_late);
#endif

#ifdef HUIYA_TIMING_PROFILE
    const uint32_t timing_begin = TimingProfileBegin(0);
    TimingProfileControlStep();
    TimingProfileEnd(0, timing_begin);
#endif
    /* Reserved for the 1 ms vehicle-control step. No sensor acquisition,
     * FOC, motor enable, logging, or blocking device I/O is started here. */
#ifdef HUIYA_PRODUCTION
#if HUIYA_TUNING_ENABLED
    TuneRunControlStep();  // Body PI for a tuning run; idle otherwise.
#else
    RunBoardControlStep();  // The first run; idle otherwise.
#endif
    /* Right after the step, the optical set for the next one: its start is a few register writes; the hardware
       takes the set and the service collects it. Only while a run wants the
       pairs (always in the timing image). */
    RuntimeBoardOpticsControlSignal();
    FocTimelineControlEnd(timeline_begin);
    // Trace coordinator only; this does not implement the reserved controller.
    TRACE_BOARD_TICK(HAL_GetTick());
#if !HUIYA_TUNING_ENABLED && !defined(HUIYA_TIMING_PROFILE)
    const LoadProbeStamp probe_end = LoadProbeStampRead(&DWT->CYCCNT);
    LoadProbeControlEnd(probe_end.cycles - probe_begin,
                         LoadProbeOwn(probe_stamp, probe_end), probe_release_delay,
                         probe_begin - probe_last_begin, probe_have_begin,
                         load_late);
    probe_last_begin = probe_begin;
    probe_have_begin = true;
#endif
    LoadBoardControlStep(LoadBoardCycles() - load_begin,
                         (uint32_t)(LoadBoardOwnCycles() - load_own_begin),
                         load_begin - load_last_begin, load_late);
    load_last_begin = load_begin;
    WatchdogBoardProgress(kWatchdogControl);
#endif
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartBackgroundTask */
/**
 * @brief Function implementing the backgroundTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartBackgroundTask */
#if defined(HUIYA_PRODUCTION) && HUIYA_FOC_TIMELINE
/* Tuning image: longest background pass and longest start-to-start period, in
 * cycles, over the whole boot and inside the run window,
 * and the longest wall time of each step (0 log seal, 1 stack scan, 2 motor
 * background, 3 UART, 4 UI). Read over SWD. */
volatile uint32_t gBackgroundPassMax, gBackgroundPeriodMax;
volatile uint32_t gBackgroundRunPassMax, gBackgroundRunPeriodMax;
volatile uint32_t gBackgroundStepMax[5], gBackgroundPasses;
#endif
void StartBackgroundTask(void* argument) {
  /* USER CODE BEGIN StartBackgroundTask */
  (void)argument;
#ifdef HUIYA_PRODUCTION
  uint32_t next_wake = osKernelGetTickCount();
#if HUIYA_LOAD_PROBE
  uint32_t probe_last_pass = 0;
  bool probe_have_pass = false;
  uint32_t probe_stack_tick = osKernelGetTickCount();
  bool probe_have_stacks = false;
#endif
#if HUIYA_FOC_TIMELINE
  uint32_t pass_last = DWT->CYCCNT;
#endif
  bool load_late = false;
  for (;;) {
#ifdef HUIYA_TIMING_PROFILE
    const uint32_t timing_begin = TimingProfileBegin(2);
#endif
    /* Load meter: wall and own time of the pass and of each step
     * (0 log seal, 1 stack scan, 2 motor background, 3 UART, 4 UI). */
    uint32_t load_step[kLoadBackgroundSteps] = {0};
    const uint32_t load_begin = DWT->CYCCNT;
    const uint64_t load_own_begin = LoadBoardOwnCycles();
    uint32_t load_step_begin = load_begin;
#if HUIYA_TUNING_ENABLED
    TuneBoardBackground();  // Seals a finished tuning log, 480 B per pass.
    load_step[0] = DWT->CYCCNT - load_step_begin;
    load_step_begin = DWT->CYCCNT;
    TuneRunRecordStack(
        uxTaskGetStackHighWaterMark((TaskHandle_t)controlTaskHandle));
    load_step[1] = DWT->CYCCNT - load_step_begin;
    load_step_begin = DWT->CYCCNT;
#endif
    // Run fit/table math before allocating the UI/panel producer frames.
    // It remains preemptible and never runs in the sensor/FOC owners.
    MotorBoardBackground();
#if !HUIYA_TUNING_ENABLED
    RunBoardBackground();  // The first run's record and SWD arm.
#endif
    load_step[2] = DWT->CYCCNT - load_step_begin;
    load_step_begin = DWT->CYCCNT;
    UartRuntimeStep(osKernelGetTickCount());
    load_step[3] = DWT->CYCCNT - load_step_begin;
    if (!UartRuntimeUiBlocked()) {
      load_step_begin = DWT->CYCCNT;
      UiBoardStep(osKernelGetTickCount());
      load_step[4] = DWT->CYCCNT - load_step_begin;
    } else {
      UiBoardUartBlocked();
    }
#if HUIYA_FOC_TIMELINE
    {
      const uint32_t pass_end = DWT->CYCCNT;
      const uint32_t pass = pass_end - load_begin;
      const uint32_t period = load_begin - pass_last;
      pass_last = load_begin;
      if (gBackgroundPasses != 0U) {
        if (pass > gBackgroundPassMax) gBackgroundPassMax = pass;
        if (period > gBackgroundPeriodMax) gBackgroundPeriodMax = period;
        if (gFocTimelineCollect) {
          if (pass > gBackgroundRunPassMax) gBackgroundRunPassMax = pass;
          if (period > gBackgroundRunPeriodMax) gBackgroundRunPeriodMax = period;
        }
        for (unsigned i = 0; i < 5U; ++i) {
          if (load_step[i] > gBackgroundStepMax[i]) gBackgroundStepMax[i] = load_step[i];
        }
      }
      ++gBackgroundPasses;
    }
#endif
    LoadBoardBackgroundPass(DWT->CYCCNT - load_begin,
                            (uint32_t)(LoadBoardOwnCycles() - load_own_begin),
                            load_step, load_late);
#if !HUIYA_TUNING_ENABLED && !defined(HUIYA_TIMING_PROFILE)
    // Scan outside the sequence window and only once per second. Include the
    // scan in the pass wall time, so its scheduling cost remains observable.
    const uint32_t probe_tick = osKernelGetTickCount();
    const bool probe_scan = !probe_have_stacks ||
                             probe_tick - probe_stack_tick >= 1000U;
    uint32_t probe_free[kLoadProbeStacks] = {0};
    uint32_t probe_valid = 0;
    const uint32_t probe_sizes[kLoadProbeStacks] = {
        sizeof(controlTaskBuffer) / sizeof(controlTaskBuffer[0]),
        sizeof(sensorTaskBuffer) / sizeof(sensorTaskBuffer[0]),
        sizeof(backgroundTaskBuffer) / sizeof(backgroundTaskBuffer[0]),
        UartBoardStackWords()};
    if (probe_scan) {
      const TaskHandle_t probe_tasks[kLoadProbeStacks] = {
          (TaskHandle_t)controlTaskHandle, (TaskHandle_t)sensorTaskHandle,
          (TaskHandle_t)backgroundTaskHandle, (TaskHandle_t)UartBoardThread()};
      for (unsigned i = 0; i < kLoadProbeStacks; ++i) {
        if (probe_tasks[i] != NULL) {
          probe_free[i] = uxTaskGetStackHighWaterMark(probe_tasks[i]);
          probe_valid |= 1U << i;
        }
      }
      probe_stack_tick = probe_tick;
      probe_have_stacks = true;
    }
    LoadProbeBegin(&gLoadProbeBackground.sequence);
    ++gLoadProbeBackground.passes;
    if (probe_have_pass) {
      LoadProbeMax(&gLoadProbeBackground.period_max,
                    load_begin - probe_last_pass);
    }
    LoadProbeMax(&gLoadProbeBackground.wall_max, DWT->CYCCNT - load_begin);
    if (probe_scan) {
      for (unsigned i = 0; i < kLoadProbeStacks; ++i) {
        gLoadProbeBackground.stack_free_words[i] = probe_free[i];
        gLoadProbeBackground.stack_size_words[i] = probe_sizes[i];
      }
      gLoadProbeBackground.stack_valid = probe_valid;
    }
    LoadProbeMax(&gLoadProbeBackground.wall_max, DWT->CYCCNT - load_begin);
    LoadProbeEnd(&gLoadProbeBackground.sequence);
    probe_last_pass = load_begin;
    probe_have_pass = true;
#endif
#ifdef HUIYA_TIMING_PROFILE
    TimingProfileEnd(2, timing_begin);
#if HUIYA_TIMING_MOTOR
    TimingWorkStep();
#endif
    TimingProfileBackgroundDone(osKernelGetTickCount() - next_wake);
    TimingProfileStacks(
        uxTaskGetStackHighWaterMark((TaskHandle_t)controlTaskHandle),
        uxTaskGetStackHighWaterMark((TaskHandle_t)sensorTaskHandle),
        uxTaskGetStackHighWaterMark(NULL));
#endif
    next_wake += kBackgroundPeriodTicks;
    WatchdogBoardProgress(kWatchdogBackground);
    const osStatus_t status = osDelayUntil(next_wake);
    if (status != osOK) {
      // Never fatal; the stop came from here.
      if (DelayWasMissed(status)) {
        ++backgroundLateWakeCount;
      } else {
        ++backgroundWaitErrorCount;
        TaskWaitErrorUnmask();
      }
      (void)osDelay(kBackgroundPeriodTicks);
      next_wake = osKernelGetTickCount();
    }
    load_late = status != osOK;
  }
#else
  for (;;) {
    uint32_t flags =
        osThreadFlagsWait(BACKGROUND_WORK_FLAG, osFlagsWaitAny, osWaitForever);
    if ((flags & osFlagsError) != 0U) {
      TaskWaitErrorUnmask();
      (void)osDelay(1U);  // Not fatal; block so an error cannot spin.
    }
  }
#endif
  /* USER CODE END StartBackgroundTask */
}

/* USER CODE BEGIN Header_StartSensorTask */
/* Dedicated owner of asynchronous sensor and display transports. */
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void* argument) {
  /* USER CODE BEGIN StartSensorTask */
  (void)argument;
#ifdef HUIYA_PRODUCTION
  if (!RuntimeBoardInit()) {
    Error_Handler();
  }
  RuntimeBoardStartWake();
#ifdef HUIYA_TIMING_PROFILE
  TimingProfileStart();
#endif
#endif
  for (;;) {
#ifdef HUIYA_PRODUCTION
    /* TIM7 is one pulse, re-armed at the end of each pass, at most 1 ms
       ahead. A bounded wait keeps the service going if a wake is ever lost:
       with no wake in 3 ticks (2 to 3 ms) the pass runs anyway
       and counts it in gRuntimeBoardStatus.wake_wait_timeouts (a lost
       wake or a late one). */
    const uint32_t flags =
        osThreadFlagsWait(1U, osFlagsWaitAny, kSensorWakeBackstopTicks);
    if (flags == (uint32_t)osFlagsErrorTimeout) {
      RuntimeBoardWaitTimeout();
    } else if ((flags & osFlagsError) != 0U) {
      /* Any other wait error is not fatal: count it,
         block one tick so it cannot spin above the lower tasks, and run the
         pass as for a wake. */
      ++sensorWaitErrorCount;
      TaskWaitErrorUnmask();
      (void)osDelay(1U);
    }
#else
    const uint32_t flags = osThreadFlagsWait(1U, osFlagsWaitAny, osWaitForever);
    if ((flags & osFlagsError) != 0U) {
      ++sensorWaitErrorCount;  // Not fatal.
      TaskWaitErrorUnmask();
      (void)osDelay(1U);
    }
#endif
#ifdef HUIYA_PRODUCTION
#ifdef HUIYA_TIMING_PROFILE
    const bool timing_sample = TimingProfileSensorSample();
    const uint32_t timing_begin = timing_sample ? TimingProfileBegin(1) : 0U;
#endif
    RuntimeBoardStep();
    WatchdogBoardProgress(kWatchdogSensor);
#ifdef HUIYA_TIMING_PROFILE
    if (timing_sample) {
      TimingProfileEnd(1, timing_begin);
    }
#endif
#endif
  }
  /* USER CODE END StartSensorTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
#ifdef HUIYA_PRODUCTION
void RtosStatusRead(RtosStatus* out) {
  out->control_late = controlLateWakeCount;
  out->background_late = backgroundLateWakeCount;
  out->sensor_notify_failures =
      sensorNotifyFailCount + imuSpiNotifyFailCount + imuTimerNotifyFailCount +
      opticsNotifyFailCount;
  out->wait_errors =
      controlWaitErrorCount + backgroundWaitErrorCount + sensorWaitErrorCount;
}
// TIM7 ownership stays in the handwritten production adapter. IRQ priority 6
// permits the CMSIS/FreeRTOS notification; all device work runs in sensorTask.
// End of an IMU transfer. Only wakes the service, which owns the transfer state
// and still needs the EOT flag, so the line itself is masked here: on the robot,
// clearing IER did not stop the interrupt and the handler starved every task.
// The service unmasks the line when it starts the next transfer.
// With the background reads on the handler finishes the read
// itself and wakes the service only when a frame was published.
void SPI3_IRQHandler(void) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  bool wake = true;
  if (DeviceBoardImuStreamActive()) {
    wake = DeviceBoardImuStreamSpiIrq();  // Masks the line itself.
  } else {
    NVIC_DisableIRQ(SPI3_IRQn);
  }
  if (wake) {
    RuntimeBoardWake();
    // A failed notify is not fatal: count it; the
    // frame stays published and the service wakes at its next period anyway.
    if ((osThreadFlagsSet(sensorTaskHandle, 1U) & osFlagsError) != 0U) {
      ++imuSpiNotifyFailCount;
    }
  }
#if HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
}
// TIM12: the IMU read period. Starts the next read; wakes the
// service only if it finished one whose end interrupt was missed.
void TIM8_BRK_TIM12_IRQHandler(void) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  if (DeviceBoardImuStreamTimerIrq()) {
    RuntimeBoardWake();
    // A failed notify is not fatal: count it; the frame
    // stays published and the service wakes at its stall deadline anyway.
    if ((osThreadFlagsSet(sensorTaskHandle, 1U) & osFlagsError) != 0U) {
      ++imuTimerNotifyFailCount;
    }
  }
#if HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
}
void TIM7_IRQHandler(void) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  LoadIsrMark load_mark;
  LoadBoardIsrBegin(&load_mark);
  TIM7->SR = 0;
  RuntimeBoardWake();
  // A failed notify is not fatal: count it;
  // the sensor task still runs at its 3-tick wait bound.
  if ((osThreadFlagsSet(sensorTaskHandle, 1U) & osFlagsError) != 0U) {
    ++sensorNotifyFailCount;
  }
  LoadBoardIsrEnd(kLoadIsrSensorWake, &load_mark);
#if HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
}
/* The optical set.
   SPI4 (NVIC 6): once per set at its EOT; the body masks its own line and
   records the time, and the service polls and releases the set. TIM5
   (NVIC 5, no RTOS call): the one-shot that starts the ON marker ADC.
   Neither waits nor recovers anything (that is sensorTask's). */
void SPI4_IRQHandler(void) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  if (SensorBoardSpiIrq()) {
    RuntimeBoardWake();
    // A failed notify is not fatal: the service still
    // looks at the held set at its overdue time.
    if ((osThreadFlagsSet(sensorTaskHandle, 1U) & osFlagsError) != 0U) {
      ++opticsNotifyFailCount;
    }
  }
#if HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
}
void TIM5_IRQHandler(void) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  SensorBoardMarkerIrq();
#if HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
}
#endif

/* USER CODE END Application */
