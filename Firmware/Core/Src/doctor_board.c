#include "doctor_board.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "main.h"
#include "motor_board.h"
#include "motor_bench.h"
#include "runtime_board.h"
#if !HUIYA_TUNING_ENABLED
#include "run_board.h"
#endif
#include "task.h"
#include "timing_probe.h"
#include "watchdog_board.h"

enum { kPeriodTicks = 2, kCyclesPerUs = 280 };

volatile DoctorBoardStatus gDoctorBoard;
#if HUIYA_FOC_TIMELINE
// Tuning image only, written over SWD: a battery voltage the supervisor sees
// instead of the real one, and one pause of the task that lets the lease lapse.
volatile float gDoctorInjectBatteryV;
volatile uint32_t gDoctorInjectStallMs;
#endif

// DTCM on purpose, like every task stack: a FOC interrupt stacks onto it.
static StaticTask_t task_control;
static uint32_t task_stack[256];
static Doctor doctor;

// The optical pairs come every 200 ms (1 ms in "T:Line") while demanded.
static const DoctorConfig kConfig = {.fatal_after_ms = 3000U,
                                     .imu_max_age_ms = 20U,
                                     .optical_max_age_ms = 500U,
                                     .battery_max_age_ms = 300U,
                                     .battery_idle_age_ms = 300U,
                                     .min_bus_v = 6.5f,
                                     .max_bus_v = 8.6f};

static uint32_t AgeMs(uint64_t now_us, uint64_t then_us) {
  return now_us >= then_us ? (uint32_t)((now_us - then_us) / 1000U) : 0U;
}

// backend_fault says why the outputs stopped; fault also carries what the bench
// reported when the backend stopped without a reason of its own.
static DoctorStopClass StopClass(const MotorBoardPeekView* motor) {
  switch (motor->backend_fault) {
    case 0U:
      return motor->fault != 0U ? kDoctorStopFoc : kDoctorStopNormal;
    case kBackendDuration:
      return kDoctorStopNormal;
    case kBackendDriver:
    case kBackendCurrent:
    case kBackendDeadline:
    case kBackendWindow:
    case kBackendSpeed:
    case kBackendGround:
    case kBackendTune:
    // A first or second run stopped by a time guard: RunStep and D_off both
    // failed. kBackendDuration above stays normal for
    // the tuning and speed runs.
    case kBackendRunDeadline:
      return kDoctorStopFoc;
    case kBackendBattery:
    case kBackendSensor:
    case kBackendSensorStale:
    case kBackendSupervisor:
      return kDoctorStopSupervised;
    default:
      return kDoctorStopOther;
  }
}

static void Step(uint32_t now_ms) {
  static MotorBoardPeekView motor;
  static RuntimeBoardPeekView runtime;
  static uint32_t runtime_sequence, runtime_at_ms;
  static DoctorOpticalClock optical_clock;
  // A failed peek keeps the last view; the runtime age below keeps growing.
  (void)MotorBoardPeek(&motor);
  RuntimeBoardPeekView peek;
  if (RuntimeBoardPeek(&peek) && peek.sequence != runtime_sequence) {
    runtime = peek;
    runtime_sequence = peek.sequence;
    runtime_at_ms = now_ms;
  }
  // Ages inside the snapshot use its own clock; time since the last publish is
  // added on this clock, so a stopped publisher does not freeze them.
  const uint32_t publish_age_ms = now_ms - runtime_at_ms;
  // Only while the optics are demanded, from each demand's start: no pairs
  // while none is wanted is no failure.
  const uint32_t optical_age_ms = DoctorOpticalAge(
      &optical_clock, runtime.optical_enabled, runtime.optical_demands,
      runtime.sensor_completed, now_ms);
  MotorBoardSupervisorView supervised;
  MotorBoardSupervisorRead(&supervised);
  if (supervised.active && supervised.bus_valid) {
    // Record only: the run's bus voltage age it judges by.
    TimingDoctorBattery(supervised.bus_age_us);
  }
  const DoctorStopClass stop_class = StopClass(&motor);
  const DoctorInput input = {
      .now_ms = now_ms,
      .driving = motor.active && motor.phase == (uint32_t)kMotorBenchRun,
      .stop_class = stop_class,
      .imu_ready = runtime.imu_ready,
      .acquisition_paused = runtime.acquisition_paused,
      .oled_ready = runtime.oled_ready,
      .imu_age_ms = AgeMs(runtime.now_us, runtime.imu_received_us) + publish_age_ms,
      .optical_enabled = runtime.optical_enabled,
      .optical_age_ms = optical_age_ms,
      .battery_valid = runtime.battery_valid,
      .battery_age_ms =
          AgeMs(runtime.now_us, runtime.battery_received_us) + publish_age_ms,
      .battery_v = runtime.battery_v,
      .run_active = supervised.active,
      .battery_judged = supervised.battery_judged,
      .floor_run = supervised.floor_run,
      .ground_stale = supervised.ground_stale,
      .run_elapsed_us = supervised.run_elapsed_us,
      .run_limit_us = supervised.run_limit_us,
      .run_battery_valid = supervised.bus_valid,
#if HUIYA_FOC_TIMELINE
      .run_battery_v = gDoctorInjectBatteryV != 0.0f ? gDoctorInjectBatteryV
                                                     : supervised.bus_v,
#else
      .run_battery_v = supervised.bus_v,
#endif
      .run_battery_age_us = supervised.bus_age_us,
      .run_battery_invalid = supervised.bus_invalid,
#if !HUIYA_TUNING_ENABLED
      .record_fatal = RunBoardRecordFatal(),
#endif
  };
  DoctorStep(&doctor, &input);
  switch (doctor.verdict) {
    case kDoctorVerdictRunTime:
      MotorBoardSupervisorStop(kBackendDuration);
      break;
    case kDoctorVerdictGround:
      MotorBoardSupervisorStop(kBackendGround);
      break;
    case kDoctorVerdictBatteryLow:
      // Brakes only in a run that can brake (run_board); otherwise it cuts.
#if !HUIYA_TUNING_ENABLED
      if (RunBoardSupervisorBrake()) {
        break;
      }
#endif
      MotorBoardSupervisorStop(kBackendBattery);
      break;
    // on a floor run the battery verdict is a
    // read but invalid value; the run stops by braking on wheel speed while
    // the motor side carries the last good reading. Otherwise it cuts.
    case kDoctorVerdictBattery:
#if !HUIYA_TUNING_ENABLED
      if (input.floor_run && RunBoardSupervisorBrake()) {
        break;
      }
#endif
      MotorBoardSupervisorStop(kBackendBattery);
      break;
    default:
      break;
  }
  MotorBoardSupervisorRenew();
}

static void Run(void* argument) {
  (void)argument;
  uint32_t next = osKernelGetTickCount();
  uint32_t last_begin = 0;
  bool have_last = false;
  gDoctorBoard.period_min_us = UINT32_MAX;
  for (;;) {
    next += kPeriodTicks;
    if (osDelayUntil(next) != osOK) {
      ++gDoctorBoard.late;
      (void)osDelay(kPeriodTicks);
      next = osKernelGetTickCount();
    }
#if HUIYA_FOC_TIMELINE
    if (gDoctorInjectStallMs != 0U) {
      const uint32_t stall_ms = gDoctorInjectStallMs;
      gDoctorInjectStallMs = 0U;
      (void)osDelay(stall_ms);
      next = osKernelGetTickCount();
    }
#endif
    const uint32_t begin = DWT->CYCCNT;
    if (have_last) {
      const uint32_t period = (begin - last_begin) / kCyclesPerUs;
      if (period > gDoctorBoard.period_max_us) {
        gDoctorBoard.period_max_us = period;
      }
      if (period < gDoctorBoard.period_min_us) {
        gDoctorBoard.period_min_us = period;
      }
    }
    last_begin = begin;
    have_last = true;
    Step(osKernelGetTickCount());
    gDoctorBoard.doctor = doctor.status;
    const uint32_t exec = (DWT->CYCCNT - begin) / kCyclesPerUs;
    if (exec > gDoctorBoard.exec_max_us) {
      gDoctorBoard.exec_max_us = exec;
    }
    gDoctorBoard.stack_free_words = uxTaskGetStackHighWaterMark(NULL);
    WatchdogBoardProgress(kWatchdogDoctor);
  }
}

bool DoctorBoardInit(void) {
  DoctorInit(&doctor, &kConfig);
  const osThreadAttr_t attributes = {.name = "doctorTask",
                                     .cb_mem = &task_control,
                                     .cb_size = sizeof(task_control),
                                     .stack_mem = task_stack,
                                     .stack_size = sizeof(task_stack),
                                     .priority = osPriorityNormal};
  return osThreadNew(Run, NULL, &attributes) != NULL;
}
