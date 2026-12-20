#include "load_board.h"

#if HUIYA_LOAD_METER
#include <stdatomic.h>
#include <string.h>

#include "FreeRTOS.h"
#include "main.h"
#include "motor_board.h"
#include "task.h"
#include "timers.h"

// The meter and the owners' maxima. Each owner's statistics have one writer
// (that owner's task) and one reader (LoadBoardReport, which may run in a
// higher-priority task). The owner resets its fields for a new window first
// and publishes the window generation last, so a reader that sees the current
// generation sees fields of this window; between the reset and the publish it
// sees the old generation and reports zeros for that owner. Fields of a
// published window are monotone (maxima and counts), so a read in the middle
// of one update is at most one update behind.
static LoadMeter meter;
static bool ready;
volatile uint32_t gLoadBoardMaskCyclesMax;

typedef struct {
  uint32_t generation;
  uint32_t service_max, services, long_services, missed_wakes;
} SensorStats;
typedef struct {
  uint32_t generation;
  uint32_t step_max, own_max, gap_max, late_wakes;
} ControlStats;
typedef struct {
  uint32_t generation;
  uint32_t pass_max, own_max, passes, late_wakes;
  uint32_t step_max[kLoadBackgroundSteps];
} BackgroundStats;
static SensorStats sensor;
static ControlStats control;
static BackgroundStats background;

static uint32_t Cycles(void) { return DWT->CYCCNT; }

void LoadBoardInit(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  LoadMeterInit(&meter, Cycles());
  memset(&sensor, 0, sizeof(sensor));
  memset(&control, 0, sizeof(control));
  memset(&background, 0, sizeof(background));
  ready = true;
}

// The task number is the trace field of the TCB, 0 until set here, and the
// scheduler hook hands it over as the slot. Tasks never numbered stay "other".
static void Assign(void* handle, unsigned slot) {
  if (handle != NULL) {
    vTaskSetTaskNumber((TaskHandle_t)handle, (UBaseType_t)slot);
  }
}
void LoadBoardAssignTasks(void* sensor_task, void* control_task,
                          void* background_task, void* uart_task) {
  Assign(sensor_task, kLoadSlotSensor);
  Assign(control_task, kLoadSlotControl);
  Assign(background_task, kLoadSlotBackground);
  Assign(uart_task, kLoadSlotUart);
  Assign(xTimerGetTimerDaemonTaskHandle(), kLoadSlotTimer);
  Assign(xTaskGetIdleTaskHandle(), kLoadSlotIdle);
}

void LoadBoardSwitchedIn(unsigned task_number) {
  if (ready) {
    LoadMeterSwitchedIn(&meter, task_number, Cycles);
  }
}
void LoadBoardSwitchedOut(void) {
  if (ready) {
    LoadMeterSwitchedOut(&meter, Cycles);
  }
}

void LoadBoardIsrBegin(LoadIsrMark* mark) {
  LoadMeterIsrBegin(&meter, Cycles, mark);
}
void LoadBoardIsrEnd(unsigned isr_class, const LoadIsrMark* mark) {
  if (ready) {
    LoadMeterIsrEnd(&meter, isr_class, Cycles, mark);
  }
}

// Owner side: true when the owner's fields already belong to the current
// window. Otherwise the caller resets its fields and then calls Publish.
static bool Current(uint32_t generation) {
  return generation == meter.window_generation;
}
static void Publish(uint32_t* generation) {
  atomic_signal_fence(memory_order_seq_cst);  // Fields first, then the tag.
  *generation = meter.window_generation;
}

void LoadBoardSensorService(uint32_t cycles, bool long_service,
                            uint32_t missed_wakes_now) {
  if (!ready) {
    return;
  }
  if (!Current(sensor.generation)) {
    sensor.service_max = sensor.services = sensor.long_services =
        sensor.missed_wakes = 0;
    Publish(&sensor.generation);
  }
  if (cycles > sensor.service_max) {
    sensor.service_max = cycles;
  }
  ++sensor.services;
  sensor.long_services += long_service ? 1U : 0U;
  sensor.missed_wakes += missed_wakes_now;
}

void LoadBoardControlStep(uint32_t wall_cycles, uint32_t own_cycles,
                          uint32_t gap_cycles, bool late_wake) {
  if (!ready) {
    return;
  }
  if (!Current(control.generation)) {
    control.step_max = control.own_max = control.gap_max = control.late_wakes =
        0;
    Publish(&control.generation);
  }
  if (wall_cycles > control.step_max) {
    control.step_max = wall_cycles;
  }
  if (own_cycles > control.own_max) {
    control.own_max = own_cycles;
  }
  if (gap_cycles > control.gap_max) {
    control.gap_max = gap_cycles;
  }
  control.late_wakes += late_wake ? 1U : 0U;
}

void LoadBoardBackgroundPass(uint32_t wall_cycles, uint32_t own_cycles,
                             const uint32_t step_cycles[kLoadBackgroundSteps],
                             bool late_wake) {
  if (!ready) {
    return;
  }
  if (!Current(background.generation)) {
    background.pass_max = background.own_max = background.passes =
        background.late_wakes = 0;
    memset(background.step_max, 0, sizeof(background.step_max));
    Publish(&background.generation);
  }
  if (wall_cycles > background.pass_max) {
    background.pass_max = wall_cycles;
  }
  if (own_cycles > background.own_max) {
    background.own_max = own_cycles;
  }
  for (unsigned i = 0; i < kLoadBackgroundSteps; ++i) {
    if (step_cycles[i] > background.step_max[i]) {
      background.step_max[i] = step_cycles[i];
    }
  }
  ++background.passes;
  background.late_wakes += late_wake ? 1U : 0U;
}

uint64_t LoadBoardOwnCycles(void) {
  return ready ? LoadMeterOwnCycles(&meter, Cycles) : 0U;
}
uint32_t LoadBoardCycles(void) { return Cycles(); }

// The only masked section of the meter. The hold measured here runs from the
// first to the last DWT read inside the mask; the disable and restore around
// it are not in the figure.
static void Totals(LoadTotals* out) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t begin = Cycles();
  LoadMeterTotals(&meter, begin, out);
  const uint32_t held = Cycles() - begin;
  if (held > gLoadBoardMaskCyclesMax) {
    gLoadBoardMaskCyclesMax = held;
  }
  __set_PRIMASK(primask);
}

void LoadBoardMark(LoadMark* mark) {
  if (mark == NULL) {
    return;
  }
  memset(mark, 0, sizeof(*mark));
  if (!ready) {
    return;
  }
  Totals(&mark->totals);
  mark->generation = LoadMeterNewWindow(&meter);
  MotorBoardLoadReset();
}

void LoadBoardReport(const LoadMark* mark, LoadReport* out) {
  if (mark == NULL || out == NULL) {
    return;
  }
  memset(out, 0, sizeof(*out));
  if (!ready) {
    return;
  }
  LoadTotals now;
  Totals(&now);
  out->core_hz = SystemCoreClock;
  LoadReportFromTotals(&mark->totals, &now, out);
  for (unsigned i = 0; i < kLoadIsrClasses; ++i) {
    out->isr_max[i] = LoadMeterIsrMax(&meter, i);
  }
  // Reader side: an owner that has not published this window reports zeros.
  if (Current(sensor.generation)) {
    out->sensor_service_max = sensor.service_max;
    out->sensor_services = sensor.services;
    out->sensor_long_services = sensor.long_services;
    out->sensor_missed_wakes = sensor.missed_wakes;
  }
  if (Current(control.generation)) {
    out->control_step_max = control.step_max;
    out->control_step_own_max = control.own_max;
    out->control_gap_max = control.gap_max;
    out->control_late_wakes = control.late_wakes;
  }
  if (Current(background.generation)) {
    out->background_pass_max = background.pass_max;
    out->background_pass_own_max = background.own_max;
    out->background_passes = background.passes;
    out->background_late_wakes = background.late_wakes;
    memcpy(out->background_step_max, background.step_max,
           sizeof(out->background_step_max));
  }
  MotorBoardLoadRead(out->foc_isr_max, out->foc_entry_age_max);
}
#endif  // HUIYA_LOAD_METER
