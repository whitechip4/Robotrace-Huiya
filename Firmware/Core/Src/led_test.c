#include "led_test.h"

#include "main.h"

static const uint32_t kStepMs = 500;
static const uint32_t kStepCount = 4;
static uint32_t last_tick_ms;
static uint32_t phase_ms;
volatile uint32_t gLedTestMask;

static void SetLeds(uint32_t mask) {
  // Clear first so two indicators never overlap during a step change.
  LL_GPIO_ResetOutputPin(STATUS_LED_0_GPIO_Port, STATUS_LED_0_Pin);
  LL_GPIO_ResetOutputPin(STATUS_LED_1_GPIO_Port, STATUS_LED_1_Pin);
  LL_GPIO_ResetOutputPin(STATUS_LED_2_GPIO_Port, STATUS_LED_2_Pin);
  if ((mask & 1U) != 0U) {
    LL_GPIO_SetOutputPin(STATUS_LED_0_GPIO_Port, STATUS_LED_0_Pin);
  }
  if ((mask & 2U) != 0U) {
    LL_GPIO_SetOutputPin(STATUS_LED_1_GPIO_Port, STATUS_LED_1_Pin);
  }
  if ((mask & 4U) != 0U) {
    LL_GPIO_SetOutputPin(STATUS_LED_2_GPIO_Port, STATUS_LED_2_Pin);
  }
  gLedTestMask = mask;
}

void LedTestInit(uint32_t now_ms) {
  LL_GPIO_SetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_ResetOutputPin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin);
  LL_GPIO_ResetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  last_tick_ms = now_ms;
  phase_ms = 0;
  SetLeds(1);
}

void LedTestPoll(uint32_t now_ms) {
  const uint32_t cycle_ms = kStepMs * kStepCount;
  const uint32_t delta_ms = now_ms - last_tick_ms;
  last_tick_ms = now_ms;
  phase_ms = (phase_ms + delta_ms % cycle_ms) % cycle_ms;
  const uint32_t step = phase_ms / kStepMs;
  const uint32_t mask = step < 3U ? 1U << step : 0U;
  if (mask != gLedTestMask) {
    SetLeds(mask);
  }
}

_Noreturn void LedTestRun(void) {
  LedTestInit(HAL_GetTick());
  for (;;) {
    LedTestPoll(HAL_GetTick());
  }
}
