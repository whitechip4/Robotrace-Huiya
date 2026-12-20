#include "app_board.h"

#include "main.h"

static const uint32_t kBeepHz = 2000;
static uint32_t tone_hz;

static void StopBeep(void) {
  LL_TIM_DisableAllOutputs(TIM15);
  TIM15->CCER = 0;
  LL_TIM_DisableCounter(TIM15);
  LL_GPIO_ResetOutputPin(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin);
  LL_GPIO_SetPinMode(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin, LL_GPIO_MODE_OUTPUT);
  tone_hz = 0;
}

void AppBoardInit(void) {
  StopBeep();
  AppBoardSetHeartbeat(false);
  LL_GPIO_ResetOutputPin(STATUS_LED_1_GPIO_Port, STATUS_LED_1_Pin);
  LL_GPIO_ResetOutputPin(STATUS_LED_2_GPIO_Port, STATUS_LED_2_Pin);
}

bool AppBoardPressed(void) {
  return LL_GPIO_IsInputPinSet(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == 0U;
}

void AppBoardSetHeartbeat(bool on) {
  if (on) {
    LL_GPIO_SetOutputPin(STATUS_LED_0_GPIO_Port, STATUS_LED_0_Pin);
  } else {
    LL_GPIO_ResetOutputPin(STATUS_LED_0_GPIO_Port, STATUS_LED_0_Pin);
  }
}

void AppBoardSetIndicators(uint8_t bits) {
  AppBoardSetHeartbeat((bits & 1U) != 0U);
  if ((bits & 2U) != 0U) {
    LL_GPIO_SetOutputPin(STATUS_LED_1_GPIO_Port, STATUS_LED_1_Pin);
  } else {
    LL_GPIO_ResetOutputPin(STATUS_LED_1_GPIO_Port, STATUS_LED_1_Pin);
  }
  if ((bits & 4U) != 0U) {
    LL_GPIO_SetOutputPin(STATUS_LED_2_GPIO_Port, STATUS_LED_2_Pin);
  } else {
    LL_GPIO_ResetOutputPin(STATUS_LED_2_GPIO_Port, STATUS_LED_2_Pin);
  }
}

void AppBoardSetBeep(bool on) { AppBoardSetTone(on ? kBeepHz : 0U); }

void AppBoardSetTone(uint32_t hz) {
  if (hz < 300U || hz > 10000U) {
    if (tone_hz != 0U) {
      StopBeep();
    }
    return;
  }
  if (tone_hz == hz) {
    return;
  }
  // Generated clock configuration supplies TIM15 from SystemCoreClock.
  // Retain CubeMX's PWM mode, polarity, alternate function and prescaler.
  if (TIM15->PSC > 65535U) {
    StopBeep();
    return;
  }
  const uint32_t period = SystemCoreClock / (TIM15->PSC + 1U) / hz;
  if (period < 2U || period > 65536U) {
    StopBeep();
    return;
  }
  if (tone_hz != 0U) {
    // CubeMX enables ARR and CH1 compare preloads. Keep the running phase;
    // suppress update transfer until both preloads are written. The next
    // normal overflow applies the pair, without a forced update or CNT reset.
    const bool updates_enabled = LL_TIM_IsEnabledUpdateEvent(TIM15) != 0U;
    LL_TIM_DisableUpdateEvent(TIM15);
    LL_TIM_SetAutoReload(TIM15, period - 1U);
    LL_TIM_OC_SetCompareCH1(TIM15, period / 2U);
    if (updates_enabled) {
      LL_TIM_EnableUpdateEvent(TIM15);
    }
    tone_hz = hz;
    return;
  }
  LL_TIM_SetAutoReload(TIM15, period - 1U);
  LL_TIM_OC_SetCompareCH1(TIM15, period / 2U);
  LL_TIM_SetCounter(TIM15, 0);
  LL_TIM_GenerateEvent_UPDATE(TIM15);
  LL_TIM_CC_EnableChannel(TIM15, LL_TIM_CHANNEL_CH1);
  LL_TIM_EnableAllOutputs(TIM15);
  LL_GPIO_SetPinMode(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin,
                     LL_GPIO_MODE_ALTERNATE);
  LL_TIM_EnableCounter(TIM15);
  tone_hz = hz;
}
