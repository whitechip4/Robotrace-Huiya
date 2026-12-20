#include "fan_board.h"

#include "main.h"

static const uint32_t kFrequencyHz = 20000;
static const uint32_t kDutyPercent = 3;
static const uint32_t kClockHz = 280000000;
static bool running;

static void Stop(void) {
  TIM2->CCER = 0;
  LL_TIM_DisableCounter(TIM2);
  LL_TIM_OC_SetCompareCH2(TIM2, 0);
  LL_GPIO_ResetOutputPin(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin);
  LL_GPIO_SetPinMode(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin,
                     LL_GPIO_MODE_OUTPUT);
  running = false;
}

void FanBoardInit(void) { Stop(); }

bool FanBoardSetTest(bool enabled) {
  if (!enabled) {
    Stop();
    return true;
  }
  // Match the frozen board clock and generated timer setup before enabling.
  // Do not silently adapt to a clock-tree or CubeMX resource change.
  const uint32_t period = kClockHz / kFrequencyHz;
  if (SystemCoreClock != kClockHz || TIM2->PSC != 0 ||
      TIM2->ARR != period - 1U) {
    Stop();
    return false;
  }
  if (!running) {
    Stop();
    LL_TIM_OC_SetCompareCH2(TIM2, period * kDutyPercent / 100U);
    LL_TIM_SetCounter(TIM2, 0);
    LL_TIM_GenerateEvent_UPDATE(TIM2);
    LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH2);
    LL_GPIO_SetPinMode(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin,
                       LL_GPIO_MODE_ALTERNATE);
    LL_TIM_EnableCounter(TIM2);
    running = true;
  }
  return true;
}

bool FanBoardRunning(void) { return running; }
