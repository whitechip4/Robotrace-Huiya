#include "suction_test.h"

#include "diag_board.h"
#include "main.h"
#include "suction_hold.h"

volatile SuctionTestStatus gSuctionTestStatus;

_Noreturn void SuctionTestFaultStop(void) {
  __disable_irq();
  // No HAL, clock, interrupt, ADC, or SPI dependency in the fault path.
  RCC->APB1LENR |= RCC_APB1LENR_TIM2EN;
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
  (void)RCC->AHB4ENR;
  TIM2->CCER = 0;
  TIM2->CR1 = 0;
  TIM2->CCR2 = 0;
  LL_GPIO_ResetOutputPin(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin);
  LL_GPIO_SetPinMode(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin,
                     LL_GPIO_MODE_OUTPUT);
  gSuctionTestStatus.running = 0;
  gSuctionTestStatus.fault = 1;
  for (;;) {
  }
}

void NMI_Handler(void) { SuctionTestFaultStop(); }
void HardFault_Handler(void) { SuctionTestFaultStop(); }
void MemManage_Handler(void) { SuctionTestFaultStop(); }
void BusFault_Handler(void) { SuctionTestFaultStop(); }
void UsageFault_Handler(void) { SuctionTestFaultStop(); }

_Noreturn void SuctionTestRun(void) {
  SuctionHold hold;
  SuctionHoldInit(&hold);
  DiagBoardSafe();
  gSuctionTestStatus.frequency_hz = 20000;
  const uint32_t kDutyPercent = 10;
  gSuctionTestStatus.duty_percent = kDutyPercent;
  bool running = false;
  for (;;) {
    const uint32_t now_ms = HAL_GetTick();
    const bool pressed =
        LL_GPIO_IsInputPinSet(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == 0U;
    const bool next = SuctionHoldStep(&hold, pressed, false, now_ms);
    // Off is applied before telemetry, with no release debounce or UART wait.
    if (next != running) {
      if (!DiagBoardSetSuctionTest(next)) {
        SuctionTestFaultStop();
      }
      running = next;
    }
    gSuctionTestStatus.tick_ms = now_ms;
    gSuctionTestStatus.pressed = pressed ? 1U : 0U;
    gSuctionTestStatus.armed = hold.armed ? 1U : 0U;
    gSuctionTestStatus.running = running ? 1U : 0U;
  }
}
