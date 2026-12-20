#include "board_safe.h"

#include "main.h"

static void LowOutput(GPIO_TypeDef* port, uint32_t pin) {
  LL_GPIO_ResetOutputPin(port, pin);
  LL_GPIO_SetPinMode(port, pin, LL_GPIO_MODE_OUTPUT);
}

void BoardSafeStop(void) {
  __disable_irq();
  /* First external safety action: assert DRVOFF, even before GPIO init. */
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
  (void)RCC->AHB4ENR;
  LL_GPIO_SetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_SetPinMode(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin, LL_GPIO_MODE_OUTPUT);

  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN;
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN |
                  RCC_APB2ENR_TIM15EN | RCC_APB2ENR_TIM17EN;
  RCC->APB1LENR |= RCC_APB1LENR_TIM2EN | RCC_APB1LENR_TIM5EN;
  (void)RCC->APB1LENR;
  (void)RCC->APB2ENR;
  (void)RCC->AHB4ENR;

  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM8->BDTR &= ~TIM_BDTR_MOE;
  TIM1->CCER = 0;
  TIM8->CCER = 0;
  TIM1->DIER = 0;
  TIM8->DIER = 0;
  TIM1->CR1 = 0;
  TIM8->CR1 = 0;
  TIM2->CCER = 0;
  TIM2->DIER = 0;
  TIM2->CR1 = 0;
  TIM2->CCR2 = 0;
  TIM15->BDTR &= ~TIM_BDTR_MOE;
  TIM15->CCER = 0;
  TIM15->DIER = 0;
  TIM15->CR1 = 0;
  TIM15->CCR1 = 0;

  /* TIM17 owns the LED DMA requests and SPI4 the ADS7953 ones. Stop the
   * producers and reset BOTH DMA controllers before writing GPIO OFF: merely
   * clearing a stream EN bit can leave a pending ON transfer. This destroys
   * all DMA configurations and requires fresh initialization, never a resume.
   * Supported: current CPU GPIO writers and DMA1/2 only. A future BDMA/MDMA
   * LED writer needs its own stop/reset here before it may be enabled.
   * This software path assumes functioning CPU/bus/RCC/GPIO; it cannot
   * guarantee outputs under arbitrary hardware faults. */
  TIM17->DIER = 0;
  TIM17->CR1 = 0;
  TIM17->CCER = 0;
  TIM5->DIER = 0;
  TIM5->CR1 = 0;
  RCC->AHB1RSTR |= RCC_AHB1RSTR_DMA1RST | RCC_AHB1RSTR_DMA2RST;
  (void)RCC->AHB1RSTR;
  __DSB();
  RCC->AHB1RSTR &= ~(RCC_AHB1RSTR_DMA1RST | RCC_AHB1RSTR_DMA2RST);
  (void)RCC->AHB1RSTR;
  __DSB();

  LowOutput(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin);
  LowOutput(L_SEN_LED_GPIO_Port, L_SEN_LED_Pin);
  LowOutput(C_SEN_LED_GPIO_Port, C_SEN_LED_Pin);
  LowOutput(G_SEN_LED_GPIO_Port, G_SEN_LED_Pin);
  LowOutput(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin);
  __DSB();
}
