#include "board_safe.h"
#include "main.h"
#include "plan_bench.h"

#ifndef HUIYA_PLAN_BENCH_BUILD_ID
#define HUIYA_PLAN_BENCH_BUILD_ID 0u
#endif
const uint32_t kPlanBenchBuildId __attribute__((used)) =
    HUIYA_PLAN_BENCH_BUILD_ID;

volatile uint32_t gPlanBenchMailbox[kPlanBenchWords]
    __attribute__((used, aligned(32)));
static PlanBench bench;
static uint32_t previous_cycles;
static uint64_t extended_cycles;

static uint64_t Cycles(void) {
  const uint32_t current = DWT->CYCCNT;
  extended_cycles += (uint32_t)(current - previous_cycles);
  previous_cycles = current;
  return extended_cycles;
}
static uint64_t Microseconds(uint64_t cycles) {
  return cycles / SystemCoreClock * 1000000u +
         cycles % SystemCoreClock * 1000000u / SystemCoreClock;
}
static bool Disabled(void) {
  return (DRV_DRVOFF_GPIO_Port->ODR & DRV_DRVOFF_Pin) != 0 && TIM1->CCER == 0 &&
         TIM8->CCER == 0 && TIM2->CCER == 0 && TIM15->CCER == 0 &&
         (TIM1->BDTR & TIM_BDTR_MOE) == 0 && (TIM8->BDTR & TIM_BDTR_MOE) == 0 &&
         (TIM15->BDTR & TIM_BDTR_MOE) == 0 &&
         (SUCTION_PWM_GPIO_Port->ODR & SUCTION_PWM_Pin) == 0 &&
         (L_SEN_LED_GPIO_Port->ODR & L_SEN_LED_Pin) == 0 &&
         (C_SEN_LED_GPIO_Port->ODR & C_SEN_LED_Pin) == 0 &&
         (G_SEN_LED_GPIO_Port->ODR & G_SEN_LED_Pin) == 0 &&
         (BUZZER_PWM_GPIO_Port->ODR & BUZZER_PWM_Pin) == 0;
}
_Noreturn void PlanBenchRun(void) {
  BoardSafeStop();  // Also disables IRQs; no RTOS or peripheral startup below.
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0) {
    SCB_DisableDCache();
  }
  __DSB();
  __ISB();
  SystemCoreClockUpdate();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  previous_cycles = 0;
  extended_cycles = 0;
  const PlanBenchPlatform platform = {
      .core_hz = SystemCoreClock,
      .cache_flags = ((SCB->CCR & SCB_CCR_IC_Msk) != 0 ? 1u : 0u) |
                     ((SCB->CCR & SCB_CCR_DC_Msk) != 0 ? 2u : 0u),
      .irq_disabled = __get_PRIMASK(),
      .build_id = *(const volatile uint32_t*)&kPlanBenchBuildId};
  if (!Disabled() ||
      !PlanBenchInit(&bench, gPlanBenchMailbox, &gRouteRecordMemory,
                     &gRoutePlanMemory, &platform)) {
    Error_Handler();
  }
  // Extend DWT on every iteration and on both sides of every slice. As with
  // any32-bit polling extension, the adapter must read at least once per
  // 2^32 core cycles; a paused debugger invalidates timing. No claimed MCU
  // timing result is produced by the host-only tests.
  for (;;) {
    const uint64_t before = Cycles();
    const bool disabled = Disabled();
    if (!disabled) {
      BoardSafeStop();
    }
    const bool stepped = PlanBenchPoll(&bench, Microseconds(before), disabled);
    const uint64_t after = Cycles();
    if (stepped) {
      PlanBenchReportSlice(&bench, (uint32_t)(after - before),
                           Microseconds(after));
    }
  }
}
