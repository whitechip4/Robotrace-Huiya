#ifndef HUIYA_CORE_INC_LED_TEST_H_
#define HUIYA_CORE_INC_LED_TEST_H_

#include <stdint.h>

// SWD observation: mask 1/2/4/0 means ///all off.
extern volatile uint32_t gLedTestMask;

// Call after MX_GPIO_Init. This image never starts PWM or the RTOS.
void LedTestInit(uint32_t now_ms);
void LedTestPoll(uint32_t now_ms);
_Noreturn void LedTestRun(void);

#endif  // HUIYA_CORE_INC_LED_TEST_H_
