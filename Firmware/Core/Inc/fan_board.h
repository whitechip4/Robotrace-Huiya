#ifndef HUIYA_CORE_INC_FAN_BOARD_H_
#define HUIYA_CORE_INC_FAN_BOARD_H_
#include <stdbool.h>

// Background task owns TIM2 CH2. CubeMX initializes PWM1, AF1 and polarity.
// This bounded Function test uses exactly 3% at 20 kHz; false always stops.
void FanBoardInit(void);
bool FanBoardSetTest(bool enabled);
bool FanBoardRunning(void);
#endif
