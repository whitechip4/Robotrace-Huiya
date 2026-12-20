#ifndef HUIYA_APP_BOARD_H_
#define HUIYA_APP_BOARD_H_

#include <stdbool.h>
#include <stdint.h>

// Owns only the status LEDs and TIM15 buzzer. SW1 is active low.
void AppBoardInit(void);
bool AppBoardPressed(void);
void AppBoardSetHeartbeat(bool on);
void AppBoardSetIndicators(uint8_t bits);
void AppBoardSetBeep(bool on);
// Nonblocking TIM15 tone, 300..10000 Hz; zero/invalid values stop output.
// Running frequency changes take effect at the next PWM update boundary.
void AppBoardSetTone(uint32_t hz);

#endif  // HUIYA_APP_BOARD_H_
