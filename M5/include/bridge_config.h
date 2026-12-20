#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
constexpr bool kUseAp = true;
constexpr uint8_t kApChannel = 6;  // Choose 1, 6 or 11 before building.
constexpr int kRobotRxPin = 32;
constexpr int kRobotTxPin = 33;
// M5StickC PLUS2 power button (M5Unified BtnPWR), active low; also the
// ext0 deep-sleep wake pin M5Unified's Power.powerOff() arms for this board.
constexpr int kPowerButtonPin = 35;
#ifndef M5_DEBUG_UART_BAUD
#define M5_DEBUG_UART_BAUD 115200
#endif
constexpr uint32_t kRobotBaud = M5_DEBUG_UART_BAUD;
constexpr size_t kRobotRxBuffer = 8192;
constexpr unsigned kUartEventQueueCapacity = 512;
inline uint32_t productionBaud(const char* command) {
  if (strcmp(command, "BAUD 115200") == 0) return 115200;
  if (strcmp(command, "BAUD 1000000") == 0) return 1000000;
  return 0;
}
constexpr uint16_t kTcpPort = 3333;
constexpr uint32_t kAuthTimeoutMs = 3000;
constexpr uint32_t kStallTimeoutMs = 2000;
constexpr size_t kQueueCapacity = 8192;
