#pragma once
#include <stdint.h>
#include <string.h>

inline uint32_t DiagnosticBaud(const char* command) {
  const char* commands[] = {"BAUD 115200",  "BAUD 460800",  "BAUD 921600",
                            "BAUD 1500000", "BAUD 2000000", "BAUD 3000000",
                            "BAUD 4000000", "BAUD 5000000"};
  const uint32_t rates[] = {115200,  460800,  921600, 1500000,
                            2000000, 3000000, 4000000, 5000000};
  for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i)
    if (strcmp(command, commands[i]) == 0) return rates[i];
  return 0;
}
