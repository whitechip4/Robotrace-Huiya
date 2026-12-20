#include "drv8316_protocol.h"

static uint16_t Ones(uint16_t word) {
  uint16_t count = 0;
  while (word != 0U) {
    word = (uint16_t)(word & (word - 1U));
    ++count;
  }
  return count;
}

static uint16_t WithParity(uint16_t word) {
  return (Ones(word) & 1U) != 0U ? (uint16_t)(word | 0x0100U) : word;
}

uint16_t Drv8316MakeRead(uint8_t address) {
  return WithParity((uint16_t)(0x8000U | ((uint32_t)(address & 0x3fU) << 9)));
}

uint16_t Drv8316MakeWrite(uint8_t address, uint8_t data) {
  return WithParity((uint16_t)(((uint32_t)(address & 0x3fU) << 9) | data));
}

bool Drv8316ParityValid(uint16_t word) { return (Ones(word) & 1U) == 0U; }
