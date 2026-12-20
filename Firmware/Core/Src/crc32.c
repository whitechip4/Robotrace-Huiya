#include "crc32.h"

uint32_t Crc32Update(uint32_t state, const uint8_t* data, size_t length) {
  for (size_t i = 0; i < length; ++i) {
    state ^= data[i];
    for (unsigned bit = 0; bit < 8; ++bit) {
      state = (state >> 1) ^ ((state & 1u) ? UINT32_C(0xedb88320) : 0);
    }
  }
  return state;
}
uint32_t Crc32(const uint8_t* data, size_t length) {
  return Crc32Update(UINT32_MAX, data, length) ^ UINT32_MAX;
}
