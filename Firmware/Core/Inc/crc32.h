#ifndef HUIYA_CORE_INC_CRC32_H_
#define HUIYA_CORE_INC_CRC32_H_
#include <stddef.h>
#include <stdint.h>

// CRC-32/ISO-HDLC. Initialize incremental state to UINT32_MAX and finish by
// XOR with UINT32_MAX. data may be NULL only for zero length. No lookup RAM.
uint32_t Crc32Update(uint32_t state, const uint8_t* data, size_t length);
uint32_t Crc32(const uint8_t* data, size_t length);
#endif  // HUIYA_CORE_INC_CRC32_H_
