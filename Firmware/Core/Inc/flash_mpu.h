#ifndef HUIYA_FLASH_MPU_H_
#define HUIYA_FLASH_MPU_H_
// Bank 2 (the first-run record store, 0x08100000, 1 MiB)
// is Device memory and never executable. The Cortex-M7 reads Normal memory
// speculatively; a speculative read of a word not yet checked by the sector
// CRC scan after an erase or program can latch an ECC flag, and a latched flag
// refuses every later Flash operation of both banks (the parameter SAVE too)
// until reset. Device memory is never read speculatively nor cached, and XN
// stops instruction fetches. The explicit byte reads after the scan are as
// before. Pure: the board applies these values in main.c.
#include <stdbool.h>
#include <stdint.h>

#define FLASH_MPU_STORE_BASE UINT32_C(0x08100000)
#define FLASH_MPU_STORE_BYTES UINT32_C(0x00100000)

typedef struct {
  uint32_t number, rbar, rasr;
} FlashMpuRegion;

// Region number 0 for [base, base + bytes): bytes a power of two from 32 B,
// base aligned to it. False (and *out untouched) otherwise.
static inline bool FlashMpuDeviceRegion(uint32_t base, uint32_t bytes,
                                        FlashMpuRegion* out) {
  if (out == 0 || bytes < 32U || (bytes & (bytes - 1U)) != 0U ||
      (base & (bytes - 1U)) != 0U) {
    return false;
  }
  uint32_t log2 = 0U;
  while ((UINT32_C(1) << log2) != bytes) {
    ++log2;
  }
  // RASR: XN (bit 28), AP=011 full access (24..26), TEX=000 S=1 C=0 B=1 =
  // shareable Device (16..21), SIZE = log2 - 1 (1..5), ENABLE (bit 0).
  *out = (FlashMpuRegion){.number = 0U,
                          .rbar = base,
                          .rasr = (UINT32_C(1) << 28) | (UINT32_C(3) << 24) |
                                  (UINT32_C(1) << 18) | (UINT32_C(1) << 16) |
                                  ((log2 - 1U) << 1) | UINT32_C(1)};
  return true;
}
#endif
