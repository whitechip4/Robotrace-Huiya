#ifndef HUIYA_CORE_INC_PARAM_FLASH_BOARD_H_
#define HUIYA_CORE_INC_PARAM_FLASH_BOARD_H_

#include "param_journal.h"

// Only the two reserved 8 KiB parameter sectors, one bounded journal chunk.
// A read never crosses a sector: its ECC preflight must cover every read byte.
static inline bool ParamFlashBoardSpanValid(uint32_t offset, size_t size,
                                            bool program) {
  return size > 0 && size <= kParamJobBytes &&
         offset < 2U * kParamSectorBytes &&
         size <= 2U * kParamSectorBytes - offset &&
         offset / kParamSectorBytes ==
             (offset + (uint32_t)size - 1U) / kParamSectorBytes &&
         (!program || ((offset | (uint32_t)size) % kParamProgramBytes == 0));
}

// Read-protection and read-secure errors (FLASH_SR bits 23, 24) come from a read
// of a protected address somewhere else, not from a parameter operation, and stay
// latched until cleared. Left alone, one of them refuses every later operation for
// the rest of the boot (the log catalog failed with IO). Returns the bits
// to clear before an operation: only when nothing but these two is set, so an ECC
// or programming error still refuses the operation.
enum {
  kParamFlashReadErrors = (1U << 23) | (1U << 24),
  kParamFlashOtherErrors = (1U << 17) | (1U << 18) | (1U << 19) | (1U << 21) |
                           (1U << 22) | (1U << 25) | (1U << 26) | (1U << 28)
};
static inline uint32_t ParamFlashBoardStaleReadErrors(uint32_t sr) {
  return (sr & kParamFlashOtherErrors) ? 0U : (sr & kParamFlashReadErrors);
}
// The status of both banks decides: true when an operation may run once *clear1 and
// *clear2 are written to CCR1 and CCR2. Any error left on either bank refuses, and
// then nothing is to be cleared.
static inline bool ParamFlashBoardErrorsAllow(uint32_t sr1, uint32_t sr2,
                                              uint32_t* clear1,
                                              uint32_t* clear2) {
  const uint32_t stale1 = ParamFlashBoardStaleReadErrors(sr1);
  const uint32_t stale2 = ParamFlashBoardStaleReadErrors(sr2);
  const bool allow = (((sr1 & ~stale1) | (sr2 & ~stale2)) &
                      (kParamFlashReadErrors | kParamFlashOtherErrors)) == 0U;
  *clear1 = allow ? stale1 : 0U;
  *clear2 = allow ? stale2 : 0U;
  return allow;
}

// ECC flags (FLASH_SR bits 25 single corrected, 26 double detected) that an
// unmasked CPU read of Bank 2 (StoreRead, route_store_board.h) can latch. Left
// set, either refuses every later operation on both banks until reset (it is not
// a lone read error above). Returns the bits found after such a read: non-zero
// fails the read, and these bits are written to CCR2.
enum { kParamFlashEccErrors = (1U << 25) | (1U << 26) };
static inline uint32_t ParamFlashBoardReadEccErrors(uint32_t sr) {
  return sr & kParamFlashEccErrors;
}

typedef struct {
  uint32_t read_count, erase_count, program_count, failures;
  uint32_t last_status, max_masked_cycles;
  // Stale read errors cleared before an operation, and the last status they had.
  uint32_t stale_read_clears, stale_read_status;
  // The longest masked window of a route store operation on Bank 2. Measured on the robot in.
  uint32_t store_max_masked_cycles;
} ParamFlashBoardStatus;
extern volatile ParamFlashBoardStatus gParamFlashBoardStatus;

// Single stopped-state storage owner only. Call after FastCodeInit.
// Unlike the pure journal, this adapter uses a bounded, synchronous maintenance
// window in ITCM. Boot reads are allowed; writes require explicit quiescence.
ParamFlashIo ParamFlashBoardIo(void);
// Stopped exclusive owner only; bounded480B, ECC preflight before CPU read.
bool ParamFlashBoardReadRaw(uint32_t id, uint32_t offset, uint8_t* data,
                            size_t size);
void ParamFlashBoardSetMaintenance(bool ready);

#endif  // HUIYA_CORE_INC_PARAM_FLASH_BOARD_H_
