#include "param_flash_board.h"

#include <string.h>

#include "fast_code.h"
#include "flash_mpu.h"
#include "main.h"
#include "route_store_board.h"
#include "stm32h7xx_hal_flash.h"

_Static_assert(kParamProgramBytes == 16, "H7A3 uses 128-bit program words");
_Static_assert(FLASH_NB_32BITWORD_IN_FLASHWORD == 4,
               "Wrong STM32 Flash geometry");
// The route store uses the same Flash word and IO chunk, and its sectors
// lie in Bank 2, after the parameter sectors' end (no shared sector).
_Static_assert((unsigned)kRouteStoreProgramBytes ==
                       (unsigned)kParamProgramBytes &&
                   (unsigned)kRouteStoreIoBytes == (unsigned)kParamJobBytes &&
                   (unsigned)kRouteStoreSectorBytes ==
                       (unsigned)kParamSectorBytes,
               "Route store and parameters share the Flash geometry");
// main.c's Device + XN region is the whole of Bank 2,
// which holds the store (and the linker's FLASH_STORE, asserted there too).
_Static_assert(FLASH_MPU_STORE_BASE == ROUTE_STORE_FLASH_BASE &&
                   FLASH_MPU_STORE_BASE + FLASH_MPU_STORE_BYTES ==
                       ROUTE_STORE_FLASH_BANK2_END &&
                   ROUTE_STORE_FLASH_END <= ROUTE_STORE_FLASH_BANK2_END,
               "MPU Device region covers the store");
_Static_assert(UINT32_C(0x08100000) <= ROUTE_STORE_FLASH_BASE &&
                   ROUTE_STORE_FLASH_BASE == FLASH_BANK2_BASE,
               "Route store starts Bank 2, after the parameter sectors");

extern const uint8_t __flash_param_start__, __flash_param_end__;
extern const uint8_t __flash_store_start__, __flash_store_end__;
static const uintptr_t kParameterStart = UINT32_C(0x080fc000);
static const uintptr_t kParameterEnd = UINT32_C(0x08100000);
static const unsigned kFirstSector = 126;
static bool maintenance_ready;
static bool in_flight;
static volatile bool bank2_held;  // RouteStoreFlashOpen .. Close.
static ParamIoStatus last_result = kParamIoDone;
static _Alignas(16) uint32_t program_words[kParamJobBytes / 4];
volatile ParamFlashBoardStatus gParamFlashBoardStatus;

enum { kProbe, kEraseSector, kProgramWords };
// The header's plain bit masks must match the device's error flags.
_Static_assert(kParamFlashReadErrors == (FLASH_SR_RDPERR | FLASH_SR_RDSERR),
               "read error bits");
_Static_assert(((FLASH_FLAG_ALL_ERRORS_BANK1 & ~(uint32_t)kParamFlashReadErrors) &
                ~(uint32_t)kParamFlashOtherErrors) == 0U,
               "every other error flag still refuses an operation");
_Static_assert(kParamFlashEccErrors == (FLASH_SR_SNECCERR | FLASH_SR_DBECCERR) &&
                   (kParamFlashEccErrors & ~(uint32_t)kParamFlashOtherErrors) == 0U,
               "ECC bits");

static bool Geometry(void) {
  return HUIYA_USE_ITCM &&
         (uintptr_t)&__flash_param_start__ == kParameterStart &&
         (uintptr_t)&__flash_param_end__ == kParameterEnd &&
         *(const volatile uint16_t*)FLASHSIZE_BASE == 2048U &&
         !(FLASH->OPTSR_CUR & FLASH_OPTSR_SWAP_BANK_OPT) &&
         !(FLASH->OPTCR & FLASH_OPTCR_SWAP_BANK);
}
// The run-data partition is all of Bank 2 (the linker's store region).
static bool StoreGeometry(void) {
  return Geometry() &&
         (uintptr_t)&__flash_store_start__ == ROUTE_STORE_FLASH_BASE &&
         (uintptr_t)&__flash_store_end__ == ROUTE_STORE_FLASH_BANK2_END;
}
static bool OutputsOff(void) {
  return !(TIM1->BDTR & TIM_BDTR_MOE) && !(TIM8->BDTR & TIM_BDTR_MOE) &&
         !LL_GPIO_IsOutputPinSet(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
}
static bool Idle(void) {
  return !(FLASH->SR1 &
           (FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE | FLASH_SR_CRC_BUSY)) &&
         !(FLASH->CR1 &
           (FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_BER | FLASH_CR_CRC_EN));
}

// The normal path has no call, literal load or stack access to busy Flash.
// PRIMASK blocks ordinary IRQs; NMI/HardFault remain enabled. Outputs are
// already inhibited before the maintenance window, including on such faults.
// A timeout must not return to Flash while the controller remains busy.
static HUIYA_FAST_CODE __attribute__((noreturn, noinline)) void ResetStopped(
    void) {
  __DSB();
  SCB->AIRCR = (UINT32_C(0x5fa) << SCB_AIRCR_VECTKEY_Pos) |
               (SCB->AIRCR & SCB_AIRCR_PRIGROUP_Msk) |
               SCB_AIRCR_SYSRESETREQ_Msk;
  __DSB();
  for (;;) {
    __NOP();
  }
}
static HUIYA_FAST_CODE __attribute__((noinline)) void WaitIdle(
    volatile uint32_t* sr, uint32_t started, uint32_t budget) {
  while (*sr &
         (FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE | FLASH_SR_CRC_BUSY)) {
    if (DWT->CYCCNT - started >= budget) {
      ResetStopped();
    }
  }
}
// The source buffer is a copied, aligned DTCM buffer, never another Flash word.
static HUIYA_FAST_CODE __attribute__((noinline)) bool Execute(
    unsigned operation, unsigned sector, uintptr_t address,
    const uint32_t* data, size_t words, uint32_t budget, uint32_t* status) {
  const bool bank2 = address >= UINT32_C(0x08100000);
  volatile uint32_t* cr = bank2 ? &FLASH->CR2 : &FLASH->CR1;
  volatile uint32_t* sr = bank2 ? &FLASH->SR2 : &FLASH->SR1;
  volatile uint32_t* keyr = bank2 ? &FLASH->KEYR2 : &FLASH->KEYR1;
  volatile uint32_t* ccr = bank2 ? &FLASH->CCR2 : &FLASH->CCR1;
  volatile uint32_t* crccr = bank2 ? &FLASH->CRCCR2 : &FLASH->CRCCR1;
  const uint32_t started = DWT->CYCCNT;
  if (*cr & FLASH_CR_LOCK) {
    *keyr = FLASH_KEY1;
    *keyr = FLASH_KEY2;
  }
  if (*cr & FLASH_CR_LOCK) {
    *status = *sr;
    return false;
  }
  *ccr = FLASH_FLAG_ALL_ERRORS_BANK1 | FLASH_SR_EOP | FLASH_SR_CRCEND;
  if (operation == kProbe) {
    // Whole sector preflight avoids range end/burst ambiguity. Each slot has
    // one journal image, so any uncorrectable word invalidates that slot.
    *cr |= FLASH_CR_CRC_EN;
    *crccr = FLASH_CRCCR_CRC_BY_SECT | FLASH_CRCCR_CLEAN_CRC |
             FLASH_CRCCR_CLEAN_SECT;
    *crccr = FLASH_CRCCR_CRC_BY_SECT | sector | FLASH_CRCCR_ADD_SECT;
    *crccr |= FLASH_CRCCR_START_CRC;
    __DSB();
    while (!(*sr & (FLASH_SR_CRCEND | FLASH_FLAG_ALL_ERRORS_BANK1))) {
      if (DWT->CYCCNT - started >= budget) {
        ResetStopped();
      }
    }
    WaitIdle(sr, started, budget);
    *cr &= ~FLASH_CR_CRC_EN;
  } else if (operation == kEraseSector) {
    *cr = (*cr & ~FLASH_CR_SNB) | FLASH_CR_SER |
          ((uint32_t)sector << FLASH_CR_SNB_Pos);
    *cr |= FLASH_CR_START;
    __DSB();
    WaitIdle(sr, started, budget);
    *cr &= ~(FLASH_CR_SER | FLASH_CR_SNB);
  } else {
    volatile uint32_t* destination = (volatile uint32_t*)address;
    for (size_t i = 0; i < words; i += 4) {
      *cr |= FLASH_CR_PG;
      __DSB();
      destination[i] = data[i];
      destination[i + 1] = data[i + 1];
      destination[i + 2] = data[i + 2];
      destination[i + 3] = data[i + 3];
      __DSB();
      WaitIdle(sr, started, budget);
      *cr &= ~FLASH_CR_PG;
      if (*sr & FLASH_FLAG_ALL_ERRORS_BANK1) {
        break;
      }
      *ccr = FLASH_SR_EOP;
    }
  }
  __DSB();
  *status = *sr;
  const bool okay = !(*status & FLASH_FLAG_ALL_ERRORS_BANK1);
  *ccr = FLASH_FLAG_ALL_ERRORS_BANK1 | FLASH_SR_EOP | FLASH_SR_CRCEND;
  *cr |= FLASH_CR_LOCK;
  __DSB();
  return okay;
}

// Only the stopped maintenance/boot owner calls this. Peripheral DMA must be
// drained by that owner before writes. Normal operating tasks never call it.
// `store`: a route store operation on Bank 2, allowed only while Bank 2 is
// held; every other Bank 2 operation (the raw catalog read) is refused then.
// `program_data`: the bytes of a program (words * 4), copied to the DTCM
// buffer inside the masked window, so no other caller can change them there.
static bool Run(unsigned operation, unsigned sector, uintptr_t address,
                const uint8_t* program_data, size_t words, uint8_t* read_data,
                size_t read_size, bool store) {
  if (__get_IPSR() || !Geometry() || !OutputsOff() ||
      !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) || SystemCoreClock != 280000000U ||
      (operation == kProgramWords &&
       (program_data == NULL || words == 0 || words % 4U != 0 ||
        words > kParamJobBytes / 4U)) ||
      (store && (!StoreGeometry() || address < ROUTE_STORE_FLASH_BASE ||
                 address >= ROUTE_STORE_FLASH_END))) {
    ++gParamFlashBoardStatus.failures;
    return false;
  }
  const bool bank2 = address >= ROUTE_STORE_FLASH_BASE;
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  // Both banks: any error flag refuses, except lone read errors, which are cleared
  // only when nothing else refuses.
  const uint32_t sr1 = FLASH->SR1, sr2 = FLASH->SR2;
  uint32_t clear1 = 0, clear2 = 0;
  const bool errors_allow =
      !in_flight && ParamFlashBoardErrorsAllow(sr1, sr2, &clear1, &clear2);
  if (errors_allow && (clear1 | clear2)) {
    gParamFlashBoardStatus.stale_read_status = sr1 | sr2;
    ++gParamFlashBoardStatus.stale_read_clears;
    FLASH->CCR1 = clear1;
    FLASH->CCR2 = clear2;
    __DSB();
  }
  // Outputs again under the mask: a task that turned them on after the
  // unmasked check cannot run until the operation ends.
  if (in_flight || !errors_allow || !Idle() || !OutputsOff() ||
      (FLASH->SR2 &
       (FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE | FLASH_SR_CRC_BUSY)) ||
      (FLASH->CR2 &
       (FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_BER | FLASH_CR_CRC_EN)) ||
      (store ? !bank2_held
             : (operation != kProbe && !maintenance_ready) ||
                   (bank2 && bank2_held)) ||
      ((FLASH->SR1 | FLASH->SR2) & FLASH_FLAG_ALL_ERRORS_BANK1)) {
    __set_PRIMASK(mask);
    ++gParamFlashBoardStatus.failures;
    return false;
  }
  in_flight = true;
  const uint32_t started = DWT->CYCCNT;
  if (operation == kProgramWords) {
    memcpy(program_words, program_data, words * 4U);  // RAM -> DTCM, masked.
  }
  const bool cached = (SCB->CCR & SCB_CCR_DC_Msk) != 0;
  if (cached) {
    SCB_DisableDCache();  // CMSIS cleans/invalidates dirty RAM before disable.
  }
  __DSB();
  uint32_t status = 0;
  const bool okay = Execute(operation, sector, address, program_words, words,
                            SystemCoreClock / 10U, &status);
  // Preflight has completed and found no ECC errors before any CPU data read.
  if (okay && read_data) {
    const volatile uint8_t* source = (const volatile uint8_t*)address;
    for (size_t i = 0; i < read_size; ++i) {
      read_data[i] = source[i];
    }
  }
  if (operation != kProbe) {
    SCB_InvalidateICache();
  }
  if (cached) {
    SCB_EnableDCache();  // CMSIS invalidates before re-enable.
  }
  __DSB();
  __ISB();
  const uint32_t elapsed = DWT->CYCCNT - started;
  gParamFlashBoardStatus.last_status = status;
  if (elapsed > gParamFlashBoardStatus.max_masked_cycles) {
    gParamFlashBoardStatus.max_masked_cycles = elapsed;
  }
  if (store && elapsed > gParamFlashBoardStatus.store_max_masked_cycles) {
    gParamFlashBoardStatus.store_max_masked_cycles = elapsed;
  }
  if (!okay) {
    ++gParamFlashBoardStatus.failures;
  }
  in_flight = false;
  __set_PRIMASK(mask);
  return okay;
}
static bool Read(void* context, uint32_t offset, uint8_t* data, size_t size) {
  (void)context;
  if (!data || !ParamFlashBoardSpanValid(offset, size, false)) {
    return false;
  }
  ++gParamFlashBoardStatus.read_count;
  return Run(kProbe, kFirstSector + offset / kParamSectorBytes,
             kParameterStart + offset, NULL, 0, data, size, false);
}
static bool Erase(void* context, unsigned sector) {
  (void)context;
  if (!maintenance_ready || sector >= 2 || !Geometry() || !OutputsOff()) {
    return false;
  }
  ++gParamFlashBoardStatus.erase_count;
  last_result =
      Run(kEraseSector, kFirstSector + sector, 0, NULL, 0, NULL, 0, false)
          ? kParamIoDone
          : kParamIoError;
  return true;  // Accepted and completed; poll exposes success or error.
}
static bool Program(void* context, uint32_t offset, const uint8_t* data,
                    size_t size) {
  (void)context;
  if (!maintenance_ready || !data ||
      !ParamFlashBoardSpanValid(offset, size, true) || !Geometry() ||
      !OutputsOff()) {
    return false;
  }
  ++gParamFlashBoardStatus.program_count;
  last_result = Run(kProgramWords, kFirstSector + offset / kParamSectorBytes,
                    kParameterStart + offset, data, size / 4U, NULL, 0, false)
                    ? kParamIoDone
                    : kParamIoError;
  return true;
}
static ParamIoStatus Poll(void* context) {
  (void)context;
  return in_flight ? kParamIoBusy : last_result;
}
ParamFlashIo ParamFlashBoardIo(void) {
  return (ParamFlashIo){
      .read = Read, .erase = Erase, .program = Program, .poll = Poll};
}
void ParamFlashBoardSetMaintenance(bool ready) { maintenance_ready = ready; }
bool ParamFlashBoardReadRaw(uint32_t id, uint32_t offset, uint8_t* data,
                            size_t size) {
  // Object 2 is Bank 2: refused while the route store holds it (also in Run).
  if (!maintenance_ready || (id == 2 && bank2_held) || !data || size == 0 ||
      size > 480 || id < 1 || id > 2) {
    return false;
  }
  const uint32_t capacity = id == 1 ? 16384U : 1048576U;
  if (offset > capacity || size > capacity - offset ||
      (uintptr_t)&__flash_store_start__ != UINT32_C(0x08100000) ||
      (uintptr_t)&__flash_store_end__ != UINT32_C(0x08200000)) {
    return false;
  }
  // At most two physical sectors for480 bytes. Both are ECC preflighted.
  while (size) {
    size_t n = kParamSectorBytes - offset % kParamSectorBytes;
    if (n > size) {
      n = size;
    }
    const uintptr_t address =
        (id == 1 ? kParameterStart : UINT32_C(0x08100000)) + offset;
    const unsigned sector =
        (id == 1 ? kFirstSector : 0) + offset / kParamSectorBytes;
    if (!Run(kProbe, sector, address, NULL, 0, data, n, false)) {
      return false;
    }
    offset += (uint32_t)n;
    data += n;
    size -= n;
  }
  return true;
}

// ---- Route store, Bank 2 ---------------------------------------------
// Second guards behind route_store_flash.c: store sectors only, whole words.
static bool StoreSector(unsigned sector) { return sector < kRouteStoreSectors; }
static bool StoreSpan(uint32_t address, size_t size, bool program) {
  return address >= ROUTE_STORE_FLASH_BASE &&
         RouteStoreFlashSpanValid(address - ROUTE_STORE_FLASH_BASE, size,
                                  program);
}
static uintptr_t SectorAddress(unsigned sector) {
  return ROUTE_STORE_FLASH_BASE + (uintptr_t)sector * kRouteStoreSectorBytes;
}
static bool StoreScan(void* context, unsigned sector) {
  (void)context;
  return StoreSector(sector) &&
         Run(kProbe, sector, SectorAddress(sector), NULL, 0, NULL, 0, true);
}
static bool StoreErase(void* context, unsigned sector) {
  (void)context;
  if (!StoreSector(sector)) {
    return false;
  }
  ++gParamFlashBoardStatus.erase_count;
  return Run(kEraseSector, sector, SectorAddress(sector), NULL, 0, NULL, 0,
             true);
}
static bool StoreProgram(void* context, uint32_t address, const uint8_t* data,
                         size_t size) {
  (void)context;
  if (!data || !StoreSpan(address, size, true)) {
    return false;
  }
  ++gParamFlashBoardStatus.program_count;
  // data is the job's RAM buffer; Run copies it to DTCM inside the window.
  return Run(kProgramWords,
             (address - ROUTE_STORE_FLASH_BASE) / kRouteStoreSectorBytes,
             address, data, size / 4U, NULL, 0, true);
}
// Not masked: every operation completes inside Run, so Bank 2 is idle here,
// and the adapter only reads a sector scanned since its last change. Bank 2
// is Device memory (set in main.c before any cache), so
// no D-cache line of it exists and the bytes come from the scanned array
// without a cache invalidation.
// An ECC flag the read latched on Bank 2 fails it and is cleared: left set it
// would refuse every later Flash operation, the parameter SAVE too, until
// reset.
static bool StoreRead(void* context, uint32_t address, uint8_t* data,
                      size_t size) {
  (void)context;
  if (!data || !StoreSpan(address, size, false) || __get_IPSR() ||
      !bank2_held || in_flight || !StoreGeometry() ||
      (FLASH->SR2 &
       (FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE | FLASH_SR_CRC_BUSY)) ||
      (FLASH->CR2 & (FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_BER))) {
    ++gParamFlashBoardStatus.failures;
    return false;
  }
  ++gParamFlashBoardStatus.read_count;
  const volatile uint8_t* source = (const volatile uint8_t*)address;
  for (size_t i = 0; i < size; ++i) {
    data[i] = source[i];
  }
  __DSB();
  const uint32_t status = FLASH->SR2;
  const uint32_t ecc = ParamFlashBoardReadEccErrors(status);
  if (ecc) {
    FLASH->CCR2 = ecc;
    __DSB();
    gParamFlashBoardStatus.last_status = status;
    ++gParamFlashBoardStatus.failures;
    return false;
  }
  return true;
}
// Held only when no other maintenance window is open (parameters, UART).
static bool StoreHold(void* context, bool held) {
  (void)context;
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  bool okay = true;
  if (!held) {
    bank2_held = false;
  } else if (bank2_held || in_flight || maintenance_ready ||
             __get_IPSR() != 0U) {
    okay = false;
  } else {
    bank2_held = true;
  }
  __DSB();
  __set_PRIMASK(mask);
  return okay;
}
RouteStoreFlashOps RouteStoreBoardOps(void) {
  return (RouteStoreFlashOps){.scan = StoreScan,
                              .read = StoreRead,
                              .erase = StoreErase,
                              .program = StoreProgram,
                              .hold = StoreHold};
}
bool RouteStoreBoardOutputsOff(void) { return OutputsOff(); }
bool RouteStoreBoardHeld(void) {
  __DMB();
  return bank2_held;
}
