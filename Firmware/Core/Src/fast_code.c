#include "fast_code.h"

#if HUIYA_USE_ITCM
#include <stdint.h>

#include "main.h"

// Linker addresses, not stored variables. ITCM starts at address zero, which
// is valid hardware memory on this target. Keep addresses as integers while
// validating the range; the linked symbols are not arrays to subtract in C.
extern uint32_t __itcm_load__;
extern uint32_t __itcm_start__;
extern uint32_t __itcm_end__;
extern uint32_t __flash_app_start__;
extern uint32_t __flash_app_end__;
extern uint32_t __axi_bss_start__;
extern uint32_t __axi_bss_end__;
#endif

bool FastCodeInit(void) {
#if HUIYA_USE_ITCM
  // The linker script word-aligns this section. Done first, because the early
  // returns below cover the ITCM copy only.
  for (volatile uint32_t* word = &__axi_bss_start__; word < &__axi_bss_end__;
       ++word) {
    *word = 0;
  }
  const uintptr_t load = (uintptr_t)&__itcm_load__;
  const uintptr_t start = (uintptr_t)&__itcm_start__;
  const uintptr_t end = (uintptr_t)&__itcm_end__;
  const uintptr_t flash_start = (uintptr_t)&__flash_app_start__;
  const uintptr_t flash_end = (uintptr_t)&__flash_app_end__;
  if (((load | start | end) & 3U) != 0U || start > end || end > 0x00010000U ||
      load < flash_start || load > flash_end ||
      end - start > flash_end - load) {
    return false;
  }
  if (start == end) {
    return true;
  }

  // Local CMSIS core_cm7.h defines ITCMCR at SCB+0x290 and EN at bit zero.
  // Preserve the implementation's size/retention/RMW fields.
  __DSB();
  SCB->ITCMCR |= SCB_ITCMCR_EN_Msk;
  __DSB();
  __ISB();
  if ((SCB->ITCMCR & SCB_ITCMCR_EN_Msk) == 0U) {
    return false;
  }

  const uint32_t* source = (const uint32_t*)load;
  volatile uint32_t* destination = (volatile uint32_t*)start;
  const uintptr_t words = (end - start) / sizeof(uint32_t);
  for (uintptr_t i = 0; i < words; ++i) {
    destination[i] = source[i];
  }
  // ITCM is not D-cache backed; barrier completion makes copied instructions
  // visible before callers can branch into them. No cache-policy change.
  __DSB();
  __ISB();
#endif
  return true;
}
