#ifndef HUIYA_CORE_INC_FAST_CODE_H_
#define HUIYA_CORE_INC_FAST_CODE_H_

#include <stdbool.h>

#ifndef HUIYA_USE_ITCM
#define HUIYA_USE_ITCM 0
#endif

#if HUIYA_USE_ITCM
#define HUIYA_FAST_CODE __attribute__((section(".itcm_text")))
// Read-only data of the FOC interrupt path. Linked into .data in DTCM, so it
// has no Flash access and no cache miss; the startup code copies it from
// Flash with the rest of .data, before main.
#define HUIYA_FAST_RODATA __attribute__((section(".dtcm_rodata")))
// Zero-initialized task-only state that needs no fast access: AXI SRAM behind
// the D-cache, cleared by FastCodeInit. DTCM keeps the FOC data, the stacks
// (a FOC interrupt stacks onto whichever task it preempts) and whatever SWD
// reads without a cache clean. Not for DMA buffers.
#define HUIYA_SLOW_BSS __attribute__((section(".axi_bss")))
#else
#define HUIYA_FAST_CODE
#define HUIYA_FAST_RODATA
#define HUIYA_SLOW_BSS
#endif

// Call from Flash before enabling any interrupt or task that uses FAST_CODE or
// SLOW_BSS. Also clears SLOW_BSS.
// Copies the linked Flash image into the STM32H7A3's 64 KiB ITCM, then orders
// instruction fetches. Never place this initializer in ITCM itself. Returns
// false on invalid linker bounds or failure to enable ITCM. No-op when off.
bool FastCodeInit(void);

#endif  // HUIYA_CORE_INC_FAST_CODE_H_
