/*
******************************************************************************
**

**  File        : LinkerScript.ld
**
**  Author		: STM32CubeMX
**
**  Abstract    : Linker script for STM32H7A3VITx series
**                2048Kbytes FLASH and 1216Kbytes RAM
**
**                Set heap size, stack size and stack location according
**                to application requirements.
**
**                Set memory bank area and size if external memory is used.
**
**  Target      : STMicroelectronics STM32
**
**  Distribution: The file is distributed “as is,” without any warranty
**                of any kind.
**
*****************************************************************************
** @attention
**
** <h2><center>&copy; COPYRIGHT(c) 2025 STMicroelectronics</center></h2>
**
** Redistribution and use in source and binary forms, with or without modification,
** are permitted provided that the following conditions are met:
**   1. Redistributions of source code must retain the above copyright notice,
**      this list of conditions and the following disclaimer.
**   2. Redistributions in binary form must reproduce the above copyright notice,
**      this list of conditions and the following disclaimer in the documentation
**      and/or other materials provided with the distribution.
**   3. Neither the name of STMicroelectronics nor the names of its contributors
**      may be used to endorse or promote products derived from this software
**      without specific prior written permission.
**
** THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
** AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
** IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
** DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
** FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
** DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
** SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
** CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
** OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
** OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**
*****************************************************************************
*/

/* Huiya-owned map; CubeMX does not overwrite this file.
 * Source: CubeMX 6.18.1 STM32H7A3xx_FLASH.ld (license above).
 * Bank 1: 1008 KiB application, then 16 KiB parameters (two erase sectors).
 * Bank 2: 1024 KiB run data. Each region stays in one bank (no bank swap).
 * Persistent regions include metadata. Record/update formats remain separate.
 * RM0455: 8 KiB erase sectors, 16-byte flash programming words.
 * Storage has no output sections or load image. Keep RAM/startup in sync
 * with generated STM32H7A3xx_FLASH.ld when changing the MCU or RAM map.
 */

/* Entry Point */
ENTRY(Reset_Handler)

/* Highest address of the user mode stack */
_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);    /* end of RAM */
_sstack = _estack - _Min_Stack_Size;
/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size = 0x200;      /* required amount of heap  */
_Min_Stack_Size = 0x1000; /* required amount of stack */

/* Specify the memory areas */
MEMORY
{
DTCMRAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 128K
/* select physical memory only; C owns array sizes. */
RAM (rw)          : ORIGIN = 0x24000000, LENGTH = 1024K
AHBRAM (rw)       : ORIGIN = 0x30000000, LENGTH = 128K
ITCMRAM (xrw)      : ORIGIN = 0x00000000, LENGTH = 64K
FLASH (rx)        : ORIGIN = 0x08000000, LENGTH = 1008K
FLASH_PARAM (!a)   : ORIGIN = 0x080FC000, LENGTH = 16K
FLASH_STORE (!a)   : ORIGIN = 0x08100000, LENGTH = 1024K
}

/* Define output sections */
SECTIONS
{
  /* The startup code goes first into FLASH */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >FLASH

  /* Optional hot code: explicit boot copy, never a second startup data copy.
   * With no input sections this has zero size and consumes no Flash bytes.
   * Keep this before .text so the LMA is reserved before later Flash output.
   */
  .itcm_text :
  {
    . = ALIGN(4);
    __itcm_start__ = .;
    *(.itcm_text)
    *(.itcm_text.*)
    . = ALIGN(4);
    __itcm_end__ = .;
  } >ITCMRAM AT>FLASH
  __itcm_load__ = LOADADDR(.itcm_text);

  /* The program code and other data goes into FLASH */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >FLASH

  /* Constant data goes into FLASH */
  .rodata :
  {
    . = ALIGN(4);
    KEEP(*(.fault_catalog))
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >FLASH

  .ARM.extab (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections goes into RAM, load LMA copy after code */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */
    *(.dtcm_rodata)    /* FOC read-only tables, HUIYA_FAST_RODATA */
    *(.dtcm_rodata*)
    *(.RamFunc)        /* .RamFunc sections */
    *(.RamFunc*)       /* .RamFunc* sections */

    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */
  } >DTCMRAM AT> FLASH


  /* Uninitialized data section */
  . = ALIGN(4);
  .bss :
  {
    /* This is used by the startup in order to initialize the .bss secion */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)

    . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
  } >DTCMRAM

  /* Watchdog evidence across reset. Outside startup's BSS zeroing. */
  .noinit (NOLOAD) :
  {
    . = ALIGN(4);
    KEEP(*(.noinit))
    . = ALIGN(4);
  } >DTCMRAM

  /* Zeroed by FastCodeInit: task-only state that needs no DTCM (HUIYA_SLOW_BSS). */
  .axi_bss (NOLOAD) :
  {
    . = ALIGN(32);
    __axi_bss_start__ = .;
    *(.axi_bss)
    *(.axi_bss*)
    . = ALIGN(32);
    __axi_bss_end__ = .;
  } >RAM

  /* All NOLOAD buffers need explicit initialization by their module owner. */
  .axisram (NOLOAD) :
  {
    . = ALIGN(32);
    KEEP(*(.route_record))
    KEEP(*(.route_plan))
    KEEP(*(.axisram))
    . = ALIGN(32);
  } >RAM
  /* Clock/cache/DMA ownership setup is required before a driver uses this. */
  .dma_ram (NOLOAD) :
  {
    . = ALIGN(32);
    KEEP(*(.dma_ram))
    . = ALIGN(32);
  } >AHBRAM

  /* User_heap_stack section, used to check that there is enough RAM left */
  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
    __dtcm_alloc_end__ = .;
  } >DTCMRAM



  /* Remove information from the standard libraries */
  /DISCARD/ :
  {
    libc.a ( * )
    libm.a ( * )
    libgcc.a ( * )
  }

}



/* RAM headroom is checked from the ELF; no per-purpose address partitions. */
/* Absolute Flash address/size symbols, not stored C variables. */
__flash_app_start__ = ABSOLUTE(ORIGIN(FLASH));
__flash_app_end__ = ABSOLUTE(ORIGIN(FLASH) + LENGTH(FLASH));
__flash_param_start__ = ABSOLUTE(ORIGIN(FLASH_PARAM));
__flash_param_end__ = ABSOLUTE(ORIGIN(FLASH_PARAM) + LENGTH(FLASH_PARAM));
__flash_store_start__ = ABSOLUTE(ORIGIN(FLASH_STORE));
__flash_store_end__ = ABSOLUTE(ORIGIN(FLASH_STORE) + LENGTH(FLASH_STORE));
__flash_erase_size__ = 8K;
__flash_program_size__ = 16;
__flash_load_end__ = LOADADDR(.data) + SIZEOF(.data);

ASSERT(__flash_app_start__ == 0x08000000 && __flash_app_end__ == 0x080FC000,
       "Application must fit the first 1008 KiB")
ASSERT(__flash_param_start__ == __flash_app_end__ &&
       __flash_param_end__ == __flash_store_start__, "Persistent flash layout overlap/gap")
ASSERT(__flash_store_start__ == 0x08100000 && __flash_store_end__ == 0x08200000,
       "Run data must occupy flash bank 2")
ASSERT(LENGTH(FLASH_PARAM) == 16K,
       "Parameters must occupy two 8 KiB erase sectors")
ASSERT((__flash_param_start__ % __flash_erase_size__) == 0 &&
       (__flash_param_end__ % __flash_erase_size__) == 0 &&
       (__flash_store_end__ % __flash_erase_size__) == 0,
       "Persistent regions must align to erase sectors")
ASSERT(__flash_load_end__ <= __flash_app_end__,
       "Application load image overlaps persistent flash")
ASSERT(ADDR(.dma_ram) >= 0x30000000 &&
       ADDR(.dma_ram) + SIZEOF(.dma_ram) <= 0x30010000,
       ".dma_ram must fit in AHBSRAM1")
ASSERT(SIZEOF(.itcm_text) <= LENGTH(ITCMRAM) &&
       __itcm_start__ >= ORIGIN(ITCMRAM) &&
       __itcm_end__ <= ORIGIN(ITCMRAM) + LENGTH(ITCMRAM),
       "Hot code exceeds the 64 KiB ITCM")
