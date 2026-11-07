/* PX-1 on an STM32F407VG.
 *
 * MEMORY
 *   FLASH 1024 KB at 0x08000000   code, rodata, and the initial values of
 *                                 every initialised variable
 *   SRAM   128 KB at 0x20000000   data, bss, and the stack
 *   CCM     64 KB at 0x10000000   left out on purpose: the core-coupled RAM
 *                                 is not reachable by DMA, and a future
 *                                 sensor driver will want DMA into its
 *                                 buffers. Putting .bss there now would have
 *                                 to be undone later.
 *
 * The A* node pool is the largest single object in .bss at ~64 KB, which is
 * half of SRAM. That is deliberate and measured (docs/RESULTS.md Part 4):
 * 2048 nodes was too few for a map with one obstacle.
 */
ENTRY(Reset_Handler)

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
  SRAM  (rw)  : ORIGIN = 0x20000000, LENGTH = 128K
}

/* 8 KB of stack. The deepest call chain is A* expansion, which is iterative -
 * there is no recursion anywhere in this firmware - so this is generous. */
_stack_size = 8K;

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH

  .text : {
    *(.text .text.*)
    *(.rodata .rodata.*)
    *(.glue_7) *(.glue_7t) *(.eh_frame)
    . = ALIGN(4);
    KEEP(*(.init)) KEEP(*(.fini))
  } > FLASH

  /* C++ static constructors. The firmware has none that matter - every object
   * is trivially constructible - but the arrays must exist for __libc_init. */
  .preinit_array : { PROVIDE_HIDDEN(__preinit_array_start = .);
                     KEEP(*(.preinit_array*));
                     PROVIDE_HIDDEN(__preinit_array_end = .); } > FLASH
  .init_array    : { PROVIDE_HIDDEN(__init_array_start = .);
                     KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*));
                     PROVIDE_HIDDEN(__init_array_end = .); } > FLASH
  .fini_array    : { PROVIDE_HIDDEN(__fini_array_start = .);
                     KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*));
                     PROVIDE_HIDDEN(__fini_array_end = .); } > FLASH

  _sidata = LOADADDR(.data);
  .data : {
    . = ALIGN(4); _sdata = .;
    *(.data .data.*)
    . = ALIGN(4); _edata = .;
  } > SRAM AT > FLASH

  .bss : {
    . = ALIGN(4); _sbss = .; __bss_start__ = _sbss;
    *(.bss .bss.*) *(COMMON)
    . = ALIGN(4); _ebss = .; __bss_end__ = _ebss;
  } > SRAM

  /* Stack at the top of SRAM, growing down toward .bss. The guard below is
   * filled with a pattern at reset so a high-water mark can be measured
   * instead of guessed. */
  ._stack_guard : { . = ALIGN(8); _guard_start = .; . = . + 1K; _guard_end = .; } > SRAM
  ._stack       : { . = ALIGN(8); . = . + _stack_size; . = ALIGN(8); } > SRAM
  _estack = ORIGIN(SRAM) + LENGTH(SRAM);

  /* Fail the link rather than discover at runtime that it does not fit. */
  ASSERT(_ebss + 1K + _stack_size <= ORIGIN(SRAM) + LENGTH(SRAM),
         "SRAM overflow: .bss plus stack guard plus stack exceeds 128K")

  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) }
}
