/* STS-only source-runtime candidate. Existing bootloader is never linked. */
ENTRY(Reset_Handler)
_estack = 0x20001000;
__profile_start = 0x08006000;
__profile_end = 0x08007400;
__settings_start = 0x08007400;
__settings_end = 0x08007800;
__bootloader_start = 0x08007800;

MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 0x6000
    RAM (xrw) : ORIGIN = 0x20000000, LENGTH = 4K
}

SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text 0x080000CC : {
        KEEP(*(.text.Reset_Handler))
        *(.text*) *(.glue_7) *(.glue_7t) *(.eh_frame*)
        KEEP(*(.init)) KEEP(*(.fini))
        . = ALIGN(4);
    } > FLASH
    .rodata : { *(.rodata*) . = ALIGN(4); } > FLASH
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx : {
        __exidx_start = .; *(.ARM.exidx*) __exidx_end = .;
    } > FLASH
    .preinit_array : {
        __preinit_array_start = .; KEEP(*(.preinit_array*)) __preinit_array_end = .;
    } > FLASH
    .init_array : {
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*))
        __init_array_end = .;
    } > FLASH
    .fini_array : {
        __fini_array_start = .; KEEP(*(.fini_array*)) __fini_array_end = .;
    } > FLASH

    _sidata = LOADADDR(.data);
    .data : {
        . = ALIGN(4); _sdata = .;
        *(.data*)
        . = ALIGN(4); __ramfunc_start = .;
        *(.ramfunc*)
        . = ALIGN(4); __ramfunc_end = .; _edata = .;
    } > RAM AT > FLASH
    __ramfunc_load = LOADADDR(.data) + (__ramfunc_start - ADDR(.data));
    __application_end = LOADADDR(.data) + SIZEOF(.data);
    .noinit (NOLOAD) : { *(.noinit*) } > RAM
    .bss (NOLOAD) : {
        . = ALIGN(4); _sbss = .; __bss_start__ = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4); _ebss = .; __bss_end__ = .;
    } > RAM
    ._user_heap_stack (NOLOAD) : {
        . = ALIGN(8); end = .; _end = .;
        /* All objects use fixed placement storage; allocating new/delete trap. */
        . += 0x400; /* Minimum stack reservation; not a measured stack bound. */
    } > RAM
    .ARM.attributes 0 : { *(.ARM.attributes) }
}

ASSERT(SIZEOF(.isr_vector) == 0xCC, "Bootloader vector padding changed")
ASSERT((Reset_Handler & ~1) == 0x080000CC, "Bootloader reset target changed")
ASSERT(__application_end <= __profile_start, "Application overlaps calibration")
ASSERT(__ramfunc_end <= _estack, "Flash operation code exceeds SRAM")
