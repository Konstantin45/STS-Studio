ENTRY(Reset_Handler)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 0x6400
RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 4K }
SECTIONS {
 .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
 .text 0x080000CC : { KEEP(*(.text.Reset_Handler)) *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
 .ARM.exidx : { *(.ARM.exidx*) } > FLASH
 _sidata = LOADADDR(.data);
 .data : { _sdata = .; *(.data*) . = ALIGN(4); __ramfunc_start = .;
 *(.ramfunc*) . = ALIGN(4); __ramfunc_end = .; _edata = .; } > RAM AT > FLASH
 __application_end = LOADADDR(.data)+SIZEOF(.data);
 .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
 .stack (NOLOAD) : { . = ALIGN(8); . += 1024; } > RAM
}
ASSERT(SIZEOF(.isr_vector)==0xCC,"loader vectors")
ASSERT((Reset_Handler & ~1)==0x080000CC,"loader entry")
ASSERT(__application_end<=0x08006400,"helper overlaps destination")
