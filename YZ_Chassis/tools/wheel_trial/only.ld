ENTRY(start)
MEMORY { SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K }
SECTIONS {
 .text 0x20000000 : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(4); } > SRAM
 .data : { *(.data*) . = ALIGN(4); } > SRAM
 .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > SRAM
 .log 0x2000b000 (NOLOAD) : { KEEP(*(.log)) } > SRAM
 /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) }
}
ASSERT(_ebss <= 0x20007c00, "image too large")
ASSERT(SIZEOF(.log) < 0x7f00, "log too large")
