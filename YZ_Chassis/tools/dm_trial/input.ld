ENTRY(run)
MEMORY {
    SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS {
    .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > SRAM
    .data : { *(.data*) } > SRAM
    .bss (NOLOAD) : { _startzero = .; *(.bss*) *(COMMON) . = ALIGN(4); _endzero = .; } > SRAM
    .report 0x20010000 (NOLOAD) : { *(.report) } > SRAM
}
ASSERT(_endzero < 0x20010000, "input capture overlaps log")
