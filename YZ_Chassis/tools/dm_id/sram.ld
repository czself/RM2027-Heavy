ENTRY(run)
MEMORY {
    SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS {
    .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > SRAM
    .data : { *(.data*) } > SRAM
    .bss (NOLOAD) : { *(.bss*) *(COMMON) } > SRAM
    .report 0x20004000 (NOLOAD) : { *(.report) } > SRAM
}
