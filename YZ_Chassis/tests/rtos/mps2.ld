/* QEMU MPS2-AN386 ELF only. The loader populates .data directly in SRAM. */
ENTRY(Reset_Handler)
MEMORY {
    CODE (rx)  : ORIGIN = 0x00000000, LENGTH = 1M
    RAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 256K
}
SECTIONS {
    .vectors : { KEEP(*(.vectors)) } > CODE
    .text : { *(.text*) *(.rodata*) } > CODE
    .ARM.exidx : { *(.ARM.exidx*) } > CODE
    .data : { *(.data*) } > RAM
    .bss : { *(.bss*) *(COMMON) } > RAM
    . = ALIGN(8);
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
}
