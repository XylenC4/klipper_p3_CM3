/* romstub: runs from RAM at 0x20003000, above the ROM bootloader's 12 KB */
MEMORY { RAM (rwx) : ORIGIN = 0x20003000, LENGTH = 4K }
SECTIONS {
    .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > RAM
    /DISCARD/ : { *(.data*) *(.bss*) *(.ARM.*) *(.comment) }
}
_stack_top = 0x20008000;
