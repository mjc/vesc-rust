/* The loader ends before the 32-byte device key. Each app ends before its
 * authenticated manifest. The build script supplies origin and length. */
ENTRY(Reset)
MEMORY {
    ROM (rx) : ORIGIN = image_base, LENGTH = image_size
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 2048
}
SECTIONS {
    .vectors : { KEEP(*(.vectors)) } > ROM
    .marker : { KEEP(*(.marker)) } > ROM
    .text : { *(.text .text.*) *(.rodata .rodata.*) } > ROM
    /* These freestanding images halt on panic and never unwind. */
    /DISCARD/ : { *(.ARM.exidx* .ARM.extab*) }
    .ramcode : ALIGN(4) {
        ram_start = .;
        KEEP(*(.ramcode))
        . = ALIGN(4);
        ram_end = .;
    } > RAM AT> ROM
    ram_source = LOADADDR(.ramcode);
    .data : { *(.data .data.*) } > RAM AT> ROM
    .bss (NOLOAD) : { *(.bss .bss.*) } > RAM
}
ASSERT(SIZEOF(.vectors) == 192 && SIZEOF(.marker) == 8, "invalid LCM vector table or marker")
ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "startup has no static initializers")
ASSERT(SIZEOF(.ramcode) <= 256, "leave at least 1792 B for the stack")
