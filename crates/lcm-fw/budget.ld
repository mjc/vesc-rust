/* Six-profile code-size probe only (not dual-slot production proof).
 * No reset vector, peripheral startup or flash writer.
 * Reserve 32 x 128 B for a candidate loader and a final page for metadata.
 * Leave the upper KiB of SRAM for stack and exception frames. */
ENTRY(lcm_probe)
MEMORY {
    APP (rx) : ORIGIN = 0x08001000, LENGTH = 12K - 128
    STATIC (rw) : ORIGIN = 0x20000000, LENGTH = 1K
}
SECTIONS {
    .text : { *(.text .text.*) *(.rodata .rodata.*) } > APP
    .ARM.exidx : { *(.ARM.exidx*) } > APP
    .data : { *(.data .data.*) } > STATIC AT> APP
    .bss (NOLOAD) : { KEEP(*(.bss.module)) *(.bss .bss.*) } > STATIC
}
