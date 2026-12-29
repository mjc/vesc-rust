/* Minimal HK32F030M-sized (16 KiB flash / 4 KiB RAM) Cortex-M0 link smoke script.
 * Fails at link time if any portable integer/protocol path pulls in compiler-rt
 * division, 64-bit multiply, or soft-float libcalls under real LTO + opt-level="z".
 */

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 16K
    RAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 4K
}

ENTRY(_start)

SECTIONS
{
    .text :
    {
        KEEP(*(.text._start))
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > FLASH

    .data :
    {
        *(.data .data.*)
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        *(.bss .bss.*)
    } > RAM

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.attributes*)
        *(.comment*)
    }
}

ASSERT(DEFINED(_start),            "thumbv6m-smoke entry point _start missing")
ASSERT(!DEFINED(__aeabi_uidiv),    "forbidden Cortex-M0 libcall: __aeabi_uidiv")
ASSERT(!DEFINED(__aeabi_uidivmod), "forbidden Cortex-M0 libcall: __aeabi_uidivmod")
ASSERT(!DEFINED(__aeabi_idiv),     "forbidden Cortex-M0 libcall: __aeabi_idiv")
ASSERT(!DEFINED(__aeabi_idivmod),  "forbidden Cortex-M0 libcall: __aeabi_idivmod")
ASSERT(!DEFINED(__aeabi_ldivmod),  "forbidden Cortex-M0 libcall: __aeabi_ldivmod")
ASSERT(!DEFINED(__aeabi_uldivmod), "forbidden Cortex-M0 libcall: __aeabi_uldivmod")
ASSERT(!DEFINED(__aeabi_lmul),     "forbidden Cortex-M0 libcall: __aeabi_lmul")
ASSERT(!DEFINED(__aeabi_fadd),     "forbidden Cortex-M0 soft-float: __aeabi_fadd")
ASSERT(!DEFINED(__aeabi_fsub),     "forbidden Cortex-M0 soft-float: __aeabi_fsub")
ASSERT(!DEFINED(__aeabi_fmul),     "forbidden Cortex-M0 soft-float: __aeabi_fmul")
ASSERT(!DEFINED(__aeabi_fdiv),     "forbidden Cortex-M0 soft-float: __aeabi_fdiv")
ASSERT(!DEFINED(__aeabi_f2iz),     "forbidden Cortex-M0 soft-float: __aeabi_f2iz")
ASSERT(!DEFINED(__aeabi_f2uiz),    "forbidden Cortex-M0 soft-float: __aeabi_f2uiz")
ASSERT(!DEFINED(__aeabi_i2f),      "forbidden Cortex-M0 soft-float: __aeabi_i2f")
ASSERT(!DEFINED(__aeabi_ui2f),     "forbidden Cortex-M0 soft-float: __aeabi_ui2f")
ASSERT(!DEFINED(__aeabi_dadd),     "forbidden Cortex-M0 soft-float: __aeabi_dadd")
ASSERT(!DEFINED(__aeabi_dsub),     "forbidden Cortex-M0 soft-float: __aeabi_dsub")
ASSERT(!DEFINED(__aeabi_dmul),     "forbidden Cortex-M0 soft-float: __aeabi_dmul")
ASSERT(!DEFINED(__aeabi_ddiv),     "forbidden Cortex-M0 soft-float: __aeabi_ddiv")
ASSERT(!DEFINED(__aeabi_f2d),      "forbidden Cortex-M0 soft-float: __aeabi_f2d")
ASSERT(!DEFINED(__aeabi_d2f),      "forbidden Cortex-M0 soft-float: __aeabi_d2f")
