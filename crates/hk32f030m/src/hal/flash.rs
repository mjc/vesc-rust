//! HK32F030M internal flash 128-byte page erase and halfword programming
//! executed from `.ramcode` in SRAM.
//!
//! Never touches Option Bytes (`FLASH_OPTKEYR` or `OPT*` bits in `FLASH_CR`).
//!
//! Because `lcm.ld` uses `KEEP(*(.ramcode))`, the `.ramcode` programmer is
//! emitted via [`crate::flash_ramcode!`] only in bootloader binaries so
//! dual-slot apps never link `.ramcode` or `FLASH_CTRL` constants.

use super::mmio::read;
use crate::regs::FLASH_WRPR_ADDR;

/// Zero-sized proof that `.ramcode` has been copied from ROM into executable
/// SRAM and synchronized with `DSB` + `ISB`.
#[derive(Debug)]
pub struct RamcodeReady {
    _private: (),
}

const _: () = {
    assert!(core::mem::size_of::<RamcodeReady>() == 0);
};

/// Read the active-low flash write-protection bitmap (`FLASH_WRPR`).
#[inline]
#[must_use]
pub fn wrpr() -> u32 {
    // SAFETY: `FLASH_WRPR` is a read-only status register.
    unsafe { read(FLASH_WRPR_ADDR) }
}

/// Copy `.ramcode` from ROM into executable SRAM and synchronize instruction
/// pipelines via `cortex_m::asm::{dsb, isb}`, returning [`RamcodeReady`].
///
/// # Safety
///
/// Must be called once at reset when `lcm.ld` defines disjoint `ram_source`,
/// `ram_start`, and `ram_end` symbols before invoking the `.ramcode` programmer.
#[must_use]
pub unsafe fn copy_ramcode() -> RamcodeReady {
    unsafe extern "C" {
        static ram_source: u8;
        static mut ram_start: u8;
        static ram_end: u8;
    }
    let src_addr = (&raw const ram_source).addr();
    let dst_addr = (&raw mut ram_start).addr();
    let n = (&raw const ram_end).addr() - dst_addr;
    // SAFETY: linker reserves disjoint ROM and SRAM regions of identical size;
    // constructing integer-provenance pointers avoids UB from the 1-byte
    // `extern "C"` linker symbols, and volatile byte accesses avoid calls into
    // `__aeabi_memcpy`.
    unsafe {
        let mut i = 0;
        while i < n {
            let byte = core::ptr::without_provenance::<u8>(src_addr + i).read_volatile();
            core::ptr::without_provenance_mut::<u8>(dst_addr + i).write_volatile(byte);
            i += 1;
        }
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    RamcodeReady { _private: () }
}

/// Emit the `.ramcode` 128-byte page erase + halfword program + volatile
/// readback helper inside a bootloader binary.
///
/// Both the verify entry point and the nested SRAM routine require
/// [`$crate::MainFlashPage`] and `&RamcodeReady`; no raw-address entry point
/// is emitted.
#[macro_export]
macro_rules! flash_ramcode {
    () => {
        /// Erase, program, and read-back verify one validated 128-byte main-flash page.
        ///
        /// Requires `&RamcodeReady` from [`$crate::hal::flash::copy_ramcode`] so
        /// `.ramcode` cannot be called before it has been copied into SRAM, and
        /// [`$crate::MainFlashPage`] so Option Byte and non-flash addresses are
        /// unreachable through this programming boundary.
        ///
        /// # Safety
        ///
        /// - `page` proves physical alignment and main-flash bounds only; callers
        ///   must still prove `page` belongs to an inactive writable app slot
        ///   (never the bootloader or active slot).
        /// - `data` must live in SRAM and interrupts must be masked.
        unsafe fn program_and_verify_main_page(
            ready: &$crate::hal::flash::RamcodeReady,
            page: $crate::MainFlashPage,
            data: &[u8; $crate::PAGE_SIZE],
        ) -> bool {
            // Nested so surrounding firmware code cannot call the SRAM routine directly.
            // SAFETY: copied into executable SRAM (`.ramcode`) before use. This function
            // and inlined helpers must have no calls or constant data references into busy flash.
            #[inline(never)]
            #[unsafe(link_section = ".ramcode")]
            unsafe fn __hk32_program_ramcode(
                _ready: &$crate::hal::flash::RamcodeReady,
                page: $crate::MainFlashPage,
                data: &[u8; $crate::PAGE_SIZE],
            ) -> bool {
                use $crate::hal::mmio::{read, write};
                use $crate::regs::{FLASH_CTRL_BASE, flash};

                const CR: u32 = FLASH_CTRL_BASE + flash::CR;
                const SR: u32 = FLASH_CTRL_BASE + flash::SR;

                #[inline(always)]
                unsafe fn wait_idle() {
                    // SAFETY: polling `FLASH_SR.BSY` during flash erase/program;
                    // volatile MMIO reads cannot be elided, so no `nop` is needed.
                    unsafe { while read(SR) & flash::SR_BSY != 0 {} }
                }

                let dest = page.address();
                // SAFETY: accesses main-flash control registers and validated 128-byte page.
                unsafe {
                    wait_idle();
                    // Clear any stale sticky status flags before unlocking so a
                    // prior failed operation cannot brick subsequent attempts.
                    write(SR, flash::SR_CLEAR_ALL);
                    write(FLASH_CTRL_BASE + flash::KEYR, flash::KEY1);
                    write(FLASH_CTRL_BASE + flash::KEYR, flash::KEY2);
                    // Every post-unlock path flows through the single constant
                    // `CR_LOCK` write below (never read-modify-write forbidden bits).
                    let ok = 'flash: {
                        if (read(CR) & flash::CR_UNSAFE_AFTER_UNLOCK) != 0 {
                            break 'flash false;
                        }
                        write(SR, flash::SR_CLEAR_ALL);
                        write(CR, flash::CR_PER);
                        write(FLASH_CTRL_BASE + flash::AR, dest);
                        write(CR, flash::CR_PER | flash::CR_STRT);
                        wait_idle();
                        let sr = read(SR);
                        write(CR, 0);
                        if (sr & flash::SR_ERR_MASK) != 0 {
                            break 'flash false;
                        }
                        const {
                            assert!($crate::PAGE_SIZE.is_multiple_of(2));
                        }
                        let mut offset = 0usize;
                        while offset < $crate::PAGE_SIZE {
                            write(CR, flash::CR_PG);
                            // SAFETY: `PAGE_SIZE` is even and `offset` advances by 2
                            // while `offset < PAGE_SIZE`, so `offset` and `offset + 1`
                            // are in bounds; raw reads eliminate slice bounds checks in
                            // release builds, while unoptimized debug/overflow-checked
                            // builds remain unsupported inside `.ramcode`.
                            let p = data.as_ptr().add(offset);
                            let word = u16::from_le_bytes([*p, *p.add(1)]);
                            core::ptr::without_provenance_mut::<u16>(
                                $crate::hal::mmio::addr_to_usize(dest).wrapping_add(offset),
                            )
                            .write_volatile(word);
                            wait_idle();
                            let sr = read(SR);
                            write(CR, 0);
                            if (sr & flash::SR_ERR_MASK) != 0 {
                                break 'flash false;
                            }
                            offset = offset.wrapping_add(2);
                        }
                        true
                    };
                    write(CR, flash::CR_LOCK);
                    ok
                }
            }

            // SAFETY: caller guarantees inactive writable slot destination and SRAM input.
            if !unsafe { __hk32_program_ramcode(ready, page, data) } {
                return false;
            }
            let dest = $crate::hal::mmio::addr_to_usize(page.address());
            data.iter().enumerate().all(|(i, byte)| {
                // SAFETY: programming finished and the target page is readable.
                unsafe { core::ptr::without_provenance::<u8>(dest + i).read_volatile() == *byte }
            })
        }
    };
}
