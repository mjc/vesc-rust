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
    let dst = &raw mut ram_start;
    let n = (&raw const ram_end as usize) - (dst as usize);
    // SAFETY: linker reserves disjoint ROM and SRAM regions of identical size.
    unsafe {
        core::ptr::copy_nonoverlapping(&raw const ram_source, dst, n);
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    RamcodeReady { _private: () }
}

/// Emit the `.ramcode` 128-byte page erase + halfword program + volatile
/// readback helper inside a bootloader binary.
#[macro_export]
macro_rules! flash_ramcode {
    () => {
        /// Erase, program, and read-back verify one 128-byte flash page at `dest`.
        ///
        /// Requires `&RamcodeReady` from [`$crate::hal::flash::copy_ramcode`] so
        /// `.ramcode` cannot be called before it has been copied into SRAM.
        ///
        /// # Safety
        ///
        /// - `dest` must be 128-byte aligned and inside a writable app slot.
        /// - `data` must live in SRAM and interrupts must be masked.
        unsafe fn program_and_verify_page(
            _ready: &$crate::hal::flash::RamcodeReady,
            dest: usize,
            data: &[u8; $crate::PAGE_SIZE],
        ) -> bool {
            // SAFETY: caller guarantees valid aligned slot destination and SRAM input.
            if !unsafe { __hk32_program_ramcode(dest, data) } {
                return false;
            }
            data.iter().enumerate().all(|(i, byte)| {
                // SAFETY: programming finished and the target page is readable.
                unsafe { core::ptr::read_volatile((dest + i) as *const u8) == *byte }
            })
        }

        /// Erase, program, and read-back verify one validated 128-byte main-flash page.
        ///
        /// # Safety
        ///
        /// - `page` proves physical alignment and main-flash bounds only; callers
        ///   must still prove `page` belongs to an inactive writable app slot
        ///   (never the bootloader or active slot).
        /// - `data` must live in SRAM and interrupts must be masked.
        #[allow(dead_code)]
        unsafe fn program_and_verify_main_page(
            ready: &$crate::hal::flash::RamcodeReady,
            page: $crate::MainFlashPage,
            data: &[u8; $crate::PAGE_SIZE],
        ) -> bool {
            // SAFETY: `page` is 128-byte aligned inside main flash; caller
            // guarantees it belongs to a writable inactive app slot.
            unsafe { program_and_verify_page(ready, page.address() as usize, data) }
        }

        // SAFETY: copied into executable SRAM (`.ramcode`) before use. This function
        // and inlined helpers must have no calls or constant data references into busy flash.
        #[inline(never)]
        #[unsafe(link_section = ".ramcode")]
        unsafe fn __hk32_program_ramcode(dest: usize, data: &[u8; $crate::PAGE_SIZE]) -> bool {
            use $crate::hal::mmio::{read, write};
            use $crate::regs::{FLASH_CTRL_BASE, flash};

            const CR: u32 = FLASH_CTRL_BASE + flash::CR;
            const SR: u32 = FLASH_CTRL_BASE + flash::SR;

            #[inline(always)]
            unsafe fn ready() -> bool {
                // SAFETY: polling `FLASH_SR` during flash erase/program.
                unsafe {
                    while read(SR) & flash::SR_BSY != 0 {
                        $crate::cortex_m::asm::nop();
                    }
                    read(SR) & flash::SR_ERR_MASK == 0
                }
            }

            // SAFETY: accesses main-flash control registers and aligned app-slot page.
            unsafe {
                if !ready() {
                    return false;
                }
                write(FLASH_CTRL_BASE + flash::KEYR, flash::KEY1);
                write(FLASH_CTRL_BASE + flash::KEYR, flash::KEY2);
                if read(CR) & flash::CR_UNSAFE_AFTER_UNLOCK != 0 {
                    return false;
                }
                write(SR, flash::SR_CLEAR_ALL);
                write(CR, flash::CR_PER);
                write(FLASH_CTRL_BASE + flash::AR, dest as u32);
                write(CR, flash::CR_PER | flash::CR_STRT);
                let mut ok = ready();
                write(CR, 0);
                for (i, pair) in data.as_chunks::<2>().0.iter().enumerate() {
                    if !ok {
                        break;
                    }
                    write(CR, flash::CR_PG);
                    core::ptr::write_volatile(
                        (dest + 2 * i) as *mut u16,
                        u16::from_le_bytes([pair[0], pair[1]]),
                    );
                    ok = ready();
                    write(CR, 0);
                }
                write(CR, flash::CR_LOCK);
                ok
            }
        }
    };
}
