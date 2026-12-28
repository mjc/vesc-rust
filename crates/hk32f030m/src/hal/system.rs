//! Cortex-M0 core control helpers built on `cortex-m`.

use super::gpio::LockedGpio;
use crate::MainFlashPage;
use cortex_m::peripheral::SCB;

/// Mask all configurable interrupts (`cpsid i`).
#[inline]
pub fn disable_interrupts() {
    cortex_m::interrupt::disable();
}

/// Request a Cortex-M0 system reset via `SCB->AIRCR` (`SYSRESETREQ`).
#[inline(never)]
pub fn sys_reset() -> ! {
    SCB::sys_reset()
}

/// Halt the core in an infinite loop without emitting `yield` (Unicorn-safe).
#[inline(never)]
pub fn halt() -> ! {
    loop {
        cortex_m::asm::nop();
    }
}

/// Reset MSP from `vector_table[0]` and branch to `vector_table[1]`.
///
/// Consumes [`LockedGpio`] to prove `GPIOA` and `GPIOB` have been frozen and
/// confirmed on the second `GPIOx_LCKR` confirmation read before handing
/// control to an application slot. Because the HK32F030M vendor driver
/// restricts `GPIO_PinLockConfig` to ports A and B, callers must either inspect
/// [`LockedGpio::gpioc_locked`] / [`LockedGpio::gpiod_locked`] or enforce
/// unconditional static audit rules for `GPIOC` and `GPIOD` (including `PD5` SWDIO).
///
/// [`MainFlashPage`] statically guarantees that the vector table address is
/// 128-byte-aligned and inside main flash, never in Option Bytes, peripherals,
/// or at a misaligned address.
///
/// # Safety
///
/// - The vector table must contain a valid initial stack pointer and Thumb
///   reset vector.
/// - Interrupts must be masked (e.g. via [`disable_interrupts`]) before
///   switching `MSP` and jumping to the target image.
#[inline]
pub unsafe fn bootload(_locked: LockedGpio, vector_table: MainFlashPage) -> ! {
    // SAFETY: caller verified the target slot's MSP and Thumb reset vector,
    // masked interrupts, and proved via `LockedGpio` that `GPIOA` and `GPIOB`
    // are locked until reset. Reading `base` and `base + 4` with independent
    // `without_provenance` pointers avoids `cortex_m::asm::bootload`'s
    // `pointer::offset(1)` provenance requirement before `bootstrap` sets MSP
    // and branches to the reset handler.
    unsafe {
        let base = super::mmio::addr_to_usize(vector_table.address());
        let msp = core::ptr::without_provenance::<u32>(base).read_volatile();
        let reset = core::ptr::without_provenance::<u32>(base.wrapping_add(4)).read_volatile();
        cortex_m::asm::bootstrap(
            core::ptr::without_provenance::<u32>(super::mmio::addr_to_usize(msp)),
            core::ptr::without_provenance::<u32>(super::mmio::addr_to_usize(reset)),
        )
    }
}
