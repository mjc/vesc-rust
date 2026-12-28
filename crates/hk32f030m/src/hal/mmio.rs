//! Low-level volatile MMIO accessors for HK32F030M peripheral registers.
//!
//! `read` and `write` remain `#[doc(hidden)] pub` solely so
//! [`crate::flash_ramcode!`] can expand inside bootloader crates; application
//! code must use the typed HAL wrappers instead of calling them directly.

/// Convert a 32-bit physical address to `usize` on 32-bit targets without `as`.
///
/// Exported solely for [`crate::flash_ramcode!`] and 32-bit bare-metal callers.
#[doc(hidden)]
#[cfg(target_pointer_width = "32")]
#[inline]
#[must_use]
pub const fn addr_to_usize(addr: u32) -> usize {
    usize::from_ne_bytes(addr.to_ne_bytes())
}

/// Read a 32-bit word-aligned MMIO register.
///
/// Exported solely for [`crate::flash_ramcode!`].
///
/// # Safety
///
/// `addr` must be a valid, word-aligned readable MMIO register or factory
/// calibration address on HK32F030M.
#[doc(hidden)]
#[inline(always)]
#[expect(
    clippy::inline_always,
    reason = "RAM flash programming must not call code in busy flash"
)]
#[must_use]
pub unsafe fn read(addr: u32) -> u32 {
    // SAFETY: caller guarantees `addr` is a valid word-aligned readable register.
    unsafe {
        core::ptr::without_provenance::<u32>(usize::from_ne_bytes(addr.to_ne_bytes()))
            .read_volatile()
    }
}

/// Write a 32-bit word-aligned MMIO register.
///
/// Exported solely for [`crate::flash_ramcode!`].
///
/// # Safety
///
/// `addr` must be a valid, word-aligned writable MMIO register owned by the
/// caller, and `value` must preserve chip safety invariants (never Option Bytes
/// or SWD pin disablement).
#[doc(hidden)]
#[inline(always)]
#[expect(
    clippy::inline_always,
    reason = "RAM flash programming must not call code in busy flash"
)]
pub unsafe fn write(addr: u32, value: u32) {
    // SAFETY: caller guarantees `addr` is a valid word-aligned writable register.
    unsafe {
        core::ptr::without_provenance_mut::<u32>(usize::from_ne_bytes(addr.to_ne_bytes()))
            .write_volatile(value);
    }
}

/// Read-modify-write a bitfield in a 32-bit MMIO register:
/// `*addr = (*addr & !clear_mask) | set_value`.
///
/// Kept `#[inline(never)]` with `extern "C"` ABI so register-setup call sites
/// stay compact and preserve the `(r0=addr, r1=clear_mask, r2=set_value)`
/// calling convention relied on by `lcm-flash`'s static Thumb-1 auditor.
///
/// # Safety
///
/// `addr` must be a valid, word-aligned read-write MMIO register owned by the
/// caller, and `(clear_mask, set_value)` must preserve chip safety invariants.
#[inline(never)]
pub(crate) unsafe extern "C" fn modify(addr: u32, clear_mask: u32, set_value: u32) {
    // SAFETY: caller guarantees valid MMIO register and safe bitfield update.
    unsafe {
        write(addr, (read(addr) & !clear_mask) | set_value);
    }
}
