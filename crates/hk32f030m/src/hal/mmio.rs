//! Low-level volatile MMIO accessors for HK32F030M peripheral registers.

/// Read a 32-bit word-aligned MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, word-aligned readable MMIO register or factory
/// calibration address on HK32F030M.
#[inline]
#[must_use]
pub unsafe fn read(addr: u32) -> u32 {
    // SAFETY: caller guarantees `addr` is a valid word-aligned readable register.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

/// Write a 32-bit word-aligned MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, word-aligned writable MMIO register owned by the
/// caller, and `value` must preserve chip safety invariants (never Option Bytes
/// or SWD pin disablement).
#[inline]
pub unsafe fn write(addr: u32, value: u32) {
    // SAFETY: caller guarantees `addr` is a valid word-aligned writable register.
    unsafe { core::ptr::write_volatile(addr as *mut u32, value) }
}

/// Read-modify-write a bitfield in a 32-bit MMIO register:
/// `*addr = (*addr & !clear_mask) | set_value`.
///
/// Kept `#[inline(never)]` so register-setup call sites stay compact and
/// match `lcm-flash`'s static Thumb-1 `(r0=addr, r1=mask, r2=value)` audit rule.
///
/// # Safety
///
/// `addr` must be a valid, word-aligned read-write MMIO register owned by the
/// caller, and `(clear_mask, set_value)` must preserve chip safety invariants.
#[inline(never)]
pub unsafe fn modify(addr: u32, clear_mask: u32, set_value: u32) {
    // SAFETY: caller guarantees valid MMIO register and safe bitfield update.
    unsafe {
        write(addr, (read(addr) & !clear_mask) | set_value);
    }
}
