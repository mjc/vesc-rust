//! Cortex-M0 `SysTick` 1 ms timer implementing `embedded-hal::delay::DelayNs`.

use super::clock::Hsi32Clocks;
pub use crate::regs::SysTickReload;
use cortex_m::peripheral::SYST;
use embedded_hal::delay::DelayNs;

const SYST_CSR_COUNTFLAG: u32 = 1 << 16;
const SYST_CSR_ENABLE_PROCESSOR_CLK: u32 = (1 << 2) | (1 << 0);

/// Zero-sized capability proving `SysTick` is configured for a 1 kHz (1 ms)
/// polling tick at 32 MHz `HCLK`.
///
/// Obtained from [`Hsi32Clocks::start_millisecond_tick`] in a cold-boot loader,
/// or explicitly via [`Self::inherited`] in a separately linked application
/// inheriting the loader's configuration.
///
/// # Delay semantics
///
/// - [`DelayNs::delay_ms`], [`DelayNs::delay_us`], and [`DelayNs::delay_ns`]
///   honor the strict `embedded-hal` minimum-delay contract by delegating to
///   [`Self::wait_ms_at_least`]: `0` returns immediately, while any positive
///   duration drains stale `COUNTFLAG`, waits for a fresh rollover edge, and
///   then counts `ms` full 1 ms intervals (elapsed time in `[ms, ms + 1]` ms).
/// - [`Self::wait_ms_ticks`] exposes the division-free rollover counter for
///   callers that explicitly accept phase-dependent shorter delays.
#[derive(Debug)]
pub struct MillisecondTick {
    _private: (),
}

const _: () = {
    assert!(core::mem::size_of::<MillisecondTick>() == 0);
};

impl MillisecondTick {
    #[inline]
    pub(crate) const fn new_unchecked() -> Self {
        Self { _private: () }
    }

    /// Construct a handle for a 1 ms `SysTick` already initialized by the bootloader.
    ///
    /// # Safety
    ///
    /// Caller must guarantee `SysTick` is running on a 32 MHz processor clock
    /// with reload `31_999` (1 ms period) and no `SysTick` interrupt enabled.
    #[must_use]
    pub const unsafe fn inherited() -> Self {
        Self { _private: () }
    }

    /// Return `true` if `SysTick` wrapped since the previous poll (clearing `COUNTFLAG`).
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves 1 ms SysTick setup
    pub fn tick(&self) -> bool {
        tick()
    }

    /// Wait `ms` 1 ms `SysTick` `COUNTFLAG` transitions (division-free).
    ///
    /// Does **not** satisfy the strict `embedded-hal` minimum-delay contract:
    /// a stale `COUNTFLAG` allows the first iteration to return immediately,
    /// and starting near rollover can return up to ~1 ms early. Use
    /// [`Self::wait_ms_at_least`] or [`DelayNs`] when a strict lower bound is
    /// required.
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves 1 ms SysTick setup
    pub fn wait_ms_ticks(&self, ms: u32) {
        wait_ms_ticks(ms);
    }

    /// Block for at least `ms` complete 1 ms `SysTick` intervals.
    ///
    /// Returns immediately when `ms == 0`. For `ms >= 1`, drains any stale
    /// `COUNTFLAG`, waits for a fresh rollover edge to synchronize phase, and
    /// counts `ms` full intervals (blocking for `(ms..=ms + 1)` ms nominal).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves 1 ms SysTick setup
    pub fn wait_ms_at_least(&self, ms: u32) {
        wait_ms_at_least(ms);
    }
}

impl DelayNs for MillisecondTick {
    #[inline]
    fn delay_ns(&mut self, ns: u32) {
        self.wait_ms_at_least(ns.div_ceil(1_000_000));
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        self.wait_ms_at_least(us.div_ceil(1_000));
    }

    #[inline]
    fn delay_ms(&mut self, ms: u32) {
        self.wait_ms_at_least(ms);
    }
}

impl DelayNs for &MillisecondTick {
    #[inline]
    fn delay_ns(&mut self, ns: u32) {
        self.wait_ms_at_least(ns.div_ceil(1_000_000));
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        self.wait_ms_at_least(us.div_ceil(1_000));
    }

    #[inline]
    fn delay_ms(&mut self, ms: u32) {
        self.wait_ms_at_least(ms);
    }
}

/// Configure the Cortex-M0 `SysTick` timer with a validated 24-bit [`SysTickReload`]
/// using the processor clock and no `SysTick` interrupt.
///
/// Kept `pub(crate)` so external code cannot silently reconfigure the period
/// underneath an active [`MillisecondTick`].
pub(crate) fn init_systick(_clocks: &Hsi32Clocks, reload: SysTickReload) {
    // SAFETY: single-owner bare-metal initialization of the Cortex-M0 SysTick block.
    // Disable before updating RVR/CVR per ARMv6-M Architecture Reference Manual B3.3.1.
    unsafe {
        let syst = &*SYST::PTR;
        syst.csr.write(0);
        syst.rvr.write(reload.raw());
        syst.cvr.write(0);
        syst.csr.write(SYST_CSR_ENABLE_PROCESSOR_CLK);
    }
}

/// Return `true` if `SysTick` wrapped since the previous poll (clearing `COUNTFLAG`).
///
/// Prefer [`MillisecondTick::tick`] when a [`MillisecondTick`] handle is available.
#[inline]
#[must_use]
pub(crate) fn tick() -> bool {
    // SAFETY: reading `SYST->CSR` is side-effect safe (clears COUNTFLAG).
    unsafe { (*SYST::PTR).csr.read() & SYST_CSR_COUNTFLAG != 0 }
}

/// Wait `ms` 1 ms `SysTick` `COUNTFLAG` transitions (division-free hot path).
///
/// Note that a stale `COUNTFLAG` or imminent rollover can cause elapsed time
/// to be shorter than `ms` milliseconds. Use [`wait_ms_at_least`] for the
/// strict `embedded-hal` minimum-delay contract.
#[inline(never)]
pub(crate) fn wait_ms_ticks(mut ms: u32) {
    while ms != 0 {
        if tick() {
            ms -= 1;
        }
    }
}

/// Block for at least `ms` complete 1 ms `SysTick` intervals.
///
/// Returns immediately when `ms == 0`. For `ms >= 1`, drains any stale
/// `COUNTFLAG`, waits for a fresh rollover edge to synchronize phase, and then
/// counts `ms` full intervals without computing `ms + 1` in `u32`.
#[inline(never)]
pub(crate) fn wait_ms_at_least(ms: u32) {
    if ms == 0 {
        return;
    }
    let _ = tick();
    while !tick() {}
    wait_ms_ticks(ms);
}
