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
    /// See [`SysTickDelay`] for phase and minimum-delay caveats.
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves 1 ms SysTick setup
    pub fn wait_ms(&self, ms: u32) {
        SysTickDelay::wait_ms(ms);
    }

    /// Return a [`SysTickDelay`] backed by this initialized 1 ms tick.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves 1 ms SysTick setup
    pub const fn delay(&self) -> SysTickDelay {
        SysTickDelay
    }
}

impl DelayNs for MillisecondTick {
    #[inline]
    fn delay_ns(&mut self, ns: u32) {
        self.delay().delay_ns(ns);
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        self.delay().delay_us(us);
    }

    #[inline]
    fn delay_ms(&mut self, ms: u32) {
        self.wait_ms(ms);
    }
}

/// Configure the Cortex-M0 `SysTick` timer with a validated 24-bit [`SysTickReload`]
/// using the processor clock and no `SysTick` interrupt.
///
/// Requires `&Hsi32Clocks` so the reload divider matches the active 32 MHz `HCLK`.
pub fn init_systick(_clocks: &Hsi32Clocks, reload: SysTickReload) {
    // SAFETY: single-owner bare-metal initialization of the Cortex-M0 SysTick block.
    unsafe {
        let syst = &*SYST::PTR;
        syst.rvr.write(reload.raw());
        syst.cvr.write(0);
        syst.csr.write(SYST_CSR_ENABLE_PROCESSOR_CLK);
    }
}

/// Return `true` if `SysTick` wrapped since the previous poll (clearing `COUNTFLAG`).
#[inline]
#[must_use]
pub fn tick() -> bool {
    // SAFETY: reading `SYST->CSR` is side-effect safe (clears COUNTFLAG).
    unsafe { (*SYST::PTR).csr.read() & SYST_CSR_COUNTFLAG != 0 }
}

/// Blocking millisecond delay backed by the free-running 1 ms Cortex-M0
/// `SysTick` counter.
///
/// # Rounding and minimum-delay contract
///
/// - [`Self::wait_ms`] and [`DelayNs::delay_ms`] are division-free and count
///   `ms` `COUNTFLAG` rollovers without resetting `SYST->CVR`.
/// - Because the counter is free-running, starting with a clear `COUNTFLAG`
///   yields an elapsed time in `((ms - 1) ms, ms ms]` for `ms >= 1` depending on
///   phase relative to the next rollover. If a stale `COUNTFLAG` is already set
///   when called, the first iteration returns immediately. Callers needing a
///   strict lower bound of at least `d` ms should drain a stale flag via
///   [`tick`] first and wait `d + 1` ticks.
/// - [`DelayNs::delay_us`] rounds up to whole milliseconds via
///   `us.div_ceil(1_000)` (`0` waits `0` ticks; `1..=1_000` waits `1` tick).
/// - [`DelayNs::delay_ns`] rounds up to whole milliseconds via
///   `ns.div_ceil(1_000_000)` (`0` waits `0` ticks; `1..=1_000_000` waits `1`
///   tick).
#[derive(Clone, Copy, Debug, Default)]
pub struct SysTickDelay;

impl SysTickDelay {
    /// Wait `ms` 1 ms `SysTick` intervals (division-free hot path).
    #[inline(never)]
    pub fn wait_ms(mut ms: u32) {
        while ms != 0 {
            if tick() {
                ms -= 1;
            }
        }
    }
}

impl DelayNs for SysTickDelay {
    #[inline]
    fn delay_ns(&mut self, ns: u32) {
        Self::wait_ms(ns.div_ceil(1_000_000));
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        Self::wait_ms(us.div_ceil(1_000));
    }

    #[inline]
    fn delay_ms(&mut self, ms: u32) {
        Self::wait_ms(ms);
    }
}
