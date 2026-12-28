//! `TIM1_CH2N` (`PB4 AF3`, complementary output) 100 Hz PWM driver implementing
//! `embedded-hal::pwm::SetDutyCycle`.
//!
//! Period: `32 MHz / 32 / 10_000 = 100 Hz` (`PSC = 31`, `ARR = 9999`).
//!
//! - [`SetDutyCycle`] and [`Pwm100Hz::set_percent`] use true full-range PWM
//!   mode 2 endpoints (`CCR2 = 10_000` for fully inactive `0%`, `CCR2 = 0` for
//!   fully active `100%`).
//! - [`Pwm100Hz::set_legacy_floatwheel_percent`] preserves the legacy
//!   Floatwheel curve (`9999` / `99`) for board code migrating from C.
//! - Both `CC2E | CC2P` and `CC2NE | CC2NP` are currently enabled for parity
//!   with the original Floatwheel firmware; `PB4 AF3` drives `TIM1_CH2N`.

use super::clock::Hsi32Clocks;
use super::mmio::write;
use crate::regs::{TIM1_BASE, tim1};
use core::convert::Infallible;
use embedded_hal::pwm::{ErrorType, SetDutyCycle};

/// Auto-reload value (`9999`) for a 100 Hz PWM period (`10_000` ticks at 1 MHz).
pub const TIM1_PERIOD: u32 = tim1::PERIOD_100HZ;

/// Zero-sized capability proving `TIM1_CH2N` (`PB4 AF3`) is clocked and
/// configured for 100 Hz inverted PWM.
///
/// Obtained from [`Hsi32Clocks::start_pwm100hz`] in a cold-boot loader, or
/// explicitly via [`Self::inherited`] in a separately linked application
/// inheriting the loader's configuration.
#[derive(Debug)]
pub struct Pwm100Hz {
    _private: (),
}

const _: () = {
    assert!(core::mem::size_of::<Pwm100Hz>() == 0);
};

impl Pwm100Hz {
    /// Configure `TIM1_CH2N` (`PB4 AF3`) for 100 Hz inverted PWM at 32 MHz
    /// `PCLK` with output fully inactive (`CCR2 = 10_000`).
    ///
    /// Caller (`Hsi32Clocks::start_pwm100hz`) enables `TIM1EN` first.
    pub(crate) fn init_100hz(_clocks: &Hsi32Clocks) -> Self {
        // SAFETY: loader-only `TIM1` initialization after `TIM1EN` clock gate.
        unsafe {
            write(TIM1_BASE + tim1::PSC, tim1::PSC_DIV_32);
            write(TIM1_BASE + tim1::ARR, TIM1_PERIOD); // 100 Hz period
            write(TIM1_BASE + tim1::CCR2, tim1::FULL_PERIOD_TICKS); // true 0% (off at boot)
            write(
                TIM1_BASE + tim1::CCMR1,
                tim1::CCMR1_OC2PE | tim1::CCMR1_OC2M_PWM2,
            );
            write(TIM1_BASE + tim1::CR2, tim1::CR2_OIS2_SET);
            write(TIM1_BASE + tim1::CCER, tim1::CCER_CH2_ACTIVE_LOW);
            write(TIM1_BASE + tim1::BDTR, tim1::BDTR_MOE);
            write(TIM1_BASE + tim1::CR1, tim1::CR1_ARPE);
            write(TIM1_BASE + tim1::EGR, tim1::EGR_UG);
            write(TIM1_BASE + tim1::CR1, tim1::CR1_ARPE | tim1::CR1_CEN);
        }
        Self { _private: () }
    }

    /// Construct a handle for `TIM1_CH2N` 100 Hz PWM already initialized by the bootloader.
    ///
    /// # Safety
    ///
    /// Caller must guarantee `TIM1EN` is enabled and `TIM1_CH2N` is configured
    /// for 100 Hz inverted PWM (`PSC = 31`, `ARR = 9999`).
    #[must_use]
    pub const unsafe fn inherited() -> Self {
        Self { _private: () }
    }

    /// Write `TIM1_CCR2` using true full-range PWM-mode-2 endpoints
    /// (`0` -> `10_000` fully inactive, `100` -> `0` fully active, clamped).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves TIM1_CH2N init
    pub fn set_percent(&self, duty_pct: u16) {
        // SAFETY: `TIM1_CCR2` is a valid compare register permitted in apps.
        unsafe {
            write(
                TIM1_BASE + tim1::CCR2,
                tim1::duty_to_ccr2_full_range(duty_pct),
            );
        }
    }

    /// Write `TIM1_CCR2` using the legacy Floatwheel headlight curve
    /// (`0` -> `9999`, `100` -> `99`, clamped).
    ///
    /// Leaves switching intervals at both endpoints; board-specific brightness
    /// curves belong in `lcm-fw`.
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves TIM1_CH2N init
    pub fn set_legacy_floatwheel_percent(&self, duty_pct: u16) {
        // SAFETY: `TIM1_CCR2` is a valid compare register permitted in apps.
        unsafe {
            write(TIM1_BASE + tim1::CCR2, tim1::duty_to_ccr2(duty_pct));
        }
    }
}

impl ErrorType for Pwm100Hz {
    type Error = Infallible;
}

impl SetDutyCycle for Pwm100Hz {
    #[inline]
    fn max_duty_cycle(&self) -> u16 {
        100
    }

    #[inline]
    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
        self.set_percent(duty);
        Ok(())
    }
}
