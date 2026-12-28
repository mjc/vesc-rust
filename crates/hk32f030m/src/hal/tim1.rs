//! `TIM1_CH2` 100 Hz PWM driver implementing `embedded-hal::pwm::SetDutyCycle`.

use super::clock::Hsi32Clocks;
use super::mmio::write;
use crate::regs::{TIM1_BASE, tim1};
use core::convert::Infallible;
use embedded_hal::pwm::{ErrorType, SetDutyCycle};

/// Auto-reload value (`9999`) for a 100 Hz PWM period at a 1 MHz timer tick.
pub const TIM1_PERIOD: u32 = tim1::PERIOD_100HZ;

/// Zero-sized capability proving `TIM1_CH2` is configured for 100 Hz inverted PWM.
///
/// Obtained from [`Hsi32Clocks::start_pwm100hz`] in a cold-boot loader, or
/// explicitly via [`Self::inherited`] in a separately linked application
/// inheriting the loader's configuration. Exposes clamped percentage control
/// rather than raw `TIM1_CCR2` writes.
#[derive(Debug)]
pub struct Pwm100Hz {
    _private: (),
}

const _: () = {
    assert!(core::mem::size_of::<Pwm100Hz>() == 0);
};

impl Pwm100Hz {
    #[inline]
    pub(crate) const fn new_unchecked() -> Self {
        Self { _private: () }
    }

    /// Construct a handle for `TIM1_CH2` 100 Hz PWM already initialized by the bootloader.
    ///
    /// # Safety
    ///
    /// Caller must guarantee `TIM1EN` is enabled and `TIM1_CH2` is configured
    /// for 100 Hz inverted PWM (`PSC = 31`, `ARR = 9999`).
    #[must_use]
    pub const unsafe fn inherited() -> Self {
        Self { _private: () }
    }

    /// Set headlight/taillight brightness as a percentage (`0..=100`, clamped).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves TIM1_CH2 init
    pub fn set_percent(&self, duty_pct: u16) {
        Tim1Ch2Pwm::set_compare(tim1::duty_to_ccr2(duty_pct));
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

/// `TIM1` channel 2 PWM output (`PB4` `AF3`) with Floatwheel inverted polarity:
/// `CCR2 = 9999` is off (`0%`), `CCR2 = 99` is `100%` (matching
/// `Set_Headlights_Brightness`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Tim1Ch2Pwm;

impl Tim1Ch2Pwm {
    /// Initialize `TIM1_CH2` for 100 Hz PWM at 32 MHz `PCLK` with output off.
    ///
    /// Requires `&Hsi32Clocks` to guarantee `PCLK = 32 MHz` before programming
    /// `TIM1_PSC = 31` (1 MHz timer tick).
    pub fn init_100hz(_clocks: &Hsi32Clocks) {
        // SAFETY: loader-only `TIM1` initialization after `TIM1EN` clock gate.
        unsafe {
            write(TIM1_BASE + tim1::PSC, tim1::PSC_DIV_32);
            write(TIM1_BASE + tim1::ARR, TIM1_PERIOD); // 100 Hz period
            write(TIM1_BASE + tim1::CCR2, TIM1_PERIOD); // lights off at boot
            write(TIM1_BASE + tim1::CCMR1, tim1::CCMR1_OC2M_PWM2);
            write(TIM1_BASE + tim1::CR2, tim1::CR2_OIS2_SET);
            write(TIM1_BASE + tim1::CCER, tim1::CCER_CH2_ACTIVE_LOW);
            write(TIM1_BASE + tim1::BDTR, tim1::BDTR_MOE);
            write(TIM1_BASE + tim1::EGR, tim1::EGR_UG);
            write(TIM1_BASE + tim1::CR1, tim1::CR1_CEN);
        }
    }

    /// Write raw `TIM1_CCR2` compare register.
    #[inline]
    pub fn set_compare(ccr2: u32) {
        // SAFETY: `TIM1_CCR2` is a valid compare register permitted in apps.
        unsafe {
            write(TIM1_BASE + tim1::CCR2, ccr2);
        }
    }
}

impl ErrorType for Tim1Ch2Pwm {
    type Error = Infallible;
}

impl SetDutyCycle for Tim1Ch2Pwm {
    #[inline]
    fn max_duty_cycle(&self) -> u16 {
        100
    }

    #[inline]
    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
        Self::set_compare(tim1::duty_to_ccr2(duty));
        Ok(())
    }
}
