//! HK32F030M `embedded-hal` 1.0 GPIO pin types, compile-time SWD-checked
//! port configuration helpers, and `GPIOx_LCKR` locking.

use super::mmio::{modify, read, write};
use crate::regs::{
    GPIO_AFRH, GPIO_AFRL, GPIO_BRR, GPIO_BSRR, GPIO_IDR, GPIO_LCKR, GPIO_LCKR_ALL_PINS,
    GPIO_LCKR_LOCK_KEY, GPIO_MODER, GPIO_OSPEEDR, GPIO_OTYPER, GPIO_PUPDR, GpioPort,
    is_swd_safe_1bit, is_swd_safe_2bit, is_swd_safe_afrh, is_swd_safe_afrl, is_valid_gpio_port,
};
use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};

/// Zero-sized digital input pin (`PORT` = `GPIOx_BASE`, `PIN` in `0..=15`).
#[derive(Clone, Copy, Debug)]
pub struct Input<const PORT: u32, const PIN: u8>;

impl<const PORT: u32, const PIN: u8> Input<PORT, PIN> {
    const fn assert_valid() {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(PIN < 16, "GPIO pin index must be in 0..=15");
    }

    /// Construct a handle to this input pin (compile-time validated port & pin).
    #[must_use]
    pub const fn new() -> Self {
        const {
            Self::assert_valid();
        }
        Self
    }
}

impl<const PORT: u32, const PIN: u8> Default for Input<PORT, PIN> {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

impl<const PORT: u32, const PIN: u8> ErrorType for Input<PORT, PIN> {
    type Error = Infallible;
}

impl<const PORT: u32, const PIN: u8> InputPin for Input<PORT, PIN> {
    #[inline]
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        const {
            Self::assert_valid();
        }
        // SAFETY: `PORT + GPIO_IDR` is a compile-time validated read-only GPIO register.
        Ok(unsafe { read(PORT + GPIO_IDR) } & (1 << PIN) != 0)
    }

    #[inline]
    fn is_low(&mut self) -> Result<bool, Self::Error> {
        const {
            Self::assert_valid();
        }
        // SAFETY: `PORT + GPIO_IDR` is a compile-time validated read-only GPIO register.
        Ok(unsafe { read(PORT + GPIO_IDR) } & (1 << PIN) == 0)
    }
}

/// Zero-sized digital output pin (`PORT` = `GPIOx_BASE`, `PIN` in `0..=15`),
/// compile-time guarded against protected SWD pins (`PB5`, `PD5`, `PA13`/`PA14`).
#[derive(Clone, Copy, Debug)]
pub struct Output<const PORT: u32, const PIN: u8>;

impl<const PORT: u32, const PIN: u8> Output<PORT, PIN> {
    const fn assert_valid_non_swd() {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(PIN < 16, "GPIO pin index must be in 0..=15");
        assert!(
            is_swd_safe_1bit(PORT, 1 << PIN, 0),
            "refusing to drive protected SWD pin as GPIO output"
        );
    }

    /// Construct a handle to this output pin (compile-time checked against SWD pins).
    #[must_use]
    pub const fn new() -> Self {
        const {
            Self::assert_valid_non_swd();
        }
        Self
    }
}

impl<const PORT: u32, const PIN: u8> Default for Output<PORT, PIN> {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

impl<const PORT: u32, const PIN: u8> ErrorType for Output<PORT, PIN> {
    type Error = Infallible;
}

impl<const PORT: u32, const PIN: u8> OutputPin for Output<PORT, PIN> {
    #[inline]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        const {
            Self::assert_valid_non_swd();
        }
        // SAFETY: `PORT + GPIO_BRR` atomically resets only non-SWD `PIN`.
        unsafe { write(PORT + GPIO_BRR, 1 << PIN) };
        Ok(())
    }

    #[inline]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        const {
            Self::assert_valid_non_swd();
        }
        // SAFETY: `PORT + GPIO_BSRR` atomically sets only non-SWD `PIN`.
        unsafe { write(PORT + GPIO_BSRR, 1 << PIN) };
        Ok(())
    }
}

/// Atomically drive the non-SWD pins in `MASK` (bits `0..=15`) high via `GPIOx_BSRR`.
#[inline]
pub fn set_pins<const PORT: u32, const MASK: u32>() {
    const {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(MASK <= 0xffff, "BSRR set mask must only touch pins 0..=15");
        assert!(
            is_swd_safe_1bit(PORT, MASK, 0),
            "refusing to set protected SWD pin via GPIOx_BSRR"
        );
    }
    // SAFETY: `PORT` and SWD safety are validated at compile time.
    unsafe { write(PORT + GPIO_BSRR, MASK) };
}

/// Atomically drive the non-SWD pins in `MASK` (bits `0..=15`) low via `GPIOx_BRR`.
#[inline]
pub fn reset_pins<const PORT: u32, const MASK: u32>() {
    const {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(MASK <= 0xffff, "BRR reset mask must only touch pins 0..=15");
        assert!(
            is_swd_safe_1bit(PORT, MASK, 0),
            "refusing to reset protected SWD pin via GPIOx_BRR"
        );
    }
    // SAFETY: `PORT` and SWD safety are validated at compile time.
    unsafe { write(PORT + GPIO_BRR, MASK) };
}

/// Zero-sized capability token proving `GPIOA..D` pin configurations are still
/// unlocked and may be modified during cold boot.
///
/// Consumed by [`UnlockedGpio::lock_all_ports`], which freezes hardware
/// configuration registers via `GPIOx_LCKR` and returns [`LockedGpio`].
#[derive(Debug)]
pub struct UnlockedGpio {
    _private: (),
}

/// Zero-sized proof that `GPIOA..D` pin modes, pulls, speeds, and alternate
/// functions have been frozen via `GPIOx_LCKR` until reset.
///
/// Required by [`crate::hal::system::bootload`] so a bootloader cannot jump
/// into an application slot without locking GPIO configuration first.
#[derive(Debug)]
pub struct LockedGpio {
    _private: (),
}

const _: () = {
    assert!(core::mem::size_of::<UnlockedGpio>() == 0);
    assert!(core::mem::size_of::<LockedGpio>() == 0);
};

impl UnlockedGpio {
    /// Mint the cold-boot unlocked GPIO configuration capability token.
    ///
    /// # Safety
    ///
    /// Must only be called once at cold boot before `GPIOx_LCKR` has been
    /// locked, when no other code holds an `UnlockedGpio` token.
    #[must_use]
    pub const unsafe fn take() -> Self {
        Self { _private: () }
    }

    /// Update `GPIOx_MODER` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
    pub fn configure_moder<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
            assert!(
                SET & !CLEAR == 0,
                "set bits must be contained within field clear mask"
            );
            assert!(
                is_swd_safe_2bit(PORT, CLEAR, SET),
                "refusing to modify protected SWD pin in GPIOx_MODER"
            );
        }
        // SAFETY: `PORT` and SWD preservation are verified at compile time.
        unsafe { modify(PORT + GPIO_MODER, CLEAR, SET) };
    }

    /// Update `GPIOx_OTYPER` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
    pub fn configure_otyper<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
            assert!(
                SET & !CLEAR == 0,
                "set bits must be contained within field clear mask"
            );
            assert!(
                is_swd_safe_1bit(PORT, CLEAR, SET),
                "refusing to modify protected SWD pin in GPIOx_OTYPER"
            );
        }
        // SAFETY: `PORT` and SWD preservation are verified at compile time.
        unsafe { modify(PORT + GPIO_OTYPER, CLEAR, SET) };
    }

    /// Update `GPIOx_OSPEEDR` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
    pub fn configure_ospeedr<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
            assert!(
                SET & !CLEAR == 0,
                "set bits must be contained within field clear mask"
            );
            assert!(
                is_swd_safe_2bit(PORT, CLEAR, SET),
                "refusing to modify protected SWD pin in GPIOx_OSPEEDR"
            );
        }
        // SAFETY: `PORT` and SWD preservation are verified at compile time.
        unsafe { modify(PORT + GPIO_OSPEEDR, CLEAR, SET) };
    }

    /// Update `GPIOx_PUPDR` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
    pub fn configure_pupdr<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
            assert!(
                SET & !CLEAR == 0,
                "set bits must be contained within field clear mask"
            );
            assert!(
                is_swd_safe_2bit(PORT, CLEAR, SET),
                "refusing to modify protected SWD pin in GPIOx_PUPDR"
            );
        }
        // SAFETY: `PORT` and SWD preservation are verified at compile time.
        unsafe { modify(PORT + GPIO_PUPDR, CLEAR, SET) };
    }

    /// Update `GPIOx_AFRL` for non-SWD pins (compile-time checked against `PB5`, `PD5`).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
    pub fn configure_afrl<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
            assert!(
                SET & !CLEAR == 0,
                "set bits must be contained within field clear mask"
            );
            assert!(
                is_swd_safe_afrl(PORT, CLEAR, SET),
                "refusing to modify protected SWD pin in GPIOx_AFRL"
            );
        }
        // SAFETY: `PORT` and SWD preservation are verified at compile time.
        unsafe { modify(PORT + GPIO_AFRL, CLEAR, SET) };
    }

    /// Update `GPIOx_AFRH` for non-SWD pins (compile-time checked against `PA13`/`PA14`).
    #[inline]
    #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
    pub fn configure_afrh<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
            assert!(
                SET & !CLEAR == 0,
                "set bits must be contained within field clear mask"
            );
            assert!(
                is_swd_safe_afrh(PORT, CLEAR, SET),
                "refusing to modify protected SWD pin in GPIOx_AFRH"
            );
        }
        // SAFETY: `PORT` and SWD preservation are verified at compile time.
        unsafe { modify(PORT + GPIO_AFRH, CLEAR, SET) };
    }

    /// Lock `GPIOA`, `GPIOB`, `GPIOC`, and `GPIOD` pin configurations until
    /// reset, consuming the unlocked capability and returning [`LockedGpio`].
    #[must_use]
    pub fn lock_all_ports(self) -> LockedGpio {
        lock_port(GpioPort::A);
        lock_port(GpioPort::B);
        lock_port(GpioPort::C);
        lock_port(GpioPort::D);
        LockedGpio { _private: () }
    }
}

/// Lock all 16 pins on `port` via the hardware `GPIOx_LCKR` sequence until reset.
#[inline(never)]
fn lock_port(port: GpioPort) {
    let lckr = port.base() + GPIO_LCKR;
    // SAFETY: standard RM/DFP lock sequence (LCKK=1, LCKK=0, LCKK=1, readback).
    unsafe {
        write(lckr, GPIO_LCKR_LOCK_KEY | GPIO_LCKR_ALL_PINS);
        write(lckr, GPIO_LCKR_ALL_PINS);
        write(lckr, GPIO_LCKR_LOCK_KEY | GPIO_LCKR_ALL_PINS);
        let _ = read(lckr);
    }
}
