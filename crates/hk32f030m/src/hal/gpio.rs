//! HK32F030M `embedded-hal` 1.0 GPIO pin types, compile-time SWD-checked
//! port configuration helpers, and `GPIOx_LCKR` locking.

use super::mmio::{modify, read, write};
use crate::regs::{
    AhbClocks, GPIO_AFRH, GPIO_AFRL, GPIO_BRR, GPIO_BSRR, GPIO_IDR, GPIO_LCKR, GPIO_LCKR_ALL_PINS,
    GPIO_LCKR_LOCK_KEY, GPIO_MODER, GPIO_OSPEEDR, GPIO_OTYPER, GPIO_PUPDR, GpioPort, Pin, RCC_BASE,
    is_swd_safe_1bit, is_swd_safe_2bit, is_swd_safe_afrh, is_swd_safe_afrl, is_valid_gpio_port,
    rcc,
};
use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};

/// Zero-sized digital input pin (`PORT` = `GPIOx_BASE`, register bit `PIN` in `0..=15`).
///
/// Validation checks the 16-bit register slot (`0..=15`) matching the host
/// auditor's full-port model; it does **not** verify that `PIN` is physically
/// bonded on the HK32F030MF4P6 TSSOP-20 package (for instance, `PC12` does not
/// exist on TSSOP-20). Callers remain responsible for checking package pinout.
#[derive(Clone, Copy, Debug)]
pub struct Input<const PORT: u32, const PIN: u8> {
    _private: (),
}

impl<const PORT: u32, const PIN: u8> Input<PORT, PIN> {
    const fn assert_valid() {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(PIN < 16, "GPIO pin index must be in 0..=15");
    }

    /// Construct a handle to this input pin (compile-time validated port & register bit `0..=15`;
    /// does not check physical package bonding on TSSOP-20).
    #[must_use]
    pub const fn new() -> Self {
        const {
            Self::assert_valid();
        }
        Self { _private: () }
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
        self.is_high().map(|high| !high)
    }
}

/// Zero-sized digital output pin (`PORT` = `GPIOx_BASE`, register bit `PIN` in `0..=15`),
/// compile-time guarded against protected SWD pins (`PB5`, `PD5`, `PA13`/`PA14`).
///
/// Like [`Input`], validation covers the 16-bit register slot and does
/// **not** check physical TSSOP-20 package bonding; verify the board schematic
/// before instantiating higher pin indices.
#[derive(Clone, Copy, Debug)]
pub struct Output<const PORT: u32, const PIN: u8> {
    _private: (),
}

impl<const PORT: u32, const PIN: u8> Output<PORT, PIN> {
    const BIT: u32 = Pin::<PORT, PIN>::new().bit();

    /// Construct a handle to this output pin (compile-time checked against SWD pins
    /// within register indices `0..=15`; does not check physical package bonding).
    #[must_use]
    pub const fn new() -> Self {
        let _ = Self::BIT;
        Self { _private: () }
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
        // SAFETY: `PORT + GPIO_BRR` atomically resets only non-SWD `PIN`.
        unsafe { write(PORT + GPIO_BRR, Self::BIT) };
        Ok(())
    }

    #[inline]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        // SAFETY: `PORT + GPIO_BSRR` atomically sets only non-SWD `PIN`.
        unsafe { write(PORT + GPIO_BSRR, Self::BIT) };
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
/// Consumed by [`UnlockedGpio::lock_all_ports`], which locks and confirms
/// `GPIOA` and `GPIOB` on the second `GPIOx_LCKR` confirmation read, attempts
/// `GPIOC` and `GPIOD` when clocked, and returns [`LockedGpio`] (or
/// [`GpioLockError`]).
#[derive(Debug)]
pub struct UnlockedGpio {
    _private: (),
}

/// Error returned when [`UnlockedGpio::lock_all_ports`] cannot confirm a
/// hardware lock on `GPIOA` or `GPIOB`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpioLockError {
    /// The port's `RCC_AHBENR` clock gate was disabled when locking ran.
    ClockDisabled(GpioPort),
    /// The second `GPIOx_LCKR` confirmation read did not report
    /// `LCKK | GPIO_LCKR_ALL_PINS`.
    LockFailed(GpioPort),
}

/// Proof that `GPIOA` and `GPIOB` pin configurations have been locked and
/// confirmed on the second `GPIOx_LCKR` confirmation read until reset.
///
/// The HK32F030M vendor driver restricts `GPIO_PinLockConfig` to `GPIOA` and
/// `GPIOB` (`IS_GPIO_LIST_PERIPH`). [`UnlockedGpio::lock_all_ports`] still
/// attempts locking on `GPIOC` and `GPIOD` when their clocks are enabled and
/// records the verified readback status in [`Self::gpioc_locked`] and
/// [`Self::gpiod_locked`] rather than claiming those ports are frozen without
/// hardware confirmation. Static auditing remains mandatory for `GPIOC` and
/// `GPIOD` (including `PD5` SWDIO).
///
/// Required by [`crate::hal::system::bootload`] so a bootloader cannot jump
/// into an application slot without verifying `GPIOA`/`GPIOB` locking first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LockedGpio {
    cd_confirmed: u8,
}

const GPIOC_LOCKED_BIT: u8 = 1 << 0;
const GPIOD_LOCKED_BIT: u8 = 1 << 1;

const _: () = {
    assert!(core::mem::size_of::<UnlockedGpio>() == 0);
    assert!(core::mem::size_of::<LockedGpio>() == 1);
};

impl LockedGpio {
    /// Return `true` if `GPIOC` was clocked and the second `GPIOx_LCKR`
    /// confirmation read reported `LCKK | GPIO_LCKR_ALL_PINS`.
    #[inline]
    #[must_use]
    pub const fn gpioc_locked(self) -> bool {
        self.cd_confirmed & GPIOC_LOCKED_BIT != 0
    }

    /// Return `true` if `GPIOD` was clocked and the second `GPIOx_LCKR`
    /// confirmation read reported `LCKK | GPIO_LCKR_ALL_PINS`.
    #[inline]
    #[must_use]
    pub const fn gpiod_locked(self) -> bool {
        self.cd_confirmed & GPIOD_LOCKED_BIT != 0
    }
}

macro_rules! configure_reg {
    (
        $(#[$meta:meta])*
        $name:ident, $offset:expr, $guard:ident, $reg_name:literal $(, max_clear = $max_clear:expr)?
    ) => {
        $(#[$meta])*
        #[inline]
        #[allow(clippy::unused_self)] // typestate token enforces unlocked GPIO
        pub fn $name<const PORT: u32, const CLEAR: u32, const SET: u32>(&mut self) {
            const {
                assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
                $(
                    assert!(
                        CLEAR <= $max_clear,
                        concat!($reg_name, " clear mask must only touch pins 0..=15")
                    );
                )?
                assert!(
                    SET & !CLEAR == 0,
                    "set bits must be contained within field clear mask"
                );
                assert!(
                    $guard(PORT, CLEAR, SET),
                    concat!("refusing to modify protected SWD pin in ", $reg_name)
                );
            }
            // SAFETY: `PORT` and SWD preservation are verified at compile time.
            unsafe { modify(PORT + $offset, CLEAR, SET) };
        }
    };
}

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

    configure_reg!(
        /// Update `GPIOx_MODER` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
        configure_moder,
        GPIO_MODER,
        is_swd_safe_2bit,
        "GPIOx_MODER"
    );
    configure_reg!(
        /// Update `GPIOx_OTYPER` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
        configure_otyper,
        GPIO_OTYPER,
        is_swd_safe_1bit,
        "GPIOx_OTYPER",
        max_clear = 0xffff
    );
    configure_reg!(
        /// Update `GPIOx_OSPEEDR` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
        configure_ospeedr,
        GPIO_OSPEEDR,
        is_swd_safe_2bit,
        "GPIOx_OSPEEDR"
    );
    configure_reg!(
        /// Update `GPIOx_PUPDR` for non-SWD pins (compile-time checked against `PB5`, `PD5`, `PA13`/`PA14`).
        configure_pupdr,
        GPIO_PUPDR,
        is_swd_safe_2bit,
        "GPIOx_PUPDR"
    );
    configure_reg!(
        /// Update `GPIOx_AFRL` for non-SWD pins (compile-time checked against `PB5`, `PD5`).
        configure_afrl,
        GPIO_AFRL,
        is_swd_safe_afrl,
        "GPIOx_AFRL"
    );
    configure_reg!(
        /// Update `GPIOx_AFRH` for non-SWD pins (compile-time checked against `PA13`/`PA14`).
        configure_afrh,
        GPIO_AFRH,
        is_swd_safe_afrh,
        "GPIOx_AFRH"
    );

    /// Lock `GPIOA` and `GPIOB` (required, returning [`GpioLockError`] if
    /// unclocked or if the second `GPIOx_LCKR` confirmation read fails)
    /// and attempt locking `GPIOC` and `GPIOD` when their clocks are enabled.
    ///
    /// Consumes `self` even on failure so callers cannot continue reconfiguring
    /// ports after a partially executed lock sequence.
    ///
    /// # Errors
    ///
    /// Returns [`GpioLockError::ClockDisabled`] if `GPIOA` or `GPIOB` is not
    /// enabled in `RCC_AHBENR`, or [`GpioLockError::LockFailed`] if either
    /// port fails the second `GPIOx_LCKR` confirmation read for
    /// `LCKK | GPIO_LCKR_ALL_PINS`.
    pub fn lock_all_ports(self) -> Result<LockedGpio, GpioLockError> {
        // SAFETY: `RCC_AHBENR` is a read-only clock-gate query here.
        let ahbenr = unsafe { read(RCC_BASE + rcc::AHBENR) };
        if ahbenr & AhbClocks::GPIOA.bits() == 0 {
            return Err(GpioLockError::ClockDisabled(GpioPort::A));
        }
        if ahbenr & AhbClocks::GPIOB.bits() == 0 {
            return Err(GpioLockError::ClockDisabled(GpioPort::B));
        }
        if !try_lock_port(GpioPort::A) {
            return Err(GpioLockError::LockFailed(GpioPort::A));
        }
        if !try_lock_port(GpioPort::B) {
            return Err(GpioLockError::LockFailed(GpioPort::B));
        }
        let mut cd_confirmed = 0_u8;
        if ahbenr & AhbClocks::GPIOC.bits() != 0 && try_lock_port(GpioPort::C) {
            cd_confirmed |= GPIOC_LOCKED_BIT;
        }
        if ahbenr & AhbClocks::GPIOD.bits() != 0 && try_lock_port(GpioPort::D) {
            cd_confirmed |= GPIOD_LOCKED_BIT;
        }
        Ok(LockedGpio { cd_confirmed })
    }
}

/// Execute the vendor 3-write + 2-read `GPIOx_LCKR` lock sequence for all 8
/// implemented HK32F030M pins (`0..=7`) on `port` and confirm
/// `LCKK | GPIO_LCKR_ALL_PINS` (`0x0001_00ff`) on the second read.
///
/// The first read after the 3-write key sequence may return `LCKK == 0` on
/// STM32F0/HK32 silicon while latching the lock, so only the second read is
/// checked for confirmation. Reserved bits `15:8` are excluded because HK32F030M
/// User Manual §8.3.8 defines only bits `7:0` as lockable.
#[inline(never)]
fn try_lock_port(port: GpioPort) -> bool {
    let lckr = port.base() + GPIO_LCKR;
    let locked_val = GPIO_LCKR_LOCK_KEY | GPIO_LCKR_ALL_PINS;
    // SAFETY: HK32F030M vendor `GPIO_PinLockConfig` sequence (LCKK=1, LCKK=0, LCKK=1, 2 reads).
    let r2 = unsafe {
        write(lckr, locked_val);
        write(lckr, GPIO_LCKR_ALL_PINS);
        write(lckr, locked_val);
        let _ = read(lckr);
        read(lckr)
    };
    (r2 & locked_val) == locked_val
}
