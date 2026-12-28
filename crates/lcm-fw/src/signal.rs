//! Zero-sized electrical polarity wrappers for `embedded-hal` 1.0 pins.
//!
//! Wrapping raw pins in [`ActiveLow`] or [`ActiveHigh`] keeps electrical
//! polarity at the board pin definition so application and bootloader logic
//! speak strictly in logical active/inactive terms with zero runtime overhead.

#![forbid(unsafe_code)]

use core::convert::Infallible;
use embedded_hal::digital::{InputPin, OutputPin, PinState};

/// Logical digital input whose electrical polarity is encoded in its type.
pub trait ActiveInput {
    /// Return `true` when the signal is in its active electrical state.
    fn is_active(&mut self) -> bool;
}

/// Logical digital output whose electrical polarity is encoded in its type.
pub trait ActiveOutput {
    /// Drive the signal to its active (`true`) or inactive (`false`) state.
    fn set_active(&mut self, active: bool);

    /// Drive the signal to its active electrical state.
    #[inline(always)]
    fn activate(&mut self) {
        self.set_active(true);
    }

    /// Drive the signal to its inactive electrical state.
    #[inline(always)]
    fn deactivate(&mut self) {
        self.set_active(false);
    }
}

/// Active-low digital signal wrapper (logical `true` maps to electrical `Low`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ActiveLow<P>(P);

impl<P> ActiveLow<P> {
    /// Wrap `pin` as an active-low signal.
    #[must_use]
    pub const fn new(pin: P) -> Self {
        Self(pin)
    }

    /// Borrow the wrapped raw pin.
    #[must_use]
    pub const fn inner(&self) -> &P {
        &self.0
    }

    /// Mutably borrow the wrapped raw pin.
    #[must_use]
    pub const fn inner_mut(&mut self) -> &mut P {
        &mut self.0
    }
}

impl<P: InputPin<Error = Infallible>> ActiveInput for ActiveLow<P> {
    #[inline(always)]
    fn is_active(&mut self) -> bool {
        let Ok(low) = self.0.is_low();
        low
    }
}

impl<P: OutputPin<Error = Infallible>> ActiveOutput for ActiveLow<P> {
    #[inline(always)]
    fn set_active(&mut self, active: bool) {
        let Ok(()) = self.0.set_state(PinState::from(!active));
    }
}

/// Active-high digital signal wrapper (logical `true` maps to electrical `High`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ActiveHigh<P>(P);

impl<P> ActiveHigh<P> {
    /// Wrap `pin` as an active-high signal.
    #[must_use]
    pub const fn new(pin: P) -> Self {
        Self(pin)
    }

    /// Borrow the wrapped raw pin.
    #[must_use]
    pub const fn inner(&self) -> &P {
        &self.0
    }

    /// Mutably borrow the wrapped raw pin.
    #[must_use]
    pub const fn inner_mut(&mut self) -> &mut P {
        &mut self.0
    }
}

impl<P: InputPin<Error = Infallible>> ActiveInput for ActiveHigh<P> {
    #[inline(always)]
    fn is_active(&mut self) -> bool {
        let Ok(high) = self.0.is_high();
        high
    }
}

impl<P: OutputPin<Error = Infallible>> ActiveOutput for ActiveHigh<P> {
    #[inline(always)]
    fn set_active(&mut self, active: bool) {
        let Ok(()) = self.0.set_state(PinState::from(active));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::digital::ErrorType;

    #[derive(Default)]
    struct MockPin {
        high: bool,
    }

    impl ErrorType for MockPin {
        type Error = Infallible;
    }

    impl InputPin for MockPin {
        fn is_high(&mut self) -> Result<bool, Self::Error> {
            Ok(self.high)
        }

        fn is_low(&mut self) -> Result<bool, Self::Error> {
            Ok(!self.high)
        }
    }

    impl OutputPin for MockPin {
        fn set_low(&mut self) -> Result<(), Self::Error> {
            self.high = false;
            Ok(())
        }

        fn set_high(&mut self) -> Result<(), Self::Error> {
            self.high = true;
            Ok(())
        }
    }

    #[test]
    fn wrappers_preserve_zero_size() {
        assert_eq!(core::mem::size_of::<ActiveLow<()>>(), 0);
        assert_eq!(core::mem::size_of::<ActiveHigh<()>>(), 0);
    }

    #[test]
    fn active_low_inverts_electrical_state() {
        let mut pin = ActiveLow::new(MockPin { high: true });
        assert!(!pin.is_active());

        pin.activate();
        assert!(!pin.inner().high);
        assert!(pin.is_active());

        pin.deactivate();
        assert!(pin.inner().high);
        assert!(!pin.is_active());
    }

    #[test]
    fn active_high_matches_electrical_state() {
        let mut pin = ActiveHigh::new(MockPin { high: false });
        assert!(!pin.is_active());

        pin.activate();
        assert!(pin.inner().high);
        assert!(pin.is_active());

        pin.deactivate();
        assert!(!pin.inner().high);
        assert!(!pin.is_active());
    }
}
