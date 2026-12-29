//! State and alert domain types backed by [`refloat_protocol`].

pub use refloat_protocol::{
    BeepReason as FloatOutBoyBeepReason, Mode as FloatOutBoyMode, RunState as FloatOutBoyRunState,
    SetpointAdjustmentType as FloatOutBoySetpointAdjustment,
    StopCondition as FloatOutBoyStopCondition,
};

/// Return whether any pushback condition owns the setpoint.
#[must_use]
pub const fn is_pushback(adjustment: FloatOutBoySetpointAdjustment) -> bool {
    match adjustment {
        FloatOutBoySetpointAdjustment::PushbackSpeed
        | FloatOutBoySetpointAdjustment::PushbackDuty
        | FloatOutBoySetpointAdjustment::PushbackError
        | FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackTemperature => true,
        FloatOutBoySetpointAdjustment::None
        | FloatOutBoySetpointAdjustment::Centering
        | FloatOutBoySetpointAdjustment::ReverseStop => false,
    }
}

/// Float Out Boy charging state.
#[derive(
    Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, vescpkg_rs::SeqlockField,
)]
#[seqlock(default_init)]
pub enum FloatOutBoyChargingState {
    /// Not charging.
    #[default]
    NotCharging,
    /// Charging is active.
    Charging,
}

/// Float Out Boy wheel-slip state.
#[derive(
    Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, vescpkg_rs::SeqlockField,
)]
#[seqlock(default_init)]
pub enum FloatOutBoyWheelSlipState {
    /// No wheel slip detected.
    #[default]
    None,
    /// Wheel slip detected.
    Detected,
}

/// Float Out Boy darkride/upside-down state.
#[derive(
    Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, vescpkg_rs::SeqlockField,
)]
#[seqlock(default_init)]
pub enum FloatOutBoyDarkRideState {
    /// Board is upright.
    #[default]
    Upright,
    /// Darkride/upside-down state is active.
    Active,
}

impl FloatOutBoyDarkRideState {
    /// Return whether darkride/upside-down mode is active.
    #[inline]
    #[must_use]
    pub const fn is_active(self) -> bool {
        matches!(self, Self::Active)
    }

    /// Negate `value` when darkride is active, leaving upright values unchanged.
    #[inline]
    #[must_use]
    pub(crate) fn apply_sign<T>(self, value: T) -> T
    where
        T: core::ops::Neg<Output = T>,
    {
        if self.is_active() { value.neg() } else { value }
    }
}

/// Float Out Boy name for the standard VESC package recorder status bits.
pub use vescpkg_rs::DataRecorderFlags as FloatOutBoyDataRecorderFlags;
