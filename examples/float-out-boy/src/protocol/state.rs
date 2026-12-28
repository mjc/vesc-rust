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
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FloatOutBoyChargingState {
    /// Not charging.
    #[default]
    NotCharging,
    /// Charging is active.
    Charging,
}

/// Float Out Boy wheel-slip state.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FloatOutBoyWheelSlipState {
    /// No wheel slip detected.
    #[default]
    None,
    /// Wheel slip detected.
    Detected,
}

/// Float Out Boy darkride/upside-down state.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FloatOutBoyDarkRideState {
    /// Board is upright.
    #[default]
    Upright,
    /// Darkride/upside-down state is active.
    Active,
}

/// Float-backed domain quantity whose sign can be flipped without integer overflow.
pub(crate) trait DarkRideSigned: Copy {
    fn negate(self) -> Self;
}

impl DarkRideSigned for vescpkg_rs::Angle {
    #[inline]
    fn negate(self) -> Self {
        -self
    }
}

impl DarkRideSigned for vescpkg_rs::AngularVelocity {
    #[inline]
    fn negate(self) -> Self {
        -self
    }
}

impl DarkRideSigned for vescpkg_rs::MotorCurrent {
    #[inline]
    fn negate(self) -> Self {
        -self
    }
}

impl FloatOutBoyDarkRideState {
    /// Return whether darkride/upside-down mode is active.
    #[inline]
    #[must_use]
    pub const fn is_active(self) -> bool {
        match self {
            Self::Upright => false,
            Self::Active => true,
        }
    }

    /// Negate `value` when darkride is active, leaving upright values unchanged.
    #[inline]
    #[must_use]
    pub(crate) fn apply_sign<T: DarkRideSigned>(self, value: T) -> T {
        match self {
            Self::Upright => value,
            Self::Active => value.negate(),
        }
    }
}

/// Float Out Boy name for the standard VESC package recorder status bits.
pub use vescpkg_rs::DataRecorderFlags as FloatOutBoyDataRecorderFlags;
