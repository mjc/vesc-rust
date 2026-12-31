//! Ride-state compatibility mapping owned by Float Out Boy.
//!
//! Source map: compact all-data uses `state_compat`/`sat_compat` at
//! `third_party/float-out-boy/src/main.c:1279-1285` and
//! `third_party/float-out-boy/src/main.c:1333-1341`; realtime data packs the typed
//! state directly at `third_party/float-out-boy/src/main.c:1934-1939`.

use core::sync::atomic::AtomicU32;

use super::{
    FloatOutBoyChargingState, FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use refloat_protocol::{BeepReason, FootpadState, StateFlags, StateStatusBits};

const RUN_STATE_SHIFT: u32 = 0;
const RUN_STATE_MASK: u8 = 0x7;
const MODE_SHIFT: u32 = 3;
const MODE_MASK: u8 = 0x3;
const CHARGING_SHIFT: u32 = 5;
const CHARGING_MASK: u8 = 0x1;
const SETPOINT_ADJUSTMENT_SHIFT: u32 = 6;
const SETPOINT_ADJUSTMENT_MASK: u8 = 0xf;
const STOP_CONDITION_SHIFT: u32 = 10;
const STOP_CONDITION_MASK: u8 = 0xf;
const WHEELSLIP_SHIFT: u32 = 14;
const WHEELSLIP_MASK: u8 = 0x1;
const DARKRIDE_SHIFT: u32 = 15;
const DARKRIDE_MASK: u8 = 0x3;

const _: () = {
    assert!(FloatOutBoyRunState::Disabled.id() <= RUN_STATE_MASK);
    assert!(FloatOutBoyRunState::Startup.id() <= RUN_STATE_MASK);
    assert!(FloatOutBoyRunState::Ready.id() <= RUN_STATE_MASK);
    assert!(FloatOutBoyRunState::Running.id() <= RUN_STATE_MASK);

    assert!(FloatOutBoyMode::Normal.id() <= MODE_MASK);
    assert!(FloatOutBoyMode::Handtest.id() <= MODE_MASK);
    assert!(FloatOutBoyMode::Flywheel.id() <= MODE_MASK);

    assert!(FloatOutBoySetpointAdjustment::None.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::Centering.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::ReverseStop.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::PushbackSpeed.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::PushbackDuty.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::PushbackError.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::PushbackHighVoltage.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::PushbackLowVoltage.id() <= SETPOINT_ADJUSTMENT_MASK);
    assert!(FloatOutBoySetpointAdjustment::PushbackTemperature.id() <= SETPOINT_ADJUSTMENT_MASK);

    assert!(FloatOutBoyStopCondition::None.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::Pitch.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::Roll.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::SwitchHalf.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::SwitchFull.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::ReverseStop.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::Quickstop.id() <= STOP_CONDITION_MASK);
    assert!(FloatOutBoyStopCondition::ImuTimeout.id() <= STOP_CONDITION_MASK);

    assert!(RUN_STATE_SHIFT + RUN_STATE_MASK.count_ones() <= MODE_SHIFT);
    assert!(MODE_SHIFT + MODE_MASK.count_ones() <= CHARGING_SHIFT);
    assert!(CHARGING_SHIFT + CHARGING_MASK.count_ones() <= SETPOINT_ADJUSTMENT_SHIFT);
    assert!(
        SETPOINT_ADJUSTMENT_SHIFT + SETPOINT_ADJUSTMENT_MASK.count_ones() <= STOP_CONDITION_SHIFT
    );
    assert!(STOP_CONDITION_SHIFT + STOP_CONDITION_MASK.count_ones() <= WHEELSLIP_SHIFT);
    assert!(WHEELSLIP_SHIFT + WHEELSLIP_MASK.count_ones() <= DARKRIDE_SHIFT);
    assert!(DARKRIDE_SHIFT + DARKRIDE_MASK.count_ones() <= u32::BITS);
};

/// Float Out Boy ride state as typed package-domain values.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRideState(u32);

impl core::fmt::Debug for FloatOutBoyRideState {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_struct("FloatOutBoyRideState")
            .field("run_state", &self.run_state())
            .field("mode", &self.mode())
            .field("charging", &self.charging())
            .field("setpoint_adjustment", &self.setpoint_adjustment())
            .field("stop_condition", &self.stop_condition())
            .field("wheelslip", &self.wheelslip())
            .field("darkride", &self.darkride())
            .finish()
    }
}

#[inline]
const fn field_u8(raw: u32, shift: u32, mask: u8) -> u8 {
    let [low, ..] = (raw >> shift).to_le_bytes();
    low & mask
}

impl vescpkg_rs::SeqlockField for FloatOutBoyRideState {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        AtomicU32::new(initial.0)
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        storage.store(value.0, core::sync::atomic::Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self(storage.load(core::sync::atomic::Ordering::Relaxed))
    }
}

impl vescpkg_rs::PackU32 for FloatOutBoyRideState {
    #[inline]
    fn pack_u32(self) -> u32 {
        self.0
    }

    #[inline]
    fn unpack_u32(bits: u32) -> Self {
        Self::from_packed_sanitized(bits)
    }
}

const fn decode_run_state(raw: u8) -> FloatOutBoyRunState {
    match raw {
        1 => FloatOutBoyRunState::Startup,
        2 => FloatOutBoyRunState::Ready,
        3 => FloatOutBoyRunState::Running,
        _ => FloatOutBoyRunState::Disabled,
    }
}

const fn decode_mode(raw: u8) -> FloatOutBoyMode {
    match raw {
        1 => FloatOutBoyMode::Handtest,
        2 => FloatOutBoyMode::Flywheel,
        _ => FloatOutBoyMode::Normal,
    }
}

const fn decode_setpoint_adjustment(raw: u8) -> FloatOutBoySetpointAdjustment {
    match raw {
        1 => FloatOutBoySetpointAdjustment::Centering,
        2 => FloatOutBoySetpointAdjustment::ReverseStop,
        5 => FloatOutBoySetpointAdjustment::PushbackSpeed,
        6 => FloatOutBoySetpointAdjustment::PushbackDuty,
        7 => FloatOutBoySetpointAdjustment::PushbackError,
        10 => FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        11 => FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        12 => FloatOutBoySetpointAdjustment::PushbackTemperature,
        _ => FloatOutBoySetpointAdjustment::None,
    }
}

const fn decode_stop_condition(raw: u8) -> FloatOutBoyStopCondition {
    match raw {
        1 => FloatOutBoyStopCondition::Pitch,
        2 => FloatOutBoyStopCondition::Roll,
        3 => FloatOutBoyStopCondition::SwitchHalf,
        4 => FloatOutBoyStopCondition::SwitchFull,
        5 => FloatOutBoyStopCondition::ReverseStop,
        6 => FloatOutBoyStopCondition::Quickstop,
        7 => FloatOutBoyStopCondition::ImuTimeout,
        _ => FloatOutBoyStopCondition::None,
    }
}

impl Default for FloatOutBoyRideState {
    fn default() -> Self {
        Self::new(
            FloatOutBoyRunState::Startup,
            FloatOutBoyMode::default(),
            FloatOutBoySetpointAdjustment::default(),
            FloatOutBoyStopCondition::default(),
        )
    }
}

impl FloatOutBoyRideState {
    const fn widen_id(value: u8) -> u32 {
        u32::from_le_bytes([value, 0, 0, 0])
    }

    const fn replace_field(bits: u32, shift: u32, mask: u8, value: u8) -> u32 {
        (bits & !(Self::widen_id(mask) << shift)) | (Self::widen_id(value & mask) << shift)
    }

    const fn run_state_id(value: FloatOutBoyRunState) -> u8 {
        match value {
            FloatOutBoyRunState::Disabled => 0,
            FloatOutBoyRunState::Startup => 1,
            FloatOutBoyRunState::Ready => 2,
            FloatOutBoyRunState::Running => 3,
        }
    }

    pub(crate) const fn mode_code_for(value: FloatOutBoyMode) -> u8 {
        match value {
            FloatOutBoyMode::Normal => 0,
            FloatOutBoyMode::Handtest => 1,
            FloatOutBoyMode::Flywheel => 2,
        }
    }

    pub(crate) const fn mode_for_code(raw: u8) -> FloatOutBoyMode {
        decode_mode(raw)
    }

    const fn adjustment_id(value: FloatOutBoySetpointAdjustment) -> u8 {
        match value {
            FloatOutBoySetpointAdjustment::None => 0,
            FloatOutBoySetpointAdjustment::Centering => 1,
            FloatOutBoySetpointAdjustment::ReverseStop => 2,
            FloatOutBoySetpointAdjustment::PushbackSpeed => 5,
            FloatOutBoySetpointAdjustment::PushbackDuty => 6,
            FloatOutBoySetpointAdjustment::PushbackError => 7,
            FloatOutBoySetpointAdjustment::PushbackHighVoltage => 10,
            FloatOutBoySetpointAdjustment::PushbackLowVoltage => 11,
            FloatOutBoySetpointAdjustment::PushbackTemperature => 12,
        }
    }

    const fn stop_condition_id(value: FloatOutBoyStopCondition) -> u8 {
        match value {
            FloatOutBoyStopCondition::None => 0,
            FloatOutBoyStopCondition::Pitch => 1,
            FloatOutBoyStopCondition::Roll => 2,
            FloatOutBoyStopCondition::SwitchHalf => 3,
            FloatOutBoyStopCondition::SwitchFull => 4,
            FloatOutBoyStopCondition::ReverseStop => 5,
            FloatOutBoyStopCondition::Quickstop => 6,
            FloatOutBoyStopCondition::ImuTimeout => 7,
        }
    }

    /// Build a Float Out Boy ride state from required enum-shaped state.
    #[must_use]
    pub const fn new(
        run_state: FloatOutBoyRunState,
        mode: FloatOutBoyMode,
        setpoint_adjustment: FloatOutBoySetpointAdjustment,
        stop_condition: FloatOutBoyStopCondition,
    ) -> Self {
        Self(
            (Self::widen_id(Self::run_state_id(run_state)) << RUN_STATE_SHIFT)
                | (Self::widen_id(Self::mode_code_for(mode)) << MODE_SHIFT)
                | (Self::widen_id(Self::adjustment_id(setpoint_adjustment))
                    << SETPOINT_ADJUSTMENT_SHIFT)
                | (Self::widen_id(Self::stop_condition_id(stop_condition)) << STOP_CONDITION_SHIFT),
        )
    }

    /// Return this state with the requested top-level run state.
    #[must_use]
    pub const fn with_run_state(self, value: FloatOutBoyRunState) -> Self {
        Self(Self::replace_field(
            self.0,
            RUN_STATE_SHIFT,
            RUN_STATE_MASK,
            Self::run_state_id(value),
        ))
    }

    /// Return this state with the requested wheel-slip state.
    #[must_use]
    pub const fn with_wheelslip(self, value: FloatOutBoyWheelSlipState) -> Self {
        let id = match value {
            FloatOutBoyWheelSlipState::None => 0,
            FloatOutBoyWheelSlipState::Detected => 1,
        };
        Self(Self::replace_field(
            self.0,
            WHEELSLIP_SHIFT,
            WHEELSLIP_MASK,
            id,
        ))
    }

    /// Return this state with the requested darkride/upside-down state.
    #[must_use]
    pub const fn with_darkride(self, value: FloatOutBoyDarkRideState) -> Self {
        let id = match value {
            FloatOutBoyDarkRideState::Upright => 0,
            FloatOutBoyDarkRideState::Active => 1,
        };
        Self(Self::replace_field(
            self.0,
            DARKRIDE_SHIFT,
            DARKRIDE_MASK,
            id,
        ))
    }

    /// Return this state with the requested setpoint adjustment.
    #[must_use]
    pub const fn with_setpoint_adjustment(self, value: FloatOutBoySetpointAdjustment) -> Self {
        Self(Self::replace_field(
            self.0,
            SETPOINT_ADJUSTMENT_SHIFT,
            SETPOINT_ADJUSTMENT_MASK,
            Self::adjustment_id(value),
        ))
    }

    /// Return this state with the requested stop condition.
    #[must_use]
    pub const fn with_stop_condition(self, value: FloatOutBoyStopCondition) -> Self {
        Self(Self::replace_field(
            self.0,
            STOP_CONDITION_SHIFT,
            STOP_CONDITION_MASK,
            Self::stop_condition_id(value),
        ))
    }

    /// Return the top-level run state.
    #[must_use]
    pub const fn run_state(self) -> FloatOutBoyRunState {
        decode_run_state(field_u8(self.0, RUN_STATE_SHIFT, RUN_STATE_MASK))
    }

    /// Return the setpoint adjustment/pushback state.
    #[must_use]
    pub const fn setpoint_adjustment(self) -> FloatOutBoySetpointAdjustment {
        decode_setpoint_adjustment(field_u8(
            self.0,
            SETPOINT_ADJUSTMENT_SHIFT,
            SETPOINT_ADJUSTMENT_MASK,
        ))
    }

    /// Return the stop condition.
    #[must_use]
    pub const fn stop_condition(self) -> FloatOutBoyStopCondition {
        decode_stop_condition(field_u8(self.0, STOP_CONDITION_SHIFT, STOP_CONDITION_MASK))
    }

    /// Return the wheel-slip state.
    #[must_use]
    pub const fn wheelslip(self) -> FloatOutBoyWheelSlipState {
        if field_u8(self.0, WHEELSLIP_SHIFT, WHEELSLIP_MASK) == 1 {
            FloatOutBoyWheelSlipState::Detected
        } else {
            FloatOutBoyWheelSlipState::None
        }
    }

    /// Return the darkride/upside-down state.
    #[must_use]
    pub const fn darkride(self) -> FloatOutBoyDarkRideState {
        if field_u8(self.0, DARKRIDE_SHIFT, DARKRIDE_MASK) == 1 {
            FloatOutBoyDarkRideState::Active
        } else {
            FloatOutBoyDarkRideState::Upright
        }
    }

    /// Return this state with the requested runtime mode.
    #[must_use]
    pub const fn with_mode(self, mode: FloatOutBoyMode) -> Self {
        Self(Self::replace_field(
            self.0,
            MODE_SHIFT,
            MODE_MASK,
            Self::mode_code_for(mode),
        ))
    }

    /// Return this state with the requested charging state.
    #[must_use]
    pub const fn with_charging(self, charging: FloatOutBoyChargingState) -> Self {
        let id = match charging {
            FloatOutBoyChargingState::NotCharging => 0,
            FloatOutBoyChargingState::Charging => 1,
        };
        Self(Self::replace_field(
            self.0,
            CHARGING_SHIFT,
            CHARGING_MASK,
            id,
        ))
    }

    /// Return the runtime mode.
    #[must_use]
    pub const fn mode(self) -> FloatOutBoyMode {
        decode_mode(field_u8(self.0, MODE_SHIFT, MODE_MASK))
    }

    /// Return the charging state.
    #[must_use]
    pub const fn charging(self) -> FloatOutBoyChargingState {
        if field_u8(self.0, CHARGING_SHIFT, CHARGING_MASK) == 1 {
            FloatOutBoyChargingState::Charging
        } else {
            FloatOutBoyChargingState::NotCharging
        }
    }

    /// Return the Refloat packed status bits for this ride state.
    pub(super) const fn state_status_bits(self, fatal_error: bool) -> StateStatusBits {
        let mut status = StateStatusBits::empty();
        if matches!(self.charging(), FloatOutBoyChargingState::Charging) {
            status = status.union(StateStatusBits::CHARGING);
        }
        if fatal_error {
            status = status.union(StateStatusBits::FATAL_ERROR);
        }
        if matches!(self.darkride(), FloatOutBoyDarkRideState::Active) {
            status = status.union(StateStatusBits::DARKRIDE);
        }
        if matches!(self.wheelslip(), FloatOutBoyWheelSlipState::Detected) {
            status = status.union(StateStatusBits::WHEELSLIP);
        }
        status
    }

    /// Return the Float Out Boy app-data Float State compatibility value.
    #[must_use]
    pub const fn float_state_compat(self) -> u8 {
        StateFlags {
            mode: self.mode(),
            run_state: self.run_state(),
            footpad: FootpadState::None,
            status: self.state_status_bits(false),
            sat: self.setpoint_adjustment(),
            stop_condition: self.stop_condition(),
            beep_reason: BeepReason::None,
        }
        .to_compat_state()
        .as_u8()
    }

    /// Return the Float Out Boy app-data setpoint-adjustment compatibility value.
    #[must_use]
    pub const fn setpoint_adjustment_compat(self) -> u8 {
        self.setpoint_adjustment().to_compat()
    }

    #[cfg(test)]
    #[inline]
    fn pack(self) -> u32 {
        self.0
    }

    #[inline]
    const fn from_packed_sanitized(raw: u32) -> Self {
        let charging = match field_u8(raw, CHARGING_SHIFT, CHARGING_MASK) {
            1 => FloatOutBoyChargingState::Charging,
            _ => FloatOutBoyChargingState::NotCharging,
        };
        let wheelslip = match field_u8(raw, WHEELSLIP_SHIFT, WHEELSLIP_MASK) {
            1 => FloatOutBoyWheelSlipState::Detected,
            _ => FloatOutBoyWheelSlipState::None,
        };
        let darkride = match field_u8(raw, DARKRIDE_SHIFT, DARKRIDE_MASK) {
            1 => FloatOutBoyDarkRideState::Active,
            _ => FloatOutBoyDarkRideState::Upright,
        };
        Self::new(
            decode_run_state(field_u8(raw, RUN_STATE_SHIFT, RUN_STATE_MASK)),
            decode_mode(field_u8(raw, MODE_SHIFT, MODE_MASK)),
            decode_setpoint_adjustment(field_u8(
                raw,
                SETPOINT_ADJUSTMENT_SHIFT,
                SETPOINT_ADJUSTMENT_MASK,
            )),
            decode_stop_condition(field_u8(raw, STOP_CONDITION_SHIFT, STOP_CONDITION_MASK)),
        )
        .with_charging(charging)
        .with_wheelslip(wheelslip)
        .with_darkride(darkride)
    }

    #[cfg(test)]
    #[inline]
    fn unpack(raw: u32) -> Self {
        Self::from_packed_sanitized(raw)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::SeqlockField as _;

    #[test]
    fn pack_unpack_round_trips_all_variant_combinations() {
        let run_states = [
            FloatOutBoyRunState::Disabled,
            FloatOutBoyRunState::Startup,
            FloatOutBoyRunState::Ready,
            FloatOutBoyRunState::Running,
        ];
        let modes = [
            FloatOutBoyMode::Normal,
            FloatOutBoyMode::Handtest,
            FloatOutBoyMode::Flywheel,
        ];
        let chargings = [
            FloatOutBoyChargingState::NotCharging,
            FloatOutBoyChargingState::Charging,
        ];
        let adjustments = [
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoySetpointAdjustment::Centering,
            FloatOutBoySetpointAdjustment::ReverseStop,
            FloatOutBoySetpointAdjustment::PushbackSpeed,
            FloatOutBoySetpointAdjustment::PushbackDuty,
            FloatOutBoySetpointAdjustment::PushbackError,
            FloatOutBoySetpointAdjustment::PushbackHighVoltage,
            FloatOutBoySetpointAdjustment::PushbackLowVoltage,
            FloatOutBoySetpointAdjustment::PushbackTemperature,
        ];
        let stop_conditions = [
            FloatOutBoyStopCondition::None,
            FloatOutBoyStopCondition::Pitch,
            FloatOutBoyStopCondition::Roll,
            FloatOutBoyStopCondition::SwitchHalf,
            FloatOutBoyStopCondition::SwitchFull,
            FloatOutBoyStopCondition::ReverseStop,
            FloatOutBoyStopCondition::Quickstop,
            FloatOutBoyStopCondition::ImuTimeout,
        ];
        let wheelslips = [
            FloatOutBoyWheelSlipState::None,
            FloatOutBoyWheelSlipState::Detected,
        ];
        let darkrides = [
            FloatOutBoyDarkRideState::Upright,
            FloatOutBoyDarkRideState::Active,
        ];

        let storage = FloatOutBoyRideState::new_storage(&FloatOutBoyRideState::default());
        for run_state in run_states {
            for mode in modes {
                for charging in chargings {
                    for adjustment in adjustments {
                        for stop_condition in stop_conditions {
                            for wheelslip in wheelslips {
                                for darkride in darkrides {
                                    let expected = FloatOutBoyRideState::new(
                                        run_state,
                                        mode,
                                        adjustment,
                                        stop_condition,
                                    )
                                    .with_charging(charging)
                                    .with_wheelslip(wheelslip)
                                    .with_darkride(darkride);
                                    let packed = expected.pack();
                                    assert_eq!(FloatOutBoyRideState::unpack(packed), expected);
                                    FloatOutBoyRideState::store_relaxed(&storage, &expected);
                                    assert_eq!(
                                        FloatOutBoyRideState::load_relaxed(&storage),
                                        expected
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn unpack_invalid_and_zero_words_fall_back_to_expected_defaults() {
        let zeroed = FloatOutBoyRideState::unpack(0);
        assert_eq!(zeroed.run_state(), FloatOutBoyRunState::Disabled);
        assert_eq!(zeroed.mode(), FloatOutBoyMode::Normal);
        assert_eq!(zeroed.charging(), FloatOutBoyChargingState::NotCharging);
        assert_eq!(
            zeroed.setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::None
        );
        assert_eq!(zeroed.stop_condition(), FloatOutBoyStopCondition::None);
        assert_eq!(zeroed.wheelslip(), FloatOutBoyWheelSlipState::None);
        assert_eq!(zeroed.darkride(), FloatOutBoyDarkRideState::Upright);

        let all_ones = FloatOutBoyRideState::unpack(u32::MAX);
        assert_eq!(all_ones.run_state(), FloatOutBoyRunState::Disabled);
        assert_eq!(all_ones.mode(), FloatOutBoyMode::Normal);
        assert_eq!(all_ones.charging(), FloatOutBoyChargingState::Charging);
        assert_eq!(
            all_ones.setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::None
        );
        assert_eq!(all_ones.stop_condition(), FloatOutBoyStopCondition::None);
        assert_eq!(all_ones.wheelslip(), FloatOutBoyWheelSlipState::Detected);
        assert_eq!(all_ones.darkride(), FloatOutBoyDarkRideState::Upright);
    }

    #[test]
    fn mode_codes_are_shared_and_reserved_values_fall_back_to_normal() {
        for (mode, code) in [
            (FloatOutBoyMode::Normal, 0),
            (FloatOutBoyMode::Handtest, 1),
            (FloatOutBoyMode::Flywheel, 2),
        ] {
            assert_eq!(FloatOutBoyRideState::mode_code_for(mode), code);
            assert_eq!(FloatOutBoyRideState::mode_for_code(code), mode);
            assert_eq!(FloatOutBoyRideState::default().with_mode(mode).mode(), mode);
        }
        for reserved in [3, 4, 5, 6, 7] {
            assert_eq!(
                FloatOutBoyRideState::mode_for_code(reserved),
                FloatOutBoyMode::Normal
            );
        }
    }
}
