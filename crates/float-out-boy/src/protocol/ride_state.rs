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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRideState {
    run_state: FloatOutBoyRunState,
    mode: FloatOutBoyMode,
    charging: FloatOutBoyChargingState,
    setpoint_adjustment: FloatOutBoySetpointAdjustment,
    stop_condition: FloatOutBoyStopCondition,
    wheelslip: FloatOutBoyWheelSlipState,
    darkride: FloatOutBoyDarkRideState,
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
        vescpkg_rs::sync::new_packed_storage(initial)
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        vescpkg_rs::sync::store_packed_relaxed(storage, value);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        vescpkg_rs::sync::load_packed_relaxed(storage)
    }
}

impl vescpkg_rs::PackU32 for FloatOutBoyRideState {
    #[inline]
    fn pack_u32(self) -> u32 {
        self.pack()
    }

    #[inline]
    fn unpack_u32(bits: u32) -> Self {
        Self::unpack(bits)
    }
}

fn decode_run_state(raw: u8) -> FloatOutBoyRunState {
    FloatOutBoyRunState::from_wire_id(raw).unwrap_or(FloatOutBoyRunState::Disabled)
}

fn decode_mode(raw: u8) -> FloatOutBoyMode {
    FloatOutBoyMode::from_wire_id(raw).unwrap_or(FloatOutBoyMode::Normal)
}

fn decode_setpoint_adjustment(raw: u8) -> FloatOutBoySetpointAdjustment {
    FloatOutBoySetpointAdjustment::from_wire_id(raw).unwrap_or(FloatOutBoySetpointAdjustment::None)
}

fn decode_stop_condition(raw: u8) -> FloatOutBoyStopCondition {
    FloatOutBoyStopCondition::from_wire_id(raw).unwrap_or(FloatOutBoyStopCondition::None)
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
    /// Build a Float Out Boy ride state from required enum-shaped state.
    #[must_use]
    pub const fn new(
        run_state: FloatOutBoyRunState,
        mode: FloatOutBoyMode,
        setpoint_adjustment: FloatOutBoySetpointAdjustment,
        stop_condition: FloatOutBoyStopCondition,
    ) -> Self {
        Self {
            run_state,
            mode,
            charging: FloatOutBoyChargingState::NotCharging,
            setpoint_adjustment,
            stop_condition,
            wheelslip: FloatOutBoyWheelSlipState::None,
            darkride: FloatOutBoyDarkRideState::Upright,
        }
    }

    vescpkg_rs::const_field_builders! {
        /// Return this state with the requested top-level run state.
        pub fn with_run_state(run_state: FloatOutBoyRunState) => run_state;
        /// Return this state with the requested wheel-slip state.
        pub fn with_wheelslip(wheelslip: FloatOutBoyWheelSlipState) => wheelslip;
        /// Return this state with the requested darkride/upside-down state.
        pub fn with_darkride(darkride: FloatOutBoyDarkRideState) => darkride;
        /// Return this state with the requested setpoint adjustment.
        pub fn with_setpoint_adjustment(setpoint_adjustment: FloatOutBoySetpointAdjustment) => setpoint_adjustment;
        /// Return this state with the requested stop condition.
        pub fn with_stop_condition(stop_condition: FloatOutBoyStopCondition) => stop_condition;
    }

    vescpkg_rs::const_field_getters! {
        /// Return the top-level run state.
        ///
        /// Mirrors upstream `d->state.state`, read by `set_cfg` at
        /// `third_party/float-out-boy/src/main.c:2369-2372`.
        pub fn run_state -> FloatOutBoyRunState = run_state;
        /// Return the setpoint adjustment/pushback state.
        pub fn setpoint_adjustment -> FloatOutBoySetpointAdjustment = setpoint_adjustment;
        /// Return the stop condition.
        pub fn stop_condition -> FloatOutBoyStopCondition = stop_condition;
        /// Return the wheel-slip state.
        pub fn wheelslip -> FloatOutBoyWheelSlipState = wheelslip;
        /// Return the darkride/upside-down state.
        pub fn darkride -> FloatOutBoyDarkRideState = darkride;
    }

    /// Return this state with the requested runtime mode.
    #[must_use]
    pub const fn with_mode(mut self, mode: FloatOutBoyMode) -> Self {
        self.mode = mode;
        self
    }

    /// Return this state with the requested charging state.
    #[must_use]
    pub const fn with_charging(mut self, charging: FloatOutBoyChargingState) -> Self {
        self.charging = charging;
        self
    }

    /// Return the runtime mode.
    #[must_use]
    pub const fn mode(self) -> FloatOutBoyMode {
        self.mode
    }

    /// Return the charging state.
    #[must_use]
    pub const fn charging(self) -> FloatOutBoyChargingState {
        self.charging
    }

    /// Return the Refloat packed status bits for this ride state.
    pub(super) const fn state_status_bits(self, fatal_error: bool) -> StateStatusBits {
        let mut status = StateStatusBits::empty();
        if matches!(self.charging, FloatOutBoyChargingState::Charging) {
            status = status.union(StateStatusBits::CHARGING);
        }
        if fatal_error {
            status = status.union(StateStatusBits::FATAL_ERROR);
        }
        if matches!(self.darkride, FloatOutBoyDarkRideState::Active) {
            status = status.union(StateStatusBits::DARKRIDE);
        }
        if matches!(self.wheelslip, FloatOutBoyWheelSlipState::Detected) {
            status = status.union(StateStatusBits::WHEELSLIP);
        }
        status
    }

    /// Return the Float Out Boy app-data Float State compatibility value.
    #[must_use]
    pub const fn float_state_compat(self) -> u8 {
        StateFlags {
            mode: self.mode(),
            run_state: self.run_state,
            footpad: FootpadState::None,
            status: self.state_status_bits(false),
            sat: self.setpoint_adjustment,
            stop_condition: self.stop_condition,
            beep_reason: BeepReason::None,
        }
        .to_compat_state()
        .as_u8()
    }

    /// Return the Float Out Boy app-data setpoint-adjustment compatibility value.
    #[must_use]
    pub const fn setpoint_adjustment_compat(self) -> u8 {
        self.setpoint_adjustment.to_compat()
    }

    #[inline]
    fn pack(self) -> u32 {
        let charging = match self.charging {
            FloatOutBoyChargingState::NotCharging => 0_u32,
            FloatOutBoyChargingState::Charging => 1_u32,
        };
        let wheelslip = match self.wheelslip {
            FloatOutBoyWheelSlipState::None => 0_u32,
            FloatOutBoyWheelSlipState::Detected => 1_u32,
        };
        let darkride = match self.darkride {
            FloatOutBoyDarkRideState::Upright => 0_u32,
            FloatOutBoyDarkRideState::Active => 1_u32,
        };
        ((u32::from(self.run_state.id()) & u32::from(RUN_STATE_MASK)) << RUN_STATE_SHIFT)
            | ((u32::from(self.mode.id()) & u32::from(MODE_MASK)) << MODE_SHIFT)
            | (charging << CHARGING_SHIFT)
            | ((u32::from(self.setpoint_adjustment.id()) & u32::from(SETPOINT_ADJUSTMENT_MASK))
                << SETPOINT_ADJUSTMENT_SHIFT)
            | ((u32::from(self.stop_condition.id()) & u32::from(STOP_CONDITION_MASK))
                << STOP_CONDITION_SHIFT)
            | (wheelslip << WHEELSLIP_SHIFT)
            | (darkride << DARKRIDE_SHIFT)
    }

    #[inline]
    fn unpack(raw: u32) -> Self {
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
        Self {
            run_state: decode_run_state(field_u8(raw, RUN_STATE_SHIFT, RUN_STATE_MASK)),
            mode: decode_mode(field_u8(raw, MODE_SHIFT, MODE_MASK)),
            charging,
            setpoint_adjustment: decode_setpoint_adjustment(field_u8(
                raw,
                SETPOINT_ADJUSTMENT_SHIFT,
                SETPOINT_ADJUSTMENT_MASK,
            )),
            stop_condition: decode_stop_condition(field_u8(
                raw,
                STOP_CONDITION_SHIFT,
                STOP_CONDITION_MASK,
            )),
            wheelslip,
            darkride,
        }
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
}
