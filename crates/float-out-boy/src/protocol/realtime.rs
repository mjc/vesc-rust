//! Realtime protocol payload types owned by Float Out Boy.
//!
//! Source map: realtime ID lists and payloads mirror the pinned Refloat cutoff at
//! `third_party/float-out-boy/src/rt_data.h:38-66` and `third_party/float-out-boy/src/main.c:1876-1960`.

use super::{
    FloatOutBoyBeepReason, FloatOutBoyChargingState as ChargingState, FloatOutBoyDataRecorderFlags,
    FloatOutBoyFootpadState, FloatOutBoyRideState, FloatOutBoyRunState as RunState,
};
use crate::package::RideData;
use vesc_protocol::buffer::{BeWriter, CursorError, flag_if};
use vescpkg_rs::{
    Angle, BatteryCurrent, DirectionalMotorCurrent, FirmwareFaultWireCode, GnssSnapshot,
    MosfetTemperature, MotorCurrent, MotorTemperature, SampleRate, SignedRatio, SystemInstant,
    VescSeconds,
};

/// Numeric width selected by command 33 control bit zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FloatOutBoyRealtimePrecision {
    /// Encode selected numeric fields with the 16-bit float codec.
    Float16,
    /// Encode selected numeric fields with the 32-bit float codec.
    Float32,
}

impl FloatOutBoyRealtimePrecision {
    pub(crate) fn write(self, writer: &mut BeWriter<'_>, value: f32) -> Result<(), CursorError> {
        match self {
            Self::Float16 => writer.write_float16_auto(value),
            Self::Float32 => writer.write_float32_auto(value),
        }
    }
}

const GNSS_FIELDS_MASK2: u32 = 0x0000_7e00;

/// Parsed command 33 payload backed by [`refloat_protocol::RealtimeRequest`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRealtimeSelectedRequest(refloat_protocol::RealtimeRequest);

impl FloatOutBoyRealtimeSelectedRequest {
    /// Parse the cutoff command 33 request shape.
    ///
    /// A partial second mask is ignored; all four bytes must be present.
    #[must_use]
    pub fn parse(payload: &[u8]) -> Option<Self> {
        let (flags, bytes) = payload.split_first()?;
        let (mask1, rest) = bytes.split_first_chunk()?;
        let mask2 = rest
            .first_chunk::<4>()
            .map_or(0, |bytes| u32::from_be_bytes(*bytes));
        Some(Self(refloat_protocol::RealtimeRequest {
            control_flags: refloat_protocol::RtControlFlags::from_bits_retain(*flags),
            mask1: refloat_protocol::RtMask1::from_bits_retain(u32::from_be_bytes(*mask1)),
            mask2: refloat_protocol::RtMask2::from_bits_retain(mask2),
        }))
    }

    /// Return the opaque control byte.
    #[must_use]
    pub const fn control_flags(self) -> u8 {
        self.0.control_flags.bits()
    }

    /// Return selection mask one.
    #[must_use]
    pub const fn mask1(self) -> refloat_protocol::RtMask1 {
        self.0.mask1
    }

    /// Return selection mask two.
    #[must_use]
    pub const fn mask2(self) -> refloat_protocol::RtMask2 {
        self.0.mask2
    }

    /// Return the selected numeric precision.
    #[must_use]
    pub const fn precision(self) -> FloatOutBoyRealtimePrecision {
        if self
            .0
            .control_flags
            .contains(refloat_protocol::RtControlFlags::USE_FLOAT32)
        {
            FloatOutBoyRealtimePrecision::Float32
        } else {
            FloatOutBoyRealtimePrecision::Float16
        }
    }

    /// Return whether any selected field needs a GNSS snapshot.
    #[must_use]
    pub const fn selects_gnss(self) -> bool {
        self.0.mask2.bits() & GNSS_FIELDS_MASK2 != 0
    }

    pub(crate) fn with_gnss(
        self,
        read: impl FnOnce() -> Option<GnssSnapshot>,
    ) -> Option<FloatOutBoyRealtimeSelectedData> {
        let gnss = if self.selects_gnss() {
            Some(read()?)
        } else {
            None
        };
        Some(FloatOutBoyRealtimeSelectedData {
            request: self,
            gnss,
        })
    }
}

/// A command 33 request paired with the GNSS sample required by its mask.
#[derive(Debug, Clone, Copy)]
pub(crate) struct FloatOutBoyRealtimeSelectedData {
    request: FloatOutBoyRealtimeSelectedRequest,
    gnss: Option<GnssSnapshot>,
}

impl FloatOutBoyRealtimeSelectedData {
    pub(crate) const fn request(&self) -> FloatOutBoyRealtimeSelectedRequest {
        self.request
    }

    pub(crate) fn gnss(&self) -> Option<&GnssSnapshot> {
        self.gnss.as_ref()
    }
}

macro_rules! realtime_data_items {
    (
        project($payloads:ident, $live:ident);
        always { $( $always:ident => $always_id:literal => $always_value:expr, )+ }
        runtime { $( $runtime:ident => $runtime_id:literal => $runtime_value:expr, )+ }
        recorded { $( $recorded:ident, )+ }
    ) => {
        /// Float Out Boy realtime-data item ID.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub enum FloatOutBoyRealtimeDataItem {
            $( #[doc = concat!("`", $always_id, "`.")] $always, )+
            $( #[doc = concat!("`", $runtime_id, "`.")] $runtime, )+
        }

        /// Realtime-data items sent in every packet, in source order.
        pub const FLOAT_OUT_BOY_REALTIME_DATA_ITEMS: [FloatOutBoyRealtimeDataItem; 19] =
            [$(FloatOutBoyRealtimeDataItem::$always,)+];

        /// Realtime-data items appended while running, in source order.
        pub const FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS: [FloatOutBoyRealtimeDataItem; 11] =
            [$(FloatOutBoyRealtimeDataItem::$runtime,)+];

        // Command 31 sends a prefix of this list, ending before the runtime
        // fields when idle. The item IDs and values share one declaration.
        pub(super) const INTERNAL_ITEMS: &[FloatOutBoyRealtimeDataItem] = &[
            $(FloatOutBoyRealtimeDataItem::$always,)+
            $(FloatOutBoyRealtimeDataItem::$runtime,)+
        ];

        /// Realtime-data items captured by the data recorder, in source order.
        pub const FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS: [FloatOutBoyRealtimeDataItem; 14] =
            [$(FloatOutBoyRealtimeDataItem::$recorded,)+];

        impl FloatOutBoyRealtimeDataItem {
            /// Return the pinned cutoff realtime-data string ID.
            #[must_use]
            pub const fn id(self) -> &'static str {
                match self {
                    $(Self::$always => $always_id,)+
                    $(Self::$runtime => $runtime_id,)+
                }
            }
        }

        /// Return the serialized length of a `count`-prefixed list of counted item ID strings.
        #[must_use]
        pub const fn counted_item_ids_len(mut items: &[FloatOutBoyRealtimeDataItem]) -> usize {
            let mut len = 1_usize;
            while let [item, rest @ ..] = items {
                len = len.saturating_add(1).saturating_add(item.id().len());
                items = rest;
            }
            len
        }

        /// Write one `count`-prefixed list of counted item ID strings into `out` at `offset`.
        #[must_use]
        #[cfg_attr(
            not(test),
            expect(
                clippy::indexing_slicing,
                reason = "const buffer writer checks cursor bounds against out.len()"
            )
        )]
        pub const fn write_counted_item_ids<const N: usize>(
            mut out: [u8; N],
            offset: usize,
            mut items: &[FloatOutBoyRealtimeDataItem],
        ) -> ([u8; N], usize) {
            let mut cursor = offset;
            let [count_byte, ..] = items.len().to_le_bytes();
            if cursor < out.len() {
                out[cursor] = count_byte;
            }
            cursor = cursor.saturating_add(1);
            while let [item, rest @ ..] = items {
                let mut bytes = item.id().as_bytes();
                let [len_byte, ..] = bytes.len().to_le_bytes();
                if cursor < out.len() {
                    out[cursor] = len_byte;
                }
                cursor = cursor.saturating_add(1);
                while let [byte, rest_bytes @ ..] = bytes {
                    if cursor < out.len() {
                        out[cursor] = *byte;
                    }
                    cursor = cursor.saturating_add(1);
                    bytes = rest_bytes;
                }
                items = rest;
            }
            (out, cursor)
        }

        /// Project one typed FOB realtime item to its protocol float value.
        #[must_use]
        pub fn realtime_value(
            $payloads: &RideData,
            item: FloatOutBoyRealtimeDataItem,
            $live: &FloatOutBoyRealtimeLiveValues,
        ) -> f32 {
            match item {
                $(FloatOutBoyRealtimeDataItem::$always => $always_value,)+
                $(FloatOutBoyRealtimeDataItem::$runtime => $runtime_value,)+
            }
        }
    };
}

// C map: order, grouping, and IDs mirror `RT_DATA_ITEMS` / `RT_DATA_RUNTIME_ITEMS` in
// Refloat e96ddab src/rt_data.h. The recorder includes each R entry in declaration order.
// Projections mirror `cmd_realtime_data` at `third_party/float-out-boy/src/main.c:1943-1948`;
// motor speed stays in the km/h expected by the VESC Tool consumer.
realtime_data_items! {
    project(payloads, live);
    always {
        ControlDt => "control.dt" => live.control_period().as_seconds() * 1000.0,
        ControlFrequency => "control.freq" => live.control_frequency().as_hertz(),
        ControlLatency => "control.latency" => live.control_latency(),
        MotorSpeed => "speed" => payloads.vehicle_speed().speed().as_kilometers_per_hour(),
        MotorErpm => "erpm" => payloads.electrical_speed().rpm().as_revolutions_per_minute(),
        MotorCurrent => "current" => payloads.motor_current().current().as_amps(),
        MotorDirectionalCurrent => "dir_current" => payloads.directional_motor_current().current().as_amps(),
        MotorFilteredCurrent => "filt_current" => payloads.filtered_motor_current().current().as_amps(),
        MotorDutyCycle => "duty_cycle" => payloads.duty_cycle().ratio().as_ratio(),
        MotorBatteryVoltage => "batt_voltage" => payloads.motor_battery_voltage().voltage().as_volts(),
        MotorBatteryCurrent => "batt_current" => payloads.battery_current().current().as_amps(),
        MotorMosfetTemperature => "mosfet_temp" => live.temperatures().mosfet().temperature().as_degrees_celsius(),
        MotorTemperature => "motor_temp" => live.temperatures().motor().temperature().as_degrees_celsius(),
        ImuPitch => "pitch" => payloads.pitch().as_degrees(),
        ImuBalancePitch => "balance_pitch" => payloads.balance_pitch().as_degrees(),
        ImuRoll => "roll" => payloads.roll().as_degrees(),
        FootpadAdc1 => "adc_left" => payloads.footpad().left_voltage().as_volts(),
        FootpadAdc2 => "adc_right" => payloads.footpad().right_voltage().as_volts(),
        RemoteInput => "remote.input" => live.remote_input().as_ratio(),
    }
    runtime {
        Setpoint => "setpoint" => payloads.setpoints().board().as_degrees(),
        AtrSetpoint => "atr.setpoint" => payloads.setpoints().atr().as_degrees(),
        BrakeTiltSetpoint => "brake_tilt.setpoint" => payloads.setpoints().brake_tilt().as_degrees(),
        TorqueTiltSetpoint => "torque_tilt.setpoint" => payloads.setpoints().torque_tilt().as_degrees(),
        TurnTiltSetpoint => "turn_tilt.setpoint" => payloads.setpoints().turn_tilt().as_degrees(),
        RemoteSetpoint => "remote.setpoint" => payloads.setpoints().remote().as_degrees(),
        BalanceCurrent => "balance_current" => payloads.balance_current().current().as_amps(),
        AtrAccelDiff => "atr.accel_diff" => live.atr_accel_diff(),
        AtrSpeedBoost => "atr.speed_boost" => live.atr_speed_boost(),
        AtrTransitionBoost => "atr.transition_boost" => live.atr_transition_boost(),
        BoosterTorque => "booster.torque" => payloads.booster_torque().as_newton_meters(),
    }
    recorded {
        ControlDt,
        ControlFrequency,
        ControlLatency,
        MotorErpm,
        MotorDirectionalCurrent,
        MotorDutyCycle,
        MotorBatteryVoltage,
        ImuPitch,
        ImuBalancePitch,
        Setpoint,
        AtrSetpoint,
        TorqueTiltSetpoint,
        BalanceCurrent,
        AtrTransitionBoost,
    }
}

vescpkg_rs::typed_field_groups! {
    attributes { #[derive(Debug, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)] }
    /// Float Out Boy realtime motor-current values that are always sent.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeMotorCurrents {
        motor: MotorCurrent => motor,
        directional: DirectionalMotorCurrent => directional,
        filtered: DirectionalMotorCurrent => filtered,
        battery: BatteryCurrent => battery,
    }
    /// Float Out Boy realtime motor-temperature values that are always sent.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeMotorTemperatures {
        mosfet: MosfetTemperature => mosfet => with_mosfet,
        motor: MotorTemperature => motor => with_motor,
    }
    /// Float Out Boy runtime setpoint values sent only while running.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeRuntimeSetpoints {
        board: Angle => board => with_board,
        atr: Angle => atr,
        brake_tilt: Angle => brake_tilt,
        torque_tilt: Angle => torque_tilt,
        turn_tilt: Angle => turn_tilt,
        remote: Angle => remote,
    }
    /// Live values outside the cached all-data payload.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeLiveValues {
        control_period: VescSeconds => control_period,
        control_frequency: SampleRate => control_frequency => with_control_frequency,
        control_latency: f32 => control_latency,
        remote_input: SignedRatio => remote_input => with_remote_input,
        atr_accel_diff: f32 => atr_accel_diff,
        atr_speed_boost: f32 => atr_speed_boost,
        atr_transition_boost: f32 => atr_transition_boost,
        temperatures: FloatOutBoyRealtimeMotorTemperatures => temperatures => with_temperatures,
    }
    /// Float Out Boy realtime tail fields appended after conditional payload values.
    ///
    /// Source map: upstream appends active-alert mask, reserved flags, and firmware
    /// fault code at `third_party/float-out-boy/src/main.c:1956-1958`.
    #[derive(Eq)]
    pub struct FloatOutBoyRealtimeTail {
        active_alert_mask: u32 => active_alert_mask,
        firmware_fault_code: FirmwareFaultWireCode => firmware_fault_code,
    }
}

impl FloatOutBoyRealtimeRuntimeSetpoints {
    pub(crate) const fn set(
        &mut self,
        board: Angle,
        atr: Angle,
        brake_tilt: Angle,
        torque_tilt: Angle,
        turn_tilt: Angle,
        remote: Angle,
    ) {
        self.board = board;
        self.atr = atr;
        self.brake_tilt = brake_tilt;
        self.torque_tilt = torque_tilt;
        self.turn_tilt = turn_tilt;
        self.remote = remote;
    }
}

/// Float Out Boy realtime-data header fields.
///
/// Source map: upstream `cmd_realtime_data` emits these header bytes at
/// `third_party/float-out-boy/src/main.c:1912-1941`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRealtimeDataHeader {
    timestamp: SystemInstant,
    ride_state: FloatOutBoyRideState,
    footpad_state: FloatOutBoyFootpadState,
    beep_reason: FloatOutBoyBeepReason,
    fatal_error: bool,
    data_recorder: FloatOutBoyDataRecorderFlags,
}

impl FloatOutBoyRealtimeDataHeader {
    /// Build the typed realtime-data header state.
    #[must_use]
    pub const fn new(
        timestamp: SystemInstant,
        ride_state: FloatOutBoyRideState,
        footpad_state: FloatOutBoyFootpadState,
        beep_reason: FloatOutBoyBeepReason,
    ) -> Self {
        Self {
            timestamp,
            ride_state,
            footpad_state,
            beep_reason,
            fatal_error: false,
            data_recorder: FloatOutBoyDataRecorderFlags::empty(),
        }
    }

    vescpkg_rs::const_field_builders! {
        /// Return this header with fatal-error state.
        pub fn with_fatal_error(fatal_error: bool) => fatal_error;
        /// Return this header with data-recorder flags.
        pub fn with_data_recorder(data_recorder: FloatOutBoyDataRecorderFlags) => data_recorder;
    }

    vescpkg_rs::const_field_getters! {
        /// Return the typed VESC system timestamp.
        pub fn timestamp -> SystemInstant = timestamp;
    }

    /// Return the Float Out Boy `v1.2.1` realtime data mask byte.
    #[must_use]
    pub const fn data_mask_compat(self) -> u8 {
        flag_if(self.running(), 0x1) | flag_if(self.charging(), 0x2) | 0x4
    }

    pub(super) const fn running(self) -> bool {
        matches!(self.ride_state.run_state(), RunState::Running)
    }

    pub(super) const fn charging(self) -> bool {
        matches!(self.ride_state.charging(), ChargingState::Charging)
    }

    /// Return the cutoff internal-realtime extra-flags byte.
    #[must_use]
    pub fn extra_flags_compat(self) -> u8 {
        flag_if(
            self.data_recorder
                .contains(FloatOutBoyDataRecorderFlags::RECORDING),
            refloat_protocol::RtExtraFlags::RECORDING.bits(),
        )
    }

    /// Return the cutoff internal-realtime packed state flags.
    #[must_use]
    pub const fn state_flags_compat(self) -> u32 {
        refloat_protocol::StateFlags {
            mode: self.ride_state.mode(),
            run_state: self.ride_state.run_state(),
            footpad: self.footpad_state,
            status: self.ride_state.state_status_bits(self.fatal_error),
            sat: self.ride_state.setpoint_adjustment(),
            stop_condition: self.ride_state.stop_condition(),
            beep_reason: self.beep_reason,
        }
        .encode()
    }
}

#[cfg(test)]
#[path = "realtime/tests.rs"]
mod encoder_tests;
