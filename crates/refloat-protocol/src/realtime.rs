//! Refloat public bitmask realtime telemetry codecs (`COMMAND_REALTIME_DATA = 33`,
//! `lukash/refloat` `src/main.c`).
//!
//! ## Wire layout (verified against `float-out-boy` cutoff `lukash/refloat@17b94a37`)
//!
//! Request (`[101, 33, control_flags: u8, mask1: u32 BE, mask2: u32 BE]`):
//! - Canonical length is 11 app-data bytes (17-byte short VESC frame).
//! - Note: upstream/Float Out Boy also accepts a 5-byte body omitting `mask2`
//!   (treating partial `mask2` bytes as zero); [`RealtimeRequest::decode_body`]
//!   strictly requires the full 9-byte body.
//!
//! Reply header (`13` bytes after `[101, 33]`, plus optional flags):
//! - `control_flags: u8` (`USE_FLOAT32 = 1 << 0`; bits `1..=7` reserved/unknown)
//! - `mask1: u32 BE` (bits `0, 1, 6..=30` verified; bits `2..=5, 31` reserved/unknown)
//! - `mask2: u32 BE` (bits `0..=14` verified; bits `15..=31` reserved/unknown)
//! - `timestamp: u32 BE` (monotonic 10 kHz / 100 µs ticks, `d->time.now`)
//! - if `RtMask1::EXTRA_FLAGS` (`1 << 0`): `extra_flags: u8` (`RECORDING = 1 << 0`; bits `1..=7` unknown)
//! - if `RtMask1::STATE_FLAGS` (`1 << 1`): `state_flags: u32 BE` ([`StateFlags`])
//!
//! Selected scalar fields follow in ascending bit order (`mask1` `6..=30`, then
//! `mask2` `0..=14`):
//! - Verified fixed-width fields (unaffected by `USE_FLOAT32`):
//!   - `mask2` bit `0` (`ODOMETER`): `u32 BE` metres
//!   - `mask2` bit `9` (`GNSS_LAT`): `f64 BE` degrees
//!   - `mask2` bit `10` (`GNSS_LON`): `f64 BE` degrees
//!   - `mask2` bit `14` (`GNSS_LAST_UPDATE`): `u32 BE` ticks
//! - Verified variable-width float fields (`float16_auto` BE when `USE_FLOAT32 == 0`,
//!   `float32_auto` BE when `USE_FLOAT32 == 1`):
//!   - `mask1` bits `6..=30`: speed (km/h), erpm, currents (A), duty cycle (ratio),
//!     battery voltage (V), battery current (A), battery SoC (fraction), MOSFET/motor
//!     temperatures (°C), pitch/balance_pitch/roll (deg), adc_left/adc_right (V),
//!     remote_input (ratio `-1.0..=1.0`), setpoints (deg), balance_current (A),
//!     loop_frequency (Hz)
//!   - `mask2` bits `1..=8`: distance_abs (m), charging voltage (V), charging
//!     current (A), amp_hours / amp_hours_charged (Ah), watt_hours /
//!     watt_hours_charged (Wh), motor_id (A)
//!   - `mask2` bits `11..=13`: gnss_altitude (m), gnss_speed (km/h), gnss_accuracy (HDOP)
//!
//! Unverified/reserved bits (`control_flags` `1..=7`, `extra_flags` `1..=7`,
//! `mask1` `2..=5 | 31`, `mask2` `15..=31`) are retained on decode. When
//! [`RealtimeHeader::has_unknown_bits`] is `true`, [`RealtimeHeader::expected_fields_len`]
//! returns `None` and [`RealtimeHeader::decode_fields`] fails closed with
//! [`DecodeError::InvalidFlags`].
//!
//! `float16_auto` decoding uses standard IEEE-754 binary16 bit conversion (mapping
//! exponent `0x1f` to `Inf`/`NaN`). Note that `float16_auto_bits` saturates
//! `f32` biased exponent `> 143` to `0x7fff`/`0xffff`, while Refloat's QML
//! `getFloat16` treats exponent `0x1f` as finite (`±131008.0`).

use bitflags::bitflags;
use vesc_protocol::{BeReader, BeWriter, SHORT_FRAME_OVERHEAD, seal_short_frame};

use crate::state::StateFlags;
use crate::{
    COMM_CUSTOM_APP_DATA, Command, DecodeError, EncodeError, PACKAGE_ID, check_capacity,
    decode_app_data_header, decode_vesc_payload_header, seal_frame_with_app_data,
};

/// Exact byte length of a `COMMAND_REALTIME_DATA` app-data request (`[101, 33, ctrl, mask1(4), mask2(4)]`).
pub const REALTIME_REQUEST_LEN: usize = 11;

/// Exact byte length of a sealed short VESC frame carrying a [`RealtimeRequest`].
pub const REALTIME_REQUEST_FRAME_LEN: usize = 1 + REALTIME_REQUEST_LEN + SHORT_FRAME_OVERHEAD;

/// Pre-sealed short VESC frame requesting only [`RtMask1::BATTERY_SOC`] as `float16_auto`.
pub const REALTIME_BATTERY_SOC_F16_REQUEST_FRAME: [u8; REALTIME_REQUEST_FRAME_LEN] =
    seal_request_frame(RealtimeRequest {
        control_flags: RtControlFlags::empty(),
        mask1: RtMask1::BATTERY_SOC,
        mask2: RtMask2::empty(),
    });

/// Pre-sealed short VESC frame requesting only [`RtMask1::BATTERY_SOC`] as `float32_auto`.
pub const REALTIME_BATTERY_SOC_F32_REQUEST_FRAME: [u8; REALTIME_REQUEST_FRAME_LEN] =
    seal_request_frame(RealtimeRequest {
        control_flags: RtControlFlags::USE_FLOAT32,
        mask1: RtMask1::BATTERY_SOC,
        mask2: RtMask2::empty(),
    });

const fn seal_request_frame(req: RealtimeRequest) -> [u8; REALTIME_REQUEST_FRAME_LEN] {
    let [a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10] = req.encode_app_data();
    let mut frame = [
        0,
        0,
        COMM_CUSTOM_APP_DATA,
        a0,
        a1,
        a2,
        a3,
        a4,
        a5,
        a6,
        a7,
        a8,
        a9,
        a10,
        0,
        0,
        0,
    ];
    let _ = seal_short_frame(&mut frame);
    frame
}

/// Mask of verified scalar `RtMask1` bits (`6..=30`).
const MASK1_SCALAR_BITS: u32 = 0x7fff_ffc0;
/// Mask of verified variable-width float `RtMask2` bits (`1..=8 | 11..=13`).
const MASK2_FLOAT_BITS: u32 = 0x0000_39fe;

bitflags! {
    /// Control flags byte in `COMMAND_REALTIME_DATA` (`33`) requests and replies.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RtControlFlags: u8 {
        /// Encode scalar items as `float32_auto` instead of `float16_auto` (`bit 0`).
        const USE_FLOAT32 = 1 << 0;
    }
}

bitflags! {
    /// Extra status flags byte when [`RtMask1::EXTRA_FLAGS`] is requested (`encode_extra_flags`).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RtExtraFlags: u8 {
        /// Onboard data recorder is actively recording (`bit 0`).
        const RECORDING = 1 << 0;
    }
}

bitflags! {
    /// First 32-bit field selection bitmask (`mask1`) for `COMMAND_REALTIME_DATA` (`33`).
    ///
    /// Verified bits: `0, 1, 6..=30` (`0x7fff_ffc3`). Bits `2..=5` and `31` are reserved/unverified.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RtMask1: u32 {
        /// `RT_MASK1_EXTRA_FLAGS` (`1 << 0`, `u8`).
        const EXTRA_FLAGS = 1 << 0;
        /// `RT_MASK1_STATE_FLAGS` (`1 << 1`, `u32` BE [`StateFlags`]).
        const STATE_FLAGS = 1 << 1;
        /// `RT_MASK1_SPEED` (`1 << 6`, float km/h).
        const SPEED = 1 << 6;
        /// `RT_MASK1_ERPM` (`1 << 7`, float electrical RPM).
        const ERPM = 1 << 7;
        /// `RT_MASK1_CURRENT` (`1 << 8`, float A).
        const CURRENT = 1 << 8;
        /// `RT_MASK1_DIR_CURRENT` (`1 << 9`, float A).
        const DIR_CURRENT = 1 << 9;
        /// `RT_MASK1_FILT_CURRENT` (`1 << 10`, float A).
        const FILT_CURRENT = 1 << 10;
        /// `RT_MASK1_DUTY_CYCLE` (`1 << 11`, float ratio).
        const DUTY_CYCLE = 1 << 11;
        /// `RT_MASK1_BATTERY_VOLTAGE` (`1 << 12`, float V).
        const BATTERY_VOLTAGE = 1 << 12;
        /// `RT_MASK1_BATTERY_CURRENT` (`1 << 13`, float A).
        const BATTERY_CURRENT = 1 << 13;
        /// `RT_MASK1_BATTERY_SOC` (`1 << 14`, float fraction `0.0..=1.0`).
        const BATTERY_SOC = 1 << 14;
        /// `RT_MASK1_MOSFET_TEMP` (`1 << 15`, float °C).
        const MOSFET_TEMP = 1 << 15;
        /// `RT_MASK1_MOTOR_TEMP` (`1 << 16`, float °C).
        const MOTOR_TEMP = 1 << 16;
        /// `RT_MASK1_PITCH` (`1 << 17`, float degrees).
        const PITCH = 1 << 17;
        /// `RT_MASK1_BALANCE_PITCH` (`1 << 18`, float degrees).
        const BALANCE_PITCH = 1 << 18;
        /// `RT_MASK1_ROLL` (`1 << 19`, float degrees).
        const ROLL = 1 << 19;
        /// `RT_MASK1_ADC_LEFT` (`1 << 20`, float V).
        const ADC_LEFT = 1 << 20;
        /// `RT_MASK1_ADC_RIGHT` (`1 << 21`, float V).
        const ADC_RIGHT = 1 << 21;
        /// `RT_MASK1_REMOTE_INPUT` (`1 << 22`, float ratio `-1.0..=1.0`).
        const REMOTE_INPUT = 1 << 22;
        /// `RT_MASK1_SETPOINT` (`1 << 23`, float degrees).
        const SETPOINT = 1 << 23;
        /// `RT_MASK1_ATR_SETPOINT` (`1 << 24`, float degrees).
        const ATR_SETPOINT = 1 << 24;
        /// `RT_MASK1_BRAKE_TILT_SETPOINT` (`1 << 25`, float degrees).
        const BRAKE_TILT_SETPOINT = 1 << 25;
        /// `RT_MASK1_TORQUE_TILT_SETPOINT` (`1 << 26`, float degrees).
        const TORQUE_TILT_SETPOINT = 1 << 26;
        /// `RT_MASK1_TURN_TILT_SETPOINT` (`1 << 27`, float degrees).
        const TURN_TILT_SETPOINT = 1 << 27;
        /// `RT_MASK1_REMOTE_SETPOINT` (`1 << 28`, float degrees).
        const REMOTE_SETPOINT = 1 << 28;
        /// `RT_MASK1_BALANCE_CURRENT` (`1 << 29`, float A).
        const BALANCE_CURRENT = 1 << 29;
        /// `RT_MASK1_LOOP_FREQUENCY` (`1 << 30`, float Hz).
        const LOOP_FREQUENCY = 1 << 30;
    }
}

bitflags! {
    /// Second 32-bit field selection bitmask (`mask2`) for `COMMAND_REALTIME_DATA` (`33`).
    ///
    /// Verified bits: `0..=14` (`0x0000_7fff`). Bits `15..=31` are reserved/unverified.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RtMask2: u32 {
        /// `RT_MASK2_ODOMETER` (`1 << 0`, always `u32` BE metres).
        const ODOMETER = 1 << 0;
        /// `RT_MASK2_DISTANCE_ABS` (`1 << 1`, float metres).
        const DISTANCE_ABS = 1 << 1;
        /// `RT_MASK2_CHARGING_VOLTAGE` (`1 << 2`, float V).
        const CHARGING_VOLTAGE = 1 << 2;
        /// `RT_MASK2_CHARGING_CURRENT` (`1 << 3`, float A).
        const CHARGING_CURRENT = 1 << 3;
        /// `RT_MASK2_AMP_HOURS` (`1 << 4`, float Ah).
        const AMP_HOURS = 1 << 4;
        /// `RT_MASK2_AMP_HOURS_CHARGED` (`1 << 5`, float Ah).
        const AMP_HOURS_CHARGED = 1 << 5;
        /// `RT_MASK2_WATT_HOURS` (`1 << 6`, float Wh).
        const WATT_HOURS = 1 << 6;
        /// `RT_MASK2_WATT_HOURS_CHARGED` (`1 << 7`, float Wh).
        const WATT_HOURS_CHARGED = 1 << 7;
        /// `RT_MASK2_MOTOR_ID` (`1 << 8`, float A, FOC direct-axis current).
        const MOTOR_ID = 1 << 8;
        /// `RT_MASK2_GNSS_LAT` (`1 << 9`, always `f64` BE degrees).
        const GNSS_LAT = 1 << 9;
        /// `RT_MASK2_GNSS_LON` (`1 << 10`, always `f64` BE degrees).
        const GNSS_LON = 1 << 10;
        /// `RT_MASK2_GNSS_ALTITUDE` (`1 << 11`, float metres).
        const GNSS_ALTITUDE = 1 << 11;
        /// `RT_MASK2_GNSS_SPEED` (`1 << 12`, float km/h).
        const GNSS_SPEED = 1 << 12;
        /// `RT_MASK2_GNSS_ACCURACY` (`1 << 13`, float HDOP unitless).
        const GNSS_ACCURACY = 1 << 13;
        /// `RT_MASK2_GNSS_LAST_UPDATE` (`1 << 14`, always `u32` BE ticks).
        const GNSS_LAST_UPDATE = 1 << 14;
    }
}

/// Request for `COMMAND_REALTIME_DATA` (`33`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RealtimeRequest {
    /// Control flags (such as `USE_FLOAT32`).
    pub control_flags: RtControlFlags,
    /// Primary 32-bit field mask.
    pub mask1: RtMask1,
    /// Secondary 32-bit field mask.
    pub mask2: RtMask2,
}

impl RealtimeRequest {
    /// Encode as an 11-byte `COMM_CUSTOM_APP_DATA` payload (`[101, 33, ctrl, mask1(4 BE), mask2(4 BE)]`).
    #[inline]
    #[must_use]
    pub const fn encode_app_data(self) -> [u8; REALTIME_REQUEST_LEN] {
        let [a0, a1, a2, a3] = self.mask1.bits().to_be_bytes();
        let [b0, b1, b2, b3] = self.mask2.bits().to_be_bytes();
        [
            PACKAGE_ID,
            Command::RealtimeData.id(),
            self.control_flags.bits(),
            a0,
            a1,
            a2,
            a3,
            b0,
            b1,
            b2,
            b3,
        ]
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 11` without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        check_capacity(REALTIME_REQUEST_LEN, out.len())?;
        let mut w = BeWriter::new(out);
        let _ = w.write_bytes(&self.encode_app_data());
        Ok(w.written())
    }

    /// Encode as a sealed short VESC frame.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 17` without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let app_data_len = 1 + REALTIME_REQUEST_LEN;
        let required = app_data_len + SHORT_FRAME_OVERHEAD;
        check_capacity(required, out.len())?;
        let Some(payload) = out.get_mut(2..2 + app_data_len) else {
            return Err(EncodeError::BufferTooSmall {
                required,
                available: out.len(),
            });
        };
        let mut w = BeWriter::new(payload);
        let _ = w.write_u8(COMM_CUSTOM_APP_DATA);
        let _ = w.write_bytes(&self.encode_app_data());
        seal_frame_with_app_data(out, app_data_len)
    }

    /// Decode the canonical 9-byte request body following `[101, 33]`, retaining unknown bits.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] when the body is not exactly 9 bytes.
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        if after_cmd.len() != 9 {
            return Err(DecodeError::Length);
        }
        let mut r = BeReader::new(after_cmd);
        let control_flags = RtControlFlags::from_bits_retain(r.read_u8()?);
        let mask1 = RtMask1::from_bits_retain(r.read_u32()?);
        let mask2 = RtMask2::from_bits_retain(r.read_u32()?);
        Ok(Self {
            control_flags,
            mask1,
            mask2,
        })
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 33, ctrl, mask1(4), mask2(4)]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or [`DecodeError::Length`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_app_data_header(payload, Command::RealtimeData)?)
    }

    /// Decode from a full VESC payload (`[36, 101, 33, ctrl, mask1(4), mask2(4)]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or [`DecodeError::Length`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_vesc_payload_header(payload, Command::RealtimeData)?)
    }
}

/// Decoded verified scalar fields following a `COMMAND_REALTIME_DATA` (`33`) header.
///
/// Each field is `Some` if and only if its corresponding bit is set in `mask1` or `mask2`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RealtimeFields {
    /// Vehicle speed in km/h (`RtMask1::SPEED`).
    pub speed_kmh: Option<f32>,
    /// Motor electrical speed in RPM (`RtMask1::ERPM`).
    pub erpm: Option<f32>,
    /// Motor current in amps (`RtMask1::CURRENT`).
    pub current_a: Option<f32>,
    /// Directional motor current in amps (`RtMask1::DIR_CURRENT`).
    pub dir_current_a: Option<f32>,
    /// Filtered motor current in amps (`RtMask1::FILT_CURRENT`).
    pub filt_current_a: Option<f32>,
    /// Motor duty cycle ratio (`RtMask1::DUTY_CYCLE`).
    pub duty_cycle: Option<f32>,
    /// Battery voltage in volts (`RtMask1::BATTERY_VOLTAGE`).
    pub battery_voltage_v: Option<f32>,
    /// Battery current in amps (`RtMask1::BATTERY_CURRENT`).
    pub battery_current_a: Option<f32>,
    /// Battery state of charge as a fraction (`0.0..=1.0`, `RtMask1::BATTERY_SOC`).
    pub battery_soc: Option<f32>,
    /// MOSFET temperature in degrees Celsius (`RtMask1::MOSFET_TEMP`).
    pub mosfet_temp_c: Option<f32>,
    /// Motor temperature in degrees Celsius (`RtMask1::MOTOR_TEMP`).
    pub motor_temp_c: Option<f32>,
    /// IMU pitch angle in degrees (`RtMask1::PITCH`).
    pub pitch_deg: Option<f32>,
    /// Balance pitch angle in degrees (`RtMask1::BALANCE_PITCH`).
    pub balance_pitch_deg: Option<f32>,
    /// IMU roll angle in degrees (`RtMask1::ROLL`).
    pub roll_deg: Option<f32>,
    /// Left footpad sensor voltage in volts (`RtMask1::ADC_LEFT`).
    pub adc_left_v: Option<f32>,
    /// Right footpad sensor voltage in volts (`RtMask1::ADC_RIGHT`).
    pub adc_right_v: Option<f32>,
    /// Remote input ratio (`-1.0..=1.0`, `RtMask1::REMOTE_INPUT`).
    pub remote_input: Option<f32>,
    /// Active board setpoint in degrees (`RtMask1::SETPOINT`).
    pub setpoint_deg: Option<f32>,
    /// ATR setpoint contribution in degrees (`RtMask1::ATR_SETPOINT`).
    pub atr_setpoint_deg: Option<f32>,
    /// Brake tilt setpoint contribution in degrees (`RtMask1::BRAKE_TILT_SETPOINT`).
    pub brake_tilt_setpoint_deg: Option<f32>,
    /// Torque tilt setpoint contribution in degrees (`RtMask1::TORQUE_TILT_SETPOINT`).
    pub torque_tilt_setpoint_deg: Option<f32>,
    /// Turn tilt setpoint contribution in degrees (`RtMask1::TURN_TILT_SETPOINT`).
    pub turn_tilt_setpoint_deg: Option<f32>,
    /// Remote setpoint contribution in degrees (`RtMask1::REMOTE_SETPOINT`).
    pub remote_setpoint_deg: Option<f32>,
    /// Balance loop output current in amps (`RtMask1::BALANCE_CURRENT`).
    pub balance_current_a: Option<f32>,
    /// Measured control loop frequency in Hz (`RtMask1::LOOP_FREQUENCY`).
    pub loop_frequency_hz: Option<f32>,
    /// Total odometer in metres (`RtMask2::ODOMETER`, always `u32` BE).
    pub odometer_m: Option<u32>,
    /// Trip distance in metres (`RtMask2::DISTANCE_ABS`).
    pub distance_abs_m: Option<f32>,
    /// Charger voltage in volts (`RtMask2::CHARGING_VOLTAGE`).
    pub charging_voltage_v: Option<f32>,
    /// Charger current in amps (`RtMask2::CHARGING_CURRENT`).
    pub charging_current_a: Option<f32>,
    /// Amp-hours discharged (`RtMask2::AMP_HOURS`).
    pub amp_hours: Option<f32>,
    /// Amp-hours charged (`RtMask2::AMP_HOURS_CHARGED`).
    pub amp_hours_charged: Option<f32>,
    /// Watt-hours discharged (`RtMask2::WATT_HOURS`).
    pub watt_hours: Option<f32>,
    /// Watt-hours charged (`RtMask2::WATT_HOURS_CHARGED`).
    pub watt_hours_charged: Option<f32>,
    /// FOC direct-axis current in amps (`RtMask2::MOTOR_ID`).
    pub motor_id_a: Option<f32>,
    /// GNSS latitude in degrees (`RtMask2::GNSS_LAT`, always `f64` BE).
    pub gnss_lat_deg: Option<f64>,
    /// GNSS longitude in degrees (`RtMask2::GNSS_LON`, always `f64` BE).
    pub gnss_lon_deg: Option<f64>,
    /// GNSS altitude in metres (`RtMask2::GNSS_ALTITUDE`).
    pub gnss_altitude_m: Option<f32>,
    /// GNSS speed in km/h (`RtMask2::GNSS_SPEED`).
    pub gnss_speed_kmh: Option<f32>,
    /// GNSS horizontal dilution of precision (`RtMask2::GNSS_ACCURACY`).
    pub gnss_accuracy_hdop: Option<f32>,
    /// GNSS last-update timestamp in ticks (`RtMask2::GNSS_LAST_UPDATE`, always `u32` BE).
    pub gnss_last_update_ticks: Option<u32>,
}

/// Decoded `COMMAND_REALTIME_DATA` (`33`) header plus opaque remaining scalar payload slice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RealtimeHeader<'a> {
    /// Echoed control flags (unknown bits retained).
    pub control_flags: RtControlFlags,
    /// Echoed primary field mask, retaining unknown bits.
    pub mask1: RtMask1,
    /// Echoed secondary field mask, retaining unknown bits.
    pub mask2: RtMask2,
    /// Monotonic Refloat timestamp (`d->time.now`).
    pub timestamp: u32,
    /// Optional extra flags byte when `RtMask1::EXTRA_FLAGS` is set (unknown bits retained).
    pub extra_flags: Option<RtExtraFlags>,
    /// Optional decoded 32-bit state flags when `RtMask1::STATE_FLAGS` is set.
    pub state_flags: Option<StateFlags>,
    /// Remaining encoded fields. Check [`Self::has_unknown_bits`] before interpreting them,
    /// or call [`Self::decode_fields`].
    pub fields: &'a [u8],
}

impl RealtimeHeader<'_> {
    /// Return `true` if `control_flags`, `mask1`, `mask2`, or `extra_flags` contain
    /// any bit not defined by this crate.
    ///
    /// Callers must refuse to interpret scalar field offsets when this returns `true`.
    #[inline]
    #[must_use]
    pub const fn has_unknown_bits(&self) -> bool {
        let extra_unknown = match self.extra_flags {
            Some(flags) => flags.bits() & !RtExtraFlags::all().bits() != 0,
            None => false,
        };
        (self.control_flags.bits() & !RtControlFlags::all().bits() != 0)
            || (self.mask1.bits() & !RtMask1::all().bits() != 0)
            || (self.mask2.bits() & !RtMask2::all().bits() != 0)
            || extra_unknown
    }

    /// Return the exact expected byte length of [`Self::fields`] for the selected
    /// verified mask bits, or `None` if [`Self::has_unknown_bits`] is `true`.
    #[must_use]
    pub fn expected_fields_len(&self) -> Option<usize> {
        if self.has_unknown_bits() {
            return None;
        }
        let float_width = if self.control_flags.contains(RtControlFlags::USE_FLOAT32) {
            4_usize
        } else {
            2_usize
        };
        let m1_floats =
            usize::try_from((self.mask1.bits() & MASK1_SCALAR_BITS).count_ones()).ok()?;
        let m2_floats =
            usize::try_from((self.mask2.bits() & MASK2_FLOAT_BITS).count_ones()).ok()?;
        let float_bytes = m1_floats.checked_add(m2_floats)?.checked_mul(float_width)?;
        let mut total = float_bytes;
        if self.mask2.contains(RtMask2::ODOMETER) {
            total = total.checked_add(4)?;
        }
        if self.mask2.contains(RtMask2::GNSS_LAT) {
            total = total.checked_add(8)?;
        }
        if self.mask2.contains(RtMask2::GNSS_LON) {
            total = total.checked_add(8)?;
        }
        if self.mask2.contains(RtMask2::GNSS_LAST_UPDATE) {
            total = total.checked_add(4)?;
        }
        Some(total)
    }

    /// Decode all selected verified scalar fields from [`Self::fields`] in ascending
    /// wire bit order.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidFlags`] if [`Self::has_unknown_bits`] is `true`,
    /// or [`DecodeError::Length`] if [`Self::fields`] is truncated or has trailing bytes.
    pub fn decode_fields(&self) -> Result<RealtimeFields, DecodeError> {
        if self.has_unknown_bits() {
            return Err(DecodeError::InvalidFlags);
        }
        let use_float32 = self.control_flags.contains(RtControlFlags::USE_FLOAT32);
        let mut input = BeReader::new(self.fields);
        let mut out = RealtimeFields::default();
        decode_mask1_fields(&mut input, self.mask1, use_float32, &mut out)?;
        decode_mask2_fields(&mut input, self.mask2, use_float32, &mut out)?;
        if !input.is_empty() {
            return Err(DecodeError::Length);
        }
        Ok(out)
    }

    /// Decode [`RtMask1::BATTERY_SOC`] directly to rounded permille (`0..=1_000`)
    /// without floating-point arithmetic or decoding unrelated scalar fields.
    ///
    /// Returns `Ok(None)` when [`RtMask1::BATTERY_SOC`] is not set in `mask1`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidFlags`] when [`Self::has_unknown_bits`] is `true`
    /// or the wire `SoC` value is negative, nonfinite, or above `1.0`.
    /// Returns [`DecodeError::Length`] when [`Self::fields`] is truncated.
    pub fn decode_battery_soc_permille(&self) -> Result<Option<u16>, DecodeError> {
        self.decode_battery_soc_scaled(
            unit_fraction_f16_bits_to_permille,
            unit_fraction_f32_bits_to_permille,
        )
    }

    /// Decode [`RtMask1::BATTERY_SOC`] directly to rounded whole percent (`0..=100`)
    /// without floating-point arithmetic or decoding unrelated scalar fields.
    ///
    /// Returns `Ok(None)` when [`RtMask1::BATTERY_SOC`] is not set in `mask1`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidFlags`] when [`Self::has_unknown_bits`] is `true`
    /// or the wire `SoC` value is negative, nonfinite, or above `1.0`.
    /// Returns [`DecodeError::Length`] when [`Self::fields`] is truncated.
    pub fn decode_battery_soc_percent(&self) -> Result<Option<u8>, DecodeError> {
        self.decode_battery_soc_scaled(
            unit_fraction_f16_bits_to_percent,
            unit_fraction_f32_bits_to_percent,
        )
    }

    fn decode_battery_soc_scaled<T>(
        &self,
        f16_decode: fn(u16) -> Option<T>,
        f32_decode: fn(u32) -> Option<T>,
    ) -> Result<Option<T>, DecodeError> {
        if self.has_unknown_bits() {
            return Err(DecodeError::InvalidFlags);
        }
        if !self.mask1.contains(RtMask1::BATTERY_SOC) {
            return Ok(None);
        }
        let use_float32 = self.control_flags.contains(RtControlFlags::USE_FLOAT32);
        let width = if use_float32 { 4_usize } else { 2_usize };
        let before_soc_mask = MASK1_SCALAR_BITS & (RtMask1::BATTERY_SOC.bits().wrapping_sub(1));
        let preceding = usize::try_from((self.mask1.bits() & before_soc_mask).count_ones())
            .map_err(|_| DecodeError::Length)?;
        let offset = preceding.checked_mul(width).ok_or(DecodeError::Length)?;
        let slice = self.fields.get(offset..).ok_or(DecodeError::Length)?;
        let mut r = BeReader::new(slice);
        let value = if use_float32 {
            f32_decode(r.read_u32()?)
        } else {
            f16_decode(r.read_u16()?)
        };
        value.map(Some).ok_or(DecodeError::InvalidFlags)
    }
}

/// Convert IEEE binary16 bits in `0.0..=1.0` to rounded permille (`0..=1_000`) using integers only.
///
/// Treats `+0.0`, `-0.0`, and subnormals as `Some(0)`. Rejects negative nonzero values,
/// values above `1.0`, infinities, and `NaN` (including `float16_auto`'s saturated `0x7fff`/`0xffff`).
#[inline]
#[must_use]
pub const fn unit_fraction_f16_bits_to_permille(bits: u16) -> Option<u16> {
    let Some(scaled) = scale_unit_fraction_f16(bits, 1_000) else {
        return None;
    };
    let [lo, hi, _, _] = scaled.to_le_bytes();
    Some(u16::from_le_bytes([lo, hi]))
}

/// Convert IEEE binary16 bits in `0.0..=1.0` to rounded whole percent (`0..=100`) using integers only.
///
/// Treats `+0.0`, `-0.0`, and subnormals as `Some(0)`. Rejects negative nonzero values,
/// values above `1.0`, infinities, and `NaN` (including `float16_auto`'s saturated `0x7fff`/`0xffff`).
#[inline]
#[must_use]
pub const fn unit_fraction_f16_bits_to_percent(bits: u16) -> Option<u8> {
    let Some(scaled) = scale_unit_fraction_f16(bits, 100) else {
        return None;
    };
    let [pct, _, _, _] = scaled.to_le_bytes();
    Some(pct)
}

#[inline]
const fn scale_unit_fraction_f16(bits: u16, scale: u32) -> Option<u32> {
    if bits == 0 || bits == 0x8000 {
        return Some(0);
    }
    if (bits >> 15) != 0 {
        return None;
    }
    let exp = (bits >> 10) & 0x1f;
    if exp == 0x1f || bits > 0x3c00 {
        return None;
    }
    if bits == 0x3c00 {
        return Some(scale);
    }
    if exp == 0 {
        // Largest binary16 subnormal is ~6.1e-5; rounds to 0 for scale <= 1_000.
        return Some(0);
    }
    let [f_lo, f_hi] = ((bits & 0x03ff) | 0x0400).to_le_bytes();
    let mantissa = u32::from_le_bytes([f_lo, f_hi, 0, 0]);
    let [e_lo, _] = exp.to_le_bytes();
    let shift = 25_u32.wrapping_sub(u32::from_le_bytes([e_lo, 0, 0, 0]));
    Some(
        mantissa
            .wrapping_mul(scale)
            .wrapping_add(1_u32 << shift.wrapping_sub(1))
            >> shift,
    )
}

/// Convert IEEE binary32 bits in `0.0..=1.0` to rounded permille (`0..=1_000`) using integers only.
///
/// Treats `+0.0`, `-0.0`, and values below `2^-11` as `Some(0)`. Rejects negative nonzero
/// values, values above `1.0`, infinities, and `NaN`. Uses pure 32-bit Thumb-1 arithmetic.
#[inline]
#[must_use]
pub const fn unit_fraction_f32_bits_to_permille(bits: u32) -> Option<u16> {
    let Some(scaled) = scale_unit_fraction_f32(bits, 1_000) else {
        return None;
    };
    let [lo, hi, _, _] = scaled.to_le_bytes();
    Some(u16::from_le_bytes([lo, hi]))
}

/// Convert IEEE binary32 bits in `0.0..=1.0` to rounded whole percent (`0..=100`) using integers only.
///
/// Treats `+0.0`, `-0.0`, and values below `2^-11` as `Some(0)`. Rejects negative nonzero
/// values, values above `1.0`, infinities, and `NaN`. Uses pure 32-bit Thumb-1 arithmetic.
#[inline]
#[must_use]
pub const fn unit_fraction_f32_bits_to_percent(bits: u32) -> Option<u8> {
    let Some(scaled) = scale_unit_fraction_f32(bits, 100) else {
        return None;
    };
    let [pct, _, _, _] = scaled.to_le_bytes();
    Some(pct)
}

#[inline]
const fn scale_unit_fraction_f32(bits: u32, scale: u32) -> Option<u32> {
    if bits == 0 || bits == 0x8000_0000 {
        return Some(0);
    }
    if (bits >> 31) != 0 {
        return None;
    }
    let exp = (bits >> 23) & 0xff;
    if exp == 0xff || bits > 0x3f80_0000 {
        return None;
    }
    if bits == 0x3f80_0000 {
        return Some(scale);
    }
    if exp < 116 {
        return Some(0);
    }
    // Keep 21 significant bits: max `mantissa * 1_000 + (1 << 30) = 3_170_892_824 < 2^32`.
    let mantissa = ((bits & 0x007f_ffff) | 0x0080_0000) >> 3;
    let shift = 147_u32.wrapping_sub(exp);
    Some(
        mantissa
            .wrapping_mul(scale)
            .wrapping_add(1_u32 << shift.wrapping_sub(1))
            >> shift,
    )
}

fn decode_mask1_fields(
    input: &mut BeReader<'_>,
    m1: RtMask1,
    use_float32: bool,
    out: &mut RealtimeFields,
) -> Result<(), DecodeError> {
    out.speed_kmh = read_opt_scalar(input, m1.contains(RtMask1::SPEED), use_float32)?;
    out.erpm = read_opt_scalar(input, m1.contains(RtMask1::ERPM), use_float32)?;
    out.current_a = read_opt_scalar(input, m1.contains(RtMask1::CURRENT), use_float32)?;
    out.dir_current_a = read_opt_scalar(input, m1.contains(RtMask1::DIR_CURRENT), use_float32)?;
    out.filt_current_a = read_opt_scalar(input, m1.contains(RtMask1::FILT_CURRENT), use_float32)?;
    out.duty_cycle = read_opt_scalar(input, m1.contains(RtMask1::DUTY_CYCLE), use_float32)?;
    out.battery_voltage_v =
        read_opt_scalar(input, m1.contains(RtMask1::BATTERY_VOLTAGE), use_float32)?;
    out.battery_current_a =
        read_opt_scalar(input, m1.contains(RtMask1::BATTERY_CURRENT), use_float32)?;
    out.battery_soc = read_opt_scalar(input, m1.contains(RtMask1::BATTERY_SOC), use_float32)?;
    out.mosfet_temp_c = read_opt_scalar(input, m1.contains(RtMask1::MOSFET_TEMP), use_float32)?;
    out.motor_temp_c = read_opt_scalar(input, m1.contains(RtMask1::MOTOR_TEMP), use_float32)?;
    out.pitch_deg = read_opt_scalar(input, m1.contains(RtMask1::PITCH), use_float32)?;
    out.balance_pitch_deg =
        read_opt_scalar(input, m1.contains(RtMask1::BALANCE_PITCH), use_float32)?;
    out.roll_deg = read_opt_scalar(input, m1.contains(RtMask1::ROLL), use_float32)?;
    out.adc_left_v = read_opt_scalar(input, m1.contains(RtMask1::ADC_LEFT), use_float32)?;
    out.adc_right_v = read_opt_scalar(input, m1.contains(RtMask1::ADC_RIGHT), use_float32)?;
    out.remote_input = read_opt_scalar(input, m1.contains(RtMask1::REMOTE_INPUT), use_float32)?;
    out.setpoint_deg = read_opt_scalar(input, m1.contains(RtMask1::SETPOINT), use_float32)?;
    out.atr_setpoint_deg = read_opt_scalar(input, m1.contains(RtMask1::ATR_SETPOINT), use_float32)?;
    out.brake_tilt_setpoint_deg = read_opt_scalar(
        input,
        m1.contains(RtMask1::BRAKE_TILT_SETPOINT),
        use_float32,
    )?;
    out.torque_tilt_setpoint_deg = read_opt_scalar(
        input,
        m1.contains(RtMask1::TORQUE_TILT_SETPOINT),
        use_float32,
    )?;
    out.turn_tilt_setpoint_deg =
        read_opt_scalar(input, m1.contains(RtMask1::TURN_TILT_SETPOINT), use_float32)?;
    out.remote_setpoint_deg =
        read_opt_scalar(input, m1.contains(RtMask1::REMOTE_SETPOINT), use_float32)?;
    out.balance_current_a =
        read_opt_scalar(input, m1.contains(RtMask1::BALANCE_CURRENT), use_float32)?;
    out.loop_frequency_hz =
        read_opt_scalar(input, m1.contains(RtMask1::LOOP_FREQUENCY), use_float32)?;
    Ok(())
}

fn decode_mask2_fields(
    input: &mut BeReader<'_>,
    m2: RtMask2,
    use_float32: bool,
    out: &mut RealtimeFields,
) -> Result<(), DecodeError> {
    out.odometer_m = if m2.contains(RtMask2::ODOMETER) {
        Some(input.read_u32()?)
    } else {
        None
    };
    out.distance_abs_m = read_opt_scalar(input, m2.contains(RtMask2::DISTANCE_ABS), use_float32)?;
    out.charging_voltage_v =
        read_opt_scalar(input, m2.contains(RtMask2::CHARGING_VOLTAGE), use_float32)?;
    out.charging_current_a =
        read_opt_scalar(input, m2.contains(RtMask2::CHARGING_CURRENT), use_float32)?;
    out.amp_hours = read_opt_scalar(input, m2.contains(RtMask2::AMP_HOURS), use_float32)?;
    out.amp_hours_charged =
        read_opt_scalar(input, m2.contains(RtMask2::AMP_HOURS_CHARGED), use_float32)?;
    out.watt_hours = read_opt_scalar(input, m2.contains(RtMask2::WATT_HOURS), use_float32)?;
    out.watt_hours_charged =
        read_opt_scalar(input, m2.contains(RtMask2::WATT_HOURS_CHARGED), use_float32)?;
    out.motor_id_a = read_opt_scalar(input, m2.contains(RtMask2::MOTOR_ID), use_float32)?;
    out.gnss_lat_deg = if m2.contains(RtMask2::GNSS_LAT) {
        Some(f64::from_bits(input.read_u64()?))
    } else {
        None
    };
    out.gnss_lon_deg = if m2.contains(RtMask2::GNSS_LON) {
        Some(f64::from_bits(input.read_u64()?))
    } else {
        None
    };
    out.gnss_altitude_m = read_opt_scalar(input, m2.contains(RtMask2::GNSS_ALTITUDE), use_float32)?;
    out.gnss_speed_kmh = read_opt_scalar(input, m2.contains(RtMask2::GNSS_SPEED), use_float32)?;
    out.gnss_accuracy_hdop =
        read_opt_scalar(input, m2.contains(RtMask2::GNSS_ACCURACY), use_float32)?;
    out.gnss_last_update_ticks = if m2.contains(RtMask2::GNSS_LAST_UPDATE) {
        Some(input.read_u32()?)
    } else {
        None
    };
    Ok(())
}

fn read_opt_scalar(
    input: &mut BeReader<'_>,
    present: bool,
    use_float32: bool,
) -> Result<Option<f32>, DecodeError> {
    if !present {
        return Ok(None);
    }
    let value = if use_float32 {
        input.read_float32_auto()?
    } else {
        decode_float16_bits(input.read_u16()?)
    };
    Ok(Some(value))
}

fn decode_float16_bits(bits: u16) -> f32 {
    let sign = u32::from(bits & 0x8000) << 16;
    let exp = u32::from((bits >> 10) & 0x1f);
    let frac = u32::from(bits & 0x03ff);
    if exp == 0 {
        if frac == 0 {
            return f32::from_bits(sign);
        }
        let mut e = 113_u32;
        let mut m = frac;
        while m & 0x0400 == 0 {
            m <<= 1;
            e = e.saturating_sub(1);
        }
        f32::from_bits(sign | (e << 23) | ((m & 0x03ff) << 13))
    } else if exp == 0x1f {
        f32::from_bits(sign | 0x7f80_0000 | (frac << 13))
    } else {
        f32::from_bits(sign | (exp.saturating_add(112) << 23) | (frac << 13))
    }
}

/// Decode the header of a `COMMAND_REALTIME_DATA` (`33`) reply following `[101, 33]`.
///
/// Unknown bits in `control_flags`, `mask1`, `mask2`, and `extra_flags` are preserved
/// so callers can detect unsupported layouts via [`RealtimeHeader::has_unknown_bits`].
///
/// # Errors
///
/// Returns [`DecodeError::Length`] when truncated or [`DecodeError::InvalidFlags`]
/// if `STATE_FLAGS` contains invalid/reserved bits.
pub fn decode_realtime_header(after_cmd: &[u8]) -> Result<RealtimeHeader<'_>, DecodeError> {
    let mut input = BeReader::new(after_cmd);
    let control_flags = RtControlFlags::from_bits_retain(input.read_u8()?);
    let mask1 = RtMask1::from_bits_retain(input.read_u32()?);
    let mask2 = RtMask2::from_bits_retain(input.read_u32()?);
    let timestamp = input.read_u32()?;
    let extra_flags = if mask1.contains(RtMask1::EXTRA_FLAGS) {
        Some(RtExtraFlags::from_bits_retain(input.read_u8()?))
    } else {
        None
    };
    let state_flags = if mask1.contains(RtMask1::STATE_FLAGS) {
        Some(StateFlags::decode(input.read_u32()?)?)
    } else {
        None
    };

    Ok(RealtimeHeader {
        control_flags,
        mask1,
        mask2,
        timestamp,
        extra_flags,
        state_flags,
        fields: input.rest(),
    })
}

/// Decode a `COMMAND_REALTIME_DATA` header from a `COMM_CUSTOM_APP_DATA` payload (`[101, 33, ...]`).
///
/// # Errors
///
/// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
#[inline]
pub fn decode_realtime_app_data(payload: &[u8]) -> Result<RealtimeHeader<'_>, DecodeError> {
    decode_realtime_header(decode_app_data_header(payload, Command::RealtimeData)?)
}

/// Decode a `COMMAND_REALTIME_DATA` header from a full VESC payload (`[36, 101, 33, ...]`).
///
/// # Errors
///
/// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
#[inline]
pub fn decode_realtime_vesc_payload(payload: &[u8]) -> Result<RealtimeHeader<'_>, DecodeError> {
    decode_realtime_header(decode_vesc_payload_header(payload, Command::RealtimeData)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{
        BeepReason, FootpadState, Mode, RunState, SetpointAdjustmentType, StateStatusBits,
        StopCondition,
    };
    use proptest::prelude::*;

    #[test]
    fn encodes_request_and_decodes_header_retaining_unknown_bits() {
        let req = RealtimeRequest {
            control_flags: RtControlFlags::USE_FLOAT32,
            mask1: RtMask1::EXTRA_FLAGS | RtMask1::STATE_FLAGS | RtMask1::SPEED,
            mask2: RtMask2::ODOMETER,
        };
        let encoded = req.encode_app_data();
        assert_eq!(encoded, [101, 33, 1, 0, 0, 0, 0x43, 0, 0, 0, 1]);
        assert_eq!(RealtimeRequest::decode_app_data(&encoded), Ok(req));

        let flags = StateFlags {
            mode: Mode::Normal,
            run_state: RunState::Ready,
            footpad: FootpadState::None,
            status: StateStatusBits::empty(),
            sat: SetpointAdjustmentType::None,
            stop_condition: StopCondition::Quickstop,
            beep_reason: BeepReason::None,
        };
        let mut reply = [0u8; 20];
        reply[0] = req.control_flags.bits() | 0x80;
        reply[1..5].copy_from_slice(&(req.mask1.bits() | (1 << 31)).to_be_bytes());
        reply[5..9].copy_from_slice(&(req.mask2.bits() | (1 << 30)).to_be_bytes());
        reply[9..13].copy_from_slice(&123_456u32.to_be_bytes());
        reply[13] = RtExtraFlags::RECORDING.bits() | 0x40;
        reply[14..18].copy_from_slice(&flags.encode().to_be_bytes());
        reply[18..20].copy_from_slice(&[0xde, 0xad]);

        let parsed = decode_realtime_header(&reply).expect("valid realtime header");
        assert!(parsed.has_unknown_bits());
        assert_eq!(parsed.control_flags.bits(), 0x81);
        assert_eq!(parsed.mask1.bits() & (1 << 31), 1 << 31);
        assert_eq!(parsed.mask2.bits() & (1 << 30), 1 << 30);
        assert_eq!(
            parsed.extra_flags.map(|f| f.bits()),
            Some(RtExtraFlags::RECORDING.bits() | 0x40)
        );
        assert_eq!(parsed.timestamp, 123_456);
        assert_eq!(parsed.state_flags, Some(flags));
        assert_eq!(parsed.fields, &[0xde, 0xad]);
    }

    #[test]
    fn preserves_unknown_selections_and_borrows_the_remaining_fields() {
        let body = [0x81, 0x80, 0, 0, 1, 0x80, 0, 0, 0, 0, 0, 0, 7, 0x81, 42];
        let header = decode_realtime_header(&body).unwrap();
        assert_eq!(header.control_flags.bits(), 0x81);
        assert_eq!(header.mask1.bits(), 0x8000_0001);
        assert_eq!(header.mask2.bits(), 0x8000_0000);
        assert_eq!(header.extra_flags.unwrap().bits(), 0x81);
        assert_eq!(header.fields, &[42]);
    }

    #[test]
    fn optional_fields_must_be_complete_in_wire_order() {
        for (mask, required) in [(0, 13), (1, 14), (2, 17), (3, 18)] {
            let mut body = [0; 18];
            body[4] = mask;
            for len in 0..required {
                assert_eq!(
                    decode_realtime_header(&body[..len]),
                    Err(DecodeError::Length)
                );
            }
            let header = decode_realtime_header(&body).unwrap();
            assert_eq!(header.fields.len(), 18 - required);
        }
    }

    proptest! {
        #[test]
        fn decode_realtime_header_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..96)) {
            let _ = decode_realtime_header(&bytes);
        }
    }
}
