//! Refloat public bitmask realtime telemetry codecs (`COMMAND_REALTIME_DATA = 33`,
//! `lukash/refloat` `src/main.c`).
//!
//! Scalar field offsets beyond `EXTRA_FLAGS` and `STATE_FLAGS` remain opaque
//! until verified against an authoritative Refloat revision or hardware capture.

use bitflags::bitflags;
use vesc_protocol::{BeReader, BeWriter, SHORT_FRAME_OVERHEAD};

use crate::state::StateFlags;
use crate::{
    COMM_CUSTOM_APP_DATA, Command, DecodeError, EncodeError, PACKAGE_ID, check_capacity,
    decode_app_data_header, decode_vesc_payload_header, seal_frame_with_app_data,
};

/// Exact byte length of a `COMMAND_REALTIME_DATA` app-data request (`[101, 33, ctrl, mask1(4), mask2(4)]`).
pub const REALTIME_REQUEST_LEN: usize = 11;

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
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RtMask1: u32 {
        /// `RT_MASK1_EXTRA_FLAGS` (`1 << 0`).
        const EXTRA_FLAGS = 1 << 0;
        /// `RT_MASK1_STATE_FLAGS` (`1 << 1`).
        const STATE_FLAGS = 1 << 1;
        /// `RT_MASK1_SPEED` (`1 << 6`).
        const SPEED = 1 << 6;
        /// `RT_MASK1_ERPM` (`1 << 7`).
        const ERPM = 1 << 7;
        /// `RT_MASK1_CURRENT` (`1 << 8`).
        const CURRENT = 1 << 8;
        /// `RT_MASK1_DIR_CURRENT` (`1 << 9`).
        const DIR_CURRENT = 1 << 9;
        /// `RT_MASK1_FILT_CURRENT` (`1 << 10`).
        const FILT_CURRENT = 1 << 10;
        /// `RT_MASK1_DUTY_CYCLE` (`1 << 11`).
        const DUTY_CYCLE = 1 << 11;
        /// `RT_MASK1_BATTERY_VOLTAGE` (`1 << 12`).
        const BATTERY_VOLTAGE = 1 << 12;
        /// `RT_MASK1_BATTERY_CURRENT` (`1 << 13`).
        const BATTERY_CURRENT = 1 << 13;
        /// `RT_MASK1_BATTERY_SOC` (`1 << 14`).
        const BATTERY_SOC = 1 << 14;
        /// `RT_MASK1_MOSFET_TEMP` (`1 << 15`).
        const MOSFET_TEMP = 1 << 15;
        /// `RT_MASK1_MOTOR_TEMP` (`1 << 16`).
        const MOTOR_TEMP = 1 << 16;
        /// `RT_MASK1_PITCH` (`1 << 17`).
        const PITCH = 1 << 17;
        /// `RT_MASK1_BALANCE_PITCH` (`1 << 18`).
        const BALANCE_PITCH = 1 << 18;
        /// `RT_MASK1_ROLL` (`1 << 19`).
        const ROLL = 1 << 19;
        /// `RT_MASK1_ADC_LEFT` (`1 << 20`).
        const ADC_LEFT = 1 << 20;
        /// `RT_MASK1_ADC_RIGHT` (`1 << 21`).
        const ADC_RIGHT = 1 << 21;
        /// `RT_MASK1_REMOTE_INPUT` (`1 << 22`).
        const REMOTE_INPUT = 1 << 22;
        /// `RT_MASK1_SETPOINT` (`1 << 23`).
        const SETPOINT = 1 << 23;
        /// `RT_MASK1_ATR_SETPOINT` (`1 << 24`).
        const ATR_SETPOINT = 1 << 24;
        /// `RT_MASK1_BRAKE_TILT_SETPOINT` (`1 << 25`).
        const BRAKE_TILT_SETPOINT = 1 << 25;
        /// `RT_MASK1_TORQUE_TILT_SETPOINT` (`1 << 26`).
        const TORQUE_TILT_SETPOINT = 1 << 26;
        /// `RT_MASK1_TURN_TILT_SETPOINT` (`1 << 27`).
        const TURN_TILT_SETPOINT = 1 << 27;
        /// `RT_MASK1_REMOTE_SETPOINT` (`1 << 28`).
        const REMOTE_SETPOINT = 1 << 28;
        /// `RT_MASK1_BALANCE_CURRENT` (`1 << 29`).
        const BALANCE_CURRENT = 1 << 29;
        /// `RT_MASK1_LOOP_FREQUENCY` (`1 << 30`).
        const LOOP_FREQUENCY = 1 << 30;
    }
}

bitflags! {
    /// Second 32-bit field selection bitmask (`mask2`) for `COMMAND_REALTIME_DATA` (`33`).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RtMask2: u32 {
        /// `RT_MASK2_ODOMETER` (`1 << 0`, `u32` metres).
        const ODOMETER = 1 << 0;
        /// `RT_MASK2_DISTANCE_ABS` (`1 << 1`).
        const DISTANCE_ABS = 1 << 1;
        /// `RT_MASK2_CHARGING_VOLTAGE` (`1 << 2`).
        const CHARGING_VOLTAGE = 1 << 2;
        /// `RT_MASK2_CHARGING_CURRENT` (`1 << 3`).
        const CHARGING_CURRENT = 1 << 3;
        /// `RT_MASK2_AMP_HOURS` (`1 << 4`).
        const AMP_HOURS = 1 << 4;
        /// `RT_MASK2_AMP_HOURS_CHARGED` (`1 << 5`).
        const AMP_HOURS_CHARGED = 1 << 5;
        /// `RT_MASK2_WATT_HOURS` (`1 << 6`).
        const WATT_HOURS = 1 << 6;
        /// `RT_MASK2_WATT_HOURS_CHARGED` (`1 << 7`).
        const WATT_HOURS_CHARGED = 1 << 7;
        /// `RT_MASK2_MOTOR_ID` (`1 << 8`, FOC direct-axis current).
        const MOTOR_ID = 1 << 8;
        /// `RT_MASK2_GNSS_LAT` (`1 << 9`, always `float64`).
        const GNSS_LAT = 1 << 9;
        /// `RT_MASK2_GNSS_LON` (`1 << 10`, always `float64`).
        const GNSS_LON = 1 << 10;
        /// `RT_MASK2_GNSS_ALTITUDE` (`1 << 11`).
        const GNSS_ALTITUDE = 1 << 11;
        /// `RT_MASK2_GNSS_SPEED` (`1 << 12`).
        const GNSS_SPEED = 1 << 12;
        /// `RT_MASK2_GNSS_ACCURACY` (`1 << 13`).
        const GNSS_ACCURACY = 1 << 13;
        /// `RT_MASK2_GNSS_LAST_UPDATE` (`1 << 14`, `u32`).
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

    /// Decode a 9-byte request body following `[101, 33]`, retaining unknown bits.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] when the body is not exactly 9 bytes.
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        if after_cmd.len() != 9 {
            return Err(DecodeError::Length);
        }
        let mut r = BeReader::new(after_cmd);
        let control_flags =
            RtControlFlags::from_bits_retain(r.read_u8().map_err(|_| DecodeError::Length)?);
        let mask1 = RtMask1::from_bits_retain(r.read_u32().map_err(|_| DecodeError::Length)?);
        let mask2 = RtMask2::from_bits_retain(r.read_u32().map_err(|_| DecodeError::Length)?);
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
    /// Remaining encoded fields. Check for unknown mask bits before interpreting them.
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
