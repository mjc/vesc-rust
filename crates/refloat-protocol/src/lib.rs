//! Allocation-free `no_std` wire protocol for the Refloat VESC package.
//!
//! Covers Refloat's canonical command IDs, state enums, packed 32-bit state
//! flags, package info (`COMMAND_INFO = 0`), lights/alerts control
//! (`COMMAND_LIGHTS_CONTROL = 20`, `COMMAND_ALERTS_CONTROL = 36`), external
//! Light Control Module (`COMMAND_LCM_* = 24..=29`), charging notification
//! (`COMMAND_CHARGING_STATE = 28`), and bitmask realtime telemetry
//! (`COMMAND_REALTIME_DATA = 33`, decoding verified scalar, energy, and GNSS
//! bits while failing closed on unverified reserved bits), matching
//! `lukash/refloat`.
//!
//! All modules are `#![no_std]`, `#![forbid(unsafe_code)]`, and zero-allocation,
//! so the same crate runs identically on 16 KiB Cortex-M0 LCM firmware,
//! STM32F4 VESC packages, and host tooling.
//!
//! # Examples
//!
//! ```
//! use refloat_protocol::{
//!     FootpadState, LcmFlags, LcmMotion, LcmPollReply, RefloatState,
//!     decode_lcm_poll_body, encode_lcm_poll_frame,
//! };
//!
//! const POLL: [u8; 19] = encode_lcm_poll_frame(b"ADV2_0_1_0\0");
//! assert_eq!(POLL[0], vesc_protocol::SHORT_FRAME_START);
//!
//! let flags = LcmFlags {
//!     state: RefloatState::RunningUpsideDown,
//!     footpad: FootpadState::Both,
//!     handtest: false,
//! };
//! let raw = [flags.encode(), 0, 72, 0x05, 0xdc, 0x00, 0x0a, 0x03, 0x20];
//! let LcmPollReply::Active(sample) = decode_lcm_poll_body(&raw).unwrap() else {
//!     panic!("expected active poll reply");
//! };
//! assert_eq!(sample.motion(), LcmMotion::Riding { duty: 72, inverted: true });
//! assert_eq!(sample.decivolts(), 800);
//! ```

#![no_std]
#![deny(warnings)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

/// Lights and alerts control codecs (`COMMAND_LIGHTS_CONTROL`, `COMMAND_ALERTS_CONTROL`).
pub mod control;
/// Package info codecs (`COMMAND_INFO = 0`, v1 & v2).
pub mod info;
/// External Light Control Module (`COMMAND_LCM_*`) and charging (`COMMAND_CHARGING_STATE`) codecs.
pub mod lcm;
/// Bitmask realtime telemetry request/header codecs (`COMMAND_REALTIME_DATA = 33`).
pub mod realtime;
/// Refloat runtime, compatibility, stop-condition, alert, BMS, and footpad state types.
pub mod state;

pub use control::{
    ALERTS_CONTROL_CLEAR_FATAL, AlertsControl, LightsControlMask, LightsControlRequest,
    LightsStatus,
};
pub use info::{
    Capabilities, INFO_V1_BODY_LEN, INFO_V2_BODY_LEN, InfoReply, InfoV1, InfoV2, decode_info_body,
};
pub use lcm::{
    CHARGING_STATE_FRAME_LEN, CHARGING_STATE_HEADER, CHARGING_STATE_MAGIC, ChargingState,
    Decivolts, LCM_DEVICE_INFO_APP_HEADER, LCM_DEVICE_INFO_HEADER, LCM_GET_BATTERY_APP_HEADER,
    LCM_GET_BATTERY_HEADER, LCM_LIGHT_INFO_APP_HEADER, LCM_LIGHT_INFO_HEADER, LCM_POLL_APP_HEADER,
    LCM_POLL_HEADER, LcmBrightness, LcmDeviceInfo, LcmExtension, LcmFlags, LcmGetBattery,
    LcmLightCtrl, LcmLightInfo, LcmMotion, LcmPollReply, LcmPollTelemetry, LcmSample,
    MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH, MAX_LCM_POLL_FRAME, POLL_FRAME_OVERHEAD, Percent,
    PitchDegrees, Relay, decode_charging_state_body, decode_lcm_poll_app_data,
    decode_lcm_poll_body, decode_lcm_poll_payload, encode_charging_state_frame,
    encode_lcm_device_info_app_data, encode_lcm_get_battery_app_data,
    encode_lcm_light_info_app_data, encode_lcm_poll_app_data, encode_lcm_poll_frame,
    encode_lcm_poll_reply, encode_lcm_poll_reply_frame_into, encode_lcm_poll_request_frame_into,
    write_lcm_poll_frame,
};
pub use realtime::{
    REALTIME_BATTERY_SOC_F16_REQUEST_FRAME, REALTIME_BATTERY_SOC_F32_REQUEST_FRAME,
    REALTIME_REQUEST_FRAME_LEN, REALTIME_REQUEST_LEN, RealtimeFields, RealtimeHeader,
    RealtimeRequest, RtControlFlags, RtExtraFlags, RtMask1, RtMask2, decode_realtime_app_data,
    decode_realtime_header, decode_realtime_vesc_payload,
};
pub use state::{
    AlertId, AlertType, BeepReason, BmsFaultCode, FootpadState, HapticFeedbackType, Mode,
    RefloatState, RunState, SetpointAdjustmentType, StateFlags, StateStatusBits, StopCondition,
};

use vesc_protocol::comm::COMM_CUSTOM_APP_DATA;

/// Refloat package interface ID inside `COMM_CUSTOM_APP_DATA` (`101`).
pub const PACKAGE_ID: u8 = 101;

/// Why a Refloat wire packet or payload was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Packet body is truncated or has an invalid length.
    Length,
    /// Packet does not begin with Refloat's expected VESC / `[PACKAGE_ID, command]` prefix.
    Header,
    /// Reserved flag bit is set or a wire enum nibble/byte is unknown.
    InvalidFlags,
    /// Duty, pitch or inversion is inconsistent with the reported state.
    InvalidMotionLevel,
    /// Pack voltage is outside `1..=i16::MAX` decivolts.
    InvalidVoltage,
    /// One of the brightness percentages exceeds `100%`.
    InvalidBrightness,
    /// `COMMAND_CHARGING_STATE` magic byte was not `151` or active flag was not `0`/`1`.
    InvalidChargingHeader,
    /// Unsupported protocol version or unknown control opcode.
    UnsupportedVersion,
}

impl core::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Length => "truncated or malformed Refloat payload length",
            Self::Header => "invalid Refloat package/command header",
            Self::InvalidFlags => "invalid or reserved Refloat flags",
            Self::InvalidMotionLevel => "Refloat duty or pitch value out of range",
            Self::InvalidVoltage => "Refloat pack voltage outside 1..=32767 decivolts",
            Self::InvalidBrightness => "Refloat brightness percentage exceeds 100%",
            Self::InvalidChargingHeader => "invalid Refloat charging state magic or active flag",
            Self::UnsupportedVersion => "unsupported Refloat command version or opcode",
        })
    }
}

impl core::error::Error for DecodeError {}

impl From<vesc_protocol::CursorError> for DecodeError {
    fn from(_: vesc_protocol::CursorError) -> Self {
        Self::Length
    }
}

impl From<vesc_protocol::UnknownWireId> for DecodeError {
    fn from(_: vesc_protocol::UnknownWireId) -> Self {
        Self::InvalidFlags
    }
}

fn trim_nul(bytes: &[u8]) -> &[u8] {
    bytes.split(|&byte| byte == 0).next().unwrap_or_default()
}

/// Why encoding a Refloat wire message failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncodeError {
    /// Destination slice is smaller than the encoded wire representation.
    BufferTooSmall {
        /// Exact byte length required.
        required: usize,
        /// Byte length supplied by the caller.
        available: usize,
    },
    /// Firmware/device name exceeded the protocol or short-frame length limit.
    InvalidName,
}

impl core::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::BufferTooSmall {
                required,
                available,
            } => write!(
                f,
                "Refloat encode buffer too small: need {required} bytes, got {available}"
            ),
            Self::InvalidName => f.write_str("Refloat device name exceeds maximum length"),
        }
    }
}

impl core::error::Error for EncodeError {}
vesc_protocol::wire_enum! {
    /// Refloat custom app-data command IDs (`lukash/refloat` `src/main.c`, `src/lcm.h`, `src/charging.h`).
    pub enum Command {
        /// Version and package metadata (`COMMAND_INFO = 0`).
        Info = 0,
        /// Legacy realtime data (`COMMAND_GET_RTDATA = 1`).
        GetRtData = 1,
        /// Runtime tuning without EEPROM persistence (`COMMAND_RT_TUNE = 2`).
        RtTune = 2,
        /// Reset runtime tune to defaults (`COMMAND_TUNE_DEFAULTS = 3`).
        TuneDefaults = 3,
        /// Save configuration to EEPROM (`COMMAND_CFG_SAVE = 4`).
        CfgSave = 4,
        /// Restore configuration from EEPROM (`COMMAND_CFG_RESTORE = 5`).
        CfgRestore = 5,
        /// Runtime startup/misc tuning (`COMMAND_TUNE_OTHER = 6`).
        TuneOther = 6,
        /// Booster configuration (`COMMAND_BOOSTER = 8`).
        Booster = 8,
        /// Print verbose diagnostics (`COMMAND_PRINT_INFO = 9`).
        PrintInfo = 9,
        /// Compact all-data snapshot (`COMMAND_GET_ALLDATA = 10`).
        GetAllData = 10,
        /// Experimental tuning payload (`COMMAND_EXPERIMENT = 11`).
        Experiment = 11,
        /// Lock/unlock board (`COMMAND_LOCK = 12`).
        Lock = 12,
        /// Toggle limited-current handtest mode (`COMMAND_HANDTEST = 13`).
        Handtest = 13,
        /// Runtime tiltback tuning (`COMMAND_TUNE_TILT = 14`).
        TuneTilt = 14,
        /// Remote input control (`COMMAND_REMOTE = 15`).
        Remote = 15,
        /// Light control (`COMMAND_LIGHTS_CONTROL = 20`).
        LightsControl = 20,
        /// Flywheel mode control (`COMMAND_FLYWHEEL = 22`).
        Flywheel = 22,
        /// External LCM periodic telemetry poll (`COMMAND_LCM_POLL = 24`).
        LcmPoll = 24,
        /// External LCM lighting info query (`COMMAND_LCM_LIGHT_INFO = 25`).
        LcmLightInfo = 25,
        /// External LCM lighting control command (`COMMAND_LCM_LIGHT_CTRL = 26`).
        LcmLightCtrl = 26,
        /// External LCM device/firmware info query (`COMMAND_LCM_DEVICE_INFO = 27`).
        LcmDeviceInfo = 27,
        /// External LCM charger status notification (`COMMAND_CHARGING_STATE = 28`).
        ChargingState = 28,
        /// External LCM battery query (`COMMAND_LCM_GET_BATTERY = 29`).
        LcmGetBattery = 29,
        /// Internal dynamic realtime telemetry (`COMMAND_REALTIME_DATA_INTERNAL = 31`).
        RealtimeDataInternal = 31,
        /// Internal dynamic realtime field ID discovery (`COMMAND_REALTIME_DATA_INTERNAL_IDS = 32`).
        RealtimeDataInternalIds = 32,
        /// Public bitmask realtime telemetry (`COMMAND_REALTIME_DATA = 33`).
        RealtimeData = 33,
        /// Active alert list (`COMMAND_ALERTS_LIST = 35`).
        AlertsList = 35,
        /// Alert control (`COMMAND_ALERTS_CONTROL = 36`).
        AlertsControl = 36,
        /// Data recorder control (`COMMAND_DATA_RECORD = 41`).
        DataRecord = 41,
        /// Data recorder header response (`COMMAND_DATA_RECORD_HEADER = 42`).
        DataRecordHeader = 42,
        /// Data recorder sample-data response (`COMMAND_DATA_RECORD_DATA = 43`).
        DataRecordData = 43,
        /// Reserved external LCM debug command (`COMMAND_LCM_DEBUG = 99`).
        LcmDebug = 99,
    }
}

/// Strip `[PACKAGE_ID, cmd]` from a `COMM_CUSTOM_APP_DATA` payload (without leading `36`).
///
/// # Errors
///
/// Returns [`DecodeError::Header`] if `payload` does not start with `[101, cmd.id()]`.
#[inline]
pub fn decode_app_data_header(payload: &[u8], cmd: Command) -> Result<&[u8], DecodeError> {
    vesc_protocol::app_data::parse_app_data_header(payload, PACKAGE_ID, cmd.id())
        .map_err(|_| DecodeError::Header)
}

/// Strip `[COMM_CUSTOM_APP_DATA, PACKAGE_ID, cmd]` from a full VESC payload.
///
/// # Errors
///
/// Returns [`DecodeError::Header`] if `payload` does not start with `[36, 101, cmd.id()]`.
#[inline]
pub fn decode_vesc_payload_header(payload: &[u8], cmd: Command) -> Result<&[u8], DecodeError> {
    let [COMM_CUSTOM_APP_DATA, app_data @ ..] = payload else {
        return Err(DecodeError::Header);
    };
    decode_app_data_header(app_data, cmd)
}

/// Alias for [`decode_app_data_header`].
///
/// # Errors
///
/// Returns [`DecodeError::Header`] if `payload` does not start with `[101, cmd.id()]`.
#[inline]
pub fn strip_app_data_header(payload: &[u8], cmd: Command) -> Result<&[u8], DecodeError> {
    decode_app_data_header(payload, cmd)
}

/// Check that `out` can hold `required` bytes before writing anything.
#[inline]
pub(crate) const fn check_capacity(required: usize, out_len: usize) -> Result<(), EncodeError> {
    if out_len < required {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out_len,
        });
    }
    Ok(())
}

/// Copy a fixed-size `COMM_CUSTOM_APP_DATA` payload into `out`.
#[inline]
pub(crate) fn encode_fixed_app_data_into<const N: usize>(
    app_data: &[u8; N],
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    check_capacity(N, out.len())?;
    let mut w = vesc_protocol::BeWriter::new(out);
    let _ = w.write_bytes(app_data);
    Ok(w.written())
}

/// Write a fixed-size `COMM_CUSTOM_APP_DATA` payload into a sealed short VESC frame.
#[inline]
pub(crate) fn encode_fixed_frame_into<const N: usize>(
    app_data: &[u8; N],
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    let app_data_len = 1_usize.saturating_add(N);
    let required = app_data_len.saturating_add(vesc_protocol::SHORT_FRAME_OVERHEAD);
    check_capacity(required, out.len())?;
    let Some(payload) = out.get_mut(2..2_usize.saturating_add(app_data_len)) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    let mut w = vesc_protocol::BeWriter::new(payload);
    let _ = w.write_u8(COMM_CUSTOM_APP_DATA);
    let _ = w.write_bytes(app_data);
    seal_frame_with_app_data(out, app_data_len)
}

/// Seal `app_data_len` bytes starting at `out[2..2 + app_data_len]` into a short VESC frame.
#[inline]
pub(crate) fn seal_frame_with_app_data(
    out: &mut [u8],
    app_data_len: usize,
) -> Result<usize, EncodeError> {
    let required = app_data_len.saturating_add(vesc_protocol::SHORT_FRAME_OVERHEAD);
    let Some(frame) = out.get_mut(..required) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    if !vesc_protocol::seal_short_frame(frame) {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    }
    Ok(required)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_helpers_validate_both_layers() {
        assert_eq!(
            decode_app_data_header(&[101, 24, 9, 8], Command::LcmPoll),
            Ok(&[9, 8][..])
        );
        assert_eq!(
            decode_app_data_header(&[100, 24, 9], Command::LcmPoll),
            Err(DecodeError::Header)
        );
        assert_eq!(
            decode_vesc_payload_header(&[36, 101, 24, 7], Command::LcmPoll),
            Ok(&[7][..])
        );
        assert_eq!(
            decode_vesc_payload_header(&[4, 101, 24, 7], Command::LcmPoll),
            Err(DecodeError::Header)
        );
        assert_eq!(
            strip_app_data_header(&[101, 28], Command::ChargingState),
            Ok(&[][..])
        );
    }
}
