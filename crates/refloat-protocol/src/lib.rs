//! Allocation-free `no_std` wire protocol for the Refloat VESC package.
//!
//! Covers Refloat's canonical command IDs, state enums, packed 32-bit state
//! flags, package info (`COMMAND_INFO = 0`), lights/alerts control
//! (`COMMAND_LIGHTS_CONTROL = 20`, `COMMAND_ALERTS_CONTROL = 36`), external
//! Light Control Module (`COMMAND_LCM_* = 24..=29`), charging notification
//! (`COMMAND_CHARGING_STATE = 28`), and bitmask realtime telemetry
//! (`COMMAND_REALTIME_DATA = 33`), matching `lukash/refloat` (`src/state.{h,c}`,
//! `src/lcm.{h,c}`, `src/charging.{h,c}`, `src/footpad_sensor.h`, `src/bms.h`,
//! `src/alert_tracker.h`, and `src/main.c`).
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
//! assert_eq!(sample.motion, LcmMotion::Riding { duty: 72, inverted: true });
//! assert_eq!(sample.decivolts, 800);
//! ```

#![no_std]
#![deny(warnings, clippy::pedantic)]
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
    LCM_POLL_HEADER, LcmBrightness, LcmDeviceInfo, LcmFlags, LcmLightCtrl, LcmLightInfo, LcmMotion,
    LcmPollReply, LcmSample, MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH, MAX_LCM_POLL_FRAME,
    decode_charging_state_body, decode_lcm_poll_body, encode_charging_state_frame,
    encode_lcm_poll_frame, encode_lcm_poll_reply, write_lcm_poll_frame,
};
pub use realtime::{
    REALTIME_REQUEST_LEN, RealtimeHeader, RealtimeRequest, RtControlFlags, RtExtraFlags, RtMask1,
    RtMask2, decode_realtime_header,
};
pub use state::{
    AlertId, AlertType, BeepReason, BmsFaultCode, FootpadState, HapticFeedbackType, Mode,
    RefloatState, RunState, SetpointAdjustmentType, StateFlags, StateStatusBits, StopCondition,
};

/// VESC `COMM_CUSTOM_APP_DATA` packet command ID (`36`).
pub const COMM_CUSTOM_APP_DATA: u8 = 36;

/// Refloat package interface ID inside `COMM_CUSTOM_APP_DATA` (`101`).
pub const PACKAGE_ID: u8 = 101;

/// Why a Refloat wire packet or payload was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Packet body is truncated or has an invalid length.
    Length,
    /// Packet does not begin with Refloat's `[PACKAGE_ID, command]` prefix.
    Header,
    /// Reserved flag bit is set or a wire enum nibble/byte is unknown.
    InvalidFlags,
    /// Duty, pitch or inversion is inconsistent with the reported state.
    InvalidMotionLevel,
    /// Pack voltage is zero or negative (`<= 0` decivolts).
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
            Self::InvalidMotionLevel => "invalid Refloat duty, pitch or inversion",
            Self::InvalidVoltage => "non-positive pack voltage",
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
pub fn strip_app_data_header(payload: &[u8], cmd: Command) -> Result<&[u8], DecodeError> {
    let prefix = [PACKAGE_ID, cmd.id()];
    payload.strip_prefix(&prefix).ok_or(DecodeError::Header)
}
