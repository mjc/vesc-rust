//! External Light Control Module (`COMMAND_LCM_* = 24..=29`) and charging
//! notification (`COMMAND_CHARGING_STATE = 28`) wire codecs
//! (`lukash/refloat` `src/lcm.{h,c}` and `src/charging.{h,c}`).

use core::num::NonZeroU16;
use vesc_protocol::{
    BeReader, BeWriter, SHORT_FRAME_OVERHEAD,
    buffer::{decode_float32_auto, decode_wire_bool, float32_auto_bits},
    seal_short_frame,
};
use vesc_units::{DeciampCurrent, DecivoltVoltage};

use crate::state::{FootpadState, RefloatState};
use crate::{
    COMM_CUSTOM_APP_DATA, Command, DecodeError, EncodeError, PACKAGE_ID, check_capacity,
    decode_app_data_header, decode_vesc_payload_header, seal_frame_with_app_data,
};

/// Maximum length of the optional NUL-terminated LCM name string (`MAX_LCM_NAME_LENGTH`).
pub const MAX_LCM_NAME_LENGTH: usize = 20;
/// Maximum length of the optional LCM relay payload (`MAX_LCM_PAYLOAD_LENGTH`).
pub const MAX_LCM_PAYLOAD_LENGTH: usize = 64;
const TELEMETRY_LEN: usize = 9;
const BRIGHTNESS_LEN: usize = 3;
/// ESC callback header and complete disabled poll reply.
pub const LCM_POLL_APP_HEADER: [u8; 2] = [PACKAGE_ID, Command::LcmPoll.id()];
/// Three-byte VESC custom app-data prefix for `COMMAND_LCM_POLL` (`[36, 101, 24]`).
pub const LCM_POLL_HEADER: [u8; 3] = [COMM_CUSTOM_APP_DATA, PACKAGE_ID, Command::LcmPoll.id()];
/// ESC callback header for `COMMAND_LCM_LIGHT_INFO` (`[101, 25]`).
pub const LCM_LIGHT_INFO_APP_HEADER: [u8; 2] = [PACKAGE_ID, Command::LcmLightInfo.id()];
/// Three-byte VESC custom app-data prefix for `COMMAND_LCM_LIGHT_INFO` (`[36, 101, 25]`).
pub const LCM_LIGHT_INFO_HEADER: [u8; 3] =
    [COMM_CUSTOM_APP_DATA, PACKAGE_ID, Command::LcmLightInfo.id()];
const LCM_LIGHT_CTRL_APP_HEADER: [u8; 2] = [PACKAGE_ID, Command::LcmLightCtrl.id()];
/// ESC callback header and complete disabled device-info reply (`[101, 27]`).
pub const LCM_DEVICE_INFO_APP_HEADER: [u8; 2] = [PACKAGE_ID, Command::LcmDeviceInfo.id()];
/// Three-byte VESC custom app-data prefix for `COMMAND_LCM_DEVICE_INFO` (`[36, 101, 27]`).
pub const LCM_DEVICE_INFO_HEADER: [u8; 3] = [
    COMM_CUSTOM_APP_DATA,
    PACKAGE_ID,
    Command::LcmDeviceInfo.id(),
];
/// ESC callback header and complete disabled battery reply (`[101, 29]`).
pub const LCM_GET_BATTERY_APP_HEADER: [u8; 2] = [PACKAGE_ID, Command::LcmGetBattery.id()];
/// Three-byte VESC custom app-data prefix for `COMMAND_LCM_GET_BATTERY` (`[36, 101, 29]`).
pub const LCM_GET_BATTERY_HEADER: [u8; 3] = [
    COMM_CUSTOM_APP_DATA,
    PACKAGE_ID,
    Command::LcmGetBattery.id(),
];
/// Three-byte VESC custom app-data prefix for `COMMAND_CHARGING_STATE` (`[36, 101, 28]`).
pub const CHARGING_STATE_HEADER: [u8; 3] = [
    COMM_CUSTOM_APP_DATA,
    PACKAGE_ID,
    Command::ChargingState.id(),
];
/// Fixed framing + `[36, 101, 24]` overhead for a short-VESC `COMMAND_LCM_POLL` frame (`8`).
pub const POLL_FRAME_OVERHEAD: usize = SHORT_FRAME_OVERHEAD + LCM_POLL_HEADER.len();
/// Maximum short-VESC frame length for a Refloat `COMMAND_LCM_POLL` reply
/// (`5` framing + `3` header + `9` telemetry + `3` brightness + `64` relay = `84`).
pub const MAX_LCM_POLL_FRAME: usize =
    POLL_FRAME_OVERHEAD + TELEMETRY_LEN + BRIGHTNESS_LEN + MAX_LCM_PAYLOAD_LENGTH;
/// Magic byte required in `COMMAND_CHARGING_STATE` (`28`) packets.
pub const CHARGING_STATE_MAGIC: u8 = 151;
/// Exact short-VESC frame length for `COMMAND_CHARGING_STATE` (`5` framing + `3` header + `6` body = `14`).
pub const CHARGING_STATE_FRAME_LEN: usize = SHORT_FRAME_OVERHEAD + CHARGING_STATE_HEADER.len() + 6;

/// Maximum absolute duty cycle percentage allowed in riding poll replies.
pub const MAX_RIDING_DUTY_PCT: u8 = 100;
/// Maximum absolute pitch angle (degrees) allowed in parked poll replies.
pub const MAX_PARKED_PITCH_DEG: u8 = 180;
/// Maximum brightness percentage allowed in LCM brightness triplets.
pub const MAX_BRIGHTNESS_PCT: u8 = 100;

/// Validated percentage in `0..=100`.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Percent(u8);

impl Percent {
    /// Minimum valid percentage (`0`).
    pub const MIN: Self = Self(0);
    /// Maximum valid percentage (`100`).
    pub const MAX: Self = Self(100);

    /// Construct a percentage if `raw <= 100`.
    #[inline]
    #[must_use]
    pub const fn try_new(raw: u8) -> Option<Self> {
        if raw <= Self::MAX.0 {
            Some(Self(raw))
        } else {
            None
        }
    }

    /// Return the underlying value (`0..=100`).
    #[inline]
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl From<Percent> for u8 {
    #[inline]
    fn from(value: Percent) -> Self {
        value.0
    }
}

impl TryFrom<u8> for Percent {
    type Error = DecodeError;

    #[inline]
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Self::try_new(value).ok_or(DecodeError::InvalidBrightness)
    }
}

/// Validated positive LCM pack voltage in tenths of a volt (`1..=i16::MAX`).
///
/// Charging-state notifications retain separate signed `i16` wire semantics.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Decivolts(NonZeroU16);

impl Decivolts {
    /// Maximum wire value representable in Refloat's signed 16-bit telemetry field (`32767`).
    pub const MAX_RAW: u16 = i16::MAX.cast_unsigned();
    /// Minimum valid pack voltage (`1` dV = `0.1` V).
    pub const MIN: Self = Self(NonZeroU16::MIN);
    /// Maximum valid pack voltage (`32767` dV = `3276.7` V).
    pub const MAX: Self = Self(NonZeroU16::MIN.saturating_add(Self::MAX_RAW.saturating_sub(1)));

    /// Construct a validated pack voltage if `1 <= raw <= i16::MAX`.
    #[inline]
    #[must_use]
    pub const fn try_new(raw: u16) -> Option<Self> {
        if raw == 0 || raw > Self::MAX_RAW {
            return None;
        }
        match NonZeroU16::new(raw) {
            Some(nz) => Some(Self(nz)),
            None => None,
        }
    }

    /// Construct from Refloat's signed big-endian wire `i16`, rejecting zero and negative values.
    #[inline]
    #[must_use]
    pub const fn from_wire_i16(raw: i16) -> Option<Self> {
        if raw <= 0 {
            return None;
        }
        Self::try_new(raw.cast_unsigned())
    }

    /// Return the underlying voltage in tenths of a volt (`1..=32767`).
    #[inline]
    #[must_use]
    pub const fn get(self) -> u16 {
        self.0.get()
    }

    /// Return the underlying [`NonZeroU16`].
    #[inline]
    #[must_use]
    pub const fn as_non_zero(self) -> NonZeroU16 {
        self.0
    }

    /// Return big-endian wire bytes.
    #[inline]
    #[must_use]
    pub const fn to_be_bytes(self) -> [u8; 2] {
        self.0.get().to_be_bytes()
    }

    /// Convert this validated pack voltage to a signed [`DecivoltVoltage`].
    #[inline]
    #[must_use]
    pub const fn as_decivolt_voltage(self) -> DecivoltVoltage {
        DecivoltVoltage::from_decivolts(self.0.get().cast_signed())
    }
}

impl From<Decivolts> for u16 {
    #[inline]
    fn from(value: Decivolts) -> Self {
        value.get()
    }
}

impl From<Decivolts> for DecivoltVoltage {
    #[inline]
    fn from(value: Decivolts) -> Self {
        value.as_decivolt_voltage()
    }
}

impl TryFrom<u16> for Decivolts {
    type Error = DecodeError;

    #[inline]
    fn try_from(value: u16) -> Result<Self, Self::Error> {
        Self::try_new(value).ok_or(DecodeError::InvalidVoltage)
    }
}

impl TryFrom<DecivoltVoltage> for Decivolts {
    type Error = DecodeError;

    #[inline]
    fn try_from(value: DecivoltVoltage) -> Result<Self, Self::Error> {
        Self::from_wire_i16(value.as_decivolts()).ok_or(DecodeError::InvalidVoltage)
    }
}

/// Validated absolute parked pitch angle in degrees (`0..=180`).
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PitchDegrees(u8);

impl PitchDegrees {
    /// Minimum valid pitch angle (`0`).
    pub const MIN: Self = Self(0);
    /// Maximum valid pitch angle (`180`).
    pub const MAX: Self = Self(MAX_PARKED_PITCH_DEG);

    /// Construct a pitch angle if `raw <= 180`.
    #[inline]
    #[must_use]
    pub const fn try_new(raw: u8) -> Option<Self> {
        if raw <= Self::MAX.0 {
            Some(Self(raw))
        } else {
            None
        }
    }

    /// Return the underlying angle in degrees (`0..=180`).
    #[inline]
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl From<PitchDegrees> for u8 {
    #[inline]
    fn from(value: PitchDegrees) -> Self {
        value.0
    }
}

impl TryFrom<u8> for PitchDegrees {
    type Error = DecodeError;

    #[inline]
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Self::try_new(value).ok_or(DecodeError::InvalidMotionLevel)
    }
}

/// Opaque borrowed LCM relay payload bounded to [`MAX_LCM_PAYLOAD_LENGTH`] (`64`) bytes.
///
/// Relay bytes are never interpreted as local commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Relay<'a>(&'a [u8]);

impl<'a> Relay<'a> {
    /// Empty relay payload.
    pub const EMPTY: Self = Self(&[]);

    /// Borrow `bytes` as a relay payload if `bytes.len() <= 64`.
    #[inline]
    #[must_use]
    pub const fn try_new(bytes: &'a [u8]) -> Option<Self> {
        if bytes.len() <= MAX_LCM_PAYLOAD_LENGTH {
            Some(Self(bytes))
        } else {
            None
        }
    }

    /// Borrow the underlying opaque byte slice.
    #[inline]
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8] {
        self.0
    }

    /// Return the number of relay bytes (`0..=64`).
    #[inline]
    #[must_use]
    pub const fn len(self) -> usize {
        self.0.len()
    }

    /// Return `true` when there are no relay bytes.
    #[inline]
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0.is_empty()
    }
}

impl Default for Relay<'_> {
    fn default() -> Self {
        Self::EMPTY
    }
}

/// Parsed and validated `flags` byte from a `COMMAND_LCM_POLL` reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmFlags {
    /// Decoded 4-bit Refloat compatibility state (`0..=15`).
    pub state: RefloatState,
    /// Decoded 2-bit footpad sensor contact state (`0..=3`).
    pub footpad: FootpadState,
    /// Handtest flag bit (`0x80`).
    pub handtest: bool,
}

impl LcmFlags {
    const STATE_MASK: u8 = 0x0f;
    const PADS_SHIFT: u8 = 4;
    const PADS_MASK: u8 = 0b11;
    const FLAG_RESERVED: u8 = 1 << 6;
    const FLAG_HANDTEST: u8 = 1 << 7;

    /// Parse a raw `flags` byte, rejecting frames with the reserved bit (`0x40`) set.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidFlags`] if the reserved bit is set.
    #[inline]
    pub fn parse(raw: u8) -> Result<Self, DecodeError> {
        if raw & Self::FLAG_RESERVED != 0 {
            return Err(DecodeError::InvalidFlags);
        }
        Ok(Self {
            state: RefloatState::try_from(raw & Self::STATE_MASK)?,
            footpad: FootpadState::try_from((raw >> Self::PADS_SHIFT) & Self::PADS_MASK)?,
            handtest: raw & Self::FLAG_HANDTEST != 0,
        })
    }

    /// Encode these flags back into the wire `flags` byte.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u8 {
        self.state.id()
            | (self.footpad.id() << Self::PADS_SHIFT)
            | vesc_protocol::buffer::flag_if(self.handtest, Self::FLAG_HANDTEST)
    }

    /// Two-bit footpad contact mask (`0..=3`).
    #[inline]
    #[must_use]
    pub const fn pads_bits(self) -> u8 {
        self.footpad.id()
    }
}

/// Meaning of the state-dependent `level` byte in a `COMMAND_LCM_POLL` reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcmMotion {
    /// Stopped, faulted, startup, charging, or disabled.
    Parked {
        /// Absolute pitch in degrees (`0..=180`), or `0` when lift detection is disabled.
        pitch: u8,
    },
    /// Actively balancing (`Running`, `RunningTiltback`, `RunningWheelslip`,
    /// `RunningUpsideDown`, or `RunningFlywheel`).
    Riding {
        /// Absolute motor duty in percent (`0..=100`).
        duty: u8,
        /// `true` when in darkride (`RunningUpsideDown`), reversing headlight direction.
        inverted: bool,
    },
}

impl LcmMotion {
    /// Interpret the state-dependent `level` byte for `state`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidMotionLevel`] when a riding duty exceeds
    /// `100%` or a parked pitch exceeds `180°`.
    #[inline]
    pub const fn decode(state: RefloatState, level: u8) -> Result<Self, DecodeError> {
        if state.is_riding() {
            match Percent::try_new(level) {
                Some(duty) => Ok(Self::Riding {
                    duty: duty.get(),
                    inverted: state.is_darkride(),
                }),
                None => Err(DecodeError::InvalidMotionLevel),
            }
        } else {
            match PitchDegrees::try_new(level) {
                Some(pitch) => Ok(Self::Parked { pitch: pitch.get() }),
                None => Err(DecodeError::InvalidMotionLevel),
            }
        }
    }

    /// Return the raw wire `level` byte (`duty` when riding, `pitch` when parked).
    #[inline]
    #[must_use]
    pub const fn wire_level(self) -> u8 {
        match self {
            Self::Parked { pitch } => pitch,
            Self::Riding { duty, .. } => duty,
        }
    }
}

/// Validated Refloat brightness percentages (`0..=100` each) from `COMMAND_LCM_POLL`
/// and `COMMAND_LCM_LIGHT_INFO` / `COMMAND_LCM_LIGHT_CTRL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmBrightness {
    riding: Percent,
    idle: Percent,
    status: Percent,
}

impl LcmBrightness {
    /// Construct from already-validated percentages.
    #[inline]
    #[must_use]
    pub const fn new(riding: Percent, idle: Percent, status: Percent) -> Self {
        Self {
            riding,
            idle,
            status,
        }
    }

    /// Validate a 3-byte `[riding, idle, status]` brightness triplet.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidBrightness`] if any byte exceeds `100`.
    #[inline]
    pub const fn parse(raw: [u8; 3]) -> Result<Self, DecodeError> {
        let [riding, idle, status] = raw;
        let (Some(riding), Some(idle), Some(status)) = (
            Percent::try_new(riding),
            Percent::try_new(idle),
            Percent::try_new(status),
        ) else {
            return Err(DecodeError::InvalidBrightness);
        };
        Ok(Self {
            riding,
            idle,
            status,
        })
    }

    /// Headlight brightness while riding (`0..=100`).
    #[inline]
    #[must_use]
    pub const fn riding(self) -> Percent {
        self.riding
    }

    /// Headlight brightness while idle/parked (`0..=100`).
    #[inline]
    #[must_use]
    pub const fn idle(self) -> Percent {
        self.idle
    }

    /// Status LED bar brightness (`0..=100`).
    #[inline]
    #[must_use]
    pub const fn status(self) -> Percent {
        self.status
    }

    /// Return `[riding, idle, status]`.
    #[inline]
    #[must_use]
    pub const fn as_array(self) -> [u8; 3] {
        [self.riding.get(), self.idle.get(), self.status.get()]
    }
}

/// Optional trailing lighting and relay extension of a `COMMAND_LCM_POLL` reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcmExtension<'a> {
    /// Compact 9-byte telemetry payload without brightness or relay bytes.
    None,
    /// Extended payload containing brightness settings and optional opaque relay bytes.
    Lighting {
        /// Validated riding, idle, and status brightness percentages.
        brightness: LcmBrightness,
        /// Opaque trailing relay bytes (`0..=64`).
        relay: Relay<'a>,
    },
}

impl<'a> LcmExtension<'a> {
    /// Return the brightness settings if present.
    #[inline]
    #[must_use]
    pub const fn brightness(self) -> Option<LcmBrightness> {
        match self {
            Self::None => None,
            Self::Lighting { brightness, .. } => Some(brightness),
        }
    }

    /// Return the relay bytes (empty when [`Self::None`]).
    #[inline]
    #[must_use]
    pub const fn relay(self) -> Relay<'a> {
        match self {
            Self::None => Relay::EMPTY,
            Self::Lighting { relay, .. } => relay,
        }
    }

    /// Exact encoded byte length of this extension.
    #[inline]
    #[must_use]
    pub const fn encoded_len(self) -> usize {
        match self {
            Self::None => 0,
            Self::Lighting { relay, .. } => relay.len().saturating_add(3),
        }
    }
}

/// Thresholds below which a motor sample is treated as stationary/parked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LcmStationaryThresholds {
    /// Maximum absolute electrical speed in ERPM.
    pub max_erpm: f32,
    /// Maximum absolute battery/input current in amperes.
    pub max_current_amps: f32,
    /// Maximum absolute duty cycle ratio.
    pub max_duty_ratio: f32,
}

impl LcmStationaryThresholds {
    /// Default parked thresholds (`10 ERPM`, `1.0 A`, `0.05` duty ratio).
    pub const DEFAULT: Self = Self {
        max_erpm: 10.0,
        max_current_amps: 1.0,
        max_duty_ratio: 0.05,
    };

    fn is_valid(self) -> bool {
        self.max_erpm.is_finite()
            && self.max_erpm >= 0.0
            && self.max_current_amps.is_finite()
            && self.max_current_amps >= 0.0
            && self.max_duty_ratio.is_finite()
            && self.max_duty_ratio >= 0.0
    }
}

impl Default for LcmStationaryThresholds {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Unvalidated float motor telemetry used to construct a startup/parked [`LcmSample`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LcmMotorSample {
    /// Filtered battery/input current in amperes.
    pub input_current_amps: f32,
    /// Signed duty cycle ratio (`-1.0..=1.0`).
    pub duty_ratio: f32,
    /// Signed electrical speed in ERPM.
    pub erpm: f32,
    /// Filtered input voltage in volts.
    pub input_volts: f32,
    /// Whether firmware reports an active fault.
    pub fault_active: bool,
    /// Firmware fault wire code (`0` when healthy or unspecified).
    pub fault_wire_code: u8,
}

impl LcmMotorSample {
    /// Normalize `fault_active` and `fault_wire_code` into the wire fault byte.
    #[inline]
    #[must_use]
    pub const fn normalized_fault(self) -> u8 {
        vesc_protocol::telemetry::normalize_fault_code(self.fault_active, self.fault_wire_code)
    }

    /// Return `true` when all fields and thresholds are finite, no fault is active,
    /// and speed, current, and duty stay within `thresholds`.
    #[must_use]
    pub fn is_stationary(self, thresholds: LcmStationaryThresholds) -> bool {
        self.input_current_amps.is_finite()
            && self.duty_ratio.is_finite()
            && self.erpm.is_finite()
            && self.input_volts.is_finite()
            && thresholds.is_valid()
            && (-thresholds.max_erpm..=thresholds.max_erpm).contains(&self.erpm)
            && (-thresholds.max_current_amps..=thresholds.max_current_amps)
                .contains(&self.input_current_amps)
            && (-thresholds.max_duty_ratio..=thresholds.max_duty_ratio).contains(&self.duty_ratio)
            && self.normalized_fault() == 0
    }

    /// Build a validated [`LcmSample`] reporting [`RefloatState::FaultStartup`] when
    /// stationary and fault-free, or [`RefloatState::Startup`] otherwise.
    ///
    /// Returns `None` if any float field is non-finite or the rounded input voltage
    /// is outside [`Decivolts`] range.
    #[must_use]
    pub fn try_to_sample(
        self,
        footpad: FootpadState,
        thresholds: LcmStationaryThresholds,
    ) -> Option<LcmSample<'static>> {
        if !self.input_current_amps.is_finite()
            || !self.duty_ratio.is_finite()
            || !self.erpm.is_finite()
            || !self.input_volts.is_finite()
        {
            return None;
        }
        let voltage = Decivolts::try_new(vesc_protocol::buffer::saturating_round_f32_to_u16(
            self.input_volts * 10.0_f32,
        ))?;
        let state = if self.is_stationary(thresholds) {
            RefloatState::FaultStartup
        } else {
            RefloatState::Startup
        };
        let flags = LcmFlags {
            state,
            footpad,
            handtest: false,
        };
        let erpm = vesc_protocol::buffer::saturating_round_f32_to_i16(self.erpm);
        let input_amps =
            vesc_protocol::buffer::saturating_round_f32_to_i16(self.input_current_amps);
        LcmSample::try_new(
            flags,
            self.normalized_fault(),
            0,
            erpm,
            input_amps,
            voltage,
            LcmExtension::None,
        )
        .ok()
    }

    /// Build an active [`LcmPollReply`] using [`Self::try_to_sample`].
    #[must_use]
    pub fn try_to_poll_reply(
        self,
        footpad: FootpadState,
        thresholds: LcmStationaryThresholds,
    ) -> Option<LcmPollReply<'static>> {
        self.try_to_sample(footpad, thresholds)
            .map(LcmPollReply::Active)
    }
}

/// Validated active `COMMAND_LCM_POLL` telemetry payload.
///
/// Fields are private so `state`, `level`, derived [`Self::motion`], `voltage`,
/// and `extension` always remain round-trip valid by construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmSample<'a> {
    flags: LcmFlags,
    fault: u8,
    level: u8,
    erpm: i16,
    input_amps: i16,
    voltage: Decivolts,
    extension: LcmExtension<'a>,
}

impl<'a> LcmSample<'a> {
    /// Validate and construct an active `COMMAND_LCM_POLL` sample.
    ///
    /// Motion interpretation (duty vs pitch and darkride inversion) is derived
    /// solely from `flags.state` and `level`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidMotionLevel`] when `level` is out of bounds
    /// for `flags.state` (`> 100` riding, `> 180` parked).
    #[inline]
    pub const fn try_new(
        flags: LcmFlags,
        fault: u8,
        level: u8,
        erpm: i16,
        input_amps: i16,
        voltage: Decivolts,
        extension: LcmExtension<'a>,
    ) -> Result<Self, DecodeError> {
        if let Err(err) = LcmMotion::decode(flags.state, level) {
            return Err(err);
        }
        Ok(Self {
            flags,
            fault,
            level,
            erpm,
            input_amps,
            voltage,
            extension,
        })
    }

    /// Parsed state, footpad contact, and handtest flags.
    #[inline]
    #[must_use]
    pub const fn flags(&self) -> LcmFlags {
        self.flags
    }

    /// VESC motor controller fault code (`mc_get_fault()`).
    #[inline]
    #[must_use]
    pub const fn fault(&self) -> u8 {
        self.fault
    }

    /// Raw validated `level` byte (`duty` when riding, `pitch` when parked).
    #[inline]
    #[must_use]
    pub const fn level(&self) -> u8 {
        self.level
    }

    /// Derive the consistent [`LcmMotion`] interpretation from `flags.state` and `level`.
    #[inline]
    #[must_use]
    pub const fn motion(&self) -> LcmMotion {
        if self.flags.state.is_riding() {
            LcmMotion::Riding {
                duty: self.level,
                inverted: self.flags.state.is_darkride(),
            }
        } else {
            LcmMotion::Parked { pitch: self.level }
        }
    }

    /// Electrical RPM (`buffer_append_float16(..., 1e0)`).
    #[inline]
    #[must_use]
    pub const fn erpm(&self) -> i16 {
        self.erpm
    }

    /// Signed input battery current in whole amps (`buffer_append_float16(..., 1e0)`).
    #[inline]
    #[must_use]
    pub const fn input_amps(&self) -> i16 {
        self.input_amps
    }

    /// Validated filtered pack voltage in tenths of a volt (`1..=i16::MAX`).
    #[inline]
    #[must_use]
    pub const fn voltage(&self) -> Decivolts {
        self.voltage
    }

    /// Pack voltage in tenths of a volt (`1..=i16::MAX`).
    #[inline]
    #[must_use]
    pub const fn decivolts(&self) -> u16 {
        self.voltage.get()
    }

    /// Optional brightness and opaque relay extension.
    #[inline]
    #[must_use]
    pub const fn extension(&self) -> LcmExtension<'a> {
        self.extension
    }

    /// Optional brightness settings (`riding`, `idle`, `status`).
    #[inline]
    #[must_use]
    pub const fn brightness(&self) -> Option<LcmBrightness> {
        self.extension.brightness()
    }

    /// Optional opaque trailing relay payload (`0..=64` bytes).
    #[inline]
    #[must_use]
    pub const fn relay(&self) -> Relay<'a> {
        self.extension.relay()
    }

    /// Encoded byte length of the body after `[36, 101, 24]`.
    #[inline]
    #[must_use]
    pub const fn encoded_body_len(&self) -> usize {
        self.extension.encoded_len().saturating_add(9)
    }
}

/// Decoded reply body after the 3-byte `[36, 101, 24]` `COMMAND_LCM_POLL` prefix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcmPollReply<'a> {
    /// External light module mode is disabled in Refloat (`lcm->enabled == false`).
    Disabled,
    /// External light module mode is enabled and returned validated telemetry.
    Active(LcmSample<'a>),
}

impl LcmPollReply<'_> {
    /// Exact encoded byte length of the reply body after `[36, 101, 24]`.
    #[inline]
    #[must_use]
    pub const fn encoded_body_len(&self) -> usize {
        match self {
            Self::Disabled => 0,
            Self::Active(sample) => sample.encoded_body_len(),
        }
    }

    /// Exact ESC callback length including `[101, 24]`.
    #[inline]
    #[must_use]
    pub const fn encoded_app_data_len(&self) -> usize {
        LCM_POLL_APP_HEADER
            .len()
            .saturating_add(self.encoded_body_len())
    }

    /// Exact encoded byte length including `[36, 101, 24]`.
    #[inline]
    #[must_use]
    pub const fn encoded_len(&self) -> usize {
        LCM_POLL_HEADER
            .len()
            .saturating_add(self.encoded_body_len())
    }

    /// Exact encoded byte length of a sealed short VESC frame.
    #[inline]
    #[must_use]
    pub const fn encoded_frame_len(&self) -> usize {
        SHORT_FRAME_OVERHEAD.saturating_add(self.encoded_len())
    }
}

/// Decode the bytes immediately following `[36, 101, 24]` in a `COMMAND_LCM_POLL` reply.
///
/// # Errors
///
/// Returns [`DecodeError`] if the body is truncated, has the reserved flag bit set,
/// has out-of-range duty/pitch/brightness, exceeds the relay limit, or reports
/// non-positive pack voltage.
#[inline]
pub fn decode_lcm_poll_body(after_poll: &[u8]) -> Result<LcmPollReply<'_>, DecodeError> {
    if after_poll.is_empty() {
        return Ok(LcmPollReply::Disabled);
    }
    let (telemetry, tail) = after_poll
        .split_first_chunk::<TELEMETRY_LEN>()
        .ok_or(DecodeError::Length)?;
    let mut input = BeReader::new(telemetry);
    let flags = LcmFlags::parse(input.read_u8()?)?;
    let fault = input.read_u8()?;
    let level = input.read_u8()?;
    let erpm = input.read_i16()?;
    let input_amps = input.read_i16()?;
    let voltage = Decivolts::try_new(input.read_u16()?).ok_or(DecodeError::InvalidVoltage)?;
    let extension = if tail.is_empty() {
        LcmExtension::None
    } else {
        let lights = LcmLightCtrl::decode_body(tail)?;
        LcmExtension::Lighting {
            brightness: lights.brightness,
            relay: lights.relay,
        }
    };
    let sample = LcmSample::try_new(flags, fault, level, erpm, input_amps, voltage, extension)?;
    Ok(LcmPollReply::Active(sample))
}

/// Decode a `COMMAND_LCM_POLL` reply from a `COMM_CUSTOM_APP_DATA` payload (`[101, 24, ...]`).
///
/// # Errors
///
/// Returns [`DecodeError::Header`] or any error from [`decode_lcm_poll_body`].
#[inline]
pub fn decode_lcm_poll_app_data(payload: &[u8]) -> Result<LcmPollReply<'_>, DecodeError> {
    decode_lcm_poll_body(decode_app_data_header(payload, Command::LcmPoll)?)
}

/// Decode a `COMMAND_LCM_POLL` reply from a full VESC payload (`[36, 101, 24, ...]`).
///
/// Uses a direct slice pattern so Thumb-1 builds emit zero `memcmp` calls.
///
/// # Errors
///
/// Returns [`DecodeError::Header`] or any error from [`decode_lcm_poll_body`].
#[inline]
pub fn decode_lcm_poll_payload(payload: &[u8]) -> Result<LcmPollReply<'_>, DecodeError> {
    let [COMM_CUSTOM_APP_DATA, PACKAGE_ID, cmd, body @ ..] = payload else {
        return Err(DecodeError::Header);
    };
    if *cmd != Command::LcmPoll.id() {
        return Err(DecodeError::Header);
    }
    decode_lcm_poll_body(body)
}

/// Raw ESC poll fields after producer-specific scaling and saturation.
///
/// Use this for compatibility with firmware that can report e.g. zero voltage
/// during startup. It preserves every byte, including values rejected by
/// [`decode_lcm_poll_app_data`]. Use [`LcmSample`] for validated replies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmPollTelemetry {
    /// Packed state, footpad and handtest flags.
    pub flags: u8,
    /// Firmware fault code.
    pub fault: u8,
    /// Duty percentage or absolute pitch in degrees.
    pub level: u8,
    /// Electrical revolutions per minute.
    pub erpm: i16,
    /// Input current in whole amperes.
    pub input_amps: i16,
    /// Input voltage in tenths of a volt.
    pub decivolts: i16,
}

impl LcmPollTelemetry {
    /// Size of the callback header, telemetry and brightness, before any relay.
    pub const WITH_BRIGHTNESS_LEN: usize =
        LCM_POLL_APP_HEADER.len() + TELEMETRY_LEN + BRIGHTNESS_LEN;

    /// Pack input voltage as a typed [`DecivoltVoltage`].
    #[inline]
    #[must_use]
    pub const fn voltage(self) -> DecivoltVoltage {
        DecivoltVoltage::from_decivolts(self.decivolts)
    }

    /// Encode a compact ESC reply without lighting or relay bytes.
    #[inline]
    #[must_use]
    pub const fn to_app_data(self) -> [u8; LCM_POLL_APP_HEADER.len() + TELEMETRY_LEN] {
        let [package, command] = LCM_POLL_APP_HEADER;
        let [rh, rl] = self.erpm.to_be_bytes();
        let [ah, al] = self.input_amps.to_be_bytes();
        let [vh, vl] = self.decivolts.to_be_bytes();
        [
            package, command, self.flags, self.fault, self.level, rh, rl, ah, al, vh, vl,
        ]
    }

    /// Encode the fixed ESC reply preceding any opaque relay bytes.
    #[inline]
    #[must_use]
    pub const fn with_brightness(self, brightness: [u8; 3]) -> [u8; Self::WITH_BRIGHTNESS_LEN] {
        let mut out = [0; Self::WITH_BRIGHTNESS_LEN];
        let data = self.to_app_data();
        let (prefix, lights) = out.split_at_mut(data.len());
        prefix.copy_from_slice(&data);
        lights.copy_from_slice(&brightness);
        out
    }
}

/// Write ESC callback bytes starting with `[101, 24]`. The firmware supplies
/// `COMM_CUSTOM_APP_DATA` when it transmits the reply.
///
/// # Errors
///
/// Returns [`EncodeError::BufferTooSmall`] without modifying a short destination.
pub fn encode_lcm_poll_app_data(
    reply: &LcmPollReply<'_>,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    check_capacity(reply.encoded_app_data_len(), out.len())?;
    let mut w = BeWriter::new(out);
    match reply {
        LcmPollReply::Disabled => {
            let _ = w.write_bytes(&LCM_POLL_APP_HEADER);
        }
        LcmPollReply::Active(sample) => {
            let telemetry = LcmPollTelemetry {
                flags: sample.flags().encode(),
                fault: sample.fault(),
                level: sample.level(),
                erpm: sample.erpm(),
                input_amps: sample.input_amps(),
                decivolts: sample.decivolts().cast_signed(),
            };
            let _ = w.write_bytes(&telemetry.to_app_data());
            if let LcmExtension::Lighting { brightness, relay } = sample.extension() {
                let _ = w.write_bytes(&brightness.as_array());
                let _ = w.write_bytes(relay.as_bytes());
            }
        }
    }
    Ok(w.written())
}

/// Write a full VESC poll reply payload starting with `[36, 101, 24]`.
///
/// # Errors
///
/// Returns [`EncodeError::BufferTooSmall`] without modifying a short destination.
pub fn encode_lcm_poll_reply(
    reply: &LcmPollReply<'_>,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    let required = reply.encoded_len();
    let available = out.len();
    let Some((command, app_data)) = out.get_mut(..required).and_then(<[_]>::split_first_mut) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available,
        });
    };
    *command = COMM_CUSTOM_APP_DATA;
    encode_lcm_poll_app_data(reply, app_data)?;
    Ok(required)
}

/// Encode a `COMMAND_LCM_POLL` reply as a sealed short VESC frame into `out`.
///
/// Checks [`LcmPollReply::encoded_frame_len`] before writing any byte.
///
/// # Errors
///
/// Returns [`EncodeError::BufferTooSmall`] if `out.len() < reply.encoded_frame_len()`.
pub fn encode_lcm_poll_reply_frame_into(
    reply: &LcmPollReply<'_>,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    let required = reply.encoded_frame_len();
    check_capacity(required, out.len())?;
    let Some(payload) = out.get_mut(2..required.saturating_sub(3)) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    let written = encode_lcm_poll_reply(reply, payload)?;
    seal_frame_with_app_data(out, written)
}

/// Build a constant short VESC `COMMAND_LCM_POLL` (`[36, 101, 24, name...]`) frame
/// sealed with CRC-16/XMODEM and framing delimiters (`0x02 ... 0x03`).
///
/// `N` must equal `POLL_FRAME_OVERHEAD + name.len()` (`8 + name.len()`).
///
/// # Panics
///
/// Use in a `const` initializer. An invalid length or a name longer than
/// [`MAX_LCM_NAME_LENGTH`] causes a panic. For runtime input use
/// [`write_lcm_poll_frame`].
#[must_use]
pub const fn encode_lcm_poll_frame<const N: usize>(name: &[u8]) -> [u8; N] {
    let mut frame = [0; N];
    assert!(
        write_lcm_poll_frame(name, &mut frame),
        "invalid LCM name or frame length"
    );
    frame
}

/// Write a poll frame into an exact-sized UART buffer. Returns `false`
/// without writing if the name exceeds 20 bytes (including any NUL) or
/// the buffer length differs from `POLL_FRAME_OVERHEAD + name.len()`.
#[must_use]
pub const fn write_lcm_poll_frame(name: &[u8], frame: &mut [u8]) -> bool {
    let [_, _, comm, package, cmd, id @ .., _, _, _] = frame else {
        return false;
    };
    if id.len() != name.len() || id.len() > MAX_LCM_NAME_LENGTH {
        return false;
    }
    [*comm, *package, *cmd] = LCM_POLL_HEADER;
    id.copy_from_slice(name);
    seal_short_frame(frame)
}

/// Encode a `COMMAND_LCM_POLL` request frame with an optional device name into `out`.
///
/// # Errors
///
/// Returns [`EncodeError::InvalidName`] if `name.len() > MAX_LCM_NAME_LENGTH`, or
/// [`EncodeError::BufferTooSmall`] if `out.len() < POLL_FRAME_OVERHEAD + name.len()`.
pub fn encode_lcm_poll_request_frame_into(
    name: &[u8],
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    if name.len() > MAX_LCM_NAME_LENGTH {
        return Err(EncodeError::InvalidName);
    }
    let required = POLL_FRAME_OVERHEAD.saturating_add(name.len());
    check_capacity(required, out.len())?;
    let Some(frame) = out.get_mut(..required) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    if !write_lcm_poll_frame(name, frame) {
        return Err(EncodeError::InvalidName);
    }
    Ok(required)
}

fn encode_app_data_from_body(
    header: [u8; 2],
    required_body_len: usize,
    out: &mut [u8],
    write_body: impl FnOnce(&mut [u8]) -> Result<usize, EncodeError>,
) -> Result<usize, EncodeError> {
    let required = header.len().saturating_add(required_body_len);
    check_capacity(required, out.len())?;
    let Some((hdr, body)) = out
        .get_mut(..required)
        .and_then(|dst| dst.split_at_mut_checked(header.len()))
    else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    let written = write_body(body)?;
    hdr.copy_from_slice(&header);
    Ok(header.len().saturating_add(written))
}

fn encode_vesc_payload_from_app_data(
    required_app_data_len: usize,
    out: &mut [u8],
    write_app_data: impl FnOnce(&mut [u8]) -> Result<usize, EncodeError>,
) -> Result<usize, EncodeError> {
    let required = required_app_data_len.saturating_add(1);
    check_capacity(required, out.len())?;
    let Some((comm, app_data)) = out.get_mut(..required).and_then(<[_]>::split_first_mut) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    let written = write_app_data(app_data)?;
    *comm = COMM_CUSTOM_APP_DATA;
    Ok(written.saturating_add(1))
}

fn encode_frame_from_vesc_payload(
    required_vesc_len: usize,
    out: &mut [u8],
    write_vesc: impl FnOnce(&mut [u8]) -> Result<usize, EncodeError>,
) -> Result<usize, EncodeError> {
    let required = SHORT_FRAME_OVERHEAD.saturating_add(required_vesc_len);
    check_capacity(required, out.len())?;
    let Some(payload) = out.get_mut(2..required.saturating_sub(3)) else {
        return Err(EncodeError::BufferTooSmall {
            required,
            available: out.len(),
        });
    };
    let written = write_vesc(payload)?;
    seal_frame_with_app_data(out, written)
}

/// Decoded `COMMAND_LCM_LIGHT_INFO` (`25`) reply body (after `[101, 25]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcmLightInfo {
    /// External light module mode is disabled (`type == 0`).
    Disabled,
    /// External light module mode is enabled (`type == 3`) with brightness settings.
    External {
        /// Configured riding/idle/status brightness percentages.
        brightness: LcmBrightness,
    },
}

impl LcmLightInfo {
    /// Encoded body length of the verified minimal representation (`1` for disabled, `4` for external).
    #[inline]
    #[must_use]
    pub const fn encoded_body_len(self) -> usize {
        match self {
            Self::Disabled => 1,
            Self::External { .. } => 4,
        }
    }

    /// Exact ESC callback payload length including `[101, 25]` (`3` for disabled, `6` for external).
    #[inline]
    #[must_use]
    pub const fn encoded_app_data_len(self) -> usize {
        LCM_LIGHT_INFO_APP_HEADER
            .len()
            .saturating_add(self.encoded_body_len())
    }

    /// Exact full VESC payload length including `[36, 101, 25]` (`4` for disabled, `7` for external).
    #[inline]
    #[must_use]
    pub const fn encoded_len(self) -> usize {
        LCM_LIGHT_INFO_HEADER
            .len()
            .saturating_add(self.encoded_body_len())
    }

    /// Exact encoded byte length of a sealed short VESC frame (`9` for disabled, `12` for external).
    #[inline]
    #[must_use]
    pub const fn encoded_frame_len(self) -> usize {
        SHORT_FRAME_OVERHEAD.saturating_add(self.encoded_len())
    }

    /// Encode the minimal verified body following `[101, 25]` into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out` if insufficient space remains.
    pub fn encode_body_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let required = self.encoded_body_len();
        check_capacity(required, out.len())?;
        let mut w = BeWriter::new(out);
        match self {
            Self::Disabled => {
                let _ = w.write_u8(0);
            }
            Self::External { brightness } => {
                let _ = w.write_u8(3);
                let _ = w.write_bytes(&brightness.as_array());
            }
        }
        Ok(w.written())
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload (`[101, 25, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_app_data_from_body(
            LCM_LIGHT_INFO_APP_HEADER,
            self.encoded_body_len(),
            out,
            |body| self.encode_body_into(body),
        )
    }

    /// Encode as a full VESC payload (`[36, 101, 25, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_vesc_payload_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_vesc_payload_from_app_data(self.encoded_app_data_len(), out, |app_data| {
            self.encode_app_data_into(app_data)
        })
    }

    /// Encode as a sealed short VESC frame into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_frame_from_vesc_payload(self.encoded_len(), out, |payload| {
            self.encode_vesc_payload_into(payload)
        })
    }

    /// Decode the bytes following `[101, 25]` (`lcm_light_info_response`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`], [`DecodeError::UnsupportedVersion`], or
    /// [`DecodeError::InvalidBrightness`].
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        match after_cmd {
            [0, ..] => Ok(Self::Disabled),
            [3, riding, idle, status, ..] => Ok(Self::External {
                brightness: LcmBrightness::parse([*riding, *idle, *status])?,
            }),
            [] | [3, ..] => Err(DecodeError::Length),
            _ => Err(DecodeError::UnsupportedVersion),
        }
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 25, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or any error from [`Self::decode_body`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_app_data_header(payload, Command::LcmLightInfo)?)
    }

    /// Decode from a full VESC payload (`[36, 101, 25, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or any error from [`Self::decode_body`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_vesc_payload_header(payload, Command::LcmLightInfo)?)
    }
}

/// Decoded `COMMAND_LCM_LIGHT_CTRL` (`26`) request payload (after `[101, 26]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmLightCtrl<'a> {
    /// Requested riding, idle, and status brightness percentages (`0..=100`).
    pub brightness: LcmBrightness,
    /// Optional opaque relay bytes forwarded on the next `COMMAND_LCM_POLL` reply (`0..=64`).
    pub relay: Relay<'a>,
}

impl<'a> LcmLightCtrl<'a> {
    /// Exact encoded body length (`3 + relay.len()`).
    #[inline]
    #[must_use]
    pub const fn encoded_body_len(self) -> usize {
        self.relay.len().saturating_add(3)
    }

    /// Encode the body following `[101, 26]` into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_body_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let required = self.encoded_body_len();
        check_capacity(required, out.len())?;
        let mut w = BeWriter::new(out);
        let _ = w.write_bytes(&self.brightness.as_array());
        let _ = w.write_bytes(self.relay.as_bytes());
        Ok(w.written())
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload (`[101, 26, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_app_data_from_body(
            LCM_LIGHT_CTRL_APP_HEADER,
            self.encoded_body_len(),
            out,
            |body| self.encode_body_into(body),
        )
    }

    /// Encode as a sealed short VESC frame into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let app_data_len = LCM_LIGHT_CTRL_APP_HEADER
            .len()
            .saturating_add(self.encoded_body_len());
        let vesc_len = app_data_len.saturating_add(1);
        encode_frame_from_vesc_payload(vesc_len, out, |payload| {
            encode_vesc_payload_from_app_data(app_data_len, payload, |app_data| {
                self.encode_app_data_into(app_data)
            })
        })
    }

    /// Decode the bytes following `[101, 26]` (`lcm_light_ctrl_request`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] if fewer than 3 bytes or `relay.len() > 64`,
    /// or [`DecodeError::InvalidBrightness`] if any brightness exceeds `100`.
    pub fn decode_body(after_cmd: &'a [u8]) -> Result<Self, DecodeError> {
        let Some((rgb, relay)) = after_cmd.split_first_chunk::<3>() else {
            return Err(DecodeError::Length);
        };
        let relay = Relay::try_new(relay).ok_or(DecodeError::Length)?;
        Ok(Self {
            brightness: LcmBrightness::parse(*rgb)?,
            relay,
        })
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 26, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or any error from [`Self::decode_body`].
    #[inline]
    pub fn decode_app_data(payload: &'a [u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_app_data_header(payload, Command::LcmLightCtrl)?)
    }

    /// Decode from a full VESC payload (`[36, 101, 26, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or any error from [`Self::decode_body`].
    #[inline]
    pub fn decode_vesc_payload(payload: &'a [u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_vesc_payload_header(payload, Command::LcmLightCtrl)?)
    }
}

/// Decoded `COMMAND_LCM_DEVICE_INFO` (`27`) reply body (after `[101, 27]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmDeviceInfo<'a> {
    /// Raw ASCII/UTF-8 firmware identifier bytes without trailing NUL.
    pub name_bytes: &'a [u8],
}

impl<'a> LcmDeviceInfo<'a> {
    #[inline]
    fn checked_name(self) -> Result<&'a [u8], EncodeError> {
        let trimmed = crate::trim_nul(self.name_bytes);
        if trimmed.len() >= MAX_LCM_NAME_LENGTH {
            return Err(EncodeError::InvalidName);
        }
        Ok(trimmed)
    }

    #[inline]
    const fn body_len_for_trimmed(trimmed: &[u8]) -> usize {
        if trimmed.is_empty() {
            0
        } else {
            trimmed.len().saturating_add(1)
        }
    }

    /// Encode the body following `[101, 27]` into `out`.
    ///
    /// Empty `name_bytes` (or leading NUL) encodes the empty disabled/unset body (`0` bytes).
    /// Non-empty names are trimmed at the first NUL and emitted with one trailing NUL
    /// terminator (`len + 1` bytes, max [`MAX_LCM_NAME_LENGTH`]).
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::InvalidName`] when the trimmed name is
    /// `>= MAX_LCM_NAME_LENGTH` bytes (leaving no room for the NUL terminator), or
    /// [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_body_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let trimmed = self.checked_name()?;
        let required = Self::body_len_for_trimmed(trimmed);
        check_capacity(required, out.len())?;
        if trimmed.is_empty() {
            return Ok(0);
        }
        let mut w = BeWriter::new(out);
        let _ = w.write_bytes(trimmed);
        let _ = w.write_u8(0);
        Ok(w.written())
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload (`[101, 27, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::InvalidName`] or [`EncodeError::BufferTooSmall`]
    /// without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let trimmed = self.checked_name()?;
        encode_app_data_from_body(
            LCM_DEVICE_INFO_APP_HEADER,
            Self::body_len_for_trimmed(trimmed),
            out,
            |body| {
                if trimmed.is_empty() {
                    return Ok(0);
                }
                let mut w = BeWriter::new(body);
                let _ = w.write_bytes(trimmed);
                let _ = w.write_u8(0);
                Ok(w.written())
            },
        )
    }

    /// Encode as a full VESC payload (`[36, 101, 27, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::InvalidName`] or [`EncodeError::BufferTooSmall`]
    /// without modifying `out`.
    pub fn encode_vesc_payload_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let trimmed = self.checked_name()?;
        let app_data_len = LCM_DEVICE_INFO_APP_HEADER
            .len()
            .saturating_add(Self::body_len_for_trimmed(trimmed));
        encode_vesc_payload_from_app_data(app_data_len, out, |app_data| {
            self.encode_app_data_into(app_data)
        })
    }

    /// Encode as a sealed short VESC frame into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::InvalidName`] or [`EncodeError::BufferTooSmall`]
    /// without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let trimmed = self.checked_name()?;
        let vesc_len = LCM_DEVICE_INFO_HEADER
            .len()
            .saturating_add(Self::body_len_for_trimmed(trimmed));
        encode_frame_from_vesc_payload(vesc_len, out, |payload| {
            self.encode_vesc_payload_into(payload)
        })
    }

    /// Decode the bytes following `[101, 27]` (`lcm_device_info_response`).
    ///
    /// Returns an empty slice when LCM is disabled or has not reported a name yet.
    #[must_use]
    pub fn decode(after_cmd: &'a [u8]) -> Self {
        let name = after_cmd.get(..MAX_LCM_NAME_LENGTH).unwrap_or(after_cmd);
        Self {
            name_bytes: crate::trim_nul(name),
        }
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 27, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] if `payload` does not start with `[101, 27]`.
    #[inline]
    pub fn decode_app_data(payload: &'a [u8]) -> Result<Self, DecodeError> {
        Ok(Self::decode(decode_app_data_header(
            payload,
            Command::LcmDeviceInfo,
        )?))
    }

    /// Decode from a full VESC payload (`[36, 101, 27, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] if `payload` does not start with `[36, 101, 27]`.
    #[inline]
    pub fn decode_vesc_payload(payload: &'a [u8]) -> Result<Self, DecodeError> {
        Ok(Self::decode(decode_vesc_payload_header(
            payload,
            Command::LcmDeviceInfo,
        )?))
    }

    /// Borrow the firmware identifier as UTF-8 if valid.
    #[must_use]
    pub fn as_str(&self) -> Option<&'a str> {
        core::str::from_utf8(self.name_bytes).ok()
    }
}

/// Decoded `COMMAND_LCM_GET_BATTERY` (`29`) reply body (after `[101, 29]`).
///
/// Matches Refloat's `lcm_get_battery_response()` (`[101, 29]` when disabled,
/// `[101, 29, float32_auto(fraction)]` when enabled). Non-finite floats are
/// normalized by [`float32_auto_bits`] (`NaN` to `0.0`, `±Inf` to `±f32::MAX`);
/// upstream Refloat C has undefined behavior on non-finite input.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LcmGetBattery {
    /// External light module mode is disabled (`[]`).
    Disabled,
    /// External light module mode is enabled with `float32_auto` battery fraction.
    Active(f32),
}

impl LcmGetBattery {
    /// Encoded body length following `[101, 29]` (`0` for disabled, `4` for active).
    #[inline]
    #[must_use]
    pub const fn encoded_body_len(self) -> usize {
        match self {
            Self::Disabled => 0,
            Self::Active(_) => 4,
        }
    }

    /// Exact ESC callback payload length including `[101, 29]` (`2` for disabled, `6` for active).
    #[inline]
    #[must_use]
    pub const fn encoded_app_data_len(self) -> usize {
        LCM_GET_BATTERY_APP_HEADER
            .len()
            .saturating_add(self.encoded_body_len())
    }

    /// Exact full VESC payload length including `[36, 101, 29]` (`3` for disabled, `7` for active).
    #[inline]
    #[must_use]
    pub const fn encoded_len(self) -> usize {
        LCM_GET_BATTERY_HEADER
            .len()
            .saturating_add(self.encoded_body_len())
    }

    /// Exact encoded byte length of a sealed short VESC frame (`8` for disabled, `12` for active).
    #[inline]
    #[must_use]
    pub const fn encoded_frame_len(self) -> usize {
        SHORT_FRAME_OVERHEAD.saturating_add(self.encoded_len())
    }

    /// Encode the body following `[101, 29]` into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_body_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let required = self.encoded_body_len();
        check_capacity(required, out.len())?;
        match self {
            Self::Disabled => Ok(0),
            Self::Active(fraction) => {
                let mut w = BeWriter::new(out);
                let _ = w.write_u32(float32_auto_bits(fraction));
                Ok(w.written())
            }
        }
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload (`[101, 29, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_app_data(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_app_data_from_body(
            LCM_GET_BATTERY_APP_HEADER,
            self.encoded_body_len(),
            out,
            |body| self.encode_body_into(body),
        )
    }

    /// Encode as a full VESC payload (`[36, 101, 29, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_vesc_payload(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_vesc_payload_from_app_data(self.encoded_app_data_len(), out, |app_data| {
            self.encode_app_data(app_data)
        })
    }

    /// Encode as a sealed short VESC frame into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        encode_frame_from_vesc_payload(self.encoded_len(), out, |payload| {
            self.encode_vesc_payload(payload)
        })
    }

    /// Decode the bytes following `[101, 29]` (`lcm_get_battery_response`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] when `after_cmd` is neither empty (`0` bytes)
    /// nor a single `float32_auto` (`4` bytes).
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        match after_cmd {
            [] => Ok(Self::Disabled),
            &[b0, b1, b2, b3] => Ok(Self::Active(decode_float32_auto([b0, b1, b2, b3]))),
            _ => Err(DecodeError::Length),
        }
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 29, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or [`DecodeError::Length`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_app_data_header(payload, Command::LcmGetBattery)?)
    }

    /// Decode from a full VESC payload (`[36, 101, 29, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or [`DecodeError::Length`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(decode_vesc_payload_header(payload, Command::LcmGetBattery)?)
    }

    /// Decode the body following `[101, 29]` directly to rounded permille (`0..=1_000`)
    /// without floating-point arithmetic.
    ///
    /// Returns `Ok(None)` when disabled (`[]`), `Ok(Some(permille))` when active and in `0.0..=1.0`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] for invalid length, or [`DecodeError::InvalidFlags`]
    /// when the wire float is negative, nonfinite, or above `1.0`.
    pub fn decode_body_permille(after_cmd: &[u8]) -> Result<Option<u16>, DecodeError> {
        match after_cmd {
            [] => Ok(None),
            &[b0, b1, b2, b3] => {
                let bits = u32::from_be_bytes([b0, b1, b2, b3]);
                vesc_protocol::buffer::unit_fraction_f32_bits_to_permille(bits)
                    .map(Some)
                    .ok_or(DecodeError::InvalidFlags)
            }
            _ => Err(DecodeError::Length),
        }
    }

    /// Decode the body following `[101, 29]` directly to rounded whole percent (`0..=100`)
    /// without floating-point arithmetic.
    ///
    /// Returns `Ok(None)` when disabled (`[]`), `Ok(Some(percent))` when active and in `0.0..=1.0`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] for invalid length, or [`DecodeError::InvalidFlags`]
    /// when the wire float is negative, nonfinite, or above `1.0`.
    pub fn decode_body_percent(after_cmd: &[u8]) -> Result<Option<u8>, DecodeError> {
        match after_cmd {
            [] => Ok(None),
            &[b0, b1, b2, b3] => {
                let bits = u32::from_be_bytes([b0, b1, b2, b3]);
                vesc_protocol::buffer::unit_fraction_f32_bits_to_percent(bits)
                    .map(Some)
                    .ok_or(DecodeError::InvalidFlags)
            }
            _ => Err(DecodeError::Length),
        }
    }

    /// Decode a `COMM_CUSTOM_APP_DATA` payload (`[101, 29, ...]`) directly to rounded permille.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode_app_data_permille(payload: &[u8]) -> Result<Option<u16>, DecodeError> {
        Self::decode_body_permille(decode_app_data_header(payload, Command::LcmGetBattery)?)
    }

    /// Decode a `COMM_CUSTOM_APP_DATA` payload (`[101, 29, ...]`) directly to rounded whole percent.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode_app_data_percent(payload: &[u8]) -> Result<Option<u8>, DecodeError> {
        Self::decode_body_percent(decode_app_data_header(payload, Command::LcmGetBattery)?)
    }
}

/// Decoded `COMMAND_CHARGING_STATE` (`28`) payload.
///
/// Retains signed `i16` voltage and current semantics matching Refloat's wire format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChargingState {
    /// Whether the charger is actively supplying the pack.
    pub active: bool,
    /// Measured charger/pack voltage in tenths of a volt.
    pub decivolts: i16,
    /// Measured charge current in tenths of an amp.
    pub deciamps: i16,
}

impl ChargingState {
    /// Exact byte length of the `COMMAND_CHARGING_STATE` body after `[36, 101, 28]`.
    pub const BODY_LEN: usize = 6;
    /// Exact byte length of the `COMM_CUSTOM_APP_DATA` payload (`[101, 28, ...]`).
    pub const APP_DATA_LEN: usize = 8;

    /// Charger/pack voltage as a typed [`DecivoltVoltage`].
    #[inline]
    #[must_use]
    pub const fn voltage(self) -> DecivoltVoltage {
        DecivoltVoltage::from_decivolts(self.decivolts)
    }

    /// Charge current as a typed [`DeciampCurrent`].
    #[inline]
    #[must_use]
    pub const fn current(self) -> DeciampCurrent {
        DeciampCurrent::from_deciamps(self.deciamps)
    }

    /// Encode the 6-byte body following `[36, 101, 28]`.
    #[inline]
    #[must_use]
    pub const fn encode_body(self) -> [u8; Self::BODY_LEN] {
        let [vh, vl] = self.decivolts.to_be_bytes();
        let [ch, cl] = self.deciamps.to_be_bytes();
        [
            CHARGING_STATE_MAGIC,
            if self.active { 1 } else { 0 },
            vh,
            vl,
            ch,
            cl,
        ]
    }

    /// Encode as an 8-byte `COMM_CUSTOM_APP_DATA` payload (`[101, 28, ...]`) into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 8` without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        check_capacity(Self::APP_DATA_LEN, out.len())?;
        let mut w = BeWriter::new(out);
        let _ = w.write_u8(PACKAGE_ID);
        let _ = w.write_u8(Command::ChargingState.id());
        let _ = w.write_bytes(&self.encode_body());
        Ok(w.written())
    }

    /// Encode as a sealed 14-byte short VESC frame into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 14` without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        check_capacity(CHARGING_STATE_FRAME_LEN, out.len())?;
        let frame = encode_charging_state_frame(self.active, self.decivolts, self.deciamps);
        let Some(dst) = out.get_mut(..CHARGING_STATE_FRAME_LEN) else {
            return Err(EncodeError::BufferTooSmall {
                required: CHARGING_STATE_FRAME_LEN,
                available: out.len(),
            });
        };
        dst.copy_from_slice(&frame);
        Ok(CHARGING_STATE_FRAME_LEN)
    }

    /// Decode the 6-byte body following `[36, 101, 28]`.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] or [`DecodeError::InvalidChargingHeader`].
    #[inline]
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        decode_charging_state_body(after_cmd)
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 28, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or
    /// [`DecodeError::InvalidChargingHeader`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        decode_charging_state_body(decode_app_data_header(payload, Command::ChargingState)?)
    }

    /// Decode from a full VESC payload (`[36, 101, 28, ...]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or
    /// [`DecodeError::InvalidChargingHeader`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        decode_charging_state_body(decode_vesc_payload_header(payload, Command::ChargingState)?)
    }
}

/// Encode a sealed 14-byte short VESC `COMMAND_CHARGING_STATE` (`28`) frame.
///
/// Only boards with validated charger sensing should transmit this frame.
#[must_use]
pub const fn encode_charging_state_frame(
    active: bool,
    decivolts: i16,
    deciamps: i16,
) -> [u8; CHARGING_STATE_FRAME_LEN] {
    let [vh, vl] = decivolts.to_be_bytes();
    let [ch, cl] = deciamps.to_be_bytes();
    let [h0, h1, h2] = CHARGING_STATE_HEADER;
    let mut out = [
        0,
        0,
        h0,
        h1,
        h2,
        CHARGING_STATE_MAGIC,
        if active { 1 } else { 0 },
        vh,
        vl,
        ch,
        cl,
        0,
        0,
        0,
    ];
    // This fixed layout always has a 9-byte payload.
    let _ = seal_short_frame(&mut out);
    out
}

/// Decode the 6-byte payload following `[36, 101, 28]` in a `COMMAND_CHARGING_STATE` packet.
///
/// # Errors
///
/// Returns [`DecodeError::Length`] when shorter than 6 bytes or
/// [`DecodeError::InvalidChargingHeader`] when the magic byte is not `151`
/// or the active byte is not `0` or `1`.
#[inline]
pub fn decode_charging_state_body(after_cmd: &[u8]) -> Result<ChargingState, DecodeError> {
    let &[magic, active, vh, vl, ah, al] = after_cmd.first_chunk().ok_or(DecodeError::Length)?;
    if magic != CHARGING_STATE_MAGIC {
        return Err(DecodeError::InvalidChargingHeader);
    }
    Ok(ChargingState {
        active: decode_wire_bool(active).ok_or(DecodeError::InvalidChargingHeader)?,
        decivolts: i16::from_be_bytes([vh, vl]),
        deciamps: i16::from_be_bytes([ah, al]),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn frame_size_constants_match_wire_layout() {
        assert_eq!(POLL_FRAME_OVERHEAD, 8);
        assert_eq!(MAX_LCM_POLL_FRAME, 84);
        assert_eq!(CHARGING_STATE_FRAME_LEN, 14);
    }

    #[test]
    fn newtype_bounds_are_enforced() {
        assert_eq!(Percent::try_new(0).map(Percent::get), Some(0));
        assert_eq!(Percent::try_new(100).map(Percent::get), Some(100));
        assert_eq!(Percent::try_new(101), None);
        assert_eq!(Percent::try_new(u8::MAX), None);

        assert_eq!(PitchDegrees::try_new(0).map(PitchDegrees::get), Some(0));
        assert_eq!(PitchDegrees::try_new(180).map(PitchDegrees::get), Some(180));
        assert_eq!(PitchDegrees::try_new(181), None);
        assert_eq!(PitchDegrees::try_new(u8::MAX), None);

        assert_eq!(Decivolts::try_new(0), None);
        assert_eq!(Decivolts::try_new(1).map(Decivolts::get), Some(1));
        assert_eq!(Decivolts::try_new(32_767).map(Decivolts::get), Some(32_767));
        assert_eq!(Decivolts::try_new(32_768), None);
        assert_eq!(Decivolts::try_new(u16::MAX), None);
        assert_eq!(Decivolts::from_wire_i16(i16::MIN), None);
        assert_eq!(Decivolts::from_wire_i16(-1), None);
        assert_eq!(Decivolts::from_wire_i16(0), None);
        assert_eq!(Decivolts::from_wire_i16(1).map(Decivolts::get), Some(1));
        assert_eq!(
            Decivolts::from_wire_i16(i16::MAX).map(Decivolts::get),
            Some(32_767)
        );
        assert_eq!(Decivolts::MIN.get(), 1);
        assert_eq!(Decivolts::MAX.get(), 32_767);

        let r0 = Relay::try_new(&[]).expect("0 bytes");
        assert!(r0.is_empty());
        let r1 = Relay::try_new(&[0x42]).expect("1 byte");
        assert_eq!(r1.len(), 1);
        let r64 = Relay::try_new(&[0x55; 64]).expect("64 bytes");
        assert_eq!(r64.len(), 64);
        assert_eq!(Relay::try_new(&[0x55; 65]), None);
    }

    #[test]
    fn flags_round_trip_and_reject_reserved_bit() {
        for raw in 0u8..=u8::MAX {
            let parsed = LcmFlags::parse(raw);
            if raw & 0x40 != 0 {
                assert_eq!(parsed, Err(DecodeError::InvalidFlags));
            } else {
                let flags = parsed.expect("valid flags");
                assert_eq!(flags.encode(), raw);
                assert_eq!(flags.state.as_u8(), raw & 0x0f);
                assert_eq!(flags.pads_bits(), (raw >> 4) & 0b11);
                assert_eq!(flags.handtest, raw & 0x80 != 0);
            }
        }
    }

    #[test]
    fn motion_validates_every_state_and_boundary_level() {
        for raw_state in 0u8..16 {
            let state = RefloatState::from_nibble(raw_state).expect("valid state");
            for level in [0u8, 1, 99, 100, 101, 179, 180, 181, 255] {
                let expected = if state.is_riding() {
                    if level <= 100 {
                        Ok(LcmMotion::Riding {
                            duty: level,
                            inverted: raw_state == 4,
                        })
                    } else {
                        Err(DecodeError::InvalidMotionLevel)
                    }
                } else if level <= 180 {
                    Ok(LcmMotion::Parked { pitch: level })
                } else {
                    Err(DecodeError::InvalidMotionLevel)
                };
                assert_eq!(LcmMotion::decode(state, level), expected);
            }
        }
    }

    #[test]
    fn poll_frame_encoder_seals_with_valid_crc() {
        const EMPTY: [u8; 8] = encode_lcm_poll_frame(b"");
        const ADV2: [u8; 19] = encode_lcm_poll_frame(b"ADV2_0_1_0\0");

        assert_eq!(
            vesc_protocol::parse_short_frame(&EMPTY),
            Some(&LCM_POLL_HEADER[..])
        );
        let body = vesc_protocol::parse_short_frame(&ADV2).expect("valid short frame");
        assert_eq!(&body[..3], &LCM_POLL_HEADER);
        assert_eq!(&body[3..], b"ADV2_0_1_0\0");

        let mut buf = [0u8; 32];
        let n = encode_lcm_poll_request_frame_into(b"ADV2_0_1_0\0", &mut buf).expect("encode req");
        assert_eq!(&buf[..n], &ADV2);
        assert_eq!(
            encode_lcm_poll_request_frame_into(&[b'a'; 21], &mut buf),
            Err(EncodeError::InvalidName)
        );
        let mut tiny = [0xee; 7];
        assert_eq!(
            encode_lcm_poll_request_frame_into(b"", &mut tiny),
            Err(EncodeError::BufferTooSmall {
                required: 8,
                available: 7
            })
        );
        assert_eq!(tiny, [0xee; 7]);
    }

    #[test]
    fn runtime_poll_requires_an_exact_buffer_and_bounded_name() {
        let mut frame = [0xaa; 29];
        assert!(!write_lcm_poll_frame(&[1; 21], &mut frame));
        assert!(!write_lcm_poll_frame(&[1; 20], &mut frame));
        assert!(!write_lcm_poll_frame(b"", &mut frame[..7]));
        assert_eq!(frame, [0xaa; 29]);
        assert!(write_lcm_poll_frame(&[1; 20], &mut frame[..28]));
        assert_eq!(&frame[2..5], &[36, 101, 24]);
        assert_eq!(&frame[5..25], &[1; 20]);
    }

    #[test]
    fn poll_limits_relay_and_preserves_borrowed_bytes() {
        let mut body = [0; 9 + 3 + 65];
        body[..12].copy_from_slice(&[0xb4, 7, 100, 0xfa, 0x24, 0xff, 0xf6, 3, 32, 100, 0, 50]);
        body[12..].fill(0xa5);
        assert_eq!(decode_lcm_poll_body(&body), Err(DecodeError::Length));
        let reply = decode_lcm_poll_body(&body[..76]).unwrap();
        let LcmPollReply::Active(sample) = reply else {
            panic!("active poll")
        };
        assert_eq!(
            (sample.erpm(), sample.input_amps(), sample.decivolts()),
            (-1500, -10, 800)
        );
        assert!(core::ptr::eq(
            sample.relay().as_bytes(),
            &raw const body[12..76]
        ));
        let mut out = [0; 79];
        assert_eq!(encode_lcm_poll_reply(&reply, &mut out), Ok(79));
        assert_eq!(&out[..3], &[36, 101, 24]);
        assert_eq!(&out[3..], &body[..76]);
    }

    #[test]
    fn poll_rejects_partial_fields_and_out_of_range_values() {
        let body = [1, 0, 100, 0, 0, 0, 0, 0x7f, 0xff, 0, 0, 0];
        for len in (1..9).chain(10..12) {
            assert_eq!(decode_lcm_poll_body(&body[..len]), Err(DecodeError::Length));
        }
        for (index, byte, error) in [
            (2, 101, DecodeError::InvalidMotionLevel),
            (7, 0x80, DecodeError::InvalidVoltage),
            (9, 101, DecodeError::InvalidBrightness),
            (10, 101, DecodeError::InvalidBrightness),
            (11, 101, DecodeError::InvalidBrightness),
        ] {
            let mut invalid = body;
            invalid[index] = byte;
            assert_eq!(decode_lcm_poll_body(&invalid), Err(error));
        }
        assert_eq!(
            decode_lcm_poll_body(&[0; 9]),
            Err(DecodeError::InvalidVoltage)
        );
    }

    #[test]
    fn short_output_never_exposes_a_partial_reply() {
        let body = [1, 0, 42, 0, 0, 0, 0, 0, 1, 1, 2, 3, 4];
        let reply = decode_lcm_poll_body(&body).unwrap();
        for capacity in 0..16 {
            let mut out = [0xaa; 16];
            assert_eq!(
                encode_lcm_poll_reply(&reply, &mut out[..capacity]),
                Err(EncodeError::BufferTooSmall {
                    required: 16,
                    available: capacity
                })
            );
            assert_eq!(out, [0xaa; 16]);
        }
    }

    #[test]
    fn sample_enforces_motion_consistency_at_construction() {
        let riding_dark = LcmFlags {
            state: RefloatState::RunningUpsideDown,
            footpad: FootpadState::None,
            handtest: false,
        };
        let parked = LcmFlags {
            state: RefloatState::FaultStartup,
            footpad: FootpadState::None,
            handtest: false,
        };
        assert_eq!(
            LcmSample::try_new(
                riding_dark,
                0,
                101,
                0,
                0,
                Decivolts::MIN,
                LcmExtension::None
            ),
            Err(DecodeError::InvalidMotionLevel)
        );
        assert_eq!(
            LcmSample::try_new(parked, 0, 181, 0, 0, Decivolts::MIN, LcmExtension::None),
            Err(DecodeError::InvalidMotionLevel)
        );
        let sample =
            LcmSample::try_new(riding_dark, 0, 42, 0, 0, Decivolts::MIN, LcmExtension::None)
                .unwrap();
        assert_eq!(
            sample.motion(),
            LcmMotion::Riding {
                duty: 42,
                inverted: true
            }
        );
    }

    #[test]
    fn poll_reply_encode_and_decode_round_trip_and_relay_limits() {
        let mut buf = [0xaa; MAX_LCM_POLL_FRAME];
        let disabled_len =
            encode_lcm_poll_reply(&LcmPollReply::Disabled, &mut buf).expect("encode disabled");
        assert_eq!(&buf[..disabled_len], &LCM_POLL_HEADER);
        assert_eq!(
            decode_lcm_poll_body(&buf[3..disabled_len]),
            Ok(LcmPollReply::Disabled)
        );
        assert_eq!(
            decode_lcm_poll_payload(&buf[..disabled_len]),
            Ok(LcmPollReply::Disabled)
        );

        let brightness = LcmBrightness::parse([80, 20, 60]).expect("valid brightness");
        let voltage = Decivolts::try_new(751).expect("valid voltage");
        for relay_len in [0usize, 1, 64] {
            let relay_bytes = [0x5a; 64];
            let relay = Relay::try_new(&relay_bytes[..relay_len]).expect("valid relay");
            let sample = LcmSample::try_new(
                LcmFlags {
                    state: RefloatState::RunningUpsideDown,
                    footpad: FootpadState::Both,
                    handtest: false,
                },
                0,
                88,
                -1500,
                12,
                voltage,
                LcmExtension::Lighting { brightness, relay },
            )
            .expect("valid sample");
            let reply = LcmPollReply::Active(sample);
            let len = encode_lcm_poll_reply(&reply, &mut buf).expect("encode active");
            assert_eq!(len, reply.encoded_len());
            assert_eq!(decode_lcm_poll_body(&buf[3..len]), Ok(reply));
            assert_eq!(decode_lcm_poll_app_data(&buf[1..len]), Ok(reply));
            assert_eq!(decode_lcm_poll_payload(&buf[..len]), Ok(reply));

            let mut frame = [0u8; MAX_LCM_POLL_FRAME];
            let f_len = encode_lcm_poll_reply_frame_into(&reply, &mut frame).expect("encode frame");
            assert_eq!(f_len, reply.encoded_frame_len());
            let payload = vesc_protocol::parse_short_frame(&frame[..f_len]).expect("valid frame");
            assert_eq!(decode_lcm_poll_payload(payload), Ok(reply));

            // Buffer too small leaves destination untouched.
            let mut short = [0xcc; MAX_LCM_POLL_FRAME];
            let err = encode_lcm_poll_reply(&reply, &mut short[..len - 1]);
            assert_eq!(
                err,
                Err(EncodeError::BufferTooSmall {
                    required: len,
                    available: len - 1
                })
            );
            assert!(short.iter().all(|&b| b == 0xcc));
        }

        // 65-byte relay rejected by both direct body and full payload decoders.
        let mut over = [0u8; 3 + 9 + 3 + 65];
        over[..3].copy_from_slice(&LCM_POLL_HEADER);
        over[3] = RefloatState::Running.as_u8();
        over[5] = 50;
        over[10..12].copy_from_slice(&600u16.to_be_bytes());
        over[12..15].copy_from_slice(&[50, 20, 20]);
        assert_eq!(decode_lcm_poll_body(&over[3..]), Err(DecodeError::Length));
        assert_eq!(decode_lcm_poll_payload(&over), Err(DecodeError::Length));
    }

    #[test]
    fn light_info_ctrl_device_info_and_charging_codecs_round_trip() {
        assert_eq!(LcmLightInfo::decode_body(&[0]), Ok(LcmLightInfo::Disabled));
        let mut buf = [0u8; 96];
        let n = LcmLightInfo::Disabled
            .encode_frame_into(&mut buf)
            .expect("encode disabled");
        assert_eq!(
            LcmLightInfo::decode_vesc_payload(
                vesc_protocol::parse_short_frame(&buf[..n]).expect("valid frame")
            ),
            Ok(LcmLightInfo::Disabled)
        );

        let brightness = LcmBrightness::parse([90, 25, 60]).expect("valid brightness");
        let ext = LcmLightInfo::External { brightness };
        assert_eq!(
            LcmLightInfo::decode_body(&[3, 90, 25, 60, 0, 0, 0, 0, 0, 0]),
            Ok(ext)
        );
        let n = ext.encode_frame_into(&mut buf).expect("encode external");
        assert_eq!(
            LcmLightInfo::decode_vesc_payload(
                vesc_protocol::parse_short_frame(&buf[..n]).expect("valid frame")
            ),
            Ok(ext)
        );
        assert_eq!(
            LcmLightInfo::decode_body(&[2, 90, 25, 60]),
            Err(DecodeError::UnsupportedVersion)
        );

        let ctrl = LcmLightCtrl {
            brightness: LcmBrightness::parse([80, 15, 50]).expect("valid brightness"),
            relay: Relay::try_new(&[0x01, 0x02]).expect("valid relay"),
        };
        assert_eq!(
            LcmLightCtrl::decode_body(&[80, 15, 50, 0x01, 0x02]),
            Ok(ctrl)
        );
        let n = ctrl.encode_frame_into(&mut buf).expect("encode ctrl");
        assert_eq!(
            LcmLightCtrl::decode_vesc_payload(
                vesc_protocol::parse_short_frame(&buf[..n]).expect("valid frame")
            ),
            Ok(ctrl)
        );

        let info = LcmDeviceInfo::decode(b"ADV2_0_1_0\0extra");
        assert_eq!(info.as_str(), Some("ADV2_0_1_0"));

        let cs = ChargingState {
            active: true,
            decivolts: -10,
            deciamps: -45,
        };
        let n = cs.encode_frame_into(&mut buf).expect("encode charge");
        assert_eq!(n, CHARGING_STATE_FRAME_LEN);
        let body = vesc_protocol::parse_short_frame(&buf[..n]).expect("valid short frame");
        assert_eq!(&body[..3], &CHARGING_STATE_HEADER);
        assert_eq!(ChargingState::decode_vesc_payload(body), Ok(cs));
    }

    proptest! {
        #[test]
        fn constructed_lcm_samples_round_trip(
            state_id in 0u8..16,
            pad_id in 0u8..4,
            handtest in any::<bool>(),
            fault in any::<u8>(),
            raw_level in any::<u8>(),
            erpm in any::<i16>(),
            input_amps in any::<i16>(),
            voltage in 1u16..=32_767,
            has_ext in any::<bool>(),
            r in 0u8..=100,
            i in 0u8..=100,
            s in 0u8..=100,
            relay_vec in prop::collection::vec(any::<u8>(), 0..=64),
        ) {
            let state = RefloatState::from_nibble(state_id).expect("state");
            let max_level = if state.is_riding() { 100 } else { 180 };
            let level = raw_level % (max_level + 1);
            let flags = LcmFlags {
                state,
                footpad: FootpadState::from_wire_id(pad_id).expect("pad"),
                handtest,
            };
            let ext = if has_ext {
                LcmExtension::Lighting {
                    brightness: LcmBrightness::parse([r, i, s]).expect("brightness"),
                    relay: Relay::try_new(&relay_vec).expect("relay"),
                }
            } else {
                LcmExtension::None
            };
            let sample = LcmSample::try_new(
                flags,
                fault,
                level,
                erpm,
                input_amps,
                Decivolts::try_new(voltage).expect("voltage"),
                ext,
            ).expect("sample");
            let reply = LcmPollReply::Active(sample);
            let mut buf = [0u8; MAX_LCM_POLL_FRAME];
            let len = encode_lcm_poll_reply(&reply, &mut buf).expect("encode");
            prop_assert_eq!(decode_lcm_poll_payload(&buf[..len]), Ok(reply));
        }

        #[test]
        fn decoders_never_panic_on_arbitrary_bytes(bytes in prop::collection::vec(any::<u8>(), 0..128)) {
            let _ = decode_lcm_poll_body(&bytes);
            let _ = decode_lcm_poll_payload(&bytes);
            let _ = decode_charging_state_body(&bytes);
            let _ = LcmLightInfo::decode_body(&bytes);
            let _ = LcmLightCtrl::decode_body(&bytes);
            let _ = LcmDeviceInfo::decode(&bytes);
        }
    }

    #[test]
    fn typed_electrical_unit_accessors_match_raw_lcm_fields() {
        const VALID: Decivolts = match Decivolts::try_new(504) {
            Some(v) => v,
            None => panic!("504 dV is valid"),
        };
        const TYPED_V: DecivoltVoltage = VALID.as_decivolt_voltage();
        assert_eq!(TYPED_V, DecivoltVoltage::from_decivolts(504));
        assert_eq!(DecivoltVoltage::from(VALID), TYPED_V);
        assert_eq!(Decivolts::try_from(TYPED_V), Ok(VALID));
        assert_eq!(
            Decivolts::try_from(DecivoltVoltage::ZERO),
            Err(DecodeError::InvalidVoltage)
        );
        assert_eq!(
            Decivolts::try_from(DecivoltVoltage::from_decivolts(-1)),
            Err(DecodeError::InvalidVoltage)
        );

        let telemetry = LcmPollTelemetry {
            flags: 0,
            fault: 0,
            level: 0,
            erpm: 0,
            input_amps: 0,
            decivolts: 625,
        };
        assert_eq!(telemetry.voltage(), DecivoltVoltage::from_decivolts(625));

        let charging = ChargingState {
            active: true,
            decivolts: 840,
            deciamps: -35,
        };
        assert_eq!(charging.voltage(), DecivoltVoltage::from_decivolts(840));
        assert_eq!(charging.current(), DeciampCurrent::from_deciamps(-35));
    }

    #[test]
    fn motor_sample_builds_stationary_moving_and_fault_replies() {
        let base = LcmMotorSample {
            input_current_amps: 0.2,
            duty_ratio: 0.01,
            erpm: 5.0,
            input_volts: 67.2,
            fault_active: false,
            fault_wire_code: 0,
        };
        assert!(base.is_stationary(LcmStationaryThresholds::DEFAULT));

        let parked = base
            .try_to_poll_reply(FootpadState::Left, LcmStationaryThresholds::DEFAULT)
            .expect("parked reply");
        let mut frame = [0_u8; MAX_LCM_POLL_FRAME];
        let len = encode_lcm_poll_reply_frame_into(&parked, &mut frame).expect("encode frame");
        let payload = vesc_protocol::parse_short_frame(&frame[..len]).expect("parse short frame");
        let decoded = decode_lcm_poll_payload(payload).expect("decode poll payload");
        assert_eq!(decoded, parked);
        match decoded {
            LcmPollReply::Active(sample) => {
                assert_eq!(sample.flags().state, RefloatState::FaultStartup);
                assert_eq!(sample.flags().footpad, FootpadState::Left);
                assert!(!sample.flags().handtest);
                assert_eq!(sample.fault(), 0);
                assert_eq!(sample.decivolts(), 672);
            }
            LcmPollReply::Disabled => panic!("expected active reply"),
        }

        for moving in [
            LcmMotorSample { erpm: 11.0, ..base },
            LcmMotorSample {
                input_current_amps: -1.1,
                ..base
            },
            LcmMotorSample {
                duty_ratio: 0.06,
                ..base
            },
        ] {
            assert!(!moving.is_stationary(LcmStationaryThresholds::DEFAULT));
            let sample = moving
                .try_to_sample(FootpadState::None, LcmStationaryThresholds::DEFAULT)
                .expect("moving sample");
            assert_eq!(sample.flags().state, RefloatState::Startup);
        }

        let active_unspecified_fault = LcmMotorSample {
            fault_active: true,
            fault_wire_code: 0,
            ..base
        };
        let fault_sample = active_unspecified_fault
            .try_to_sample(FootpadState::Both, LcmStationaryThresholds::DEFAULT)
            .expect("fault sample");
        assert_eq!(fault_sample.fault(), 1);
        assert_eq!(fault_sample.flags().state, RefloatState::Startup);

        // Non-finite telemetry and invalid/zero voltages fail closed.
        for bad in [
            LcmMotorSample {
                erpm: f32::NAN,
                ..base
            },
            LcmMotorSample {
                input_current_amps: f32::INFINITY,
                ..base
            },
            LcmMotorSample {
                duty_ratio: f32::NEG_INFINITY,
                ..base
            },
            LcmMotorSample {
                input_volts: f32::NAN,
                ..base
            },
            LcmMotorSample {
                input_volts: 0.0,
                ..base
            },
        ] {
            assert_eq!(
                bad.try_to_sample(FootpadState::None, LcmStationaryThresholds::DEFAULT),
                None
            );
        }

        // Invalid thresholds treat the sample as non-stationary rather than parked.
        assert!(!base.is_stationary(LcmStationaryThresholds {
            max_erpm: -1.0,
            ..LcmStationaryThresholds::DEFAULT
        }));
    }

    #[cfg(not(target_arch = "arm"))]
    proptest::proptest! {
        #[test]
        fn motor_sample_round_trips_and_enforces_stationary_state(
            input_current_amps in -200.0_f32..=200.0_f32,
            duty_ratio in -1.0_f32..=1.0_f32,
            erpm in -50_000.0_f32..=50_000.0_f32,
            input_volts in 0.1_f32..=150.0_f32,
            fault_active in proptest::prelude::any::<bool>(),
            fault_wire_code in proptest::prelude::any::<u8>(),
            pad_id in 0_u8..=3_u8,
        ) {
            let footpad = FootpadState::from_wire_id(pad_id).expect("valid pad id");
            let sample = LcmMotorSample {
                input_current_amps,
                duty_ratio,
                erpm,
                input_volts,
                fault_active,
                fault_wire_code,
            };
            let reply = sample
                .try_to_poll_reply(footpad, LcmStationaryThresholds::DEFAULT)
                .expect("finite in-range voltage produces reply");
            let mut frame = [0_u8; MAX_LCM_POLL_FRAME];
            let len = encode_lcm_poll_reply_frame_into(&reply, &mut frame).expect("encode frame");
            let payload = vesc_protocol::parse_short_frame(&frame[..len]).expect("parse short frame");
            let decoded = decode_lcm_poll_payload(payload).expect("decode poll payload");
            proptest::prop_assert_eq!(decoded, reply);

            if let LcmPollReply::Active(inner) = decoded {
                let expected_state = if sample.is_stationary(LcmStationaryThresholds::DEFAULT) {
                    RefloatState::FaultStartup
                } else {
                    RefloatState::Startup
                };
                proptest::prop_assert_eq!(inner.flags().state, expected_state);
                proptest::prop_assert_eq!(inner.flags().footpad, footpad);
                proptest::prop_assert!(!inner.flags().handtest);
                proptest::prop_assert_eq!(inner.fault(), sample.normalized_fault());
            } else {
                proptest::prop_assert!(false, "expected active poll reply");
            }
        }
    }
}
