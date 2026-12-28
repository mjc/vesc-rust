//! External Light Control Module (`COMMAND_LCM_* = 24..=29`) and charging
//! notification (`COMMAND_CHARGING_STATE = 28`) wire codecs
//! (`lukash/refloat` `src/lcm.{h,c}` and `src/charging.{h,c}`).

use crate::state::{FootpadState, RefloatState};
use crate::{COMM_CUSTOM_APP_DATA, Command, DecodeError, PACKAGE_ID};
use vesc_protocol::{
    BeReader, BeWriter, SHORT_FRAME_OVERHEAD, buffer::decode_wire_bool, seal_short_frame,
};

/// Maximum length of the optional NUL-terminated LCM name string (`MAX_LCM_NAME_LENGTH`).
pub const MAX_LCM_NAME_LENGTH: usize = 20;
/// Maximum length of the optional LCM relay payload (`MAX_LCM_PAYLOAD_LENGTH`).
pub const MAX_LCM_PAYLOAD_LENGTH: usize = 64;
const TELEMETRY_LEN: usize = 9;
const BRIGHTNESS_LEN: usize = 3;
const POLL_PREFIX_LEN: usize = LCM_POLL_HEADER.len() + TELEMETRY_LEN;
/// Maximum short-VESC frame length for a Refloat `COMMAND_LCM_POLL` reply
/// (`2` header + `3` command + `9` telemetry + `3` brightness + `64` relay + `3` trailer).
pub const MAX_LCM_POLL_FRAME: usize =
    SHORT_FRAME_OVERHEAD + POLL_PREFIX_LEN + BRIGHTNESS_LEN + MAX_LCM_PAYLOAD_LENGTH;
/// Magic byte required in `COMMAND_CHARGING_STATE` (`28`) packets.
pub const CHARGING_STATE_MAGIC: u8 = 151;
/// Exact short-VESC frame length for `COMMAND_CHARGING_STATE` (`2 + 3 + 6 + 3`).
pub const CHARGING_STATE_FRAME_LEN: usize = 14;

/// Maximum absolute duty cycle percentage allowed in riding poll replies.
pub const MAX_RIDING_DUTY_PCT: u8 = 100;
/// Maximum absolute pitch angle (degrees) allowed in parked poll replies.
pub const MAX_PARKED_PITCH_DEG: u8 = 180;
/// Maximum brightness percentage allowed in LCM brightness triplets.
pub const MAX_BRIGHTNESS_PCT: u8 = 100;

/// Three-byte VESC custom app-data prefix for `COMMAND_LCM_POLL` (`[36, 101, 24]`).
pub const LCM_POLL_HEADER: [u8; 3] = [COMM_CUSTOM_APP_DATA, PACKAGE_ID, Command::LcmPoll.id()];
/// Three-byte VESC custom app-data prefix for `COMMAND_CHARGING_STATE` (`[36, 101, 28]`).
pub const CHARGING_STATE_HEADER: [u8; 3] = [
    COMM_CUSTOM_APP_DATA,
    PACKAGE_ID,
    Command::ChargingState.id(),
];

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
    pub const fn parse(raw: u8) -> Result<Self, DecodeError> {
        if raw & Self::FLAG_RESERVED != 0 {
            return Err(DecodeError::InvalidFlags);
        }
        let Some(state) = RefloatState::from_nibble(raw & Self::STATE_MASK) else {
            return Err(DecodeError::InvalidFlags);
        };
        let Some(footpad) = FootpadState::from_wire_id((raw >> Self::PADS_SHIFT) & Self::PADS_MASK)
        else {
            return Err(DecodeError::InvalidFlags);
        };
        Ok(Self {
            state,
            footpad,
            handtest: raw & Self::FLAG_HANDTEST != 0,
        })
    }

    /// Encode these flags back into the wire `flags` byte.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u8 {
        let mut raw = self.state.as_u8() | (self.footpad.id() << Self::PADS_SHIFT);
        if self.handtest {
            raw |= Self::FLAG_HANDTEST;
        }
        raw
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
        match state.is_riding() {
            true if level <= MAX_RIDING_DUTY_PCT => Ok(Self::Riding {
                duty: level,
                inverted: state.is_darkride(),
            }),
            false if level <= MAX_PARKED_PITCH_DEG => Ok(Self::Parked { pitch: level }),
            _ => Err(DecodeError::InvalidMotionLevel),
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
pub struct LcmBrightness([u8; BRIGHTNESS_LEN]);

impl LcmBrightness {
    /// Validate a 3-byte `[riding, idle, status]` brightness triplet.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidBrightness`] if any byte exceeds `100`.
    #[inline]
    pub const fn parse(raw: [u8; 3]) -> Result<Self, DecodeError> {
        match raw {
            [
                0..=MAX_BRIGHTNESS_PCT,
                0..=MAX_BRIGHTNESS_PCT,
                0..=MAX_BRIGHTNESS_PCT,
            ] => Ok(Self(raw)),
            _ => Err(DecodeError::InvalidBrightness),
        }
    }

    /// Return `[riding, idle, status]`.
    #[inline]
    #[must_use]
    pub const fn as_array(self) -> [u8; 3] {
        self.0
    }
}

/// Decoded active `COMMAND_LCM_POLL` telemetry payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmSample<'a> {
    /// Parsed state, footpad contact, and handtest flags.
    pub flags: LcmFlags,
    /// VESC motor controller fault code (`mc_get_fault()`).
    pub fault: u8,
    /// Parsed duty (riding) or pitch (parked) field.
    pub motion: LcmMotion,
    /// Electrical RPM (`buffer_append_float16(..., 1e0)`).
    pub erpm: i16,
    /// Signed input battery current in whole amps (`buffer_append_float16(..., 1e0)`).
    pub input_amps: i16,
    /// Filtered pack voltage in tenths of a volt (`buffer_append_float16(..., 1e1)`).
    pub decivolts: u16,
    /// Optional Refloat brightness settings (`riding`, `idle`, `status`).
    pub brightness: Option<LcmBrightness>,
    /// Optional trailing relay bytes forwarded by `COMMAND_LCM_LIGHT_CTRL`.
    pub relay: &'a [u8],
}

/// Decoded reply body after the 3-byte `[36, 101, 24]` `COMMAND_LCM_POLL` prefix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcmPollReply<'a> {
    /// External light module mode is disabled in Refloat (`lcm->enabled == false`).
    Disabled,
    /// External light module mode is enabled and returned validated telemetry.
    Active(LcmSample<'a>),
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
    let motion = LcmMotion::decode(flags.state, input.read_u8()?)?;
    let erpm = input.read_i16()?;
    let input_amps = input.read_i16()?;
    let decivolts = checked_voltage(input.read_u16()?)?;
    let (brightness, relay) = if tail.is_empty() {
        (None, tail)
    } else {
        let lights = LcmLightCtrl::decode(tail)?;
        (Some(lights.brightness), lights.relay)
    };
    Ok(LcmPollReply::Active(LcmSample {
        flags,
        fault,
        motion,
        erpm,
        input_amps,
        decivolts,
        brightness,
        relay,
    }))
}

// Refloat sends a signed i16. Reject zero and negative readings in both directions.
fn checked_voltage(value: u16) -> Result<u16, DecodeError> {
    match value {
        1..=0x7fff => Ok(value),
        _ => Err(DecodeError::InvalidVoltage),
    }
}

impl LcmSample<'_> {
    fn encoded_len(&self) -> Result<usize, DecodeError> {
        checked_voltage(self.decivolts)?;
        if LcmMotion::decode(self.flags.state, self.motion.wire_level())? != self.motion {
            return Err(DecodeError::InvalidMotionLevel);
        }
        match self.brightness {
            None if self.relay.is_empty() => Ok(POLL_PREFIX_LEN),
            Some(_) if self.relay.len() <= MAX_LCM_PAYLOAD_LENGTH => {
                Ok((POLL_PREFIX_LEN + BRIGHTNESS_LEN).saturating_add(self.relay.len()))
            }
            _ => Err(DecodeError::Length),
        }
    }
}

/// Encode a `COMMAND_LCM_POLL` reply (including leading `[36, 101, 24]`) into `out`,
/// returning the number of bytes written.
///
/// Validation and capacity checks precede the first write, so an error
/// leaves the caller's buffer intact.
///
/// # Errors
///
/// Returns [`DecodeError::Length`] for insufficient capacity or a relay without
/// brightness or over 64 bytes. Rejects invalid voltage and motion inconsistent
/// with the reported state.
pub fn encode_lcm_poll_reply(
    reply: &LcmPollReply<'_>,
    out: &mut [u8],
) -> Result<usize, DecodeError> {
    let len = match reply {
        LcmPollReply::Disabled => LCM_POLL_HEADER.len(),
        LcmPollReply::Active(sample) => sample.encoded_len()?,
    };
    let mut writer = BeWriter::new(out.get_mut(..len).ok_or(DecodeError::Length)?);
    writer.write_bytes(&LCM_POLL_HEADER)?;
    if let LcmPollReply::Active(sample) = reply {
        writer.write_u8(sample.flags.encode())?;
        writer.write_u8(sample.fault)?;
        writer.write_u8(sample.motion.wire_level())?;
        writer.write_i16(sample.erpm)?;
        writer.write_i16(sample.input_amps)?;
        writer.write_u16(sample.decivolts)?;
        if let Some(brightness) = sample.brightness {
            writer.write_bytes(&brightness.as_array())?;
            writer.write_bytes(sample.relay)?;
        }
    }
    Ok(writer.written())
}

/// Build a constant short VESC `COMMAND_LCM_POLL` (`[36, 101, 24, name...]`) frame
/// sealed with CRC-16/XMODEM and framing delimiters (`0x02 ... 0x03`).
///
/// `N` must equal `8 + name.len()` (`2` header + `3` command + `name.len()` + `3` trailer).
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
/// the buffer length differs from `8 + name.len()`.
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
    /// Decode the bytes following `[101, 25]` (`lcm_light_info_response`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`], [`DecodeError::UnsupportedVersion`], or
    /// [`DecodeError::InvalidBrightness`].
    pub fn decode(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        match after_cmd {
            [0, ..] => Ok(Self::Disabled),
            [3, riding, idle, status, ..] => Ok(Self::External {
                brightness: LcmBrightness::parse([*riding, *idle, *status])?,
            }),
            [] | [3, ..] => Err(DecodeError::Length),
            _ => Err(DecodeError::UnsupportedVersion),
        }
    }
}

/// Decoded `COMMAND_LCM_LIGHT_CTRL` (`26`) request payload (after `[101, 26]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmLightCtrl<'a> {
    /// Requested riding, idle, and status brightness percentages (`0..=100`).
    pub brightness: LcmBrightness,
    /// Optional generic relay bytes forwarded on the next `COMMAND_LCM_POLL` reply.
    pub relay: &'a [u8],
}

impl<'a> LcmLightCtrl<'a> {
    /// Decode the bytes following `[101, 26]` (`lcm_light_ctrl_request`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] if fewer than 3 bytes or `relay.len() > 64`,
    /// or [`DecodeError::InvalidBrightness`] if any brightness exceeds `100`.
    pub fn decode(after_cmd: &'a [u8]) -> Result<Self, DecodeError> {
        let Some((rgb, relay)) = after_cmd.split_first_chunk::<3>() else {
            return Err(DecodeError::Length);
        };
        if relay.len() > MAX_LCM_PAYLOAD_LENGTH {
            return Err(DecodeError::Length);
        }
        Ok(Self {
            brightness: LcmBrightness::parse(*rgb)?,
            relay,
        })
    }
}

/// Decoded `COMMAND_LCM_DEVICE_INFO` (`27`) reply body (after `[101, 27]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcmDeviceInfo<'a> {
    /// Raw ASCII/UTF-8 firmware identifier bytes without trailing NUL.
    pub name_bytes: &'a [u8],
}

impl<'a> LcmDeviceInfo<'a> {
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

    /// Borrow the firmware identifier as UTF-8 if valid.
    #[must_use]
    pub fn as_str(&self) -> Option<&'a str> {
        core::str::from_utf8(self.name_bytes).ok()
    }
}

/// Decoded `COMMAND_CHARGING_STATE` (`28`) payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChargingState {
    /// Whether the charger is actively supplying the pack.
    pub active: bool,
    /// Measured charger/pack voltage in tenths of a volt.
    pub decivolts: i16,
    /// Measured charge current in tenths of an amp.
    pub deciamps: i16,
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
            (sample.erpm, sample.input_amps, sample.decivolts),
            (-1500, -10, 800)
        );
        assert!(core::ptr::eq(sample.relay, &raw const body[12..76]));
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
                Err(DecodeError::Length)
            );
            assert_eq!(out, [0xaa; 16]);
        }
    }

    #[test]
    fn poll_rejects_motion_that_would_change_on_the_wire() {
        let LcmPollReply::Active(mut sample) =
            decode_lcm_poll_body(&[4, 0, 42, 0, 0, 0, 0, 0, 1]).unwrap()
        else {
            panic!("active poll")
        };
        for motion in [
            LcmMotion::Parked { pitch: 42 },
            LcmMotion::Riding {
                duty: 42,
                inverted: false,
            },
        ] {
            sample.motion = motion;
            let mut out = [0xaa; 12];
            assert_eq!(
                encode_lcm_poll_reply(&LcmPollReply::Active(sample), &mut out),
                Err(DecodeError::InvalidMotionLevel)
            );
            assert_eq!(out, [0xaa; 12]);
        }
    }

    #[test]
    fn poll_reply_encode_and_decode_round_trip() {
        let mut buf = [0u8; MAX_LCM_POLL_FRAME];
        let disabled_len =
            encode_lcm_poll_reply(&LcmPollReply::Disabled, &mut buf).expect("encode disabled");
        assert_eq!(&buf[..disabled_len], &LCM_POLL_HEADER);
        assert_eq!(
            decode_lcm_poll_body(&buf[3..disabled_len]),
            Ok(LcmPollReply::Disabled)
        );

        let sample = LcmSample {
            flags: LcmFlags {
                state: RefloatState::RunningUpsideDown,
                footpad: FootpadState::Both,
                handtest: false,
            },
            fault: 0,
            motion: LcmMotion::Riding {
                duty: 88,
                inverted: true,
            },
            erpm: -1500,
            input_amps: 12,
            decivolts: 751,
            brightness: Some(LcmBrightness::parse([80, 20, 60]).unwrap()),
            relay: &[0xaa, 0xbb],
        };
        let len =
            encode_lcm_poll_reply(&LcmPollReply::Active(sample), &mut buf).expect("encode active");
        assert_eq!(len, 17);
        assert_eq!(
            decode_lcm_poll_body(&buf[3..len]),
            Ok(LcmPollReply::Active(sample))
        );
    }

    #[test]
    fn light_info_ctrl_device_info_and_charging_codecs_work() {
        assert_eq!(LcmLightInfo::decode(&[0]), Ok(LcmLightInfo::Disabled));
        assert_eq!(
            LcmLightInfo::decode(&[3, 90, 25, 60, 0, 0, 0, 0, 0, 0]),
            Ok(LcmLightInfo::External {
                brightness: LcmBrightness::parse([90, 25, 60]).unwrap()
            })
        );
        assert_eq!(
            LcmLightInfo::decode(&[2, 90, 25, 60]),
            Err(DecodeError::UnsupportedVersion)
        );

        let ctrl = LcmLightCtrl::decode(&[80, 15, 50, 0x01, 0x02]).expect("valid light ctrl");
        assert_eq!(ctrl.brightness.as_array(), [80, 15, 50]);
        assert_eq!(ctrl.relay, &[0x01, 0x02]);

        let info = LcmDeviceInfo::decode(b"ADV2_0_1_0\0extra");
        assert_eq!(info.as_str(), Some("ADV2_0_1_0"));

        let frame = encode_charging_state_frame(true, 840, 45);
        let body = vesc_protocol::parse_short_frame(&frame).expect("valid short frame");
        assert_eq!(&body[..3], &CHARGING_STATE_HEADER);
        assert_eq!(
            decode_charging_state_body(&body[3..]),
            Ok(ChargingState {
                active: true,
                decivolts: 840,
                deciamps: 45,
            })
        );
    }

    proptest! {
        #[test]
        fn decoders_never_panic_on_arbitrary_bytes(bytes in prop::collection::vec(any::<u8>(), 0..128)) {
            let _ = decode_lcm_poll_body(&bytes);
            let _ = decode_charging_state_body(&bytes);
            let _ = LcmLightInfo::decode(&bytes);
            let _ = LcmLightCtrl::decode(&bytes);
            let _ = LcmDeviceInfo::decode(&bytes);
        }
    }
}
