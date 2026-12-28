//! Short VESC / Refloat link state machine and telemetry decoder.
//!
//! Refloat wire protocol definitions (`RefloatState`, `LcmFlags`, `LcmMotion`,
//! `COMMAND_LCM_POLL`, `COMMAND_CHARGING_STATE`) live in [`refloat_protocol`].

use crate::{Board, MAX_FRAME};
pub use lcm_protocol::crc;
use refloat_protocol::{
    LCM_POLL_HEADER, LcmPollReply, decode_lcm_poll_body, encode_lcm_poll_frame,
};
pub use refloat_protocol::{
    LcmBrightness, LcmFlags as RefloatFlags, LcmMotion as Motion, RefloatState,
    encode_charging_state_frame as encode_charge,
};

const VALUES: u8 = 4;

/// Maximum absolute electrical RPM allowed for guarded shutdown.
const SHUTDOWN_MAX_ERPM: u32 = 10;
/// Maximum absolute battery current (centiamps) allowed for guarded shutdown.
const SHUTDOWN_MAX_CENTIAMPS: u32 = 100;
/// Maximum absolute battery current (whole amps) in Refloat wire units for shutdown.
const SHUTDOWN_MAX_REFLOAT_AMPS: u16 = 1;
/// Consecutive missed Refloat polls allowed before falling back to `GET_VALUES`.
const REFLOAT_MAX_MISSES: u8 = 2;
/// Number of `GET_VALUES` slots spent before reprobing Refloat.
const VESC_FALLBACK_SLOTS: u8 = 49;

#[inline(always)]
const fn is_safe_parked_flags(
    state: RefloatState,
    motion: Motion,
    pads: u8,
    handtest: bool,
) -> bool {
    match motion {
        Motion::Parked { .. } => state.allows_shutdown() && pads == 0 && !handtest,
        Motion::Riding { .. } => false,
    }
}

/// Rejected packet. Invalid input never counts as a successful poll.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Missing delimiter, bad CRC, or incorrect frame length.
    Frame,
    /// Unsupported command or invalid telemetry fields.
    Payload,
    /// No matching request in flight.
    Unexpected,
}

/// Source of a telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// External light module poll.
    Refloat,
    /// Generic VESC `GET_VALUES` fallback.
    Vesc,
}

/// One complete sample. No pointers into the receive buffer survive decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Telemetry {
    /// Wire format.
    pub source: Source,
    /// State used for display only.
    pub motion: Motion,
    /// Low four bits of Refloat state, absent on fallback.
    pub state: Option<RefloatState>,
    /// Left and right contacts as a bitmask.
    pub pads: u8,
    /// Refloat handtest flag.
    pub handtest: bool,
    /// Motor fault code.
    pub fault: u8,
    /// Electrical RPM.
    pub erpm: i32,
    /// Signed battery current in hundredths of an amp.
    pub input_centiamps: i32,
    /// Pack voltage in tenths of a volt.
    pub decivolts: u16,
    /// Riding light, idle light and status bar percentages.
    pub brightness: Option<[u8; 3]>,
}

impl Telemetry {
    /// Return `true` when this sample is a fresh, idle Refloat reading that
    /// qualifies for guarded button-hold shutdown.
    #[inline(always)]
    #[must_use]
    pub const fn is_safe_parked_for_shutdown(&self) -> bool {
        match (self.source, self.state) {
            (Source::Refloat, Some(state)) => {
                is_safe_parked_flags(state, self.motion, self.pads, self.handtest)
                    && self.erpm.unsigned_abs() <= SHUTDOWN_MAX_ERPM
                    && self.input_centiamps.unsigned_abs() <= SHUTDOWN_MAX_CENTIAMPS
            }
            (Source::Vesc, _) | (Source::Refloat, None) => false,
        }
    }
}

/// A disabled external module is an explicit response with no telemetry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// Refloat returned the header alone.
    Disabled,
    /// Validated telemetry.
    Sample(Telemetry),
}

#[inline(always)]
fn frame_body(frame: &[u8]) -> Result<&[u8], Error> {
    if frame.len() > MAX_FRAME {
        return Err(Error::Frame);
    }
    vesc_protocol::parse_short_frame(frame).ok_or(Error::Frame)
}

#[inline(always)]
fn validate_values(body: &[u8]) -> Result<(&[u8; 54], u16, u16), Error> {
    // Through the fault byte of the full GET_VALUES response. Later firmware
    // appends PID, controller ID, temperatures, d/q voltages and status.
    let bytes: &[u8; 54] = body.first_chunk().ok_or(Error::Payload)?;
    let permille = i32::from(i16::from_be_bytes([bytes[21], bytes[22]])).unsigned_abs();
    if permille > 1000 {
        return Err(Error::Payload);
    }
    let v = i16::from_be_bytes([bytes[27], bytes[28]]);
    if v <= 0 {
        return Err(Error::Payload);
    }
    Ok((bytes, permille as u16, v as u16))
}

/// Decode exactly one UART frame. The receive driver must discard partial
/// frames on timeout or overrun. Optional relay bytes never dispatch commands.
pub fn decode(frame: &[u8]) -> Result<Reply, Error> {
    let body = frame_body(frame)?;
    if body.first() == Some(&VALUES) {
        return values(body).map(Reply::Sample);
    }
    let Some(after_poll) = body.strip_prefix(&LCM_POLL_HEADER) else {
        return Err(Error::Payload);
    };
    match decode_lcm_poll_body(after_poll).map_err(|_| Error::Payload)? {
        LcmPollReply::Disabled => Ok(Reply::Disabled),
        LcmPollReply::Active(sample) => Ok(Reply::Sample(Telemetry {
            source: Source::Refloat,
            motion: sample.motion,
            state: Some(sample.flags.state),
            pads: sample.flags.pads_bits(),
            handtest: sample.flags.handtest,
            fault: sample.fault,
            erpm: i32::from(sample.erpm),
            input_centiamps: i32::from(sample.input_amps) * 100,
            decivolts: sample.decivolts,
            brightness: sample.brightness.map(LcmBrightness::as_array),
        })),
    }
}

fn values(body: &[u8]) -> Result<Telemetry, Error> {
    let (bytes, permille, decivolts) = validate_values(body)?;
    let input_centiamps = i32::from_be_bytes([bytes[9], bytes[10], bytes[11], bytes[12]]);
    let erpm = i32::from_be_bytes([bytes[23], bytes[24], bytes[25], bytes[26]]);
    let motion = if erpm.unsigned_abs() > 100 || input_centiamps.unsigned_abs() > 100 {
        Motion::Riding {
            // Exact for permille in 0..=1000 without linking 32-bit division.
            duty: ((u32::from(permille) * 205) >> 11) as u8,
            inverted: false,
        }
    } else {
        Motion::Parked { pitch: 0 }
    };
    Ok(Telemetry {
        source: Source::Vesc,
        motion,
        state: None,
        pads: 0,
        handtest: false,
        fault: bytes[53],
        erpm,
        input_centiamps,
        decivolts,
        brightness: None,
    })
}

const GET_VALUES: [u8; 6] = {
    let mut frame = [0, 0, VALUES, 0, 0, 0];
    assert!(vesc_protocol::seal_short_frame(&mut frame));
    frame
};

/// Protocol discovery and fallback state for [`Link`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LinkPhase {
    /// No Refloat reply received yet; counts consecutive missed probes (`0..=2`).
    Unidentified { misses: u8 },
    /// Spending `remaining` slots (`1..=49`) on generic VESC `GET_VALUES` before reprobing.
    VescFallback { remaining: u8 },
    /// Refloat responded previously; counts consecutive missed probes (`0..=2`).
    Identified { misses: u8 },
}

impl Default for LinkPhase {
    fn default() -> Self {
        Self::Unidentified { misses: 0 }
    }
}

/// Single outstanding request. Start a new slot only after a reply or timeout.
#[derive(Default)]
pub struct Link {
    pending: Option<Source>,
    phase: LinkPhase,
}

impl Link {
    /// Return the next short packet. After three missed polls or a disabled
    /// response, spend 49 slots on `GET_VALUES` before rechecking Refloat.
    pub fn request(&mut self, board: Board) -> &'static [u8] {
        if self.pending == Some(Source::Refloat) {
            self.phase = match self.phase {
                LinkPhase::Unidentified { misses } if misses < REFLOAT_MAX_MISSES => {
                    LinkPhase::Unidentified { misses: misses + 1 }
                }
                LinkPhase::Identified { misses } if misses < REFLOAT_MAX_MISSES => {
                    LinkPhase::Identified { misses: misses + 1 }
                }
                LinkPhase::Unidentified { .. }
                | LinkPhase::Identified { .. }
                | LinkPhase::VescFallback { .. } => LinkPhase::VescFallback {
                    remaining: VESC_FALLBACK_SLOTS,
                },
            };
        }
        match self.phase {
            LinkPhase::VescFallback { remaining } => {
                self.phase = if remaining > 1 {
                    LinkPhase::VescFallback {
                        remaining: remaining - 1,
                    }
                } else {
                    LinkPhase::Unidentified {
                        misses: REFLOAT_MAX_MISSES,
                    }
                };
                self.pending = Some(Source::Vesc);
                &GET_VALUES
            }
            LinkPhase::Identified { .. } => {
                self.pending = Some(Source::Refloat);
                &const { encode_lcm_poll_frame::<8>(b"") }
            }
            LinkPhase::Unidentified { .. } => {
                self.pending = Some(Source::Refloat);
                match board {
                    Board::PintV => &const { encode_lcm_poll_frame::<20>(b"PintV_0_1_0\0") },
                    Board::Xrv => &const { encode_lcm_poll_frame::<18>(b"XRV_0_1_0\0") },
                    Board::Gtv => &const { encode_lcm_poll_frame::<18>(b"GTV_0_1_0\0") },
                    Board::AdvP42a | Board::AdvDg40 => {
                        &const { encode_lcm_poll_frame::<18>(b"ADV_0_1_0\0") }
                    }
                    Board::Adv2 => &const { encode_lcm_poll_frame::<19>(b"ADV2_0_1_0\0") },
                }
            }
        }
    }

    /// Accept one matching reply. A corrupt packet leaves the slot pending.
    #[inline(never)]
    pub fn receive(&mut self, frame: &[u8]) -> Result<Option<Telemetry>, Error> {
        let reply = decode(frame)?;
        let source = match reply {
            Reply::Disabled => Source::Refloat,
            Reply::Sample(t) => t.source,
        };
        if self.pending != Some(source) {
            return Err(Error::Unexpected);
        }
        self.pending = None;
        match reply {
            Reply::Disabled => {
                self.phase = LinkPhase::VescFallback {
                    remaining: VESC_FALLBACK_SLOTS,
                };
                Ok(None)
            }
            Reply::Sample(t) => {
                if source == Source::Refloat {
                    self.phase = LinkPhase::Identified { misses: 0 };
                }
                Ok(Some(t))
            }
        }
    }

    /// Accept one matching reply and report whether it is a parked Refloat
    /// sample that qualifies for guarded shutdown.
    pub fn receive_parked(&mut self, frame: &[u8]) -> Result<bool, Error> {
        let body = frame_body(frame)?;
        if body.first() == Some(&VALUES) {
            validate_values(body)?;
            if self.pending != Some(Source::Vesc) {
                return Err(Error::Unexpected);
            }
            self.pending = None;
            return Ok(false);
        }
        let Some(after_poll) = body.strip_prefix(&LCM_POLL_HEADER) else {
            return Err(Error::Payload);
        };
        let reply = decode_lcm_poll_body(after_poll).map_err(|_| Error::Payload)?;
        if self.pending != Some(Source::Refloat) {
            return Err(Error::Unexpected);
        }
        self.pending = None;
        let LcmPollReply::Active(sample) = reply else {
            self.phase = LinkPhase::VescFallback {
                remaining: VESC_FALLBACK_SLOTS,
            };
            return Ok(false);
        };
        self.phase = LinkPhase::Identified { misses: 0 };
        Ok(is_safe_parked_flags(
            sample.flags.state,
            sample.motion,
            sample.flags.pads_bits(),
            sample.flags.handtest,
        ) && sample.erpm.unsigned_abs() <= SHUTDOWN_MAX_ERPM as u16
            && sample.input_amps.unsigned_abs() <= SHUTDOWN_MAX_REFLOAT_AMPS)
    }
}
