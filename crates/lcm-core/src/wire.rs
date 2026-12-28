//! Short VESC / Refloat link state machine and telemetry decoder.
//!
//! Refloat wire protocol definitions (`RefloatState`, `LcmFlags`, `LcmMotion`,
//! `COMMAND_LCM_POLL`, `COMMAND_CHARGING_STATE`) live in [`refloat_protocol`].

use crate::{Board, MAX_FRAME};
pub use lcm_protocol::crc;
use refloat_protocol::{Decivolts, LcmPollReply, decode_lcm_poll_payload, encode_lcm_poll_frame};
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
#[cfg(test)]
const SHUTDOWN_MAX_REFLOAT_AMPS: u16 = 1;
/// Consecutive missed Refloat polls allowed before falling back to `GET_VALUES`.
const REFLOAT_MAX_MISSES: u8 = 2;
/// Number of `GET_VALUES` slots spent before reprobing Refloat.
const VESC_FALLBACK_SLOTS: u8 = 49;

#[inline(always)]
const fn is_safe_parked_flags(
    state: RefloatState,
    motion: Motion,
    pads_clear: bool,
    handtest: bool,
) -> bool {
    match motion {
        Motion::Parked { .. } => state.allows_shutdown() && pads_clear && !handtest,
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

/// Validated Refloat telemetry in native wire units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct RefloatTelemetry {
    flags: RefloatFlags,
    motion: Motion,
    fault: u8,
    erpm: i16,
    input_amps: i16,
    voltage: Decivolts,
    brightness: Option<LcmBrightness>,
}

impl RefloatTelemetry {
    #[inline(always)]
    const fn from_sample(sample: &refloat_protocol::LcmSample<'_>) -> Self {
        Self {
            flags: sample.flags(),
            motion: sample.motion(),
            fault: sample.fault(),
            erpm: sample.erpm(),
            input_amps: sample.input_amps(),
            voltage: sample.voltage(),
            brightness: sample.brightness(),
        }
    }

    #[cfg(test)]
    #[inline(always)]
    const fn is_safe_parked(self) -> bool {
        is_safe_parked_flags(
            self.flags.state,
            self.motion,
            self.flags.footpad.is_clear(),
            self.flags.handtest,
        ) && self.erpm.unsigned_abs() <= SHUTDOWN_MAX_ERPM as u16
            && self.input_amps.unsigned_abs() <= SHUTDOWN_MAX_REFLOAT_AMPS
    }

    #[inline(always)]
    const fn into_telemetry(self) -> Telemetry {
        Telemetry {
            source: Source::Refloat,
            motion: self.motion,
            state: Some(self.flags.state),
            pads: self.flags.pads_bits(),
            handtest: self.flags.handtest,
            fault: self.fault,
            erpm: self.erpm as i32,
            input_centiamps: (self.input_amps as i32) * 100,
            decivolts: self.voltage.get(),
            brightness: match self.brightness {
                Some(b) => Some(b.as_array()),
                None => None,
            },
        }
    }
}

/// Validated VESC `GET_VALUES` fallback telemetry in native wire units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct VescTelemetry {
    motion: Motion,
    fault: u8,
    erpm: i32,
    input_centiamps: i32,
    voltage: Decivolts,
}

impl VescTelemetry {
    #[inline(always)]
    const fn into_telemetry(self) -> Telemetry {
        Telemetry {
            source: Source::Vesc,
            motion: self.motion,
            state: None,
            pads: 0,
            handtest: false,
            fault: self.fault,
            erpm: self.erpm,
            input_centiamps: self.input_centiamps,
            decivolts: self.voltage.get(),
            brightness: None,
        }
    }
}

/// Validated internal reply representation preventing impossible source/state pairs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DecodedReply {
    Disabled,
    Sample(Telemetry),
}

impl DecodedReply {
    #[inline(always)]
    const fn source(self) -> Source {
        match self {
            Self::Disabled => Source::Refloat,
            Self::Sample(t) => t.source,
        }
    }
}

/// One complete sample. No pointers into the receive buffer survive decoding.
///
/// Compatibility fields remain public in this branch so `crates/lcm-fw/src/power/tests.rs`
/// continues to compile unmodified until integration.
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
                is_safe_parked_flags(state, self.motion, self.pads == 0, self.handtest)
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

/// Validated 54-byte prefix of a VESC `GET_VALUES` response.
struct ValuesPrefix<'a> {
    bytes: &'a [u8; 54],
    duty_permille: u16,
    voltage: Decivolts,
}

#[inline(always)]
fn frame_body(frame: &[u8]) -> Result<&[u8], Error> {
    if frame.len() > MAX_FRAME {
        return Err(Error::Frame);
    }
    vesc_protocol::parse_short_frame(frame).ok_or(Error::Frame)
}

#[inline(always)]
fn validate_values(body: &[u8]) -> Result<ValuesPrefix<'_>, Error> {
    // Through the fault byte of the full GET_VALUES response. Later firmware
    // appends PID, controller ID, temperatures, d/q voltages and status.
    let bytes: &[u8; 54] = body.first_chunk().ok_or(Error::Payload)?;
    let permille = i32::from(i16::from_be_bytes([bytes[21], bytes[22]])).unsigned_abs();
    if permille > 1000 {
        return Err(Error::Payload);
    }
    let voltage = Decivolts::from_wire_i16(i16::from_be_bytes([bytes[27], bytes[28]]))
        .ok_or(Error::Payload)?;
    Ok(ValuesPrefix {
        bytes,
        duty_permille: permille as u16,
        voltage,
    })
}

#[inline(always)]
fn decode_values_from_prefix(prefix: ValuesPrefix<'_>) -> VescTelemetry {
    let bytes = prefix.bytes;
    let input_centiamps = i32::from_be_bytes([bytes[9], bytes[10], bytes[11], bytes[12]]);
    let erpm = i32::from_be_bytes([bytes[23], bytes[24], bytes[25], bytes[26]]);
    let motion = if erpm.unsigned_abs() > 100 || input_centiamps.unsigned_abs() > 100 {
        Motion::Riding {
            // Exact for permille in 0..=1000 without linking 32-bit division.
            duty: ((u32::from(prefix.duty_permille) * 205) >> 11) as u8,
            inverted: false,
        }
    } else {
        Motion::Parked { pitch: 0 }
    };
    VescTelemetry {
        motion,
        fault: bytes[53],
        erpm,
        input_centiamps,
        voltage: prefix.voltage,
    }
}

#[inline(always)]
fn decode_values(body: &[u8]) -> Result<VescTelemetry, Error> {
    validate_values(body).map(decode_values_from_prefix)
}

#[inline(always)]
fn decode_reply_frame(frame: &[u8]) -> Result<DecodedReply, Error> {
    let body = frame_body(frame)?;
    if body.first() == Some(&VALUES) {
        return decode_values(body).map(|v| DecodedReply::Sample(v.into_telemetry()));
    }
    match decode_lcm_poll_payload(body).map_err(|_| Error::Payload)? {
        LcmPollReply::Disabled => Ok(DecodedReply::Disabled),
        LcmPollReply::Active(sample) => Ok(DecodedReply::Sample(
            RefloatTelemetry::from_sample(&sample).into_telemetry(),
        )),
    }
}

/// Decode exactly one UART frame. The receive driver must discard partial
/// frames on timeout or overrun. Optional relay bytes never dispatch commands.
pub fn decode(frame: &[u8]) -> Result<Reply, Error> {
    match decode_reply_frame(frame)? {
        DecodedReply::Disabled => Ok(Reply::Disabled),
        DecodedReply::Sample(t) => Ok(Reply::Sample(t)),
    }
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

    #[inline(always)]
    fn accept_source(&mut self, source: Source, disabled: bool) -> Result<(), Error> {
        if self.pending != Some(source) {
            return Err(Error::Unexpected);
        }
        self.pending = None;
        if disabled {
            self.phase = LinkPhase::VescFallback {
                remaining: VESC_FALLBACK_SLOTS,
            };
        } else if source == Source::Refloat {
            self.phase = LinkPhase::Identified { misses: 0 };
        }
        Ok(())
    }

    #[inline(always)]
    fn accept(&mut self, reply: DecodedReply) -> Result<Option<Telemetry>, Error> {
        let source = reply.source();
        match reply {
            DecodedReply::Disabled => {
                self.accept_source(source, true)?;
                Ok(None)
            }
            DecodedReply::Sample(t) => {
                self.accept_source(source, false)?;
                Ok(Some(t))
            }
        }
    }

    /// Accept one matching reply. A corrupt packet leaves the slot pending.
    #[inline(never)]
    pub fn receive(&mut self, frame: &[u8]) -> Result<Option<Telemetry>, Error> {
        let body = frame_body(frame)?;
        if body.first() == Some(&VALUES) {
            let prefix = validate_values(body)?;
            self.accept_source(Source::Vesc, false)?;
            return Ok(Some(decode_values_from_prefix(prefix).into_telemetry()));
        }
        match decode_lcm_poll_payload(body).map_err(|_| Error::Payload)? {
            LcmPollReply::Disabled => {
                self.accept_source(Source::Refloat, true)?;
                Ok(None)
            }
            LcmPollReply::Active(sample) => {
                self.accept_source(Source::Refloat, false)?;
                Ok(Some(
                    RefloatTelemetry::from_sample(&sample).into_telemetry(),
                ))
            }
        }
    }

    /// Accept one matching reply and report whether it is a parked Refloat
    /// sample that qualifies for guarded shutdown.
    pub fn receive_parked(&mut self, frame: &[u8]) -> Result<bool, Error> {
        let reply = decode_reply_frame(frame)?;
        Ok(self
            .accept(reply)?
            .is_some_and(|t| t.is_safe_parked_for_shutdown()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refloat_native_shutdown_check_matches_telemetry_for_all_boundaries() {
        for raw_state in 0u8..16 {
            let state = RefloatState::from_nibble(raw_state).expect("state");
            for pad_bits in 0u8..4 {
                let footpad =
                    refloat_protocol::FootpadState::from_wire_id(pad_bits).expect("footpad");
                for handtest in [false, true] {
                    let flags = RefloatFlags {
                        state,
                        footpad,
                        handtest,
                    };
                    let motion = Motion::decode(state, 0).expect("motion");
                    for erpm in [i16::MIN, -11, -10, 0, 10, 11, i16::MAX] {
                        for input_amps in [i16::MIN, -2, -1, 0, 1, 2, i16::MAX] {
                            let sample = RefloatTelemetry {
                                flags,
                                motion,
                                fault: 0,
                                erpm,
                                input_amps,
                                voltage: Decivolts::try_new(600).expect("voltage"),
                                brightness: None,
                            };
                            assert_eq!(
                                sample.is_safe_parked(),
                                sample.into_telemetry().is_safe_parked_for_shutdown()
                            );
                        }
                    }
                }
            }
        }
    }
}
