//! Short VESC / Refloat link state machine and telemetry decoder.
//!
//! Refloat wire protocol definitions (`RefloatState`, `LcmFlags`, `LcmMotion`,
//! `COMMAND_LCM_POLL`, `COMMAND_CHARGING_STATE`) live in [`refloat_protocol`].

use crate::{Board, MAX_FRAME};
use core::num::NonZeroU8;
pub use lcm_protocol::crc;
pub use refloat_protocol::{
    Decivolts, FootpadState, LcmBrightness, LcmFlags as RefloatFlags, LcmMotion as Motion, Percent,
    RefloatState, encode_charging_state_frame as encode_charge,
};
use refloat_protocol::{LcmPollReply, decode_lcm_poll_payload, encode_lcm_poll_frame};

const VALUES: u8 = 4;

/// Maximum absolute electrical RPM allowed for guarded shutdown.
const SHUTDOWN_MAX_ERPM: u32 = 10;
/// Maximum absolute battery current (centiamps) allowed for guarded shutdown.
const SHUTDOWN_MAX_CENTIAMPS: u32 = 100;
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

#[cfg(not(target_os = "none"))]
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Frame => f.write_str("invalid short frame"),
            Self::Payload => f.write_str("invalid telemetry payload"),
            Self::Unexpected => f.write_str("unexpected telemetry reply"),
        }
    }
}

#[cfg(not(target_os = "none"))]
impl core::error::Error for Error {}

/// Protocol-specific payload carried by a [`Telemetry`] sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// External Refloat light-module poll.
    Refloat {
        /// Low four bits of Refloat state.
        state: RefloatState,
        /// Refloat handtest flag.
        handtest: bool,
        /// Validated riding, idle, and status-bar brightness percentages (`0..=100`).
        brightness: Option<LcmBrightness>,
    },
    /// Generic VESC `GET_VALUES` fallback.
    Vesc,
}

#[inline(always)]
fn telemetry_from_refloat(sample: &refloat_protocol::LcmSample<'_>) -> Telemetry {
    let flags = sample.flags();
    Telemetry {
        source: Source::Refloat {
            state: flags.state,
            handtest: flags.handtest,
            brightness: sample.brightness(),
        },
        motion: sample.motion(),
        pads: flags.footpad,
        fault: NonZeroU8::new(sample.fault()),
        erpm: i32::from(sample.erpm()),
        input_centiamps: i32::from(sample.input_amps()) * 100,
        decivolts: sample.voltage(),
    }
}

/// One complete sample. No pointers into the receive buffer survive decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Telemetry {
    /// Wire format and protocol-specific fields.
    pub source: Source,
    /// State used for display only.
    pub motion: Motion,
    /// Left and right footpad contact state.
    pub pads: FootpadState,
    /// Non-zero motor fault code, or `None` when healthy.
    pub fault: Option<NonZeroU8>,
    /// Electrical RPM.
    pub erpm: i32,
    /// Signed battery current in hundredths of an amp.
    pub input_centiamps: i32,
    /// Validated positive pack voltage in tenths of a volt (`1..=32767`).
    pub decivolts: Decivolts,
}

impl Telemetry {
    /// Return the validated Refloat brightness percentages, if present.
    #[inline(always)]
    #[must_use]
    pub const fn brightness(&self) -> Option<LcmBrightness> {
        match self.source {
            Source::Refloat { brightness, .. } => brightness,
            Source::Vesc => None,
        }
    }

    /// Return `true` when this sample is a fresh, idle Refloat reading that
    /// qualifies for guarded button-hold shutdown.
    #[inline(always)]
    #[must_use]
    pub const fn is_safe_parked_for_shutdown(&self) -> bool {
        let Source::Refloat {
            state, handtest, ..
        } = self.source
        else {
            return false;
        };
        is_safe_parked_flags(state, self.motion, self.pads.is_clear(), handtest)
            && self.erpm.unsigned_abs() <= SHUTDOWN_MAX_ERPM
            && self.input_centiamps.unsigned_abs() <= SHUTDOWN_MAX_CENTIAMPS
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
fn decode_values(body: &[u8]) -> Result<Telemetry, Error> {
    // Through the fault byte of the full GET_VALUES response. Later firmware
    // appends PID, controller ID, temperatures, d/q voltages and status.
    let bytes: &[u8; 54] = body.first_chunk().ok_or(Error::Payload)?;
    let permille = i16::from_be_bytes([bytes[21], bytes[22]]).unsigned_abs();
    if permille > 1000 {
        return Err(Error::Payload);
    }
    // Exact for permille in 0..=1000 without linking 32-bit division.
    let duty = u8::try_from((u32::from(permille) * 205) >> 11).unwrap_or(u8::MAX);
    let voltage = Decivolts::from_wire_i16(i16::from_be_bytes([bytes[27], bytes[28]]))
        .ok_or(Error::Payload)?;
    let input_centiamps = i32::from_be_bytes([bytes[9], bytes[10], bytes[11], bytes[12]]);
    let erpm = i32::from_be_bytes([bytes[23], bytes[24], bytes[25], bytes[26]]);
    let motion = if erpm.unsigned_abs() > 100 || input_centiamps.unsigned_abs() > 100 {
        Motion::Riding {
            duty,
            inverted: false,
        }
    } else {
        Motion::Parked { pitch: 0 }
    };
    Ok(Telemetry {
        source: Source::Vesc,
        motion,
        pads: FootpadState::None,
        fault: NonZeroU8::new(bytes[53]),
        erpm,
        input_centiamps,
        decivolts: voltage,
    })
}

/// Decode exactly one UART frame. The receive driver must discard partial
/// frames on timeout or overrun. Optional relay bytes never dispatch commands.
pub fn decode(frame: &[u8]) -> Result<Reply, Error> {
    let body = frame_body(frame)?;
    if body.first() == Some(&VALUES) {
        return decode_values(body).map(Reply::Sample);
    }
    match decode_lcm_poll_payload(body).map_err(|_| Error::Payload)? {
        LcmPollReply::Disabled => Ok(Reply::Disabled),
        LcmPollReply::Active(sample) => Ok(Reply::Sample(telemetry_from_refloat(&sample))),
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
    /// Polling Refloat (`identified == false` sends the board identity string);
    /// counts consecutive missed probes (`0..=2`).
    Refloat { identified: bool, misses: u8 },
    /// Spending `remaining` slots (`1..=49`) on generic VESC `GET_VALUES` before reprobing.
    VescFallback { remaining: u8 },
}

impl Default for LinkPhase {
    fn default() -> Self {
        Self::Refloat {
            identified: false,
            misses: 0,
        }
    }
}

impl LinkPhase {
    const fn on_miss(self) -> Self {
        match self {
            Self::Refloat { identified, misses } if misses < REFLOAT_MAX_MISSES => Self::Refloat {
                identified,
                misses: misses + 1,
            },
            Self::Refloat { .. } | Self::VescFallback { .. } => Self::VescFallback {
                remaining: VESC_FALLBACK_SLOTS,
            },
        }
    }
}

/// Wire protocol of the single outstanding request in [`Link`].
#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingSource {
    Refloat,
    Vesc,
}

/// Single outstanding request. Start a new slot only after a reply or timeout.
#[derive(Default)]
pub struct Link {
    pending: Option<PendingSource>,
    phase: LinkPhase,
}

impl Link {
    /// Return the next short packet. After three missed polls or a disabled
    /// response, spend 49 slots on `GET_VALUES` before rechecking Refloat.
    pub fn request(&mut self, board: Board) -> &'static [u8] {
        if self.pending == Some(PendingSource::Refloat) {
            self.phase = self.phase.on_miss();
        }
        match self.phase {
            LinkPhase::VescFallback { remaining } => {
                self.phase = if remaining > 1 {
                    LinkPhase::VescFallback {
                        remaining: remaining - 1,
                    }
                } else {
                    LinkPhase::Refloat {
                        identified: false,
                        misses: REFLOAT_MAX_MISSES,
                    }
                };
                self.pending = Some(PendingSource::Vesc);
                &GET_VALUES
            }
            LinkPhase::Refloat {
                identified: true, ..
            } => {
                self.pending = Some(PendingSource::Refloat);
                &const { encode_lcm_poll_frame::<8>(b"") }
            }
            LinkPhase::Refloat {
                identified: false, ..
            } => {
                self.pending = Some(PendingSource::Refloat);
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
    fn accept_source(&mut self, source: PendingSource, disabled: bool) -> Result<(), Error> {
        if self.pending != Some(source) {
            return Err(Error::Unexpected);
        }
        self.pending = None;
        if disabled {
            self.phase = LinkPhase::VescFallback {
                remaining: VESC_FALLBACK_SLOTS,
            };
        } else if source == PendingSource::Refloat {
            self.phase = LinkPhase::Refloat {
                identified: true,
                misses: 0,
            };
        }
        Ok(())
    }

    /// Accept one matching reply. A corrupt packet leaves the slot pending.
    #[inline(never)]
    pub fn receive(&mut self, frame: &[u8]) -> Result<Option<Telemetry>, Error> {
        let body = frame_body(frame)?;
        if body.first() == Some(&VALUES) {
            let sample = decode_values(body)?;
            self.accept_source(PendingSource::Vesc, false)?;
            return Ok(Some(sample));
        }
        match decode_lcm_poll_payload(body).map_err(|_| Error::Payload)? {
            LcmPollReply::Disabled => {
                self.accept_source(PendingSource::Refloat, true)?;
                Ok(None)
            }
            LcmPollReply::Active(sample) => {
                self.accept_source(PendingSource::Refloat, false)?;
                Ok(Some(telemetry_from_refloat(&sample)))
            }
        }
    }

    /// Accept one matching reply and report whether it is a parked Refloat
    /// sample that qualifies for guarded shutdown.
    pub fn receive_parked(&mut self, frame: &[u8]) -> Result<bool, Error> {
        Ok(self
            .receive(frame)?
            .as_ref()
            .is_some_and(Telemetry::is_safe_parked_for_shutdown))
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
                            let expected = is_safe_parked_flags(
                                flags.state,
                                motion,
                                flags.footpad.is_clear(),
                                flags.handtest,
                            ) && u32::from(erpm.unsigned_abs()) <= SHUTDOWN_MAX_ERPM
                                && input_amps.unsigned_abs() <= 1;
                            let sample = Telemetry {
                                source: Source::Refloat {
                                    state: flags.state,
                                    handtest: flags.handtest,
                                    brightness: None,
                                },
                                motion,
                                pads: flags.footpad,
                                fault: None,
                                erpm: i32::from(erpm),
                                input_centiamps: i32::from(input_amps) * 100,
                                decivolts: Decivolts::try_new(600).unwrap(),
                            };
                            assert_eq!(expected, sample.is_safe_parked_for_shutdown());
                        }
                    }
                }
            }
        }
    }
}
