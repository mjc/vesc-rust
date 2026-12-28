//! Short VESC frames. See lukash/refloat 4d800386f2 src/lcm.c and src/state.c.
use crate::{Board, MAX_FRAME};

const POLL: [u8; 3] = [36, 101, 24];
const VALUES: u8 = 4;

/// Maximum absolute duty cycle percentage allowed in Refloat riding frames.
const MAX_RIDING_DUTY_PCT: u8 = 100;
/// Maximum absolute pitch angle (degrees) allowed in Refloat parked frames.
const MAX_PARKED_PITCH_DEG: u8 = 180;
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

/// Refloat LCM telemetry state codes (`0..=15`), carried in the low nibble of
/// the `flags` byte after the `[36, 101, 24]` poll header
/// (`lukash/refloat 4d800386f2 src/lcm.c` and `src/state.c`).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefloatState {
    /// State `0`: startup (neither riding nor shutdown-eligible).
    Startup = 0,
    /// State `1`: running.
    Running = 1,
    /// State `2`: running with tiltback.
    Tiltback = 2,
    /// State `3`: running with wheelslip.
    Wheelslip = 3,
    /// State `4`: darkride (inverted headlight direction).
    Darkride = 4,
    /// State `5`: running in flywheel mode.
    Flywheel = 5,
    /// State `6`: parked and eligible for guarded shutdown.
    Parked6 = 6,
    /// State `7`: parked and eligible for guarded shutdown.
    Parked7 = 7,
    /// State `8`: parked and eligible for guarded shutdown.
    Parked8 = 8,
    /// State `9`: parked and eligible for guarded shutdown.
    Parked9 = 9,
    /// State `10`: parked and eligible for guarded shutdown.
    Parked10 = 10,
    /// State `11`: parked and eligible for guarded shutdown.
    Parked11 = 11,
    /// State `12`: parked and eligible for guarded shutdown.
    Parked12 = 12,
    /// State `13`: parked and eligible for guarded shutdown.
    Parked13 = 13,
    /// State `14`: non-riding state explicitly excluded from guarded shutdown.
    ShutdownExcluded = 14,
    /// State `15`: parked and eligible for guarded shutdown.
    Parked15 = 15,
}

impl RefloatState {
    /// Decode a 4-bit Refloat state code (`0..=15`), returning `None` if `raw > 15`.
    #[inline(always)]
    #[must_use]
    pub const fn from_nibble(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Startup),
            1 => Some(Self::Running),
            2 => Some(Self::Tiltback),
            3 => Some(Self::Wheelslip),
            4 => Some(Self::Darkride),
            5 => Some(Self::Flywheel),
            6 => Some(Self::Parked6),
            7 => Some(Self::Parked7),
            8 => Some(Self::Parked8),
            9 => Some(Self::Parked9),
            10 => Some(Self::Parked10),
            11 => Some(Self::Parked11),
            12 => Some(Self::Parked12),
            13 => Some(Self::Parked13),
            14 => Some(Self::ShutdownExcluded),
            15 => Some(Self::Parked15),
            _ => None,
        }
    }

    /// Return the raw 4-bit wire value (`0..=15`).
    #[inline(always)]
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    /// Return `true` when this state represents riding (`1..=5`).
    #[inline(always)]
    #[must_use]
    pub const fn is_riding(self) -> bool {
        match self {
            Self::Running | Self::Tiltback | Self::Wheelslip | Self::Darkride | Self::Flywheel => {
                true
            }
            Self::Startup
            | Self::Parked6
            | Self::Parked7
            | Self::Parked8
            | Self::Parked9
            | Self::Parked10
            | Self::Parked11
            | Self::Parked12
            | Self::Parked13
            | Self::ShutdownExcluded
            | Self::Parked15 => false,
        }
    }

    /// Interpret the state-dependent `level` byte as a validated [`Motion`].
    ///
    /// Riding states (`1..=5`) require `duty <= 100` (with [`Self::Darkride`]
    /// setting `inverted = true`). All other states require `pitch <= 180`.
    #[inline(always)]
    pub const fn motion(self, level: u8) -> Result<Motion, Error> {
        let is_riding = self.is_riding();
        let limit = if is_riding {
            MAX_RIDING_DUTY_PCT
        } else {
            MAX_PARKED_PITCH_DEG
        };
        if level > limit {
            return Err(Error::Payload);
        }
        Ok(if is_riding {
            Motion::Riding {
                duty: level,
                inverted: self.as_u8() == Self::Darkride.as_u8(),
            }
        } else {
            Motion::Parked { pitch: level }
        })
    }

    /// Return `true` when this state allows guarded button-hold shutdown
    /// (`6..=13 | 15`, explicitly excluding `0`, riding states `1..=5`, and `14`).
    #[inline(always)]
    #[must_use]
    pub const fn allows_shutdown(self) -> bool {
        match self {
            Self::Parked6
            | Self::Parked7
            | Self::Parked8
            | Self::Parked9
            | Self::Parked10
            | Self::Parked11
            | Self::Parked12
            | Self::Parked13
            | Self::Parked15 => true,
            Self::Startup
            | Self::Running
            | Self::Tiltback
            | Self::Wheelslip
            | Self::Darkride
            | Self::Flywheel
            | Self::ShutdownExcluded => false,
        }
    }
}

/// Parsed and validated Refloat `flags` byte (first byte after the poll header).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RefloatFlags {
    /// Decoded 4-bit state code (`0..=15`).
    pub state: RefloatState,
    /// Two-bit left/right footpad contact mask (`0..=3`).
    pub pads: u8,
    /// Handtest flag bit (`0x80`).
    pub handtest: bool,
}

impl RefloatFlags {
    /// Low-nibble mask for the Refloat state code (`0x0F`).
    const STATE_MASK: u8 = 0x0f;
    /// Bit shift of the 2-bit left/right footpad contact field.
    const PADS_SHIFT: u8 = 4;
    /// Unshifted mask for the 2-bit left/right footpad contact field (`0b11`).
    const PADS_MASK: u8 = 0b11;
    /// Reserved bit (`0x40`); frames with this bit set are rejected.
    const FLAG_RESERVED: u8 = 1 << 6;
    /// Handtest flag bit (`0x80`).
    const FLAG_HANDTEST: u8 = 1 << 7;

    /// Parse a raw `flags` byte, rejecting frames with the reserved bit set.
    #[inline(always)]
    pub const fn parse(raw: u8) -> Result<Self, Error> {
        if raw & Self::FLAG_RESERVED != 0 {
            return Err(Error::Payload);
        }
        let Some(state) = RefloatState::from_nibble(raw & Self::STATE_MASK) else {
            return Err(Error::Payload);
        };
        Ok(Self {
            state,
            pads: (raw >> Self::PADS_SHIFT) & Self::PADS_MASK,
            handtest: raw & Self::FLAG_HANDTEST != 0,
        })
    }
}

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

/// Meaning of the state-dependent byte in a Refloat reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    /// Stopped or charging.
    Parked {
        /// Absolute pitch, zero when lift detection is disabled.
        pitch: u8,
    },
    /// Running, including tiltback, wheelslip, darkride or flywheel.
    Riding {
        /// Absolute motor duty in percent.
        duty: u8,
        /// Darkride reverses the lights.
        inverted: bool,
    },
}

/// Source of a telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// External light module poll.
    Refloat,
    /// Generic VESC GET_VALUES fallback.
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

pub use lcm_protocol::crc;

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
    let decivolts = voltage(bytes[27], bytes[28])?;
    Ok((bytes, permille as u16, decivolts))
}

struct ValidRefloat<'a> {
    head: &'a [u8; 9],
    flags: RefloatFlags,
    motion: Motion,
    brightness: Option<[u8; 3]>,
    decivolts: u16,
}

#[inline(always)]
fn validate_refloat_after_poll(after_poll: &[u8]) -> Result<ValidRefloat<'_>, Error> {
    let Some((head, rest)) = after_poll.split_first_chunk::<9>() else {
        return Err(Error::Payload);
    };
    let flags = RefloatFlags::parse(head[0])?;
    let motion = flags.state.motion(head[2])?;
    let brightness = if rest.is_empty() {
        None
    } else {
        let Some((rgb, _)) = rest.split_first_chunk::<3>() else {
            return Err(Error::Payload);
        };
        if rgb.iter().any(|&b| b > 100) {
            return Err(Error::Payload);
        }
        Some(*rgb)
    };
    let decivolts = voltage(head[7], head[8])?;
    Ok(ValidRefloat {
        head,
        flags,
        motion,
        brightness,
        decivolts,
    })
}

/// Decode exactly one UART frame. The receive driver must discard partial
/// frames on timeout or overrun. Optional relay bytes never dispatch commands.
pub fn decode(frame: &[u8]) -> Result<Reply, Error> {
    let body = frame_body(frame)?;
    if body.first() == Some(&VALUES) {
        return values(body).map(Reply::Sample);
    }
    let [36, 101, 24, after_poll @ ..] = body else {
        return Err(Error::Payload);
    };
    if after_poll.is_empty() {
        return Ok(Reply::Disabled);
    }
    let ValidRefloat {
        head,
        flags,
        motion,
        brightness,
        decivolts,
    } = validate_refloat_after_poll(after_poll)?;
    Ok(Reply::Sample(Telemetry {
        source: Source::Refloat,
        motion,
        state: Some(flags.state),
        pads: flags.pads,
        handtest: flags.handtest,
        fault: head[1],
        erpm: i32::from(i16::from_be_bytes([head[3], head[4]])),
        input_centiamps: i32::from(i16::from_be_bytes([head[5], head[6]])) * 100,
        decivolts,
        brightness,
    }))
}

// Inlining lets the LCM keep just the validity check when it needs no display.
#[inline(always)]
fn voltage(hi: u8, lo: u8) -> Result<u16, Error> {
    let v = i16::from_be_bytes([hi, lo]);
    if v <= 0 {
        return Err(Error::Payload);
    }
    Ok(v as u16)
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

const fn finish(frame: &mut [u8]) {
    assert!(vesc_protocol::seal_short_frame(frame));
}

// All poll requests are constant. Store complete frames in flash, including
// the terminating NUL of the optional Refloat device name and the wire CRC.
const fn poll<const N: usize>(name: &[u8]) -> [u8; N] {
    let mut frame = [0; N];
    let (_, rest) = frame.split_at_mut(2);
    let (cmd, rest) = rest.split_at_mut(POLL.len());
    cmd.copy_from_slice(&POLL);
    let (id, _) = rest.split_at_mut(rest.len() - 3);
    id.copy_from_slice(name);
    finish(&mut frame);
    frame
}

const GET_VALUES: [u8; 6] = {
    let mut frame = [0, 0, VALUES, 0, 0, 0];
    finish(&mut frame);
    frame
};

/// Encode a Refloat charging notification from measured tenths of volts and amps.
/// Only boards with validated charger sensing should send this.
pub fn encode_charge(active: bool, decivolts: i16, deciamps: i16) -> [u8; 14] {
    let [vh, vl] = decivolts.to_be_bytes();
    let [ch, cl] = deciamps.to_be_bytes();
    let mut out = [
        0,
        0,
        36,
        101,
        28,
        151,
        u8::from(active),
        vh,
        vl,
        ch,
        cl,
        0,
        0,
        0,
    ];
    finish(&mut out);
    out
}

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
    /// response, spend 49 slots on GET_VALUES before rechecking Refloat.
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
                &const { poll::<8>(b"") }
            }
            LinkPhase::Unidentified { .. } => {
                self.pending = Some(Source::Refloat);
                match board {
                    Board::PintV => &const { poll::<20>(b"PintV_0_1_0\0") },
                    Board::Xrv => &const { poll::<18>(b"XRV_0_1_0\0") },
                    Board::Gtv => &const { poll::<18>(b"GTV_0_1_0\0") },
                    Board::AdvP42a | Board::AdvDg40 => &const { poll::<18>(b"ADV_0_1_0\0") },
                    Board::Adv2 => &const { poll::<19>(b"ADV2_0_1_0\0") },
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
        let [36, 101, 24, after_poll @ ..] = body else {
            return Err(Error::Payload);
        };
        let refloat = if after_poll.is_empty() {
            None
        } else {
            Some(validate_refloat_after_poll(after_poll)?)
        };
        if self.pending != Some(Source::Refloat) {
            return Err(Error::Unexpected);
        }
        self.pending = None;
        let Some(valid) = refloat else {
            self.phase = LinkPhase::VescFallback {
                remaining: VESC_FALLBACK_SLOTS,
            };
            return Ok(false);
        };
        self.phase = LinkPhase::Identified { misses: 0 };
        let erpm = i16::from_be_bytes([valid.head[3], valid.head[4]]);
        let amps = i16::from_be_bytes([valid.head[5], valid.head[6]]);
        Ok(is_safe_parked_flags(
            valid.flags.state,
            valid.motion,
            valid.flags.pads,
            valid.flags.handtest,
        ) && erpm.unsigned_abs() <= SHUTDOWN_MAX_ERPM as u16
            && amps.unsigned_abs() <= SHUTDOWN_MAX_REFLOAT_AMPS)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refloat_state_round_trips_and_classifies_all_nibbles() {
        for raw in 0..=15u8 {
            let state = RefloatState::from_nibble(raw).expect("valid 4-bit state");
            assert_eq!(state.as_u8(), raw);
            let allows = matches!(raw, 6..=13 | 15);
            assert_eq!(state.allows_shutdown(), allows, "raw={raw}");
            if matches!(raw, 1..=5) {
                assert_eq!(
                    state.motion(100),
                    Ok(Motion::Riding {
                        duty: 100,
                        inverted: raw == 4,
                    })
                );
                assert_eq!(state.motion(101), Err(Error::Payload));
            } else {
                assert_eq!(state.motion(180), Ok(Motion::Parked { pitch: 180 }));
                assert_eq!(state.motion(181), Err(Error::Payload));
            }
        }
        for raw in 16..=u8::MAX {
            assert_eq!(RefloatState::from_nibble(raw), None);
        }
    }

    #[test]
    fn refloat_flags_reject_reserved_bit_and_extract_fields() {
        for raw in 0..=u8::MAX {
            let parsed = RefloatFlags::parse(raw);
            if raw & 0x40 != 0 {
                assert_eq!(parsed, Err(Error::Payload), "raw={raw:#x}");
            } else {
                let flags = parsed.expect("unreserved flags should parse");
                assert_eq!(flags.state.as_u8(), raw & 0x0f);
                assert_eq!(flags.pads, (raw >> 4) & 0b11);
                assert_eq!(flags.handtest, raw & 0x80 != 0);
            }
        }
    }
}
