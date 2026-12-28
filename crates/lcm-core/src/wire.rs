//! Short VESC frames. See lukash/refloat 4d800386f2 src/lcm.c and src/state.c.
use crate::{Board, MAX_FRAME};

const POLL: [u8; 3] = [36, 101, 24];
const VALUES: u8 = 4;

/// Refloat LCM telemetry state codes and flag bits carried in the first byte
/// after the `[36, 101, 24]` poll header (`lukash/refloat 4d800386f2 src/lcm.c`
/// and `src/state.c`).
pub mod refloat_state {
    /// First riding state (`1..=5` are riding states).
    pub const RIDING_MIN: u8 = 1;
    /// Last riding state (`1..=5` are riding states).
    pub const RIDING_MAX: u8 = 5;
    /// Darkride riding state (`4`): headlight direction is inverted.
    pub const DARKRIDE: u8 = 4;
    /// First parked state safe for guarded shutdown (`6..=13 | 15`).
    pub const PARKED_MIN: u8 = 6;
    /// Last parked state safe for guarded shutdown (`15`).
    pub const PARKED_MAX: u8 = 15;
    /// State `14` is explicitly excluded from parked shutdown eligibility.
    pub const SHUTDOWN_EXCLUDED: u8 = 14;

    /// Low-nibble mask for the Refloat state code (`0x0F`).
    pub const STATE_MASK: u8 = 0x0f;
    /// Bit shift of the 2-bit left/right footpad contact field in `flags`.
    pub const PADS_SHIFT: u8 = 4;
    /// Unshifted mask for the 2-bit left/right footpad contact field (`0b11`).
    pub const PADS_MASK: u8 = 0b11;
    /// Reserved bit in `flags` (`0x40`); frames with this bit set are rejected.
    pub const FLAG_RESERVED: u8 = 1 << 6;
    /// Handtest flag bit in `flags` (`0x80`).
    pub const FLAG_HANDTEST: u8 = 1 << 7;

    /// Returns `true` when `state` is in the Refloat riding range (`1..=5`).
    #[inline(always)]
    #[must_use]
    pub const fn is_riding_state(state: u8) -> bool {
        state.wrapping_sub(RIDING_MIN) < (RIDING_MAX - RIDING_MIN + 1)
    }

    /// Returns `true` when `state` is a parked state safe for guarded shutdown
    /// (`6..=13 | 15`, explicitly excluding `14`).
    ///
    /// When passed a full `flags` byte, any set upper bit (`pads`, `reserved`,
    /// or `handtest`) yields `>= 16`, so this rejects unsafe flags directly.
    #[inline(always)]
    #[must_use]
    pub const fn is_parked_shutdown_state(state: u8) -> bool {
        state.wrapping_sub(PARKED_MIN) < (PARKED_MAX - PARKED_MIN + 1) && state != SHUTDOWN_EXCLUDED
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
    pub state: Option<u8>,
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
    brightness: Option<[u8; 3]>,
    decivolts: u16,
}

#[inline(always)]
fn validate_refloat_after_poll(after_poll: &[u8]) -> Result<ValidRefloat<'_>, Error> {
    let Some((head, rest)) = after_poll.split_first_chunk::<9>() else {
        return Err(Error::Payload);
    };
    let flags = head[0];
    let level = head[2];
    let state = flags & refloat_state::STATE_MASK;
    let limit = if refloat_state::is_riding_state(state) {
        100
    } else {
        180
    };
    if flags & refloat_state::FLAG_RESERVED != 0 || level > limit {
        return Err(Error::Payload);
    }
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
        brightness,
        decivolts,
    } = validate_refloat_after_poll(after_poll)?;
    let flags = head[0];
    let state = flags & refloat_state::STATE_MASK;
    let level = head[2];
    let motion = if refloat_state::is_riding_state(state) {
        Motion::Riding {
            duty: level,
            inverted: state == refloat_state::DARKRIDE,
        }
    } else {
        Motion::Parked { pitch: level }
    };
    Ok(Reply::Sample(Telemetry {
        source: Source::Refloat,
        motion,
        state: Some(state),
        pads: (flags >> refloat_state::PADS_SHIFT) & refloat_state::PADS_MASK,
        handtest: flags & refloat_state::FLAG_HANDTEST != 0,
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

/// Single outstanding request. Start a new slot only after a reply or timeout.
#[derive(Default)]
pub struct Link {
    pending: Option<Source>,
    // 0..=2: unidentified Refloat (misses 0..=2)
    // 3..=51: VESC GET_VALUES fallback (slots remaining = state - 2; 3 -> 2 reprobes)
    // 52..=54: identified Refloat (misses 0..=2)
    state: u8,
}

impl Link {
    /// Return the next short packet. After three missed polls or a disabled
    /// response, spend 49 slots on GET_VALUES before rechecking Refloat.
    pub fn request(&mut self, board: Board) -> &'static [u8] {
        if self.pending == Some(Source::Refloat) {
            self.state = if self.state == 2 || self.state == 54 {
                51
            } else {
                self.state + 1
            };
        }
        if self.state.wrapping_sub(3) < 49 {
            self.state -= 1;
            self.pending = Some(Source::Vesc);
            return &GET_VALUES;
        }
        self.pending = Some(Source::Refloat);
        if self.state >= 52 {
            return &const { poll::<8>(b"") };
        }
        match board {
            Board::PintV => &const { poll::<20>(b"PintV_0_1_0\0") },
            Board::Xrv => &const { poll::<18>(b"XRV_0_1_0\0") },
            Board::Gtv => &const { poll::<18>(b"GTV_0_1_0\0") },
            Board::AdvP42a | Board::AdvDg40 => &const { poll::<18>(b"ADV_0_1_0\0") },
            Board::Adv2 => &const { poll::<19>(b"ADV2_0_1_0\0") },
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
                self.state = 51;
                Ok(None)
            }
            Reply::Sample(t) => {
                if source == Source::Refloat {
                    self.state = 52;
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
        let head = if after_poll.is_empty() {
            None
        } else {
            Some(validate_refloat_after_poll(after_poll)?.head)
        };
        if self.pending != Some(Source::Refloat) {
            return Err(Error::Unexpected);
        }
        self.pending = None;
        let Some(head) = head else {
            self.state = 51;
            return Ok(false);
        };
        self.state = 52;
        let flags = head[0];
        let erpm = i16::from_be_bytes([head[3], head[4]]);
        let amps = i16::from_be_bytes([head[5], head[6]]);
        Ok(refloat_state::is_parked_shutdown_state(flags)
            && erpm.wrapping_add(10) as u16 <= 20
            && amps.wrapping_add(1) as u16 <= 2)
    }
}
