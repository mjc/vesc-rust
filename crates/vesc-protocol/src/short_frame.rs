//! Short VESC UART framing (`0x02 <len: u8> <payload> <crc16_be: 2 B> 0x03`).
//!
//! Shared across `lcm-protocol`, `lcm-core`, `lcm-fw`, `lcm-bridge`, and tests
//! so every producer and consumer uses one checked `no_std` implementation.

use crate::crc16;

/// Short VESC frame start delimiter (`0x02`).
pub const SHORT_FRAME_START: u8 = 0x02;
/// Short VESC frame end delimiter (`0x03`).
pub const SHORT_FRAME_END: u8 = 0x03;
/// Framing bytes around a short VESC payload: start, length, 2-byte CRC, end.
pub const SHORT_FRAME_OVERHEAD: usize = 5;

/// Reason a streaming short VESC frame byte was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShortFrameError {
    /// Declared payload length was `0` or exceeded the receive buffer capacity.
    InvalidLength,
    /// Trailing delimiter was not `0x03` or the CRC-16/XMODEM did not match.
    InvalidFrame,
}

/// Write the short-frame header (`0x02`, `len`), trailing CRC-16/XMODEM, and
/// `0x03` delimiter around the payload already placed in `frame[2..len - 3]`.
///
/// Returns `false` if `frame.len()` is outside `6..=260`.
#[must_use]
pub const fn seal_short_frame(frame: &mut [u8]) -> bool {
    if frame.len() < SHORT_FRAME_OVERHEAD + 1 || frame.len() > SHORT_FRAME_OVERHEAD + 255 {
        return false;
    }
    let (header, rest) = frame.split_at_mut(2);
    let (body, tail) = rest.split_at_mut(rest.len().saturating_sub(3));
    let [start, len_slot] = header else {
        return false;
    };
    let [crc_hi, crc_lo, end] = tail else {
        return false;
    };
    // `body.len()` is checked in `1..=255` above.
    #[expect(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        reason = "body.len() is explicitly bounded to 1..=255"
    )]
    let body_len = body.len() as u8;
    *start = SHORT_FRAME_START;
    *len_slot = body_len;
    let [hi, lo] = crc16(body).to_be_bytes();
    *crc_hi = hi;
    *crc_lo = lo;
    *end = SHORT_FRAME_END;
    true
}

/// Validate a complete short VESC frame and borrow its payload slice.
///
/// CRC-16/XMODEM (init `0`, no final XOR) evaluates to `0` over
/// `payload || crc_be` if and only if the checksum matches `crc16(payload)`.
#[must_use]
pub fn parse_short_frame(frame: &[u8]) -> Option<&[u8]> {
    let [SHORT_FRAME_START, len, rest @ .., SHORT_FRAME_END] = frame else {
        return None;
    };
    let payload_len = usize::from(*len);
    if payload_len == 0 || payload_len.checked_add(2) != Some(rest.len()) || crc16(rest) != 0 {
        return None;
    }
    rest.get(..payload_len)
}

/// Feed one received byte into an external receive buffer, returning
/// `Ok(Some(frame_len))` when a complete short frame has been buffered.
///
/// `verify_crc`: when `true`, validates `0x03` and CRC-16/XMODEM before
/// returning `Ok(Some(len))`; when `false`, returns as soon as the length
/// header's byte count is reached (letting callers inspect/verify later).
///
/// # Errors
///
/// Returns [`ShortFrameError::InvalidLength`] if the length byte is `0` or
/// exceeds `buf.len() - 5`, or [`ShortFrameError::InvalidFrame`] when
/// `verify_crc` is `true` and the trailing delimiter or CRC fails.
#[inline]
pub fn push_short_frame_byte(
    buf: &mut [u8],
    used: &mut usize,
    byte: u8,
    verify_crc: bool,
) -> Result<Option<usize>, ShortFrameError> {
    if *used == 0 {
        if byte == SHORT_FRAME_START
            && let Some(first) = buf.first_mut()
        {
            *first = byte;
            *used = 1;
        }
        return Ok(None);
    }
    if *used == 1 {
        let payload_len = usize::from(byte);
        let total = payload_len.saturating_add(SHORT_FRAME_OVERHEAD);
        if payload_len == 0 || total > buf.len() {
            *used = 0;
            return Err(ShortFrameError::InvalidLength);
        }
        if let Some(slot) = buf.get_mut(1) {
            *slot = byte;
            *used = 2;
        }
        return Ok(None);
    }
    if let Some(slot) = buf.get_mut(*used) {
        *slot = byte;
        *used = used.saturating_add(1);
    } else {
        *used = 0;
        return Err(ShortFrameError::InvalidLength);
    }
    let Some(&declared_len) = buf.get(1) else {
        *used = 0;
        return Err(ShortFrameError::InvalidLength);
    };
    let expected = usize::from(declared_len).saturating_add(SHORT_FRAME_OVERHEAD);
    if *used < expected {
        return Ok(None);
    }
    *used = 0;
    if !verify_crc {
        return Ok(Some(expected));
    }
    let Some(frame) = buf.get(..expected) else {
        return Err(ShortFrameError::InvalidFrame);
    };
    if parse_short_frame(frame).is_some() {
        Ok(Some(expected))
    } else {
        Err(ShortFrameError::InvalidFrame)
    }
}

/// Incremental decoder for short VESC frames backed by an inline buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShortFrameDecoder<const MAX_FRAME: usize> {
    buf: [u8; MAX_FRAME],
    used: usize,
}

impl<const MAX_FRAME: usize> Default for ShortFrameDecoder<MAX_FRAME> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_FRAME: usize> ShortFrameDecoder<MAX_FRAME> {
    /// Create an empty frame decoder.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_FRAME],
            used: 0,
        }
    }

    /// Discard any partially received bytes.
    pub fn reset(&mut self) {
        self.used = 0;
    }

    /// Push one byte and borrow the complete, CRC-verified raw frame when ready.
    ///
    /// # Errors
    ///
    /// Returns [`ShortFrameError`] on an out-of-range length byte, missing end
    /// delimiter, or invalid CRC-16/XMODEM.
    pub fn push(&mut self, byte: u8) -> Result<Option<&[u8]>, ShortFrameError> {
        match push_short_frame_byte(&mut self.buf, &mut self.used, byte, true)? {
            Some(len) => Ok(self.buf.get(..len)),
            None => Ok(None),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        SHORT_FRAME_END, SHORT_FRAME_START, ShortFrameDecoder, ShortFrameError, parse_short_frame,
        seal_short_frame,
    };

    #[test]
    fn seal_and_parse_round_trip() {
        let mut frame = [0_u8; 8];
        frame[2..5].copy_from_slice(&[36, 101, 24]);
        assert!(seal_short_frame(&mut frame));
        assert_eq!(frame[0], SHORT_FRAME_START);
        assert_eq!(frame[1], 3);
        assert_eq!(frame[7], SHORT_FRAME_END);
        assert_eq!(parse_short_frame(&frame), Some(&[36, 101, 24][..]));

        let mut bad_crc = frame;
        bad_crc[6] ^= 1;
        assert_eq!(parse_short_frame(&bad_crc), None);
    }

    #[test]
    fn streaming_decoder_ignores_noise_and_rejects_bad_frames() {
        let mut frame = [0_u8; 8];
        frame[2..5].copy_from_slice(&[36, 101, 24]);
        assert!(seal_short_frame(&mut frame));

        let mut dec = ShortFrameDecoder::<16>::new();
        assert_eq!(dec.push(0x00), Ok(None));
        assert_eq!(dec.push(0xff), Ok(None));
        for &b in &frame[..7] {
            assert_eq!(dec.push(b), Ok(None));
        }
        assert_eq!(dec.push(frame[7]), Ok(Some(frame.as_slice())));

        assert_eq!(dec.push(SHORT_FRAME_START), Ok(None));
        assert_eq!(dec.push(0), Err(ShortFrameError::InvalidLength));
        assert_eq!(dec.push(SHORT_FRAME_START), Ok(None));
        assert_eq!(dec.push(12), Err(ShortFrameError::InvalidLength));

        let mut corrupt = frame;
        corrupt[5] ^= 0x80;
        for &b in &corrupt[..7] {
            assert_eq!(dec.push(b), Ok(None));
        }
        assert_eq!(dec.push(corrupt[7]), Err(ShortFrameError::InvalidFrame));
    }
}
