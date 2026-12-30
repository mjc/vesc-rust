//! Short VESC UART framing (`0x02 <len: u8> <payload> <crc16_be: 2 B> 0x03`).
//!
//! Use [`ShortFrameDecoder`] for checked streaming or [`push_short_frame_byte`]
//! when a UART driver supplies the receive buffer.

use crate::crc16;

/// Short VESC frame start delimiter (`0x02`).
pub const SHORT_FRAME_START: u8 = 0x02;
/// Medium VESC frame start delimiter with a 16-bit payload length (`0x03`).
pub const PACKET_START_16B: u8 = 0x03;
/// Long VESC frame start delimiter with a 24-bit payload length (`0x04`).
pub const PACKET_START_24B: u8 = 0x04;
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
    let [start, len_slot, body @ .., crc_hi, crc_lo, end] = frame else {
        return false;
    };
    if body.is_empty() || body.len() > 255 {
        return false;
    }
    let body_len = body.len().to_le_bytes()[0];
    *start = SHORT_FRAME_START;
    *len_slot = body_len;
    let [hi, lo] = crc16(body).to_be_bytes();
    *crc_hi = hi;
    *crc_lo = lo;
    *end = SHORT_FRAME_END;
    true
}

/// Write a sealed short VESC frame for `payload` into the prefix of `out`.
///
/// Returns `Some(frame_len)` on success, or `None` when `payload.len()` is
/// outside `1..=255` or `out` is shorter than `payload.len() + SHORT_FRAME_OVERHEAD`.
#[must_use]
pub const fn write_short_frame(payload: &[u8], out: &mut [u8]) -> Option<usize> {
    if payload.is_empty() || payload.len() > 255 {
        return None;
    }
    let Some(frame_len) = payload.len().checked_add(SHORT_FRAME_OVERHEAD) else {
        return None;
    };
    let Some((frame, _)) = out.split_at_mut_checked(frame_len) else {
        return None;
    };
    let Some((_, rest)) = frame.split_at_mut_checked(2) else {
        return None;
    };
    let Some((body, _)) = rest.split_at_mut_checked(payload.len()) else {
        return None;
    };
    body.copy_from_slice(payload);
    if seal_short_frame(frame) {
        Some(frame_len)
    } else {
        None
    }
}

/// Encode `payload` into an exact-size sealed short VESC frame `[u8; N]`.
///
/// Returns `None` when `payload.len()` is outside `1..=255` or
/// `N != payload.len() + SHORT_FRAME_OVERHEAD`.
#[must_use]
pub const fn encode_short_frame<const N: usize>(payload: &[u8]) -> Option<[u8; N]> {
    let mut frame = [0_u8; N];
    match write_short_frame(payload, &mut frame) {
        Some(written) if written == N => Some(frame),
        _ => None,
    }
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
/// Start with `used = 0` and keep the same buffer between calls. Reset it
/// on timeout. A start in place of a missing delimiter begins the next
/// frame when verification is enabled.
///
/// # Errors
///
/// Returns [`ShortFrameError::InvalidLength`] if the length byte is `0` or
/// exceeds the buffer capacity, or progress is out of bounds. Returns [`ShortFrameError::InvalidFrame`] when
/// `verify_crc` is `true` and the trailing delimiter or CRC fails.
#[inline]
pub fn push_short_frame_byte(
    buf: &mut [u8],
    used: &mut usize,
    byte: u8,
    verify_crc: bool,
) -> Result<Option<usize>, ShortFrameError> {
    // Only retain progress on incomplete frames. All rejection paths reset.
    let pos = core::mem::take(used);
    if pos == 0 && byte != SHORT_FRAME_START {
        return Ok(None);
    }
    let slot = buf.get_mut(pos).ok_or(ShortFrameError::InvalidLength)?;
    *slot = byte;
    if pos == 0 {
        *used = 1;
        return Ok(None);
    }

    let [SHORT_FRAME_START, len, ..] = &*buf else {
        return Err(ShortFrameError::InvalidFrame);
    };
    let expected = usize::from(*len).saturating_add(SHORT_FRAME_OVERHEAD);
    if *len == 0 || expected > buf.len() || pos >= expected {
        return Err(ShortFrameError::InvalidLength);
    }
    let received = pos.saturating_add(1);
    if received < expected {
        *used = received;
        return Ok(None);
    }
    if verify_crc && buf.get(..expected).and_then(parse_short_frame).is_none() {
        // A dropped delimiter may have put the next start in its place.
        // The first byte in the buffer is already SHORT_FRAME_START.
        *used = usize::from(byte == SHORT_FRAME_START);
        return Err(ShortFrameError::InvalidFrame);
    }
    Ok(Some(expected))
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
    fn missing_end_does_not_consume_the_next_start() {
        let frame = [2, 1, 0, 0, 0, 3]; // XMODEM CRC of a single zero is zero.
        let mut decoder = ShortFrameDecoder::<6>::new();
        for &byte in &frame[..5] {
            assert_eq!(decoder.push(byte), Ok(None));
        }
        assert_eq!(decoder.push(2), Err(ShortFrameError::InvalidFrame));
        for &byte in &frame[1..5] {
            assert_eq!(decoder.push(byte), Ok(None));
        }
        assert_eq!(decoder.push(3), Ok(Some(frame.as_slice())));
    }

    #[test]
    fn external_buffer_rejects_stale_progress_even_with_deferred_crc() {
        let mut buf = [2, 1, 0, 0, 0, 3, 0];
        for mut used in [6, usize::MAX] {
            assert_eq!(
                super::push_short_frame_byte(&mut buf, &mut used, 0, false),
                Err(ShortFrameError::InvalidLength)
            );
            assert_eq!(used, 0);
        }
    }

    #[test]
    fn short_frame_size_limits() {
        for frame in [[0; 5].as_mut_slice(), [0; 261].as_mut_slice()] {
            assert!(!seal_short_frame(frame));
        }
        let mut max = [2; 260];
        assert!(seal_short_frame(&mut max));
        assert_eq!(max[1], 255);
        assert_eq!(parse_short_frame(&max), Some(&[2; 255][..]));
        let mut decoder = ShortFrameDecoder::<260>::new();
        for &byte in &max[..259] {
            assert_eq!(decoder.push(byte), Ok(None));
        }
        assert_eq!(decoder.push(3), Ok(Some(max.as_slice())));
    }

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

    #[test]
    fn write_and_encode_short_frame_round_trip_and_reject_bad_sizes() {
        const ENCODED: Option<[u8; 8]> = super::encode_short_frame::<8>(&[36, 101, 24]);
        let frame = ENCODED.expect("exact size encodes in const context");
        assert_eq!(frame[0], SHORT_FRAME_START);
        assert_eq!(frame[1], 3);
        assert_eq!(frame[7], SHORT_FRAME_END);
        assert_eq!(parse_short_frame(&frame), Some(&[36, 101, 24][..]));

        let mut buf = [0xaa_u8; 10];
        assert_eq!(super::write_short_frame(&[36, 101, 24], &mut buf), Some(8));
        assert_eq!(&buf[..8], &frame);
        assert_eq!(&buf[8..], &[0xaa, 0xaa]);

        assert_eq!(super::encode_short_frame::<7>(&[36, 101, 24]), None);
        assert_eq!(super::encode_short_frame::<9>(&[36, 101, 24]), None);
        assert_eq!(super::encode_short_frame::<5>(&[]), None);
        assert_eq!(super::write_short_frame(&[], &mut buf), None);
        assert_eq!(super::write_short_frame(&[0; 256], &mut [0; 261]), None);
    }
}
