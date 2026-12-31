//! Bounded, allocation-free firmware logging.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::fmt;

use vesc_math::DivConst;

/// Failure reported when a bounded log cannot be sent to firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogError {
    /// The fixed buffer overflowed; no partial message was sent.
    Truncated,
    /// The payload contains a NUL byte and cannot be sent as a C string.
    InteriorNul,
    /// The target firmware does not expose its logging slot.
    Unsupported,
}

impl_error!(LogError {
    Truncated => "firmware log message exceeds its fixed buffer",
    InteriorNul => "firmware log message contains an interior NUL byte",
    Unsupported => "firmware logging is unavailable",
});

fn decimal_bytes(buffer: &mut [u8; 10], mut value: u32) -> &[u8] {
    let mut remaining = buffer.iter_mut().rev();
    for slot in remaining.by_ref() {
        let (next, digit) = value.div_rem_const::<10>();
        *slot = b'0' + u8::try_from(digit).unwrap_or(0);
        if next == 0 {
            break;
        }
        value = next;
    }
    let start = remaining.len();
    buffer.get(start..).unwrap_or_default()
}

struct LogWriter<'a> {
    bytes: &'a mut [u8],
    len: &'a mut usize,
    truncated: &'a mut bool,
    interior_nul: &'a mut bool,
}

impl LogWriter<'_> {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_bytes(&mut self, bytes: &[u8]) {
        let limit = self.bytes.len().saturating_sub(1);
        for &byte in bytes {
            if byte == 0 {
                *self.interior_nul = true;
                continue;
            }
            if *self.len < limit
                && let Some(slot) = self.bytes.get_mut(*self.len)
            {
                *slot = byte;
                *self.len += 1;
            } else {
                *self.truncated = true;
            }
        }
        if let Some(terminator) = self.bytes.get_mut((*self.len).min(limit)) {
            *terminator = 0;
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_u8_decimal(&mut self, value: u8) {
        let (tens_and_hundreds, ones) = value.div_rem_const::<10>();
        let (hundreds, tens) = tens_and_hundreds.div_rem_const::<10>();
        let digits = [b'0' + hundreds, b'0' + tens, b'0' + ones];
        let first = usize::from(value < 100) + usize::from(value < 10);
        if let Some(slice) = digits.get(first..) {
            self.write_bytes(slice);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_u32(&mut self, value: u32) {
        self.write_bytes(decimal_bytes(&mut [0; 10], value));
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_i32(&mut self, value: i32) {
        if value < 0 {
            self.write_bytes(b"-");
        }
        self.write_u32(value.unsigned_abs());
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_hex(&mut self, value: u32) {
        let mut buf = [0_u8; 10];
        buf[0] = b'0';
        buf[1] = b'x';
        for (index, slot) in buf[2..].iter_mut().enumerate() {
            let shift = 28 - (index * 4);
            let nibble = u8::try_from((value >> shift) & 0x0f).unwrap_or(0);
            *slot = if nibble < 10 {
                b'0' + nibble
            } else {
                b'a' + (nibble - 10)
            };
        }
        self.write_bytes(&buf);
    }
}

fn flush_log(
    bytes: &[u8],
    len: usize,
    truncated: bool,
    interior_nul: bool,
) -> Result<usize, LogError> {
    if truncated {
        return Err(LogError::Truncated);
    }
    if interior_nul {
        return Err(LogError::InteriorNul);
    }
    // SAFETY: `FirmwareLog::new` enforces `CAPACITY > 0` at compile time,
    // and `bytes` is zero-initialized with `bytes[len]` kept as `0` after
    // every write, so `bytes` is always NUL-terminated.
    let sent = unsafe { crate::ffi::printf_data(bytes.as_ptr().cast()) };
    sent.map(|()| len).ok_or(LogError::Unsupported)
}

/// A fixed-capacity log message that never allocates.
pub struct FirmwareLog<const CAPACITY: usize> {
    bytes: [u8; CAPACITY],
    len: usize,
    truncated: bool,
    interior_nul: bool,
}

impl<const CAPACITY: usize> FirmwareLog<CAPACITY> {
    /// Send a C string prefix followed by a decimal number. Both parts are
    /// NUL-free by construction, so only the combined length needs checking.
    pub fn send_decimal(
        effects: &crate::FirmwareEffects,
        prefix: &core::ffi::CStr,
        value: u32,
    ) -> Result<(), LogError> {
        let mut log = Self::new();
        let (_, mut out) = log.bytes.split_last_mut().ok_or(LogError::Truncated)?;
        let mut digits = [0; 10];
        for part in [prefix.to_bytes(), decimal_bytes(&mut digits, value)] {
            let (dst, rest) = out
                .split_at_mut_checked(part.len())
                .ok_or(LogError::Truncated)?;
            for (slot, byte) in dst.iter_mut().zip(part) {
                *slot = *byte;
            }
            out = rest;
            log.len += part.len();
        }
        log.flush(effects).map(drop)
    }

    /// Create an empty log. One byte is reserved for the firmware C terminator.
    ///
    /// `CAPACITY` must be at least 1; zero-capacity logs are rejected at
    /// compile time.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(
                CAPACITY > 0,
                "FirmwareLog capacity must be at least 1 for the NUL terminator"
            );
        }
        Self {
            bytes: [0; CAPACITY],
            len: 0,
            truncated: false,
            interior_nul: false,
        }
    }

    /// Return the bytes currently buffered, excluding the C terminator.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or(&self.bytes)
    }

    /// Return whether input exceeded the fixed message capacity.
    #[must_use]
    pub const fn is_truncated(&self) -> bool {
        self.truncated
    }

    fn writer(&mut self) -> LogWriter<'_> {
        LogWriter {
            bytes: &mut self.bytes,
            len: &mut self.len,
            truncated: &mut self.truncated,
            interior_nul: &mut self.interior_nul,
        }
    }

    /// Append bytes, retaining the prefix that fits in the fixed buffer.
    #[inline]
    pub fn write_bytes(&mut self, bytes: &[u8]) {
        self.writer().write_bytes(bytes);
    }

    /// Append one byte value as allocation-free base-10 ASCII.
    #[inline]
    pub fn write_u8_decimal(&mut self, value: u8) {
        self.writer().write_u8_decimal(value);
    }

    /// Append one unsigned 32-bit integer as allocation-free base-10 ASCII.
    #[inline]
    pub fn write_u32(&mut self, value: u32) {
        self.writer().write_u32(value);
    }

    /// Append one signed 32-bit integer as allocation-free base-10 ASCII.
    #[inline]
    pub fn write_i32(&mut self, value: i32) {
        self.writer().write_i32(value);
    }

    /// Append one unsigned 32-bit integer as allocation-free lowercase `0x`-prefixed hexadecimal.
    #[inline]
    pub fn write_hex(&mut self, value: u32) {
        self.writer().write_hex(value);
    }

    /// Send the complete message through firmware's constant `%s` path.
    #[inline]
    pub fn flush(&self, _effects: &crate::FirmwareEffects) -> Result<usize, LogError> {
        flush_log(&self.bytes, self.len, self.truncated, self.interior_nul)
    }
}

impl<const CAPACITY: usize> Default for FirmwareLog<CAPACITY> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAPACITY: usize> fmt::Write for FirmwareLog<CAPACITY> {
    fn write_str(&mut self, value: &str) -> fmt::Result {
        self.write_bytes(value.as_bytes());
        Ok(())
    }
}
