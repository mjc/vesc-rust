//! Shared LCM wire CRC, recovery protocol and boot selection.
#![no_std]
#![forbid(unsafe_code)]

/// Continue VESC UART CRC-16/XMODEM over another slice.
pub(crate) const fn crc_from(crc: u16, bytes: &[u8]) -> u16 {
    vesc_protocol::crc16_update(crc, bytes)
}

/// VESC UART CRC-16/XMODEM.
#[must_use]
pub const fn crc(bytes: &[u8]) -> u16 {
    vesc_protocol::crc16(bytes)
}

/// LCM recovery protocol and boot selection.
pub mod recovery;
