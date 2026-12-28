//! Shared LCM wire CRC, recovery protocol and boot selection.
#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::as_conversions,
        clippy::cast_lossless,
        clippy::cast_possible_truncation,
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss
    )
)]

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
