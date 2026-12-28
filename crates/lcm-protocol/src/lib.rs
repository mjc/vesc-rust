//! Shared LCM wire CRC, recovery protocol and boot selection.
#![no_std]
#![forbid(unsafe_code)]

// Bitwise XMODEM avoids a 512-byte lookup table.
/// VESC UART CRC-16/XMODEM.
pub const fn crc(mut bytes: &[u8]) -> u16 {
    let mut crc = 0u16;
    while let Some((&byte, rest)) = bytes.split_first() {
        bytes = rest;
        crc ^= (byte as u16) << 8;
        let mut bits = 8;
        while bits != 0 {
            bits -= 1;
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    crc
}

/// LCM recovery protocol and boot selection.
pub mod recovery;
