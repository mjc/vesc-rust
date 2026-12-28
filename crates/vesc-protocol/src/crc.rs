//! VESC UART CRC-16/XMODEM checksum helpers.
//!
//! Bare-metal targets (`target_os = "none"`) use the compact bitwise loop so
//! tiny Cortex-M0 images (such as the HK32F030M bootloader) never pay for a
//! 512-byte lookup table. Host builds use a compile-time 256-entry table.

#[cfg(not(target_os = "none"))]
const CRC16_TABLE: [u16; 256] = {
    let mut table = [0_u16; 256];
    let mut rem = table.as_mut_slice();
    let mut byte = 0_u8;
    while let Some((slot, rest)) = rem.split_first_mut() {
        *slot = crc16_byte(0, byte);
        rem = rest;
        byte = byte.wrapping_add(1);
    }
    table
};

const fn crc16_byte(mut crc: u16, byte: u8) -> u16 {
    crc ^= u16::from_be_bytes([byte, 0]);
    let mut bit = 0_u8;
    while bit < 8 {
        crc = if crc & 0x8000 != 0 {
            (crc << 1) ^ 0x1021
        } else {
            crc << 1
        };
        bit = bit.wrapping_add(1);
    }
    crc
}

/// Continue a VESC UART CRC-16/XMODEM checksum over `bytes`.
#[cfg(target_os = "none")]
#[must_use]
pub const fn crc16_update(mut crc: u16, mut bytes: &[u8]) -> u16 {
    while let Some((&byte, rest)) = bytes.split_first() {
        bytes = rest;
        crc = crc16_byte(crc, byte);
    }
    crc
}

/// Continue a VESC UART CRC-16/XMODEM checksum over `bytes`.
#[cfg(not(target_os = "none"))]
#[must_use]
pub const fn crc16_update(mut crc: u16, mut bytes: &[u8]) -> u16 {
    while let Some((&byte, rest)) = bytes.split_first() {
        bytes = rest;
        let [hi, _] = crc.to_be_bytes();
        #[expect(
            clippy::as_conversions,
            clippy::indexing_slicing,
            reason = "u8 index is always within the 256-entry lookup table"
        )]
        let entry = CRC16_TABLE[(hi ^ byte) as usize];
        crc = entry ^ (crc << 8);
    }
    crc
}

/// Compute the VESC UART CRC-16/XMODEM checksum for `bytes`.
#[must_use]
pub const fn crc16(bytes: &[u8]) -> u16 {
    crc16_update(0, bytes)
}

#[cfg(test)]
mod tests {
    use super::{crc16, crc16_byte, crc16_update};

    #[test]
    fn matches_standard_xmodem_vector() {
        assert_eq!(crc16(b"123456789"), 0x31c3);
        assert_eq!(crc16(&[]), 0);
    }

    #[test]
    fn incremental_update_matches_bitwise_reference() {
        let data = b"vesc-uart-crc16-incremental-check";
        let bitwise = data.iter().copied().fold(0_u16, crc16_byte);
        assert_eq!(crc16(data), bitwise);
        let (head, tail) = data.split_at(11);
        assert_eq!(crc16_update(crc16(head), tail), bitwise);
    }
}
