//! VESC UART CRC-16/XMODEM checksum helpers.
//!
//! Uses a tableless, inner-loop-free algebraic byte step for polynomial `0x1021`
//! (`x^12 + x^5 + 1`): zero lookup table, smaller and ~5–6× faster than bitwise
//! looping on Cortex-M0, and identical across bare-metal and host targets.

const fn crc16_byte(crc: u16, byte: u8) -> u16 {
    let x = (crc >> 8) ^ u16::from_be_bytes([0, byte]);
    let x = x ^ (x >> 4);
    (crc << 8) ^ (x << 12) ^ (x << 5) ^ x
}

/// Continue a VESC UART CRC-16/XMODEM checksum over `bytes`.
#[must_use]
pub const fn crc16_update(mut crc: u16, mut bytes: &[u8]) -> u16 {
    while let Some((&byte, rest)) = bytes.split_first() {
        bytes = rest;
        crc = crc16_byte(crc, byte);
    }
    crc
}

/// Compute the VESC UART CRC-16/XMODEM checksum for `bytes`.
#[must_use]
pub const fn crc16(bytes: &[u8]) -> u16 {
    crc16_update(0, bytes)
}

const fn crc32_with_poly(crc: u32, mut bytes: &[u8], poly: u32) -> u32 {
    let mut state = !crc;
    while let Some((&byte, rest)) = bytes.split_first() {
        bytes = rest;
        state ^= u32::from_le_bytes([byte, 0, 0, 0]);
        let mut bit = 0_u8;
        while bit < 8 {
            let mask = (state & 1).wrapping_neg();
            state = (state >> 1) ^ (poly & mask);
            bit = bit.wrapping_add(1);
        }
    }
    !state
}

/// Continue an IEEE 802.3 CRC-32 (`0xedb8_8320`) checksum over `bytes`.
///
/// Uses a tableless, branchless bitwise step so bare-metal Cortex-M0 builds
/// stay free of lookup tables, `u64`, and division helpers. Passing the output
/// of a previous call yields the same checksum as hashing the concatenated
/// slices in one pass (`crc32_ieee_update(crc32_ieee(a), b) == crc32_ieee(a || b)`).
#[must_use]
pub const fn crc32_ieee_update(crc: u32, bytes: &[u8]) -> u32 {
    crc32_with_poly(crc, bytes, 0xedb8_8320)
}

/// Compute the IEEE 802.3 CRC-32 (`0xedb8_8320`) checksum for `bytes`.
#[must_use]
pub const fn crc32_ieee(bytes: &[u8]) -> u32 {
    crc32_ieee_update(0, bytes)
}

/// Continue a Castagnoli CRC-32C (`0x82f6_3b78`) checksum over `bytes`.
///
/// Uses a tableless, branchless bitwise step so bare-metal Cortex-M0 builds
/// stay free of lookup tables, `u64`, and division helpers. Passing the output
/// of a previous call yields the same checksum as hashing the concatenated
/// slices in one pass (`crc32c_update(crc32c(a), b) == crc32c(a || b)`).
#[must_use]
pub const fn crc32c_update(crc: u32, bytes: &[u8]) -> u32 {
    crc32_with_poly(crc, bytes, 0x82f6_3b78)
}

/// Compute the Castagnoli CRC-32C (`0x82f6_3b78`) checksum for `bytes`.
#[must_use]
pub const fn crc32c(bytes: &[u8]) -> u32 {
    crc32c_update(0, bytes)
}

#[cfg(test)]
mod tests {
    use super::{
        crc16, crc16_byte, crc16_update, crc32_ieee, crc32_ieee_update, crc32c, crc32c_update,
    };

    fn crc16_byte_bitwise(mut crc: u16, byte: u8) -> u16 {
        crc ^= u16::from_be_bytes([byte, 0]);
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
        crc
    }

    #[test]
    fn matches_standard_xmodem_vector() {
        assert_eq!(crc16(b"123456789"), 0x31c3);
        assert_eq!(crc16(&[]), 0);
    }

    #[test]
    fn algebraic_step_matches_bitwise_reference_for_all_bytes() {
        for seed in [0_u16, 0x00ff, 0x1234, 0x8000, 0xabcd, 0xffff] {
            for byte in 0_u8..=u8::MAX {
                assert_eq!(
                    crc16_byte(seed, byte),
                    crc16_byte_bitwise(seed, byte),
                    "seed={seed:#06x} byte={byte:#04x}"
                );
            }
        }
    }

    #[test]
    fn incremental_update_matches_bitwise_reference() {
        let data = b"vesc-uart-crc16-incremental-check";
        let bitwise = data.iter().copied().fold(0_u16, crc16_byte_bitwise);
        assert_eq!(crc16(data), bitwise);
        let (head, tail) = data.split_at(11);
        assert_eq!(crc16_update(crc16(head), tail), bitwise);
    }

    #[test]
    fn crc32_ieee_matches_standard_vector_and_incremental_update() {
        const EMPTY: u32 = crc32_ieee(&[]);
        const CHECK: u32 = crc32_ieee(b"123456789");
        assert_eq!(EMPTY, 0);
        assert_eq!(CHECK, 0xcbf4_3926);
        assert_eq!(crc32_ieee(&[]), 0x0000_0000);
        assert_eq!(crc32_ieee(b"123456789"), 0xcbf4_3926);
        let data = b"123456789";
        let (head, tail) = data.split_at(4);
        assert_eq!(crc32_ieee_update(crc32_ieee(head), tail), 0xcbf4_3926);
    }

    #[test]
    fn crc32c_matches_standard_vector_and_incremental_update() {
        const EMPTY: u32 = crc32c(&[]);
        const CHECK: u32 = crc32c(b"123456789");
        assert_eq!(EMPTY, 0);
        assert_eq!(CHECK, 0xe306_9283);
        assert_eq!(crc32c(&[]), 0x0000_0000);
        assert_eq!(crc32c(b"123456789"), 0xe306_9283);
        let data = b"123456789";
        let (head, tail) = data.split_at(4);
        assert_eq!(crc32c_update(crc32c(head), tail), 0xe306_9283);
    }
}
