/// Timer value for a `0` bit: high for 31 of 105 ticks at 84 MHz, about 370 ns.
pub const ZERO_PULSE: u16 = 31;
/// Timer value for a `1` bit: high for 72 of 105 ticks at 84 MHz, about 860 ns.
pub const ONE_PULSE: u16 = 72;
/// Timer value that ends a frame by holding the wire low.
pub const RESET_PULSE: u16 = 0;

/// Convert one byte to its eight timer pulses, most significant bit first.
///
/// Only needed with [`Ws2812Strip::paint`](super::Ws2812Strip::paint) or
/// direct `setup` calls on ARM targets.
///
/// # Examples
///
/// ```
/// use vesc_leds::stm32f4::{ONE_PULSE, ZERO_PULSE, encode_byte};
///
/// let pulses = encode_byte(0b1000_0001);
/// assert_eq!(pulses[0], ONE_PULSE);
/// assert_eq!(pulses[1], ZERO_PULSE);
/// assert_eq!(pulses[7], ONE_PULSE);
/// ```
#[must_use]
pub const fn encode_byte(byte: u8) -> [u16; 8] {
    const fn bit_pulse(byte: u8, bit: u8) -> u16 {
        if byte & bit == 0 {
            ZERO_PULSE
        } else {
            ONE_PULSE
        }
    }

    [
        bit_pulse(byte, 0x80),
        bit_pulse(byte, 0x40),
        bit_pulse(byte, 0x20),
        bit_pulse(byte, 0x10),
        bit_pulse(byte, 0x08),
        bit_pulse(byte, 0x04),
        bit_pulse(byte, 0x02),
        bit_pulse(byte, 0x01),
    ]
}

/// Encode `bytes` into consecutive 8-slot WS2812 PWM duty pulse chunks in `dst`
/// (MSB first per byte), returning the number of pulses written or `None` if
/// `dst` is too small.
#[must_use]
pub fn encode_bytes(dst: &mut [u16], bytes: &[u8]) -> Option<usize> {
    let written = bytes.len().checked_mul(8)?;
    let prefix = dst.get_mut(..written)?;
    encode_bytes_exact(prefix, bytes);
    Some(written)
}

/// Encode every byte in `bytes` into `dst` (caller ensures `dst.len() >= bytes.len() * 8`).
pub(crate) fn encode_bytes_exact(dst: &mut [u16], bytes: &[u8]) {
    for (chunk, &byte) in dst.as_chunks_mut::<8>().0.iter_mut().zip(bytes) {
        let mut bits = byte;
        for slot in chunk {
            *slot = if bits & 0x80 != 0 {
                ONE_PULSE
            } else {
                ZERO_PULSE
            };
            bits <<= 1;
        }
    }
}
#[cfg(test)]
mod encode_bytes_tests {
    use super::{ONE_PULSE, ZERO_PULSE, encode_byte, encode_bytes};

    #[test]
    fn encodes_consecutive_bytes_and_rejects_short_destination() {
        let bytes = [0x00, 0xa5, 0xff];
        let mut dst = [0_u16; 26];
        assert_eq!(encode_bytes(&mut dst, &bytes), Some(24));
        assert_eq!(&dst[..8], &[ZERO_PULSE; 8]);
        assert_eq!(&dst[8..16], &encode_byte(0xa5));
        assert_eq!(&dst[16..24], &[ONE_PULSE; 8]);
        assert_eq!(&dst[24..], &[0, 0]);

        let mut short = [0_u16; 23];
        assert_eq!(encode_bytes(&mut short, &bytes), None);
        assert_eq!(short, [0_u16; 23]);

        assert_eq!(encode_bytes(&mut [], &[]), Some(0));
    }
}
