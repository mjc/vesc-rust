//! 32 MHz HSI bitbanged WS2812 driver (GRB wire order, interrupts masked).

use super::mmio::write;
use crate::regs::{GPIO_BRR, GPIO_BSRR, is_swd_safe_1bit, is_valid_gpio_port};

#[inline(never)]
fn send_byte<const PORT: u32, const PIN: u8>(mut byte: u8) {
    let bit = 1_u32 << PIN;
    let set_reg = PORT + GPIO_BSRR;
    let reset_reg = PORT + GPIO_BRR;
    let mut bits = 8_u8;
    while bits != 0 {
        // SAFETY: toggling the caller-configured WS2812 data pin via BSRR/BRR.
        unsafe {
            if byte & 0x80 != 0 {
                // ~750 ns high (8 volatile writes at 32 MHz, matching Floatwheel io_ws2812.c).
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
            } else {
                // ~250 ns high (3 volatile writes at 32 MHz).
                write(set_reg, bit);
                write(set_reg, bit);
                write(set_reg, bit);
            }
            write(reset_reg, bit);
        }
        byte <<= 1;
        bits -= 1;
    }
}

/// Bitbang 10 RGB pixels (in GRB wire order) onto non-SWD `(PORT, PIN)` at 32 MHz HSI.
///
/// Caller must have configured the pin as push-pull output and masked interrupts.
#[inline(never)]
pub fn bitbang_10_grb<const PORT: u32, const PIN: u8>(pixels: &[[u8; 3]; 10]) {
    const {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(PIN < 16, "GPIO pin index must be in 0..=15");
        assert!(
            is_swd_safe_1bit(PORT, 1 << PIN, 0),
            "refusing to bitbang WS2812 onto protected SWD pin"
        );
    }

    let bit = 1_u32 << PIN;
    let brr = PORT + GPIO_BRR;
    // Reset pulse (>80 us low) before latching a new frame.
    for _ in 0..512 {
        // SAFETY: holding WS2812 data line low for reset latch.
        unsafe { write(brr, bit) };
    }
    for &[r, g, b] in pixels {
        send_byte::<PORT, PIN>(g);
        send_byte::<PORT, PIN>(r);
        send_byte::<PORT, PIN>(b);
    }
    // SAFETY: leave WS2812 line low between frames.
    unsafe { write(brr, bit) };
}
