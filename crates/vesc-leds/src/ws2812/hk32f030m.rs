//! Enable the `hk32f030m` feature on bare-metal ARM. The board configures the
//! pin as a push-pull output and supplies its register mapping via [`DataPin`].
//! The driver owns the pin while transmitting. Clock and flash timing must
//! remain at 32 MHz HSI and two wait states for the entire transfer.

/// A validated HK32F030M GPIO output handle.
///
/// # Safety
///
/// While a handle exists, writing `MASK` to the word-aligned `BSRR` and
/// `BSRR + 16` (BRR) must be safe and set or clear only this pin. The HAL
/// must enforce the port, pin and protected-pin restrictions.
pub unsafe trait DataPin {
    /// Physical address of the port's set register.
    const BSRR: u32;
    /// A single output bit in the low half of the register.
    const MASK: u32;
}

/// WS2812 transmitter on a configured HK32F030M output.
///
/// A nonempty [`crate::LedStrip::write_bytes`] masks interrupts for the reset
/// interval and frame. Use [`crate::LedStrip::buffered`] to render patterns
/// before entering that critical section.
pub struct Bitbang<P>(pub P);

// Send the common RGB case in 24-bit groups. Mixed strips and RGBW frames
// can end with one or two more bytes.
#[inline]
fn send_wire(mut wire: &[u8], mut send: impl FnMut(u32, u32)) {
    while let Some((&[a, b, c], rest)) = wire.split_first_chunk::<3>() {
        send(u32::from_be_bytes([a, b, c, 0]), 24);
        wire = rest;
    }
    for &byte in wire {
        send(u32::from(byte) << 24, 8);
    }
}

#[cfg(all(feature = "hk32f030m", target_arch = "arm", target_os = "none"))]
#[expect(
    clippy::unused_self,
    reason = "keep the validated pin borrowed during every MMIO operation"
)]
impl<P: DataPin> Bitbang<P> {
    #[inline]
    fn low(&self) {
        let brr = usize::from_ne_bytes((P::BSRR + 16).to_ne_bytes());
        // SAFETY: The held DataPin permits a single-bit write to this BRR.
        unsafe { core::ptr::without_provenance_mut::<u32>(brr).write_volatile(P::MASK) };
    }

    #[inline]
    fn reset(&self) {
        let mut remaining = 512_u32;
        loop {
            self.low();
            remaining -= 1;
            if remaining == 0 {
                break;
            }
        }
    }

    #[inline]
    fn send_bits(&self, shifted: u32, bits: u32) {
        let bit = P::MASK;
        let bsrr = P::BSRR;
        // Branch before the rising edge. Hoisting a common BSRR store
        // across the branch stretches a zero through a flash refill.
        // Matches Floatwheel `io_ws2812.c`: 8 `BSRR` writes (~750 ns) for `1`,
        // 3 `BSRR` writes (~250 ns) for `0`, immediately followed by `BRR`.
        // SAFETY: DataPin guarantees these MMIO addresses and a single valid bit.
        // All stores target BSRR or BRR. No stack or other memory is touched.
        unsafe {
            core::arch::asm!(
                "1:",
                "lsls {shifted}, {shifted}, #1",
                "bcc 2f",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}, #16]",
                "b 3f",
                "2:",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}]",
                "str {bit}, [{bsrr}, #16]",
                "str {bit}, [{bsrr}, #16]",
                "str {bit}, [{bsrr}, #16]",
                "str {bit}, [{bsrr}, #16]",
                "3:",
                "subs {bits}, #1",
                "bne 1b",
                shifted = inout(reg) shifted => _,
                bits = inout(reg) bits => _,
                bit = in(reg) bit,
                bsrr = in(reg) bsrr,
                options(nostack),
            );
        }
    }

    /// Fill a GRB strip while the caller already has interrupts masked.
    /// This needs no frame buffer. A zero-length strip does no I/O.
    #[inline]
    pub fn fill_grb_masked<const N: usize>(
        &mut self,
        color: crate::Grb,
        _cs: cortex_m::interrupt::CriticalSection,
    ) {
        if N == 0 {
            return;
        }
        let word = u32::from_be_bytes([color.green, color.red, color.blue, 0]);
        self.reset();
        let mut remaining = N;
        loop {
            self.send_bits(word, 24);
            remaining -= 1;
            if remaining == 0 {
                break;
            }
        }
        self.low();
    }
}

#[cfg(all(feature = "hk32f030m", target_arch = "arm", target_os = "none"))]
impl<P: DataPin> crate::LedStrip for Bitbang<P> {
    type Error = core::convert::Infallible;

    #[inline]
    fn write_bytes(&mut self, wire: &[u8]) -> Result<(), Self::Error> {
        if !wire.is_empty() {
            cortex_m::interrupt::free(|_| {
                self.reset();
                send_wire(wire, |word, bits| self.send_bits(word, bits));
                self.low();
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::send_wire;

    #[test]
    fn wire_bytes_go_out_msb_first_in_full_words_and_tails() {
        let wire = [0x80, 0xff, 0x03, 0x5a, 0x02, 0x01, 0xcd, 0x87];
        for len in 0..=wire.len() {
            let mut bits = 0_u64;
            let mut count = 0;
            send_wire(&wire[..len], |word, n| {
                assert!(n == 24 || n == 8);
                bits = (bits << n) | u64::from(word >> (32 - n));
                count += n;
            });
            let mut expected = [0; 8];
            expected[8 - len..].copy_from_slice(&wire[..len]);
            assert_eq!(bits, u64::from_be_bytes(expected));
            assert_eq!(count, u32::try_from(len).unwrap() * 8);
        }
    }
}
