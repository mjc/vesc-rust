//! Portable, `unsafe`-free correctly rounded IEEE-754 binary32 square root.

/// Computes square root for a single-precision input using integer bit-by-bit
/// digit extraction (zero `unsafe`, zero `libm`).
///
/// On Cortex-M4F, `vescpkg-rs` provides a hardware `vsqrt.f32` wrapper for
/// performance-sensitive internal callers.
#[inline]
#[must_use]
pub fn sqrt(x: f32) -> f32 {
    let bits = x.to_bits();
    if bits == 0 || bits == 0x8000_0000 {
        return x;
    }
    if (bits >> 31) != 0 || bits > 0x7f80_0000 {
        return f32::NAN;
    }
    if bits == 0x7f80_0000 {
        return x;
    }
    let mut exp = u32::cast_signed((bits >> 23) & 0xff).wrapping_sub(127);
    let mut mant = bits & 0x007f_ffff;
    if exp == -127 {
        let shift = mant.leading_zeros().saturating_sub(8);
        mant = (mant << shift) & 0x007f_ffff;
        exp = (-126_i32).wrapping_sub(u32::cast_signed(shift));
    }
    let mut rad = u64::from(mant | 0x0080_0000);
    if (exp & 1) != 0 {
        rad <<= 1;
        exp = exp.wrapping_sub(1);
    }
    // Scale radicand so the restoring square root produces 26 bits (24 + round + sticky).
    rad <<= 27;
    let mut rem = 0_u64;
    let mut q = 0_u64;
    let mut shift = 52_u32;
    loop {
        rem = (rem << 2) | ((rad >> shift) & 3);
        let trial = (q << 2) | 1;
        if rem >= trial {
            rem = rem.wrapping_sub(trial);
            q = (q << 1) | 1;
        } else {
            q <<= 1;
        }
        if shift == 0 {
            break;
        }
        shift = shift.wrapping_sub(2);
    }
    // `q` has 26 bits: top 24 are significand, bit 1 is halfway, bit 0 + `rem` are sticky.
    let sticky = (rem != 0) || ((q & 1) != 0);
    let round_bit = (q & 2) != 0;
    let mut sig = q >> 2;
    if round_bit && (sticky || ((sig & 1) != 0)) {
        sig = sig.wrapping_add(1);
    }
    let mut out_exp = exp >> 1;
    if sig >= (1_u64 << 24) {
        sig >>= 1;
        out_exp = out_exp.wrapping_add(1);
    }
    let sig_bits = u32::try_from(sig & 0x007f_ffff).unwrap_or(0);
    let exp_bits = i32::cast_unsigned(out_exp.wrapping_add(127)) << 23;
    f32::from_bits(exp_bits | sig_bits)
}
