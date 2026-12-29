//! Single-precision rounding and floating-point remainder without `libm`.

/// Rounds a single-precision input down toward negative infinity without `libm`.
#[must_use]
pub const fn floor(x: f32) -> f32 {
    let bits = x.to_bits();
    let exp = ((bits >> 23) & 0xff).wrapping_sub(127);
    let biased = (bits >> 23) & 0xff;
    if biased >= 150 {
        // Already integral, infinity, or NaN.
        return x;
    }
    if biased < 127 {
        if bits.trailing_zeros() >= 31 {
            return x;
        }
        return if (bits >> 31) != 0 { -1.0 } else { 0.0 };
    }
    let frac_mask = 0x007f_ffff_u32 >> exp;
    if (bits & frac_mask) == 0 {
        return x;
    }
    let adjusted = if (bits >> 31) != 0 {
        bits.wrapping_add(frac_mask.wrapping_add(1))
    } else {
        bits
    };
    f32::from_bits(adjusted & !frac_mask)
}

/// Rounds a single-precision input halfway away from zero without `libm`.
#[must_use]
pub const fn round(x: f32) -> f32 {
    let bits = x.to_bits();
    let biased = (bits >> 23) & 0xff;
    if biased >= 150 {
        return x;
    }
    let sign = bits & 0x8000_0000;
    if biased < 126 {
        return f32::from_bits(sign);
    }
    if biased == 126 {
        return f32::from_bits(sign | 0x3f80_0000);
    }
    let exp = biased.wrapping_sub(127);
    let half_bit = 0x0040_0000_u32 >> exp;
    let frac_mask = 0x007f_ffff_u32 >> exp;
    f32::from_bits(bits.wrapping_add(half_bit) & !frac_mask)
}

/// Computes the floating-point remainder after truncated division (`fmodf`) for
/// single-precision inputs.
///
/// This matches C `fmodf` / `libm::fmodf` (quotient truncated toward zero; result
/// carries the sign of `x`), not IEEE 754 `remainderf` (round-to-nearest quotient).
#[must_use]
pub const fn fmod(x: f32, modulus: f32) -> f32 {
    let sx = x.to_bits() & 0x8000_0000;
    let ax = x.to_bits() & 0x7fff_ffff;
    let ay = modulus.to_bits() & 0x7fff_ffff;
    if ay == 0 || ax >= 0x7f80_0000 || ay > 0x7f80_0000 {
        return f32::NAN;
    }
    if ax <= ay {
        if ax == ay {
            return f32::from_bits(sx);
        }
        return x;
    }
    let (num, ex) = significand_exponent(ax);
    let (div, ey) = significand_exponent(ay);
    let rem = reduce_significand(num, ex.wrapping_sub(ey), div);
    if rem == 0 {
        return f32::from_bits(sx);
    }
    let lead = 23_u32.wrapping_sub(rem.ilog2());
    let shift = if ey < lead { ey } else { lead };
    let bits = (rem << shift).wrapping_add(ey.wrapping_sub(shift) << 23);
    f32::from_bits(sx.wrapping_add(bits))
}

const fn significand_exponent(bits: u32) -> (u32, u32) {
    let adjusted = bits.saturating_sub(0x0080_0000);
    (bits.wrapping_sub(adjusted & 0x7f80_0000), adjusted >> 23)
}

const fn reduce_significand(mut value: u32, exponent: u32, divisor: u32) -> u32 {
    if divisor == 0 {
        return 0;
    }
    // Initial reduction `value % divisor` via shift-subtract (handles subnormal
    // divisors where `value >= 2 * divisor` without emitting runtime integer division).
    let mut shift = divisor
        .leading_zeros()
        .saturating_sub(value.leading_zeros());
    loop {
        let shifted = divisor << shift;
        if value >= shifted {
            value = value.wrapping_sub(shifted);
        }
        if shift == 0 {
            break;
        }
        shift = shift.wrapping_sub(1);
    }
    let mut remaining = exponent;
    while remaining > 0 {
        value <<= 1;
        if value >= divisor {
            value = value.wrapping_sub(divisor);
        }
        remaining = remaining.wrapping_sub(1);
    }
    value
}
