//! Single-precision trigonometric functions using Cody-Waite and Payne-Hanek reduction.

use super::MAGIC_ROUND;

const INV_PI_2: f32 = core::f32::consts::FRAC_2_PI;
const PI_2_1: f32 = f32::from_bits(0x3fc9_0000); // 1.5703125 (12 exact mantissa bits)
const PI_2_2: f32 = f32::from_bits(0x39fd_a000); // 0.0004837513 (12 exact mantissa bits)
const PI_2_3: f32 = f32::from_bits(0x33a2_2169); // 7.54979e-8
const PI_2_4: f32 = f32::from_bits(0xa700_0000); // -1.7763568e-15
const TRIG_FAST_LIMIT: f32 = 6_433.0; // |q| <= 4096 so qf * PI_2_{1,2} are exact in f32

// 192-bit expansion of `2 / pi` = sum_i W[i] * 2^(-32 * (i + 1)).
// Covers every finite `f32` up to `f32::MAX` with >35 guard bits remaining.
const TWO_OVER_PI_WORDS: [u32; 6] = [
    0xa2f9_836e,
    0x4e44_1529,
    0xfc27_57d1,
    0xf534_ddc0,
    0xdb62_9599,
    0x3c43_9041,
];

const TOP_30_MASK: u32 = 0x3fff_ffff; // high 30 bits of a 62-bit Q2.60 word pair

#[inline]
fn reduce_pi_2_bounded(angle: f32) -> (u32, f32) {
    let shifted = angle * INV_PI_2 + MAGIC_ROUND;
    let qf = shifted - MAGIC_ROUND;
    let reduced = (((angle - qf * PI_2_1) - qf * PI_2_2) - qf * PI_2_3) - qf * PI_2_4;
    (shifted.to_bits() & 3, reduced)
}

#[inline]
fn reduce_pi_2(angle: f32) -> (u32, f32) {
    if angle.abs() > TRIG_FAST_LIMIT {
        return reduce_pi_2_payne_hanek(angle);
    }
    reduce_pi_2_bounded(angle)
}

#[inline]
const fn split_u64(value: u64) -> (u32, u32) {
    let [b0, b1, b2, b3, b4, b5, b6, b7] = value.to_le_bytes();
    (
        u32::from_le_bytes([b0, b1, b2, b3]),
        u32::from_le_bytes([b4, b5, b6, b7]),
    )
}

#[inline]
const fn shift_pair_left(lo: u32, hi: u32, shift: u32) -> (u32, u32) {
    if shift == 0 {
        (lo, hi)
    } else if shift < 32 {
        (
            lo << shift,
            (hi << shift) | (lo >> 32_u32.wrapping_sub(shift)),
        )
    } else {
        (0, lo << shift.wrapping_sub(32))
    }
}

#[inline]
const fn shift_pair_right(lo: u32, hi: u32, shift: u32) -> (u32, u32) {
    if shift < 32 {
        (
            (lo >> shift) | (hi << 32_u32.wrapping_sub(shift)),
            hi >> shift,
        )
    } else {
        (hi >> shift.wrapping_sub(32), 0)
    }
}

#[inline(never)]
fn reduce_pi_2_payne_hanek(angle: f32) -> (u32, f32) {
    let bits = angle.to_bits();
    let negative = (bits >> 31) != 0;
    let biased_exp = i32::from((bits >> 23).to_le_bytes()[0]);
    let mantissa = (bits & 0x007f_ffff) | 0x0080_0000;
    let exp2 = biased_exp.wrapping_sub(150); // unbiased_exp - 23

    // Only words where `-55 <= exp2 - 32*(i+1) + 60 <= 61` overlap the 62-bit window.
    // `word_shift` starts at 32 for word 0 and increments by 32 per word (at most 3 active).
    let mut acc_lo = 0_u32;
    let mut acc_hi = 0_u32;
    let mut word_shift = 32_i32;
    for &word in &TWO_OVER_PI_WORDS {
        let shift = exp2.wrapping_sub(word_shift).wrapping_add(60);
        word_shift = word_shift.wrapping_add(32);
        if shift >= 62 {
            continue;
        }
        if shift <= -56 {
            break;
        }
        let (prod_lo, prod_hi) = split_u64(u64::from(mantissa).wrapping_mul(u64::from(word)));
        let (add_lo, add_hi) = if shift >= 0 {
            shift_pair_left(prod_lo, prod_hi, i32::cast_unsigned(shift))
        } else {
            shift_pair_right(prod_lo, prod_hi, i32::cast_unsigned(shift.wrapping_neg()))
        };
        let (next_lo, carry) = acc_lo.overflowing_add(add_lo);
        acc_lo = next_lo;
        acc_hi = acc_hi.wrapping_add(add_hi).wrapping_add(u32::from(carry)) & TOP_30_MASK;
    }

    let rounded_q = acc_hi.wrapping_add(0x0800_0000) >> 28;
    let frac_lo = acc_lo;
    let frac_hi = acc_hi.wrapping_sub(rounded_q << 28) & TOP_30_MASK;
    let frac_neg = (frac_hi & 0x2000_0000) != 0;
    let (mag_lo, mag_hi) = if frac_neg {
        let (neg_lo, borrow) = 0_u32.overflowing_sub(frac_lo);
        let neg_hi = 0_u32.wrapping_sub(frac_hi).wrapping_sub(u32::from(borrow)) & TOP_30_MASK;
        (neg_lo, neg_hi)
    } else {
        (frac_lo, frac_hi)
    };
    let reduced = q60_to_radians(mag_lo, mag_hi, frac_neg);
    let quadrant = rounded_q & 3;
    if negative {
        ((0_u32.wrapping_sub(quadrant)) & 3, -reduced)
    } else {
        (quadrant, reduced)
    }
}

fn q60_to_radians(mag_lo: u32, mag_hi: u32, frac_neg: bool) -> f32 {
    if (mag_lo | mag_hi) == 0 {
        return 0.0;
    }
    let lz = if mag_hi != 0 {
        mag_hi.leading_zeros()
    } else {
        32_u32.wrapping_add(mag_lo.leading_zeros())
    };
    let rshift = 40_i32.wrapping_sub(u32::cast_signed(lz));
    let mut unbiased_exp = 3_i32.wrapping_sub(u32::cast_signed(lz));
    let mut mant = if rshift > 0 {
        let rs = i32::cast_unsigned(rshift);
        let (half_lo, half_hi) = shift_pair_left(1, 0, rs.wrapping_sub(1));
        let round_bit = ((mag_lo & half_lo) | (mag_hi & half_hi)) != 0;
        let sticky_lo = mag_lo & half_lo.wrapping_sub(1);
        let sticky_hi = if half_lo == 0 {
            mag_hi & half_hi.wrapping_sub(1)
        } else {
            0
        };
        let sticky = (sticky_lo | sticky_hi) != 0;
        let (mut shifted, _) = shift_pair_right(mag_lo, mag_hi, rs);
        if round_bit && (sticky || (shifted & 1) != 0) {
            shifted = shifted.wrapping_add(1);
        }
        if shifted >= (1_u32 << 24) {
            shifted >>= 1;
            unbiased_exp = unbiased_exp.wrapping_add(1);
        }
        shifted
    } else {
        let (shifted, _) =
            shift_pair_left(mag_lo, mag_hi, i32::cast_unsigned(rshift.wrapping_neg()));
        shifted
    };
    mant &= 0x007f_ffff;
    let exp_bits = i32::cast_unsigned(unbiased_exp.wrapping_add(127)) << 23;
    let sign_bit = if frac_neg { 0x8000_0000_u32 } else { 0 };
    f32::from_bits(sign_bit | exp_bits | mant) * core::f32::consts::FRAC_PI_2
}

fn sin_core(r: f32) -> f32 {
    let z = r * r;
    let p = -1.666_666_7e-1_f32
        + z * (8.333_334e-3_f32 + z * (-1.984_127e-4_f32 + z * 2.755_731_4e-6_f32));
    r + r * (z * p)
}

fn cos_core(r: f32) -> f32 {
    let z = r * r;
    let p = 4.166_666_8e-2_f32
        + z * (-1.388_888_9e-3_f32 + z * (2.480_158_8e-5_f32 + z * -2.755_731_4e-7_f32));
    (1.0 - 0.5 * z) + z * (z * p)
}

/// Computes sine for a single-precision input without calling `libm`.
#[must_use]
pub fn sin(x: f32) -> f32 {
    if !x.is_finite() {
        return f32::NAN;
    }
    if x == 0.0 {
        return x;
    }
    let (q, r) = reduce_pi_2(x);
    match q {
        0 => sin_core(r),
        1 => cos_core(r),
        2 => -sin_core(r),
        _ => -cos_core(r),
    }
}

#[inline]
fn cos_from_reduced(q: u32, r: f32) -> f32 {
    match q {
        0 => cos_core(r),
        1 => -sin_core(r),
        2 => -cos_core(r),
        _ => sin_core(r),
    }
}

#[inline]
fn sin_cos_from_reduced(quadrant: u32, reduced: f32) -> (f32, f32) {
    let sine = sin_core(reduced);
    let cosine = cos_core(reduced);
    match quadrant {
        0 => (sine, cosine),
        1 => (cosine, -sine),
        2 => (-sine, -cosine),
        _ => (-cosine, sine),
    }
}

#[inline]
fn tan_from_reduced(quadrant: u32, reduced: f32) -> f32 {
    let sine = sin_core(reduced);
    let cosine = cos_core(reduced);
    if (quadrant & 1) == 0 {
        sine / cosine
    } else {
        -cosine / sine
    }
}

/// Computes cosine for a single-precision input without calling `libm`.
#[must_use]
pub fn cos(x: f32) -> f32 {
    if !x.is_finite() {
        return f32::NAN;
    }
    let (q, r) = reduce_pi_2(x);
    cos_from_reduced(q, r)
}

/// Computes cosine for `|x| <= 6_433.0` using only Cody-Waite reduction (no Payne-Hanek).
///
/// Returns `NaN` for non-finite inputs or `|x| > 6_433.0`.
#[must_use]
pub fn cos_bounded(x: f32) -> f32 {
    if !x.is_finite() || x.abs() > TRIG_FAST_LIMIT {
        return f32::NAN;
    }
    let (q, r) = reduce_pi_2_bounded(x);
    cos_from_reduced(q, r)
}

/// Computes `(sin(x), cos(x))` with a single range reduction and without `libm`.
#[must_use]
pub fn sin_cos(x: f32) -> (f32, f32) {
    if !x.is_finite() {
        return (f32::NAN, f32::NAN);
    }
    if x == 0.0 {
        return (x, 1.0);
    }
    let (quadrant, reduced) = reduce_pi_2(x);
    sin_cos_from_reduced(quadrant, reduced)
}

/// Computes `(sin(x), cos(x))` for `|x| <= 6_433.0` using only Cody-Waite reduction (no Payne-Hanek).
///
/// Returns `(NaN, NaN)` for non-finite inputs or `|x| > 6_433.0`.
#[must_use]
pub fn sin_cos_bounded(x: f32) -> (f32, f32) {
    if !x.is_finite() || x.abs() > TRIG_FAST_LIMIT {
        return (f32::NAN, f32::NAN);
    }
    if x == 0.0 {
        return (x, 1.0);
    }
    let (quadrant, reduced) = reduce_pi_2_bounded(x);
    sin_cos_from_reduced(quadrant, reduced)
}

/// Computes tangent for a single-precision input without calling `libm`.
#[must_use]
pub fn tan(x: f32) -> f32 {
    if !x.is_finite() {
        return f32::NAN;
    }
    if x == 0.0 {
        return x;
    }
    let (quadrant, reduced) = reduce_pi_2(x);
    tan_from_reduced(quadrant, reduced)
}

/// Computes tangent for `|x| <= 6_433.0` using only Cody-Waite reduction (no Payne-Hanek).
///
/// Returns `NaN` for non-finite inputs or `|x| > 6_433.0`.
#[must_use]
pub fn tan_bounded(x: f32) -> f32 {
    if !x.is_finite() || x.abs() > TRIG_FAST_LIMIT {
        return f32::NAN;
    }
    if x == 0.0 {
        return x;
    }
    let (quadrant, reduced) = reduce_pi_2_bounded(x);
    tan_from_reduced(quadrant, reduced)
}
