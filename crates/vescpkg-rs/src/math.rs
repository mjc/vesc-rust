//! Pure-Rust, position-independent `no_std` float math entrypoints.
//!
//! No `libm` dependency is linked in production builds on firmware or host.

#[inline]
fn asin_poly(z: f32) -> f32 {
    ((((4.216_32e-2 * z + 2.418_131e-2) * z + 4.547_002_6e-2) * z + 7.495_300_3e-2) * z)
        + 1.666_675_2e-1
}

/// Computes arcsine for a single-precision input.
#[must_use]
pub fn asin(x: f32) -> f32 {
    let ax = x.abs();
    if x.is_nan() || ax > 1.0 {
        return f32::NAN;
    }
    let z = if ax <= 0.5 { ax * ax } else { 0.5 * (1.0 - ax) };
    let p = asin_poly(z);
    let y = if ax <= 0.5 {
        ax + ax * z * p
    } else {
        let s = sqrt(z);
        core::f32::consts::FRAC_PI_2 - 2.0 * (s + s * z * p)
    };
    y.copysign(x)
}

/// Computes arccosine for a single-precision input in radians.
#[must_use]
pub fn acos(x: f32) -> f32 {
    let ax = x.abs();
    if x.is_nan() || ax > 1.0 {
        return f32::NAN;
    }
    if ax <= 0.5 {
        let z = x * x;
        let p = asin_poly(z);
        core::f32::consts::FRAC_PI_2 - (x + x * z * p)
    } else {
        let z = 0.5 * (1.0 - ax);
        let s = sqrt(z);
        let half = s + s * z * asin_poly(z);
        if x.is_sign_negative() {
            core::f32::consts::PI - 2.0 * half
        } else {
            2.0 * half
        }
    }
}

/// Degree-15 odd Remez minimax approximation of `atan(a)` on `[0, 1]` with exact
/// linear term (`c0 = 1.0`): `a + (a * s) * P(s)`, `s = a^2`.
#[inline]
fn atan_unit(a: f32) -> f32 {
    let s = a * a;
    let p = -0.333_323_93
        + s * (0.199_742_14
            + s * (-0.140_413_28
                + s * (0.099_684_73
                    + s * (-0.060_203_13 + s * (0.024_734_065 - 0.004_822_535 * s)))));
    a + (a * s) * p
}

/// Computes the arctangent of a single-precision input in radians.
#[must_use]
pub fn atan(x: f32) -> f32 {
    if x.is_nan() {
        return f32::NAN;
    }
    let ax = x.abs();
    if ax.is_infinite() {
        return core::f32::consts::FRAC_PI_2.copysign(x);
    }
    let angle = if ax > 1.0 {
        core::f32::consts::FRAC_PI_2 - atan_unit(1.0 / ax)
    } else {
        atan_unit(ax)
    };
    angle.copysign(x)
}

/// Computes the quadrant-preserving arctangent for single-precision inputs.
#[must_use]
pub fn atan2(y: f32, x: f32) -> f32 {
    if x.is_nan() || y.is_nan() {
        return f32::NAN;
    }
    let ax = x.abs();
    let ay = y.abs();
    let swap = ax < ay;
    let (mn, mx) = if swap { (ax, ay) } else { (ay, ax) };
    let a = mn / mx;
    let r = if a.is_nan() {
        // 0/0 or Inf/Inf: only possible when ax == ay == 0 or both are Inf.
        if mx == 0.0 {
            0.0
        } else {
            core::f32::consts::FRAC_PI_4
        }
    } else {
        atan_unit(a)
    };
    let xneg = x.is_sign_negative();
    let angle = if swap {
        if xneg {
            core::f32::consts::FRAC_PI_2 + r
        } else {
            core::f32::consts::FRAC_PI_2 - r
        }
    } else if xneg {
        core::f32::consts::PI - r
    } else {
        r
    };
    angle.copysign(y)
}

/// Computes a fast single-division approximation of `atan2(y, x)` in radians.
///
/// Uses a self-normalizing ratio on `[-1, 1]` with a degree-5 odd Remez minimax
/// polynomial (maximum error ~6.09e-4 rad / 0.035 deg).
#[must_use]
pub fn fast_atan2(y: f32, x: f32) -> f32 {
    if x.is_nan() || y.is_nan() {
        return f32::NAN;
    }
    let ax = x.abs();
    let ay = y.abs();
    let angle = if ax.is_infinite() {
        if ay.is_infinite() {
            if x.is_sign_negative() {
                3.0 * core::f32::consts::FRAC_PI_4
            } else {
                core::f32::consts::FRAC_PI_4
            }
        } else if x.is_sign_negative() {
            core::f32::consts::PI
        } else {
            0.0
        }
    } else if ay.is_infinite() {
        core::f32::consts::FRAC_PI_2
    } else if ax == 0.0 && ay == 0.0 {
        if x.is_sign_negative() {
            core::f32::consts::PI
        } else {
            0.0
        }
    } else {
        let mut sx = x;
        let mut say = ay;
        let mut denom = ax + ay;
        if denom.is_infinite() {
            sx *= 0.5;
            say *= 0.5;
            denom = 0.5 * ax + say;
        }
        let (num, offset) = if sx.is_sign_negative() {
            (sx + say, 3.0 * core::f32::consts::FRAC_PI_4)
        } else {
            (sx - say, core::f32::consts::FRAC_PI_4)
        };
        let r = num / denom;
        let s = r * r;
        offset - r * (0.995_356_2 + s * (-0.288_682_73 + 0.079_332_9 * s))
    };
    angle.copysign(y)
}

const INV_PI_2: f32 = core::f32::consts::FRAC_2_PI;
const PI_2_1: f32 = f32::from_bits(0x3fc9_0000); // 1.5703125 (12 exact mantissa bits)
const PI_2_2: f32 = f32::from_bits(0x39fd_a000); // 0.0004837513 (12 exact mantissa bits)
const PI_2_3: f32 = f32::from_bits(0x33a2_2169); // 7.54979e-8
const PI_2_4: f32 = f32::from_bits(0xa700_0000); // -1.7763568e-15
const TRIG_MAGIC_ROUND: f32 = 12_582_912.0; // 1.5 * 2^23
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
fn reduce_pi_2(angle: f32) -> (u32, f32) {
    if angle.abs() > TRIG_FAST_LIMIT {
        return reduce_pi_2_payne_hanek(angle);
    }
    let shifted = angle * INV_PI_2 + TRIG_MAGIC_ROUND;
    let qf = shifted - TRIG_MAGIC_ROUND;
    let reduced = (((angle - qf * PI_2_1) - qf * PI_2_2) - qf * PI_2_3) - qf * PI_2_4;
    (shifted.to_bits() & 3, reduced)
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
        (lo << shift, (hi << shift) | (lo >> (32 - shift)))
    } else {
        (0, lo << (shift - 32))
    }
}

#[inline]
const fn shift_pair_right(lo: u32, hi: u32, shift: u32) -> (u32, u32) {
    if shift < 32 {
        ((lo >> shift) | (hi << (32 - shift)), hi >> shift)
    } else {
        (hi >> (shift - 32), 0)
    }
}

#[inline(never)]
fn reduce_pi_2_payne_hanek(angle: f32) -> (u32, f32) {
    let bits = angle.to_bits();
    let negative = (bits >> 31) != 0;
    let biased_exp = i32::from((bits >> 23).to_le_bytes()[0]);
    let mantissa = (bits & 0x007f_ffff) | 0x0080_0000;
    let exp2 = biased_exp - 150; // unbiased_exp - 23

    // Only words where `-55 <= exp2 - 32*(i+1) + 60 <= 61` overlap the 62-bit window.
    // `word_shift` starts at 32 for word 0 and increments by 32 per word (at most 3 active).
    let mut acc_lo = 0_u32;
    let mut acc_hi = 0_u32;
    let mut word_shift = 32_i32;
    for &word in &TWO_OVER_PI_WORDS {
        let shift = exp2 - word_shift + 60;
        word_shift += 32;
        if shift >= 62 {
            continue;
        }
        if shift <= -56 {
            break;
        }
        let (prod_lo, prod_hi) = split_u64(u64::from(mantissa) * u64::from(word));
        let (add_lo, add_hi) = if shift >= 0 {
            shift_pair_left(prod_lo, prod_hi, i32::cast_unsigned(shift))
        } else {
            shift_pair_right(prod_lo, prod_hi, i32::cast_unsigned(-shift))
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
        32 + mag_lo.leading_zeros()
    };
    let rshift = 40_i32 - u32::cast_signed(lz);
    let mut unbiased_exp = 3_i32 - u32::cast_signed(lz);
    let mut mant = if rshift > 0 {
        let rs = i32::cast_unsigned(rshift);
        let (half_lo, half_hi) = shift_pair_left(1, 0, rs - 1);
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
            unbiased_exp += 1;
        }
        shifted
    } else {
        let (shifted, _) = shift_pair_left(mag_lo, mag_hi, i32::cast_unsigned(-rshift));
        shifted
    };
    mant &= 0x007f_ffff;
    let exp_bits = i32::cast_unsigned(unbiased_exp + 127) << 23;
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

/// Computes cosine for a single-precision input without calling `libm`.
#[must_use]
pub fn cos(x: f32) -> f32 {
    if !x.is_finite() {
        return f32::NAN;
    }
    let (q, r) = reduce_pi_2(x);
    match q {
        0 => cos_core(r),
        1 => -sin_core(r),
        2 => -cos_core(r),
        _ => sin_core(r),
    }
}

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

const LN2_HI: f32 = 0.693_115_23; // exact 12 mantissa bits
const LN2_LO: f32 = 3.194_618_3e-5;
const INV_LN2: f32 = core::f32::consts::LOG2_E;
const EXP_LN2_HI: f32 = core::f32::consts::LN_2; // top 24 bits of ln(2)
const EXP_LN2_LO: f32 = -1.904_654_2e-9;
const INV_LN2_HI: f32 = core::f32::consts::LOG2_E; // top 24 bits of 1 / ln(2)
const INV_LN2_LO: f32 = 1.925_963e-8;
const THIRD_HI: f32 = 0.333_333_34;
const THIRD_LO: f32 = -9.934_108e-9;

#[inline]
const fn two_sum(lhs: f32, rhs: f32) -> (f32, f32) {
    let sum = lhs + rhs;
    let delta = sum - lhs;
    let err = (lhs - (sum - delta)) + (rhs - delta);
    (sum, err)
}

#[inline]
const fn two_prod(lhs: f32, rhs: f32) -> (f32, f32) {
    let prod = lhs * rhs;
    let split_lhs = 4_097.0 * lhs;
    let lhs_hi = split_lhs - (split_lhs - lhs);
    let lhs_lo = lhs - lhs_hi;
    let split_rhs = 4_097.0 * rhs;
    let rhs_hi = split_rhs - (split_rhs - rhs);
    let rhs_lo = rhs - rhs_hi;
    let err = (((lhs_hi * rhs_hi - prod) + lhs_hi * rhs_lo) + lhs_lo * rhs_hi) + lhs_lo * rhs_lo;
    (prod, err)
}

#[inline]
const fn scale_pow2(val: f32, power: i32) -> f32 {
    if power > 126 {
        let first = f32::from_bits(i32::cast_unsigned(power - 64 + 127) << 23);
        let second = f32::from_bits(i32::cast_unsigned(64 + 127) << 23);
        (val * first) * second
    } else if power >= -126 {
        val * f32::from_bits(i32::cast_unsigned(power + 127) << 23)
    } else {
        let first = f32::from_bits(i32::cast_unsigned(power + 24 + 127) << 23);
        let second = f32::from_bits(i32::cast_unsigned(-24 + 127) << 23);
        (val * first) * second
    }
}

#[inline]
fn magic_round_i32(value: f32) -> (f32, i32) {
    let shifted = value + TRIG_MAGIC_ROUND;
    let rounded_f32 = shifted - TRIG_MAGIC_ROUND;
    let offset = u32::cast_signed((shifted.to_bits() & 0x007f_ffff).wrapping_sub(0x0040_0000));
    (rounded_f32, offset)
}

fn log2_df(value: f32) -> (f32, f32) {
    let mut bits = value.to_bits();
    let mut biased_exp = u32::cast_signed((bits >> 23) & 0xff);
    if biased_exp == 0 {
        let scaled = value * 16_777_216.0; // 2^24
        bits = scaled.to_bits();
        biased_exp = u32::cast_signed((bits >> 23) & 0xff) - 24;
    }
    let mut int_exp = biased_exp - 127;
    let mut mantissa = f32::from_bits((bits & 0x007f_ffff) | 0x3f80_0000);
    if mantissa > core::f32::consts::SQRT_2 {
        mantissa *= 0.5;
        int_exp += 1;
    }
    let (num_hi, num_lo) = two_sum(mantissa, -1.0);
    let (den_hi, den_lo) = two_sum(mantissa, 1.0);
    let quot0 = num_hi / den_hi;
    let (prod_hi, prod_lo) = two_prod(quot0, den_hi);
    let (rem_hi, mut rem_lo) = two_sum(num_hi, -prod_hi);
    rem_lo = (rem_lo + num_lo) - prod_lo - quot0 * den_lo;
    let quot1 = (rem_hi + rem_lo) / den_hi;
    let (arg_hi, arg_lo) = two_sum(quot0, quot1);
    let (sq_hi, mut sq_lo) = two_prod(arg_hi, arg_hi);
    sq_lo += 2.0 * arg_hi * arg_lo;
    let tail = sq_hi * (0.2 + sq_hi * (1.0 / 7.0 + sq_hi * (1.0 / 9.0 + sq_hi * (1.0 / 11.0))));
    let (cube_hi, mut cube_lo) = two_prod(arg_hi, sq_hi);
    cube_lo += arg_hi * sq_lo + arg_lo * sq_hi;
    let (c3_hi, mut c3_lo) = two_prod(cube_hi, THIRD_HI);
    c3_lo += cube_hi * THIRD_LO + cube_lo * THIRD_HI;
    let (sum_hi, mut sum_lo) = two_sum(arg_hi, c3_hi);
    sum_lo = (sum_lo + arg_lo) + c3_lo + cube_hi * tail;
    let ln_hi = 2.0 * sum_hi;
    let ln_lo = 2.0 * sum_lo;
    let (log_hi, mut log_lo) = two_prod(ln_hi, INV_LN2_HI);
    log_lo += ln_hi * INV_LN2_LO + ln_lo * INV_LN2_HI;
    let exp_f32 = f32::from(i16::try_from(int_exp).unwrap_or(0));
    let (out_hi, mut out_lo) = two_sum(exp_f32, log_hi);
    out_lo += log_lo;
    (out_hi, out_lo)
}

fn exp2_df(exp_hi: f32, exp_lo: f32) -> f32 {
    if exp_hi > 129.0 {
        return f32::INFINITY;
    }
    if exp_hi < -151.0 {
        return 0.0;
    }
    let (kf, power) = magic_round_i32(exp_hi);
    let (rem_hi, mut rem_lo) = two_sum(exp_hi, -kf);
    rem_lo += exp_lo;
    let (scaled_hi, mut scaled_lo) = two_prod(rem_hi, EXP_LN2_HI);
    scaled_lo += rem_hi * EXP_LN2_LO + rem_lo * EXP_LN2_HI;
    let term = scaled_hi + scaled_lo;
    let poly = 1.0
        + term
            * (1.0
                + term
                    * (0.5
                        + term
                            * (1.0 / 6.0
                                + term
                                    * (1.0 / 24.0 + term * (1.0 / 120.0 + term * (1.0 / 720.0))))));
    scale_pow2(poly, power)
}

fn is_odd_integer(value: f32) -> bool {
    let bits = value.to_bits() & 0x7fff_ffff;
    let biased = (bits >> 23) & 0xff;
    if !(127..150).contains(&biased) {
        return false;
    }
    let exp = biased.wrapping_sub(127);
    let frac_mask = 0x007f_ffff_u32 >> exp;
    if (bits & frac_mask) != 0 {
        return false;
    }
    let one_bit = frac_mask.wrapping_add(1);
    (bits & one_bit) != 0
}

/// Raises one single-precision value to a single-precision power without `libm`.
#[must_use]
pub fn pow(base: f32, exponent: f32) -> f32 {
    if exponent == 0.0 || base.to_bits() == 0x3f80_0000 {
        return 1.0;
    }
    if base.is_nan() || exponent.is_nan() {
        return f32::NAN;
    }
    let odd_int = is_odd_integer(exponent);
    if exponent.is_infinite() {
        let abs_base = base.abs();
        if abs_base.to_bits() == 0x3f80_0000 {
            return 1.0;
        }
        return if (abs_base < 1.0) == exponent.is_sign_positive() {
            0.0
        } else {
            f32::INFINITY
        };
    }
    if base == 0.0 {
        let mag = if exponent.is_sign_positive() {
            0.0
        } else {
            f32::INFINITY
        };
        return if odd_int { mag.copysign(base) } else { mag };
    }
    if base.is_infinite() {
        let mag = if exponent.is_sign_positive() {
            f32::INFINITY
        } else {
            0.0
        };
        return if base.is_sign_negative() && odd_int {
            -mag
        } else {
            mag
        };
    }
    let negative_result = if base.is_sign_negative() {
        if floor(exponent).to_bits() != exponent.to_bits() {
            return f32::NAN;
        }
        odd_int
    } else {
        false
    };
    let (log_hi, log_lo) = log2_df(base.abs());
    let (prod_hi, mut prod_lo) = two_prod(log_hi, exponent);
    prod_lo += log_lo * exponent;
    let mag = exp2_df(prod_hi, prod_lo);
    if negative_result { -mag } else { mag }
}

/// Computes the floating-point remainder after truncated division (`fmodf`) for
/// single-precision inputs.
///
/// This matches C `fmodf` / `libm::fmodf` (quotient truncated toward zero; result
/// carries the sign of `x`), not IEEE 754 `remainderf` (round-to-nearest quotient).
#[must_use]
pub fn fmod(x: f32, modulus: f32) -> f32 {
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
    let rem = reduce_significand(num, ex - ey, div);
    if rem == 0 {
        return f32::from_bits(sx);
    }
    let shift = ey.min(23 - rem.ilog2());
    let bits = (rem << shift) + ((ey - shift) << 23);
    f32::from_bits(sx + bits)
}

fn significand_exponent(bits: u32) -> (u32, u32) {
    let adjusted = bits.saturating_sub(0x0080_0000);
    (bits - (adjusted & 0x7f80_0000), adjusted >> 23)
}

fn reduce_significand(mut value: u32, exponent: u32, divisor: u32) -> u32 {
    if value >= divisor.saturating_mul(2) {
        value = value.checked_rem(divisor).unwrap_or_default();
    }
    for _ in 0..exponent {
        value = value.checked_sub(divisor).unwrap_or(value);
        value <<= 1;
    }
    value.checked_sub(divisor).unwrap_or(value)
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

/// Computes base-e exponential for a single-precision input without `libm`.
#[must_use]
pub fn exp(x: f32) -> f32 {
    if x.is_nan() {
        return f32::NAN;
    }
    if x > 88.722_84 {
        return f32::INFINITY;
    }
    if x < -103.972_08 {
        return 0.0;
    }
    let (kf, power) = magic_round_i32(x * INV_LN2);
    let rem = (x - kf * LN2_HI) - kf * LN2_LO;
    let poly = 1.0
        + rem
            * (1.0
                + rem
                    * (0.5
                        + rem
                            * (1.0 / 6.0
                                + rem
                                    * (1.0 / 24.0
                                        + rem
                                            * (1.0 / 120.0
                                                + rem * (1.0 / 720.0 + rem * (1.0 / 5_040.0)))))));
    scale_pow2(poly, power)
}

/// Computes hyperbolic tangent for a single-precision input without `libm`.
#[must_use]
pub fn tanh(x: f32) -> f32 {
    if x.is_nan() {
        return f32::NAN;
    }
    let ax = x.abs();
    if ax >= 9.0 {
        return 1.0_f32.copysign(x);
    }
    if ax < 1.0e-3 {
        return x;
    }
    let two_ax = 2.0 * ax;
    let one_minus_e = if two_ax < 0.1 {
        two_ax
            * (1.0 - two_ax * (0.5 - two_ax * (1.0 / 6.0 - two_ax * (1.0 / 24.0 - two_ax / 120.0))))
    } else {
        1.0 - exp(-two_ax)
    };
    let mag = one_minus_e / (2.0 - one_minus_e);
    mag.copysign(x)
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
    let sine = sin_core(reduced);
    let cosine = cos_core(reduced);
    if (quadrant & 1) == 0 {
        sine / cosine
    } else {
        -cosine / sine
    }
}

#[cfg(all(
    target_arch = "arm",
    target_abi = "eabihf",
    not(target_feature = "vfp2")
))]
#[unsafe(naked)]
extern "C" fn vsqrt_f32(_x: f32) -> f32 {
    // SAFETY: `thumbv7em-none-eabihf` uses the `aapcs-vfp` ABI, passing and
    // returning `f32` in `s0`. Using `naked_asm!` keeps the value in `s0`
    // without a GPR<->FPU `vmov` bounce while staying compatible with Rust
    // toolchains (MSRV 1.89..1.96) where `inout(sreg)` requires `vfp2`.
    core::arch::naked_asm!(".fpu fpv4-sp-d16", "vsqrt.f32 s0, s0", "bx lr");
}

/// Computes square root for a single-precision input.
#[inline]
#[must_use]
pub fn sqrt(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_abi = "eabihf", target_feature = "vfp2"))]
    {
        let mut value = x;
        // SAFETY: `vsqrt.f32` reads and writes only the supplied single-precision FPU register.
        unsafe {
            core::arch::asm!(
                "vsqrt.f32 {0}, {0}",
                inout(sreg) value,
                options(pure, nomem, nostack, preserves_flags),
            );
        }
        value
    }
    #[cfg(all(
        target_arch = "arm",
        target_abi = "eabihf",
        not(target_feature = "vfp2")
    ))]
    {
        vsqrt_f32(x)
    }
    #[cfg(not(all(target_arch = "arm", target_abi = "eabihf")))]
    {
        // Exact correctly-rounded IEEE-754 binary32 square root using integer
        // bit-by-bit digit extraction (zero `libm` dependency).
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
        let mut exp = u32::cast_signed((bits >> 23) & 0xff) - 127;
        let mut mant = bits & 0x007f_ffff;
        if exp == -127 {
            let shift = mant.leading_zeros().saturating_sub(8);
            mant = (mant << shift) & 0x007f_ffff;
            exp = -126 - u32::cast_signed(shift);
        }
        let mut rad = u64::from(mant | 0x0080_0000);
        if (exp & 1) != 0 {
            rad <<= 1;
            exp -= 1;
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
                rem -= trial;
                q = (q << 1) | 1;
            } else {
                q <<= 1;
            }
            if shift == 0 {
                break;
            }
            shift -= 2;
        }
        // `q` has 26 bits: top 24 are significand, bit 1 is halfway, bit 0 + `rem` are sticky.
        let sticky = (rem != 0) || ((q & 1) != 0);
        let round_bit = (q & 2) != 0;
        let mut sig = q >> 2;
        if round_bit && (sticky || ((sig & 1) != 0)) {
            sig = sig.wrapping_add(1);
        }
        let mut out_exp = exp / 2;
        if sig >= (1_u64 << 24) {
            sig >>= 1;
            out_exp += 1;
        }
        let sig_bits = u32::try_from(sig & 0x007f_ffff).unwrap_or(0);
        let exp_bits = i32::cast_unsigned(out_exp + 127) << 23;
        f32::from_bits(exp_bits | sig_bits)
    }
}

#[cfg(test)]
mod tests {
    use super::{
        acos, asin, atan, atan2, cos, exp, fast_atan2, floor, fmod, pow, round, sin, sqrt, tan,
        tanh,
    };
    use std::eprintln;

    fn approx_eq(left: f32, right: f32) {
        assert!(
            (left - right).abs() <= 1.0e-6,
            "left={left:?} right={right:?}"
        );
    }

    #[test]
    fn sinf_matches_host_libm_for_representative_angles() {
        for value in [
            0.0,
            core::f32::consts::FRAC_PI_6,
            core::f32::consts::FRAC_PI_4,
            core::f32::consts::FRAC_PI_2,
            -core::f32::consts::FRAC_PI_3,
            1.75,
        ] {
            approx_eq(sin(value), libm::sinf(value));
        }
    }

    #[test]
    fn cosf_matches_host_libm_for_representative_angles() {
        for value in [
            0.0,
            core::f32::consts::FRAC_PI_6,
            core::f32::consts::FRAC_PI_4,
            core::f32::consts::FRAC_PI_2,
            -core::f32::consts::FRAC_PI_3,
            1.75,
        ] {
            approx_eq(cos(value), libm::cosf(value));
        }
    }

    #[test]
    fn animation_math_matches_host_libm_at_boundaries() {
        for value in [-2.5, -1.0, -0.5, 0.0, 0.5, 1.0, 2.5] {
            assert_eq!(round(value), libm::roundf(value));
            assert_eq!(floor(value), libm::floorf(value));
            assert_eq!(fmod(value, 2.0), libm::fmodf(value, 2.0));
        }
        assert_eq!(pow(0.5, 3.2), libm::powf(0.5, 3.2));
    }

    #[test]
    fn tanf_matches_host_libm_for_representative_angles() {
        for value in [0.0, core::f32::consts::FRAC_PI_6, -0.5, 0.75] {
            approx_eq(tan(value), libm::tanf(value));
        }
    }

    #[test]
    fn asinf_matches_host_libm_for_boundary_inputs() {
        for value in [-1.0, -0.5, 0.0, 0.5, 1.0] {
            approx_eq(asin(value), libm::asinf(value));
        }
    }

    #[test]
    fn sqrtf_matches_host_libm_for_positive_inputs() {
        for value in [0.0, 0.5, 1.0, 2.0, 9.0, 123.456] {
            approx_eq(sqrt(value), libm::sqrtf(value));
        }
    }

    #[test]
    fn trig_wrappers_preserve_expected_symmetry() {
        for value in [
            core::f32::consts::FRAC_PI_8,
            core::f32::consts::FRAC_PI_6,
            core::f32::consts::FRAC_PI_4,
        ] {
            approx_eq(sin(-value), -sin(value));
            approx_eq(cos(-value), cos(value));
        }
    }

    #[test]
    fn asinf_preserves_boundary_signs() {
        assert!(asin(-1.0).is_sign_negative());
        approx_eq(asin(0.0), 0.0);
        assert!(asin(1.0).is_sign_positive());
    }

    #[test]
    fn asinf_dense_sweep_stays_within_one_micro_radian() {
        for index in 0..=20_000_u32 {
            let value =
                -1.0 + 2.0 * (f32::from(u16::try_from(index).unwrap_or_default()) / 20_000.0);
            assert!((asin(value) - libm::asinf(value)).abs() < 1.0e-6);
        }
        assert!(asin(f32::NAN).is_nan());
        assert!(asin(1.000_001).is_nan());
        assert!(asin(-1.000_001).is_nan());
    }

    #[test]
    fn acosf_dense_sweep_and_boundaries() {
        let mut max_error = 0.0_f32;
        for index in 0..=20_000_u16 {
            let value = -1.0 + 2.0 * (f32::from(index) / 20_000.0);
            let actual = acos(value);
            let expected = libm::acosf(value);
            let error = (actual - expected).abs();
            max_error = max_error.max(error);
            assert!(
                error < 1.0e-6,
                "value={value:?} actual={actual:?} expected={expected:?} error={error:?}"
            );
        }
        for value in [
            -1.0,
            -0.5,
            -0.0,
            0.0,
            0.5,
            1.0,
            1.0 - f32::EPSILON * 0.5,
            -1.0 + f32::EPSILON * 0.5,
            f32::MIN_POSITIVE,
            -f32::MIN_POSITIVE,
        ] {
            let actual = acos(value);
            let expected = libm::acosf(value);
            if value == 1.0 {
                assert_eq!(actual.to_bits(), expected.to_bits(), "value={value:?}");
            } else if value == 0.0 {
                // `core::f32::consts::FRAC_PI_2` is the nearest f32 to pi/2; `libm::acosf(±0.0)` is 1 ULP below.
                assert_eq!(actual.to_bits(), core::f32::consts::FRAC_PI_2.to_bits());
                assert!((actual - expected).abs() <= f32::EPSILON * core::f32::consts::FRAC_PI_2);
            } else if value == -1.0 {
                // `core::f32::consts::PI` is the nearest f32 to pi; `libm::acosf(-1.0)` is 1 ULP below.
                assert_eq!(actual.to_bits(), core::f32::consts::PI.to_bits());
                assert!((actual - expected).abs() <= f32::EPSILON * core::f32::consts::PI);
            } else {
                let error = (actual - expected).abs();
                max_error = max_error.max(error);
                assert!(
                    error < 1.0e-6,
                    "value={value:?} actual={actual:?} expected={expected:?} error={error:?}"
                );
            }
        }
        for value in [
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            1.000_001,
            -1.000_001,
        ] {
            assert!(acos(value).is_nan(), "value={value:?}");
        }
        eprintln!("acos dense sweep max error: {max_error:?}");
    }

    #[test]
    fn fast_atan2_dense_sweep_and_boundaries() {
        let mut max_error = 0.0_f32;
        for radius in [1.0e-20_f32, 1.0, 1.0e20, f32::MAX] {
            for index in 0..36_000_u16 {
                let angle = -core::f32::consts::PI
                    + 2.0 * core::f32::consts::PI * (f32::from(index) / 36_000.0);
                let y = radius * libm::sinf(angle);
                let x = radius * libm::cosf(angle);
                let actual = fast_atan2(y, x);
                let expected = libm::atan2f(y, x);
                let error = (actual - expected).abs();
                max_error = max_error.max(error);
                assert!(
                    error < 6.2e-4,
                    "angle={angle:?} radius={radius:?} actual={actual:?} expected={expected:?} error={error:?}"
                );
            }
        }
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            f32::MIN_POSITIVE,
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ];
        for y in values {
            for x in values {
                let actual = fast_atan2(y, x);
                let expected = libm::atan2f(y, x);
                if expected.is_nan() {
                    assert!(actual.is_nan(), "y={y:?} x={x:?}");
                } else if y == 0.0 && (x == 0.0 || x.is_infinite()) {
                    assert_eq!(actual.to_bits(), expected.to_bits(), "y={y:?} x={x:?}");
                } else if y.is_infinite() && x.is_finite() {
                    // `core::f32::consts::FRAC_PI_2` is the nearest f32 to pi/2;
                    // `libm::atan2f(inf, finite)` returns 1 ULP below.
                    let expected_bits = core::f32::consts::FRAC_PI_2.copysign(y).to_bits();
                    assert_eq!(actual.to_bits(), expected_bits, "y={y:?} x={x:?}");
                    assert!((actual - expected).abs() < 1.0e-6, "y={y:?} x={x:?}");
                } else if y.is_infinite() && x.is_infinite() {
                    assert_eq!(actual.to_bits(), expected.to_bits(), "y={y:?} x={x:?}");
                } else {
                    assert_eq!(
                        actual.is_sign_negative(),
                        expected.is_sign_negative(),
                        "y={y:?} x={x:?} actual={actual:?} expected={expected:?}"
                    );
                    let error = (actual - expected).abs();
                    assert!(
                        error < 6.2e-4,
                        "y={y:?} x={x:?} actual={actual:?} expected={expected:?} error={error:?}"
                    );
                }
            }
        }
        eprintln!("fast_atan2 dense sweep max error: {max_error:?}");
    }

    #[test]
    fn atan2f_dense_sweep_stays_within_one_micro_radian() {
        let mut max_error = 0.0_f32;
        for radius in [1.0e-20_f32, 1.0, 1.0e20] {
            for index in 0..36_000_u16 {
                let angle = -core::f32::consts::PI
                    + 2.0 * core::f32::consts::PI * (f32::from(index) / 36_000.0);
                let y = radius * libm::sinf(angle);
                let x = radius * libm::cosf(angle);
                let error = (atan2(y, x) - libm::atan2f(y, x)).abs();
                max_error = max_error.max(error);
                assert!(
                    error < 1.0e-6,
                    "angle={angle:?} radius={radius:?} error={error:?}"
                );
            }
        }
        eprintln!("atan2 dense sweep max error: {max_error:?}");
    }

    #[test]
    fn atan2f_matches_libm_at_ieee_boundaries() {
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            f32::MIN_POSITIVE,
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ];
        for y in values {
            for x in values {
                let actual = atan2(y, x);
                let expected = libm::atan2f(y, x);
                if expected.is_nan() {
                    assert!(actual.is_nan(), "y={y:?} x={x:?}");
                } else if expected == 0.0
                    || expected.abs() == core::f32::consts::PI
                    || expected.abs() == core::f32::consts::FRAC_PI_2
                {
                    assert_eq!(actual.to_bits(), expected.to_bits(), "y={y:?} x={x:?}");
                } else {
                    assert!(
                        (actual - expected).abs() < 1.0e-6,
                        "y={y:?} x={x:?} actual={actual:?} expected={expected:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn atanf_matches_libm_across_dense_sweep_and_boundaries() {
        let mut max_error = 0.0_f32;
        for index in 0..=20_000_u16 {
            let value = -100.0 + 200.0 * (f32::from(index) / 20_000.0);
            let actual = atan(value);
            let expected = libm::atanf(value);
            let error = (actual - expected).abs();
            max_error = max_error.max(error);
            assert!(
                error <= 5.0e-7,
                "value={value:?} actual={actual:?} expected={expected:?} error={error:?}"
            );
        }
        for value in [
            0.0,
            -0.0,
            1.0,
            -1.0,
            f32::MIN_POSITIVE,
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ] {
            let actual = atan(value);
            let expected = libm::atanf(value);
            if expected.is_nan() {
                assert!(actual.is_nan());
            } else {
                let error = (actual - expected).abs();
                max_error = max_error.max(error);
                assert!(error < 1.0e-6);
            }
        }
        eprintln!("atan dense sweep max error: {max_error:?}");
    }

    #[test]
    fn atan_reduction_boundaries_are_monotone_and_accurate() {
        let cutoff = 0.414_213_56_f32;
        for center in [cutoff, 1.0_f32] {
            let first = center.to_bits() - 64;
            let last = center.to_bits() + 64;
            for bits in first..last {
                let a = f32::from_bits(bits);
                let b = f32::from_bits(bits + 1);
                assert!(atan(a) <= atan(b), "atan({a:?}) > atan({b:?})");
                assert!(
                    atan2(a, 1.0) <= atan2(b, 1.0),
                    "atan2({a:?}) > atan2({b:?})"
                );
                assert!((atan(a) - libm::atanf(a)).abs() <= 5.0e-7);
                assert!((atan2(a, 1.0) - libm::atan2f(a, 1.0)).abs() <= 5.0e-7);
            }
        }
        for index in 0..=20_000_u16 {
            let value = f32::from(index) / 20_000.0;
            assert!((atan(value) - libm::atanf(value)).abs() <= 5.0e-7);
        }
    }

    #[test]
    fn fmodf_matches_libm_bit_for_bit_at_ieee_boundaries() {
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            7.0,
            -7.0,
            f32::MIN_POSITIVE,
            f32::from_bits(1),
            f32::from_bits(2),
            f32::from_bits(0x007f_ffff),
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ];
        let moduli = [
            0.0,
            -0.0,
            0.5,
            -3.0,
            f32::MIN_POSITIVE,
            f32::from_bits(1),
            f32::INFINITY,
            f32::NAN,
        ];
        for value in values {
            for modulus in moduli {
                let actual = fmod(value, modulus);
                let reference = libm::fmodf(value, modulus);
                if reference.is_nan() {
                    assert!(actual.is_nan(), "x={value:?}, y={modulus:?}");
                } else {
                    assert_eq!(
                        actual.to_bits(),
                        reference.to_bits(),
                        "x={value:?}, y={modulus:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn sqrtf_reports_nan_for_negative_inputs() {
        assert!(sqrt(-1.0).is_nan());
    }

    #[test]
    fn sin_cos_tan_dense_sweep_and_boundaries() {
        let mut max_sin = 0.0_f32;
        let mut max_cos = 0.0_f32;
        let mut max_tan_rel = 0.0_f32;
        for index in -50_000_i32..=50_000_i32 {
            let x = f32::from(i16::try_from(index / 2).unwrap_or(0)) * 0.004
                + match index % 2 {
                    1 => 0.002,
                    -1 => -0.002,
                    _ => 0.0,
                };
            let sin_err = (sin(x) - libm::sinf(x)).abs();
            let cos_err = (cos(x) - libm::cosf(x)).abs();
            max_sin = max_sin.max(sin_err);
            max_cos = max_cos.max(cos_err);
            assert!(sin_err <= 2.0e-7, "sin({x:?}) err={sin_err:?}");
            assert!(cos_err <= 2.0e-7, "cos({x:?}) err={cos_err:?}");

            let t_ref = libm::tanf(x);
            if t_ref.abs() < 1.0e3 && t_ref != 0.0 {
                let rel = (tan(x) - t_ref).abs() / t_ref.abs().max(1.0);
                max_tan_rel = max_tan_rel.max(rel);
                assert!(rel <= 1.0e-6, "tan({x:?}) rel={rel:?}");
            }
        }
        assert_eq!(sin(0.0).to_bits(), 0.0_f32.to_bits());
        assert_eq!(sin(-0.0).to_bits(), (-0.0_f32).to_bits());
        assert_eq!(cos(0.0).to_bits(), 1.0_f32.to_bits());
        assert_eq!(cos(-0.0).to_bits(), 1.0_f32.to_bits());
        assert_eq!(tan(0.0).to_bits(), 0.0_f32.to_bits());
        assert_eq!(tan(-0.0).to_bits(), (-0.0_f32).to_bits());
        for non_finite in [f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
            assert!(sin(non_finite).is_nan());
            assert!(cos(non_finite).is_nan());
            assert!(tan(non_finite).is_nan());
        }
        for large in [100.0_f32, 500.0, 1_000.0, 6_400.0, -6_400.0] {
            assert!((sin(large) - libm::sinf(large)).abs() <= 2.0e-7);
            assert!((cos(large) - libm::cosf(large)).abs() <= 2.0e-7);
        }
        for huge in [
            10_000.0_f32,
            -10_000.0,
            1.0e6,
            1.0e9,
            -1.0e9,
            1.0e20,
            -1.0e20,
            f32::MAX,
            -f32::MAX,
        ] {
            assert!(
                (sin(huge) - libm::sinf(huge)).abs() <= 2.0e-7,
                "sin({huge:?})={} ref={}",
                sin(huge),
                libm::sinf(huge)
            );
            assert!(
                (cos(huge) - libm::cosf(huge)).abs() <= 2.0e-7,
                "cos({huge:?})={} ref={}",
                cos(huge),
                libm::cosf(huge)
            );
        }
        eprintln!("trig max_sin={max_sin:?} max_cos={max_cos:?} max_tan_rel={max_tan_rel:?}");
    }

    #[test]
    fn expf_and_tanhf_match_host_libm() {
        let mut max_exp_rel = 0.0_f32;
        for index in -10_300_i32..=8_870_i32 {
            let value = f32::from(i16::try_from(index).unwrap_or(0)) * 0.01;
            let actual = exp(value);
            let expected = libm::expf(value);
            if expected > 0.0 && expected.is_finite() {
                let rel = (actual - expected).abs() / expected;
                max_exp_rel = max_exp_rel.max(rel);
                assert!(
                    rel <= 2.0e-6,
                    "exp({value:?})={actual:?} expected={expected:?} rel={rel:?}"
                );
            }
        }
        assert!(exp(f32::NAN).is_nan());
        assert_eq!(exp(f32::INFINITY), f32::INFINITY);
        assert_eq!(exp(f32::NEG_INFINITY), 0.0);
        assert_eq!(exp(0.0).to_bits(), 1.0_f32.to_bits());
        assert_eq!(exp(-0.0).to_bits(), 1.0_f32.to_bits());

        let mut max_tanh_err = 0.0_f32;
        for index in -10_000_i32..=10_000_i32 {
            let value = f32::from(i16::try_from(index).unwrap_or(0)) * 0.001;
            let err = (tanh(value) - libm::tanhf(value)).abs();
            max_tanh_err = max_tanh_err.max(err);
            assert!(err <= 2.0e-6, "tanh({value:?}) err={err:?}");
        }
        assert!(tanh(f32::NAN).is_nan());
        assert_eq!(tanh(f32::INFINITY), 1.0);
        assert_eq!(tanh(f32::NEG_INFINITY), -1.0);
        assert_eq!(tanh(0.0).to_bits(), 0.0_f32.to_bits());
        assert_eq!(tanh(-0.0).to_bits(), (-0.0_f32).to_bits());
        eprintln!("exp max_rel={max_exp_rel:?} tanh max_err={max_tanh_err:?}");
    }

    #[test]
    fn floor_round_pow_and_sqrt_match_libm() {
        for value in [
            0.0_f32,
            -0.0,
            0.25,
            -0.25,
            0.5,
            -0.5,
            1.5,
            -1.5,
            2.5,
            -2.5,
            f32::MIN_POSITIVE,
            -f32::MIN_POSITIVE,
            f32::from_bits(1),
            f32::from_bits(0x8000_0001),
            8_388_607.5,
            -8_388_607.5,
            8_388_608.0,
            -8_388_608.0,
            f32::MAX,
            -f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ] {
            let fl = floor(value);
            let fl_ref = libm::floorf(value);
            let rd = round(value);
            let rd_ref = libm::roundf(value);
            if fl_ref.is_nan() {
                assert!(fl.is_nan());
                assert!(rd.is_nan());
            } else {
                assert_eq!(fl.to_bits(), fl_ref.to_bits(), "floor({value:?})");
                assert_eq!(rd.to_bits(), rd_ref.to_bits(), "round({value:?})");
            }
            if value >= 0.0 && value.is_finite() {
                assert_eq!(
                    sqrt(value).to_bits(),
                    libm::sqrtf(value).to_bits(),
                    "sqrt({value:?})"
                );
            }
        }
        let mut max_pow_rel = 0.0_f32;
        for base in [
            0.1_f32,
            0.5,
            0.99,
            1.01,
            2.0,
            core::f32::consts::PI,
            10.0,
            100.0,
        ] {
            for exponent in [-3.2_f32, -1.5, -0.5, 0.3, 0.5, 1.5, 2.7, 3.2, 5.0] {
                let actual = pow(base, exponent);
                let expected = libm::powf(base, exponent);
                let rel = (actual - expected).abs() / expected;
                max_pow_rel = max_pow_rel.max(rel);
                assert!(
                    rel <= 5.0e-7,
                    "pow({base:?}, {exponent:?})={actual:?} expected={expected:?} rel={rel:?}"
                );
            }
        }
        assert_eq!(pow(-2.0, 3.0), -8.0);
        assert_eq!(pow(-2.0, 4.0), 16.0);
        assert!(pow(-2.0, 0.5).is_nan());
        assert_eq!(pow(f32::NAN, 0.0), 1.0);
        assert_eq!(pow(1.0, f32::NAN), 1.0);
        assert_eq!(pow(-0.0, -3.0), f32::NEG_INFINITY);
        assert_eq!(pow(-0.0, -2.0), f32::INFINITY);
        assert_eq!(pow(-0.0, 3.0).to_bits(), (-0.0_f32).to_bits());
        assert_eq!(pow(-0.0, 2.0).to_bits(), 0.0_f32.to_bits());
        eprintln!("pow max_rel={max_pow_rel:?}");
    }
}
