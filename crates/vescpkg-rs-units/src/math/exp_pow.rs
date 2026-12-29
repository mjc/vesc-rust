//! Single-precision exponential, power, and hyperbolic functions without `libm`.

use super::{MAGIC_ROUND, floor};

const LN2_HI: f32 = 0.693_115_23; // exact 12 mantissa bits
const LN2_LO: f32 = 3.194_618_3e-5;
const INV_LN2: f32 = core::f32::consts::LOG2_E;
const EXP_LN2_HI: f32 = core::f32::consts::LN_2; // top 24 bits of ln(2)
const EXP_LN2_LO: f32 = -1.904_654_2e-9;
const INV_LN2_HI: f32 = core::f32::consts::LOG2_E; // top 24 bits of 1 / ln(2)
const INV_LN2_LO: f32 = 1.925_963e-8;
const THIRD_HI: f32 = 0.333_333_34;
const THIRD_LO: f32 = -9.934_108e-9;

/// IEEE-754 `f32` bit patterns for `2^(-r/4)` with `r` in `0..=3`, matching
/// `bldc` PR #79 (`fast_pow2_neg_quarter`).
const POW2_NEG_QUARTER_FRAC: [u32; 4] = [
    0x3f80_0000, // 1.0f         = 2^(-0/4)
    0x3f57_44fd, // 0.840896415f = 2^(-1/4)
    0x3f35_04f3, // 0.707106781f = 2^(-2/4)
    0x3f18_37f0, // 0.594603558f = 2^(-3/4)
];
const POW2_NEG_QUARTER_MAX_N: i32 = 504;
const F32_EXP_SHIFT: u32 = 23;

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
        let first = f32::from_bits(i32::cast_unsigned(power.wrapping_add(63)) << 23);
        let second = f32::from_bits(i32::cast_unsigned(64 + 127) << 23);
        (val * first) * second
    } else if power >= -126 {
        val * f32::from_bits(i32::cast_unsigned(power.wrapping_add(127)) << 23)
    } else {
        let first = f32::from_bits(i32::cast_unsigned(power.wrapping_add(151)) << 23);
        let second = f32::from_bits(i32::cast_unsigned(-24 + 127) << 23);
        (val * first) * second
    }
}

#[inline]
fn magic_round_i32(value: f32) -> (f32, i32) {
    let shifted = value + MAGIC_ROUND;
    let rounded_f32 = shifted - MAGIC_ROUND;
    let offset = u32::cast_signed((shifted.to_bits() & 0x007f_ffff).wrapping_sub(0x0040_0000));
    (rounded_f32, offset)
}

fn log2_df(value: f32) -> (f32, f32) {
    let mut bits = value.to_bits();
    let mut biased_exp = u32::cast_signed((bits >> 23) & 0xff);
    if biased_exp == 0 {
        let scaled = value * 16_777_216.0; // 2^24
        bits = scaled.to_bits();
        biased_exp = u32::cast_signed((bits >> 23) & 0xff).wrapping_sub(24);
    }
    let mut int_exp = biased_exp.wrapping_sub(127);
    let mut mantissa = f32::from_bits((bits & 0x007f_ffff) | 0x3f80_0000);
    if mantissa > core::f32::consts::SQRT_2 {
        mantissa *= 0.5;
        int_exp = int_exp.wrapping_add(1);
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

#[inline]
const fn exp_taylor7(r: f32) -> f32 {
    1.0 + r
        * (1.0
            + r * (0.5
                + r * (1.0 / 6.0
                    + r * (1.0 / 24.0 + r * (1.0 / 120.0 + r * (1.0 / 720.0 + r / 5_040.0))))))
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
    scale_pow2(exp_taylor7(scaled_hi + scaled_lo), power)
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
    scale_pow2(exp_taylor7(rem), power)
}

/// Approximate `exp(-x)` for non-negative `x` in `[0.0, 10.0)` without `std` or `libm`.
///
/// Reduces `x = k * ln(2) + r` with `|r| <= ln(2) / 2` using a high/low split
/// of `ln(2)` so `k * LN2_HI` is exact in `f32`, then evaluates a degree-7
/// Taylor polynomial for `exp(-r)` and scales by `2^-k`.
#[must_use]
pub fn exp_neg(x: f32) -> f32 {
    const MAGIC: f32 = 8_388_608.0; // 2^23: adding this rounds non-negative values to integer.
    const EXPONENT_SCALE: u32 = 0x0080_0000; // 1 << 23.
    const EXPONENT_BIAS: u32 = 127;

    let shifted = x * core::f32::consts::LOG2_E + MAGIC;
    let k = shifted - MAGIC;
    let exponent_drop = shifted.to_bits().saturating_sub(MAGIC.to_bits());
    let neg_r = (k * LN2_HI - x) + k * LN2_LO;
    let scale = f32::from_bits(
        EXPONENT_BIAS
            .saturating_sub(exponent_drop)
            .saturating_mul(EXPONENT_SCALE),
    );
    exp_taylor7(neg_r) * scale
}

/// Computes `1 - exp(-x)` for non-negative `x` without `std` or `libm`.
///
/// Returns `0.0` for non-finite or non-positive inputs, `1.0` for `x >= 18.0`,
/// a 4th-order Taylor series for `x < 0.1` to avoid cancellation, and
/// `1.0 - exp_neg(x)` otherwise (max error `<= 8.5e-8`).
#[must_use]
pub fn one_minus_exp_neg(x: f32) -> f32 {
    if !x.is_finite() || x <= 0.0 {
        return 0.0;
    }
    if x >= 18.0 {
        return 1.0;
    }
    if x < 0.1 {
        return x * (1.0 - x * (0.5 - x * (1.0 / 6.0 - x / 24.0)));
    }
    1.0 - exp_neg(x)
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
    let one_minus_e = one_minus_exp_neg(2.0 * ax);
    let mag = one_minus_e / (2.0 - one_minus_e);
    mag.copysign(x)
}

/// Compute `2^(-n/4)` via a 4-entry fractional table and IEEE-754 exponent
/// subtraction, matching `bldc` PR #79's `fast_pow2_neg_quarter`.
///
/// Exact to 0 ULP for every `n` in `0..=503` (biased exponent remains `>= 1`,
/// so every value in this range is a normal `f32`). Clamps `n <= 0` to `1.0`
/// and `n >= 504` to `0.0`. Note that `n = 504` (`2^-126 = f32::MIN_POSITIVE`)
/// is clamped to `0.0` to match PR #79 bit-for-bit.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::math::pow2_neg_quarter;
///
/// assert_eq!(pow2_neg_quarter(0), 1.0);
/// assert_eq!(pow2_neg_quarter(-4), 1.0);
/// assert_eq!(pow2_neg_quarter(4), 0.5);
/// assert_eq!(pow2_neg_quarter(504), 0.0);
/// ```
#[inline]
#[must_use]
pub const fn pow2_neg_quarter(n: i32) -> f32 {
    if n <= 0 {
        return 1.0;
    }
    if n >= POW2_NEG_QUARTER_MAX_N {
        return 0.0;
    }
    let u = u32::from_le_bytes(n.to_le_bytes());
    let [f0, f1, f2, f3] = POW2_NEG_QUARTER_FRAC;
    let frac_bits = match u & 3 {
        0 => f0,
        1 => f1,
        2 => f2,
        _ => f3,
    };
    let bits = frac_bits.wrapping_sub((u >> 2) << F32_EXP_SHIFT);
    f32::from_bits(bits)
}
