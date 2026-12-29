//! Division-free integer fixed-point helpers for `no_std` targets.
//!
//! These helpers avoid software division routines (such as `u32_div_rem` and
//! `__aeabi_uidiv` on Cortex-M0 / Thumb-1) using exact multiply-shift math with
//! proven integer domains. All functions are `const fn`, panic-free, float-arithmetic-free,
//! and avoid `as` casts and checked arithmetic side effects.

/// Magic multiplier for exact `floor(value / 10)` on all `u16` inputs.
///
/// Since `10 * 52_429 = 524_290 = 2^19 + 2`, the approximation error for
/// `n = 10k + 9` satisfies `2k + 9 * 52_429 < 2^19` whenever `k <= 26_213`
/// (`n <= 262_139`). That covers every `u16` value (`0..=65_535`), and the
/// worst-case product `65_535 * 52_429 = 3_435_934_515` fits in `u32`.
const DIV_BY_10_U16_MUL: u32 = 52_429;
const DIV_BY_10_U16_SHIFT: u32 = 19;

/// Compact magic multiplier for exact `floor(permille / 10)` on `0..=1000`.
///
/// Since `10 * 205 = 2_050 = 2^11 + 2`, the approximation error is exact
/// through `permille = 1_028`, covering the entire clamped `0..=1_000` domain
/// while letting Thumb-1 materialize the multiplier with a single 8-bit
/// immediate load (matching `vesc_protocol::Values::duty_percent`).
const DIV_BY_10_PERMILLE_MUL: u32 = 205;
const DIV_BY_10_PERMILLE_SHIFT: u32 = 11;
const PERMILLE_FULL: u16 = 1_000;

/// Q16 reciprocal of `10` (`ceil(2^16 / 10)`).
///
/// Since `10 * 6_554 = 65_540 = 2^16 + 4`, `floor(n * 6_554 / 2^16) == n / 10`
/// holds exactly for all `n` in `0..=16_379`. For `u8 * (0..=9)`, the maximum
/// intermediate numerator is `255 * 9 = 2_295`, and the maximum `u32` product is
/// `15_041_430`.
const TENTH_Q16: u32 = 6_554;
const Q16_SHIFT: u32 = 16;
const TENTHS_FULL: u8 = 10;

/// Magic multiplier for exact `floor(percent * 255 / 100)` on `0..=100`.
///
/// Verified exhaustively over all `percent` in `0..=100` (`0 -> 0`, `1 -> 2`,
/// `50 -> 127`, `99 -> 252`, `100 -> 255`).
const PERCENT_TO_U8_MUL: u32 = 5_223;
const PERCENT_TO_U8_SHIFT: u32 = 11;
const PERCENT_FULL: u8 = 100;

/// Magic multiplier for exact `floor(value / 10_000)` on all `u32` inputs.
///
/// Since `10_000 * 3_518_437_209 = 2^45 + 1_168`, for any `v = 10_000q + r` with
/// `q <= 429_496` and `r <= 9_999`, the error satisfies
/// `q * 1_168 + r * 3_518_437_209 = 35_181_355_320_331 < 2^45`.
const DIV_BY_10_000_U32_MUL: u64 = 3_518_437_209;
const DIV_BY_10_000_U32_SHIFT: u32 = 45;

/// Compute exact `floor(value / 10)` for every `value` in `0..=u16::MAX`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::div_u16_by_10;
///
/// assert_eq!(div_u16_by_10(0), 0);
/// assert_eq!(div_u16_by_10(99), 9);
/// assert_eq!(div_u16_by_10(100), 10);
/// assert_eq!(div_u16_by_10(u16::MAX), 6_553);
/// ```
#[inline]
#[must_use]
pub const fn div_u16_by_10(value: u16) -> u16 {
    let [lo, hi] = value.to_le_bytes();
    let wide = u32::from_le_bytes([lo, hi, 0, 0]);
    let [q_lo, q_hi, _, _] =
        (wide.wrapping_mul(DIV_BY_10_U16_MUL) >> DIV_BY_10_U16_SHIFT).to_le_bytes();
    u16::from_le_bytes([q_lo, q_hi])
}

/// Compute exact `(value / 10, value % 10)` for every `value` in `0..=u16::MAX`.
///
/// The returned remainder is always in `0..=9`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::div_rem_u16_by_10;
///
/// assert_eq!(div_rem_u16_by_10(0), (0, 0));
/// assert_eq!(div_rem_u16_by_10(47), (4, 7));
/// assert_eq!(div_rem_u16_by_10(u16::MAX), (6_553, 5));
/// ```
#[inline]
#[must_use]
pub const fn div_rem_u16_by_10(value: u16) -> (u16, u8) {
    let quotient = div_u16_by_10(value);
    let [rem, _] = value.wrapping_sub(quotient.wrapping_mul(10)).to_le_bytes();
    (quotient, rem)
}

/// Convert a permille value to a whole percentage rounded down, clamped to `0..=100`.
///
/// For `permille` in `0..=1_000`, returns exact `permille / 10` using the
/// compact `* 205 >> 11` multiply-shift matching
/// `vesc_protocol::Values::duty_percent`. Inputs above `1_000` saturate to
/// `100`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::percent_floor_from_permille;
///
/// assert_eq!(percent_floor_from_permille(0), 0);
/// assert_eq!(percent_floor_from_permille(999), 99);
/// assert_eq!(percent_floor_from_permille(1_000), 100);
/// assert_eq!(percent_floor_from_permille(1_500), 100);
/// ```
#[inline]
#[must_use]
pub const fn percent_floor_from_permille(permille: u16) -> u8 {
    let clamped = if permille > PERMILLE_FULL {
        PERMILLE_FULL
    } else {
        permille
    };
    let [lo, hi] = clamped.to_le_bytes();
    let wide = u32::from_le_bytes([lo, hi, 0, 0]);
    let [pct, _, _, _] =
        (wide.wrapping_mul(DIV_BY_10_PERMILLE_MUL) >> DIV_BY_10_PERMILLE_SHIFT).to_le_bytes();
    pct
}

/// Scale a byte value by `min(tenths, 10) / 10`, rounded down.
///
/// For `tenths` in `0..=9`, returns exact `floor(value * tenths / 10)` using
/// the Q16 reciprocal `6_554 >> 16`. Inputs with `tenths >= 10` saturate to
/// `value`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::scale_u8_by_tenths;
///
/// assert_eq!(scale_u8_by_tenths(255, 0), 0);
/// assert_eq!(scale_u8_by_tenths(255, 5), 127);
/// assert_eq!(scale_u8_by_tenths(255, 9), 229);
/// assert_eq!(scale_u8_by_tenths(255, 10), 255);
/// assert_eq!(scale_u8_by_tenths(200, 15), 200);
/// ```
#[inline]
#[must_use]
pub const fn scale_u8_by_tenths(value: u8, tenths: u8) -> u8 {
    if tenths >= TENTHS_FULL {
        return value;
    }
    let wide_value = u32::from_le_bytes([value, 0, 0, 0]);
    let wide_tenths = u32::from_le_bytes([tenths, 0, 0, 0]);
    let scaled = wide_value.wrapping_mul(wide_tenths).wrapping_mul(TENTH_Q16) >> Q16_SHIFT;
    let [result, _, _, _] = scaled.to_le_bytes();
    result
}

/// Split a clamped permille value (`0..=1_000`) into `(percent, remainder)` using
/// the compact 8-bit `* 205 >> 11` multiplier (no Thumb-1 literal-pool load).
///
/// Inputs above `1_000` clamp to `1_000`, returning `(100, 0)`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::div_rem_permille_by_10;
///
/// assert_eq!(div_rem_permille_by_10(0), (0, 0));
/// assert_eq!(div_rem_permille_by_10(759), (75, 9));
/// assert_eq!(div_rem_permille_by_10(1_000), (100, 0));
/// assert_eq!(div_rem_permille_by_10(1_500), (100, 0));
/// ```
#[inline]
#[must_use]
pub const fn div_rem_permille_by_10(permille: u16) -> (u8, u8) {
    let clamped = if permille > PERMILLE_FULL {
        PERMILLE_FULL
    } else {
        permille
    };
    let percent = percent_floor_from_permille(clamped);
    let [p_lo, p_hi] = clamped
        .wrapping_sub(u16::from_le_bytes([percent, 0]).wrapping_mul(10))
        .to_le_bytes();
    let _ = p_hi;
    (percent, p_lo)
}

/// Map a whole percentage (`0..=100`) to `0..=255`, rounded down and clamped.
///
/// Exact `floor(min(percent, 100) * 255 / 100)` via `* 5_223 >> 11`.
/// Inputs above `100` saturate to `255`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::percent_to_u8;
///
/// assert_eq!(percent_to_u8(0), 0);
/// assert_eq!(percent_to_u8(50), 127);
/// assert_eq!(percent_to_u8(100), 255);
/// assert_eq!(percent_to_u8(150), 255);
/// ```
#[inline]
#[must_use]
pub const fn percent_to_u8(percent: u8) -> u8 {
    let clamped = if percent > PERCENT_FULL {
        PERCENT_FULL
    } else {
        percent
    };
    let wide = u32::from_le_bytes([clamped, 0, 0, 0]);
    let [result, _, _, _] =
        (wide.wrapping_mul(PERCENT_TO_U8_MUL) >> PERCENT_TO_U8_SHIFT).to_le_bytes();
    result
}

/// Compute exact `floor(value / 10_000)` for every `value` in `0..=u32::MAX`.
///
/// Avoids hardware/software division routines via a proven 45-bit multiply-shift.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::div_u32_by_10_000;
///
/// assert_eq!(div_u32_by_10_000(0), 0);
/// assert_eq!(div_u32_by_10_000(9_999), 0);
/// assert_eq!(div_u32_by_10_000(10_000), 1);
/// assert_eq!(div_u32_by_10_000(u32::MAX), 429_496);
/// ```
#[inline]
#[must_use]
pub const fn div_u32_by_10_000(value: u32) -> u32 {
    let [b0, b1, b2, b3] = value.to_le_bytes();
    let wide = u64::from_le_bytes([b0, b1, b2, b3, 0, 0, 0, 0]);
    let [q0, q1, q2, q3, _, _, _, _] =
        (wide.wrapping_mul(DIV_BY_10_000_U32_MUL) >> DIV_BY_10_000_U32_SHIFT).to_le_bytes();
    u32::from_le_bytes([q0, q1, q2, q3])
}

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
/// use vescpkg_rs_units::fixed_point::pow2_neg_quarter;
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
