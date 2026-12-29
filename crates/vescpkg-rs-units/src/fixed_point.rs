//! Division-free integer fixed-point helpers for `no_std` targets.
//!
//! These helpers avoid software division routines (such as `u32_div_rem` and
//! `__aeabi_uidiv` on Cortex-M0 / Thumb-1) using exact multiply-shift math with
//! proven integer domains. All functions are `const fn`, panic-free, float-free,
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

/// Split `value >> 4` at bit 14 to compute exact `floor(value / 10_000)` in pure 32-bit
/// arithmetic (no `u64` multiply / `__aeabi_lmul` on Cortex-M0).
///
/// Since `10_000 = 16 * 625` and `2^14 = 26 * 625 + 134`, every `u32` input yields
/// `hi = (value >> 4) >> 14 <= 16_383`, `lo <= 16_383`, and
/// `rem = 134 * hi + lo <= 2_211_705`. Multiplying by `1_678` stays below `2^32`
/// (`3_711_240_990`), and `1_678 / 2^20` slightly exceeds `1 / 625`, so the quotient
/// estimate is always in `{exact, exact + 1}` and one comparison corrects it.
const DIV_BY_10_000_U32_REM_HI: u32 = 134;
const DIV_BY_10_000_U32_QUOT_HI: u32 = 26;
const DIV_BY_10_000_U32_DIVISOR: u32 = 625;
const DIV_BY_10_000_U32_MUL: u32 = 1_678;
const DIV_BY_10_000_U32_SHIFT: u32 = 20;

/// Multiplier for exact `floor(value / 3)` on all `u8` inputs.
///
/// Since `3 * 171 = 513 = 2^9 + 1`, for any `v = 3q + r` with `q <= 85` and
/// `r <= 2`, the error satisfies `q + 171r <= 85 + 342 = 427 < 2^9`.
const DIV_BY_3_U8_MUL: u16 = 171;
const DIV_BY_3_U8_SHIFT: u32 = 9;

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
/// Avoids hardware/software division and 64-bit multiplies (`__aeabi_lmul`) via pure
/// 32-bit arithmetic.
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
    let scaled = value >> 4;
    let hi = scaled >> 14;
    let lo = scaled & 0x3fff;
    let rem = hi.wrapping_mul(DIV_BY_10_000_U32_REM_HI).wrapping_add(lo);
    let q_est = rem.wrapping_mul(DIV_BY_10_000_U32_MUL) >> DIV_BY_10_000_U32_SHIFT;
    let q_lo = if q_est.wrapping_mul(DIV_BY_10_000_U32_DIVISOR) > rem {
        q_est.wrapping_sub(1)
    } else {
        q_est
    };
    hi.wrapping_mul(DIV_BY_10_000_U32_QUOT_HI)
        .wrapping_add(q_lo)
}

/// Scale a byte by `factor / 256` with half-up rounding (`(a * b + 128) >> 8`).
///
/// Zero floats, zero divisions, and zero `u64` operations. Note that dividing by
/// `256` rather than `255` means `scale_u8(255, 255) == 254`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::scale_u8;
///
/// assert_eq!(scale_u8(0, 255), 0);
/// assert_eq!(scale_u8(200, 128), 100);
/// assert_eq!(scale_u8(255, 255), 254);
/// ```
#[inline]
#[must_use]
pub const fn scale_u8(value: u8, factor: u8) -> u8 {
    let a = u16::from_le_bytes([value, 0]);
    let b = u16::from_le_bytes([factor, 0]);
    let [_, scaled] = a.wrapping_mul(b).wrapping_add(128).to_le_bytes();
    scaled
}

/// Compute exact `floor(value / 3)` for every `value` in `0..=u8::MAX`.
///
/// Avoids software division routines via `(value * 171) >> 9`.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::div_u8_by_3;
///
/// assert_eq!(div_u8_by_3(0), 0);
/// assert_eq!(div_u8_by_3(2), 0);
/// assert_eq!(div_u8_by_3(3), 1);
/// assert_eq!(div_u8_by_3(255), 85);
/// ```
#[inline]
#[must_use]
pub const fn div_u8_by_3(value: u8) -> u8 {
    let wide = u16::from_le_bytes([value, 0]);
    let [q, _] = (wide.wrapping_mul(DIV_BY_3_U8_MUL) >> DIV_BY_3_U8_SHIFT).to_le_bytes();
    q
}
