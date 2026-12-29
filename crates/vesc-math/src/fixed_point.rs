//! Division-free integer fixed-point helpers for `no_std` targets.
//!
//! Compatibility names delegating to [`crate::const_div`] so Cortex-M0 stays
//! free of `__aeabi_uidiv` and `__aeabi_lmul`, while targets with hardware
//! division or wide multiplies use native optimal codegen. All functions are
//! `const fn`, panic-free, float-free, and avoid `as` casts.

use crate::const_div::{
    div_const_u8, div_const_u16, div_const_u32, div_rem_const_u16, scale_ratio_floor,
};

const PERMILLE_FULL: u16 = 1_000;
const TENTHS_FULL: u8 = 10;

/// Compute exact `floor(value / 10)` for every `value` in `0..=u16::MAX`.
///
/// # Examples
///
/// ```
/// use vesc_math::div_u16_by_10;
///
/// assert_eq!(div_u16_by_10(0), 0);
/// assert_eq!(div_u16_by_10(9), 0);
/// assert_eq!(div_u16_by_10(10), 1);
/// assert_eq!(div_u16_by_10(65_535), 6_553);
/// ```
#[inline]
#[must_use]
pub const fn div_u16_by_10(value: u16) -> u16 {
    div_const_u16::<10>(value)
}

/// Compute exact `(value / 10, value % 10)` for every `value` in `0..=u16::MAX`.
///
/// # Examples
///
/// ```
/// use vesc_math::div_rem_u16_by_10;
///
/// assert_eq!(div_rem_u16_by_10(0), (0, 0));
/// assert_eq!(div_rem_u16_by_10(12_349), (1_234, 9));
/// ```
#[inline]
#[must_use]
pub const fn div_rem_u16_by_10(value: u16) -> (u16, u8) {
    let (quotient, remainder) = div_rem_const_u16::<10>(value);
    (quotient, remainder.to_le_bytes()[0])
}

/// Convert a permille value (`0..=1_000`, clamped above `1_000`) to whole percent, rounded down.
///
/// # Examples
///
/// ```
/// use vesc_math::percent_floor_from_permille;
///
/// assert_eq!(percent_floor_from_permille(0), 0);
/// assert_eq!(percent_floor_from_permille(999), 99);
/// assert_eq!(percent_floor_from_permille(1_000), 100);
/// assert_eq!(percent_floor_from_permille(1_500), 100);
/// ```
#[inline]
#[must_use]
pub const fn percent_floor_from_permille(permille: u16) -> u8 {
    let [lo, hi] = permille.to_le_bytes();
    let pct = scale_ratio_floor::<1, 10, 1_000>(u32::from_le_bytes([lo, hi, 0, 0]));
    pct.to_le_bytes()[0]
}

/// Scale a byte value by `min(tenths, 10) / 10`, rounded down.
///
/// # Examples
///
/// ```
/// use vesc_math::scale_u8_by_tenths;
///
/// assert_eq!(scale_u8_by_tenths(255, 0), 0);
/// assert_eq!(scale_u8_by_tenths(255, 5), 127);
/// assert_eq!(scale_u8_by_tenths(255, 10), 255);
/// assert_eq!(scale_u8_by_tenths(255, 12), 255);
/// ```
#[inline]
#[must_use]
pub const fn scale_u8_by_tenths(value: u8, tenths: u8) -> u8 {
    let clamped = if tenths > TENTHS_FULL {
        TENTHS_FULL
    } else {
        tenths
    };
    let product = u16::from_le_bytes([value, 0]).wrapping_mul(u16::from_le_bytes([clamped, 0]));
    div_const_u16::<10>(product).to_le_bytes()[0]
}

/// Split a clamped permille value (`0..=1_000`) into `(percent, tenth_percent)`.
///
/// # Examples
///
/// ```
/// use vesc_math::div_rem_permille_by_10;
///
/// assert_eq!(div_rem_permille_by_10(0), (0, 0));
/// assert_eq!(div_rem_permille_by_10(753), (75, 3));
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
    let (quotient, remainder) = div_rem_const_u16::<10>(clamped);
    (quotient.to_le_bytes()[0], remainder.to_le_bytes()[0])
}

/// Scale a clamped percent (`0..=100`) to a byte (`0..=255`), rounded down.
///
/// # Examples
///
/// ```
/// use vesc_math::percent_to_u8;
///
/// assert_eq!(percent_to_u8(0), 0);
/// assert_eq!(percent_to_u8(50), 127);
/// assert_eq!(percent_to_u8(100), 255);
/// assert_eq!(percent_to_u8(200), 255);
/// ```
#[inline]
#[must_use]
pub const fn percent_to_u8(percent: u8) -> u8 {
    let result = scale_ratio_floor::<255, 100, 100>(u32::from_le_bytes([percent, 0, 0, 0]));
    result.to_le_bytes()[0]
}

/// Compute exact `floor(value / 10_000)` for every `value` in `0..=u32::MAX`.
///
/// # Examples
///
/// ```
/// use vesc_math::div_u32_by_10_000;
///
/// assert_eq!(div_u32_by_10_000(0), 0);
/// assert_eq!(div_u32_by_10_000(9_999), 0);
/// assert_eq!(div_u32_by_10_000(10_000), 1);
/// assert_eq!(div_u32_by_10_000(u32::MAX), 429_496);
/// ```
#[inline]
#[must_use]
pub const fn div_u32_by_10_000(value: u32) -> u32 {
    div_const_u32::<10_000>(value)
}

/// Scale a byte by `factor / 255` with exact nearest rounding (`round(a * b / 255)`).
///
/// Uses the pure-`u16`, division-free identity `t = a * b + 128; (t + (t >> 8)) >> 8`,
/// which matches `(u16::from(a) * u16::from(b) + 127) / 255` for all 65,536 `(u8, u8)`
/// pairs, preserves `scale_u8(x, 255) == x` and `scale_u8(x, 0) == 0`, and is commutative.
///
/// # Examples
///
/// ```
/// use vesc_math::scale_u8;
///
/// assert_eq!(scale_u8(0, 255), 0);
/// assert_eq!(scale_u8(200, 128), 100);
/// assert_eq!(scale_u8(255, 255), 255);
/// ```
#[inline]
#[must_use]
pub const fn scale_u8(value: u8, factor: u8) -> u8 {
    let a = u16::from_le_bytes([value, 0]);
    let b = u16::from_le_bytes([factor, 0]);
    let t = a.wrapping_mul(b).wrapping_add(128);
    let [_, scaled] = t.wrapping_add(t >> 8).to_le_bytes();
    scaled
}

/// Compute exact `floor(value / 3)` for every `value` in `0..=u8::MAX`.
///
/// # Examples
///
/// ```
/// use vesc_math::div_u8_by_3;
///
/// assert_eq!(div_u8_by_3(0), 0);
/// assert_eq!(div_u8_by_3(2), 0);
/// assert_eq!(div_u8_by_3(3), 1);
/// assert_eq!(div_u8_by_3(255), 85);
/// ```
#[inline]
#[must_use]
pub const fn div_u8_by_3(value: u8) -> u8 {
    div_const_u8::<3>(value)
}

/// Move a signed level toward `target` by at most `step`, without overshooting.
/// The unsigned step can span the entire distance from -128 to 127 in one call.
/// A step may cross zero. Choose zero as the target to stop there first.
///
/// ```
/// use vesc_math::slew_toward_i8;
///
/// assert_eq!(slew_toward_i8(-128, 127, 200), 72);
/// assert_eq!(slew_toward_i8(127, -128, 255), -128);
/// ```
#[inline]
#[must_use]
pub const fn slew_toward_i8(current: i8, target: i8, step: u8) -> i8 {
    if step >= current.abs_diff(target) {
        target
    } else if current < target {
        current.wrapping_add_unsigned(step)
    } else {
        current.wrapping_sub_unsigned(step)
    }
}
