//! Division-free integer fixed-point helpers for `no_std` targets.
//!
//! For constant-divisor integer division, remainder, ceiling, and bounded
//! rational scaling, use [`crate::const_div`] (`By<D>`, `DivConst`,
//! `BoundedU32`, `scale_ratio_floor`, `scale_ratio_round`).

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
