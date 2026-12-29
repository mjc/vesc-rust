//! Compile-time constant division, bounded integers, and rational scaling for `no_std` targets.
//!
//! Picks the optimal exact strategy per target at compile time:
//! - On **Cortex-M0 / M0+** (`thumbv6m`, no hardware `udiv` and no `umull`):
//!   uses shift, single `u32` multiply-shift, pure-32-bit split multiply-shift,
//!   or pure-32-bit Granlund-Montgomery `mulhi_u32` so every `u8`, `u16`, and
//!   `u32` divisor `1..=u32::MAX` avoids both `__aeabi_uidiv` and `__aeabi_lmul`.
//! - On **Cortex-M3 / M4F / M7 and host targets** (hardware `udiv` or wide multiply):
//!   dispatches directly to native `value / D` so LLVM emits `udiv` or its optimal
//!   wide magic multiply without split overhead.

use core::ops::{Div, Rem};

/// Zero-sized constant divisor operand enabling `x / By::<D>` and `x % By::<D>`.
///
/// Zero divisors are rejected at compile time:
///
/// ```compile_fail
/// use vesc_math::const_div::By;
///
/// let _ = 10_u8 / By::<0>;
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct By<const D: u32>;

/// Unsigned 32-bit value guaranteed by construction to satisfy `value <= MAX`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[repr(transparent)]
pub struct BoundedU32<const MAX: u32>(u32);

impl<const MAX: u32> BoundedU32<MAX> {
    /// Construct a bounded value, clamping inputs above `MAX` down to `MAX`.
    #[inline]
    #[must_use]
    pub const fn clamped(value: u32) -> Self {
        Self(if value > MAX { MAX } else { value })
    }

    /// Construct a bounded value if `value <= MAX`, returning `None` otherwise.
    #[inline]
    #[must_use]
    pub const fn try_new(value: u32) -> Option<Self> {
        if value <= MAX {
            Some(Self(value))
        } else {
            None
        }
    }

    /// Return the underlying value (guaranteed `<= MAX`).
    #[inline]
    #[must_use]
    pub const fn get(self) -> u32 {
        self.0
    }

    /// Compute exact `floor(self * NUM / DEN)` with a compile-time-proven single `u32` multiply-shift
    /// when available; otherwise reduces `(NUM, DEN)` by `gcd` and uses pure 32-bit arithmetic when
    /// the reduced numerator fits in `u32` (falling back to `u64` on non-M0 targets, or a compile
    /// error on Cortex-M0 if the reduced numerator exceeds `u32::MAX`).
    #[inline]
    #[must_use]
    pub const fn scale_ratio_floor<const NUM: u32, const DEN: u32>(self) -> u32 {
        scale_ratio_floor_inner::<NUM, DEN, MAX>(self.0)
    }

    /// Compute exact half-up `floor((self * NUM + DEN / 2) / DEN)` with a compile-time-proven
    /// single `u32` multiply-shift when available; otherwise reduces `(NUM, DEN)` by `gcd` and uses
    /// pure 32-bit arithmetic when the reduced numerator fits in `u32` (falling back to `u64` on
    /// non-M0 targets, or a compile error on Cortex-M0 if it exceeds `u32::MAX`).
    #[inline]
    #[must_use]
    pub const fn scale_ratio_round<const NUM: u32, const DEN: u32>(self) -> u32 {
        scale_ratio_round_inner::<NUM, DEN, MAX>(self.0)
    }
}

/// Compile-time constant division and remainder operations.
///
/// Rejects `D == 0` at compile time. Remainder and ceiling reuse the quotient
/// so callers pay for only one constant division.
///
/// ```compile_fail
/// use vesc_math::const_div::DivConst;
///
/// let _ = 10_u32.div_const::<0>();
/// ```
pub trait DivConst: Sized {
    /// Exact floor quotient `floor(self / D)`.
    #[must_use]
    fn div_const<const D: u32>(self) -> Self;

    /// Exact remainder `self % D`, derived from [`div_const`](Self::div_const).
    #[must_use]
    fn rem_const<const D: u32>(self) -> Self;

    /// Combined `(floor(self / D), self % D)`, sharing one quotient calculation.
    #[must_use]
    fn div_rem_const<const D: u32>(self) -> (Self, Self);

    /// Exact ceiling quotient `ceil(self / D)`, overflow-free at type maximums.
    #[must_use]
    fn div_ceil_const<const D: u32>(self) -> Self;
}

#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DivPlan {
    One,
    Zero,
    Shift {
        tz: u32,
    },
    MulShift {
        tz: u32,
        mul: u32,
        shift: u32,
    },
    Split {
        tz: u32,
        d_odd: u32,
        split_bits: u32,
        q_hi: u32,
        rem_hi: u32,
        mul: u32,
        shift: u32,
        needs_correction: bool,
    },
    MulHi {
        tz: u32,
        mul: u32,
        shift: u32,
        add: bool,
    },
}

#[inline]
const fn gcd_u32(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        let next = match a.checked_rem(b) {
            Some(rem) => rem,
            None => 0,
        };
        a = b;
        b = next;
    }
    a
}

#[inline]
const fn widen_u32(value: u32) -> u64 {
    let [b0, b1, b2, b3] = value.to_le_bytes();
    u64::from_le_bytes([b0, b1, b2, b3, 0, 0, 0, 0])
}

#[inline]
const fn widen_u64(value: u64) -> u128 {
    let [b0, b1, b2, b3, b4, b5, b6, b7] = value.to_le_bytes();
    u128::from_le_bytes([b0, b1, b2, b3, b4, b5, b6, b7, 0, 0, 0, 0, 0, 0, 0, 0])
}

#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
#[inline]
const fn u64_to_u32_checked(value: u64) -> Option<u32> {
    if value <= widen_u32(u32::MAX) {
        let [b0, b1, b2, b3, _, _, _, _] = value.to_le_bytes();
        Some(u32::from_le_bytes([b0, b1, b2, b3]))
    } else {
        None
    }
}

/// High 32 bits of the unsigned product `a * b` using only 32-bit arithmetic.
///
/// Uses four 16x16 `wrapping_mul` products so Cortex-M0 avoids `__aeabi_lmul`.
#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
macro_rules! mulhi_u32_expr {
    ($a:expr, $b:expr) => {{
        let a: u32 = $a;
        let b: u32 = $b;
        let a_lo = a & 0xffff;
        let a_hi = a >> 16;
        let b_lo = b & 0xffff;
        let b_hi = b >> 16;
        let p0 = a_lo.wrapping_mul(b_lo);
        let p1 = a_lo.wrapping_mul(b_hi);
        let p2 = a_hi.wrapping_mul(b_lo);
        let p3 = a_hi.wrapping_mul(b_hi);
        let mid = (p0 >> 16)
            .wrapping_add(p1 & 0xffff)
            .wrapping_add(p2 & 0xffff);
        p3.wrapping_add(p1 >> 16)
            .wrapping_add(p2 >> 16)
            .wrapping_add(mid >> 16)
    }};
}

#[cfg(test)]
#[inline]
const fn mulhi_u32(a: u32, b: u32) -> u32 {
    mulhi_u32_expr!(a, b)
}

/// Find the smallest `(mul, shift)` such that `floor((x * mul) / 2^shift) == floor(x * num / den)`
/// for every `x` in `0..=max_in`, with `x * mul <= u32::MAX`.
const fn find_ratio_floor(num: u32, den: u32, max_in: u32) -> Option<(u32, u32)> {
    assert!(den > 0, "denominator must be non-zero");
    if num == 0 {
        return Some((0, 0));
    }
    let g = gcd_u32(num, den);
    let (Some(n_u32), Some(d_u32)) = (num.checked_div(g), den.checked_div(g)) else {
        return None;
    };
    let n = widen_u32(n_u32);
    let d = widen_u32(d_u32);
    let max_x = widen_u32(max_in);
    let max_u32 = widen_u32(u32::MAX);
    let mut shift = 0_u32;
    while shift < 32 {
        let two_s = 1_u128 << shift;
        let scaled = widen_u64(n) << shift;
        let d_wide = widen_u64(d);
        let m_wide = scaled.div_ceil(d_wide);
        let err = m_wide.wrapping_mul(d_wide).wrapping_sub(scaled);
        if m_wide <= widen_u64(max_u32)
            && widen_u64(max_x).saturating_mul(m_wide) <= widen_u64(max_u32)
            && widen_u64(max_x).saturating_mul(err) < two_s
        {
            let [b0, b1, b2, b3, ..] = m_wide.to_le_bytes();
            return Some((u32::from_le_bytes([b0, b1, b2, b3]), shift));
        }
        shift = shift.wrapping_add(1);
    }
    None
}

/// Find the smallest `(mul, shift)` such that
/// `floor((x * mul + 2^(shift - 1)) / 2^shift) == floor((x * num + den / 2) / den)`
/// for every `x` in `0..=max_in`, with `x * mul + 2^(shift - 1) <= u32::MAX`.
const fn find_ratio_round(num: u32, den: u32, max_in: u32) -> Option<(u32, u32)> {
    assert!(den > 0, "denominator must be non-zero");
    if num == 0 {
        return Some((0, 0));
    }
    let g = gcd_u32(num, den);
    let (Some(n), Some(d)) = (num.checked_div(g), den.checked_div(g)) else {
        return None;
    };
    if d == 1 {
        return if widen_u32(max_in).wrapping_mul(widen_u32(n)) <= widen_u32(u32::MAX) {
            Some((n, 0))
        } else {
            None
        };
    }
    let n_wide = widen_u64(widen_u32(n));
    let d_wide = widen_u64(widen_u32(d));
    let max_x = widen_u64(widen_u32(max_in));
    let max_u32 = widen_u64(widen_u32(u32::MAX));
    let mut shift = 1_u32;
    while shift < 32 {
        let two_s = 1_u128 << shift;
        let half = 1_u128 << shift.wrapping_sub(1);
        let scaled = n_wide << shift;
        let m_wide = scaled.div_ceil(d_wide);
        let err = m_wide.wrapping_mul(d_wide).wrapping_sub(scaled);
        // When `d` is odd, `floor(d / 2) = (d - 1) / 2`, so adding `2^(s - 1)` is
        // already `2^(s - 1)` closer to the next integer than the exact midpoint.
        let err_limit = if d & 1 == 1 { half } else { two_s };
        if m_wide <= max_u32
            && max_x.saturating_mul(m_wide).saturating_add(half) <= max_u32
            && max_x.saturating_mul(err) < err_limit
        {
            let [b0, b1, b2, b3, ..] = m_wide.to_le_bytes();
            return Some((u32::from_le_bytes([b0, b1, b2, b3]), shift));
        }
        shift = shift.wrapping_add(1);
    }
    None
}

#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
const fn find_mul_for_rem(d_odd: u32, rem_max: u32) -> Option<(u32, u32, bool)> {
    let d_wide = widen_u64(widen_u32(d_odd));
    let rem_wide = widen_u64(widen_u32(rem_max));
    let max_u32 = widen_u64(widen_u32(u32::MAX));
    let mut shift = 1_u32;
    while shift < 32 {
        let two_s = 1_u128 << shift;
        let m_wide = two_s.div_ceil(d_wide);
        if m_wide > max_u32 || rem_wide.saturating_mul(m_wide) > max_u32 {
            shift = shift.wrapping_add(1);
            continue;
        }
        let err = m_wide.wrapping_mul(d_wide).wrapping_sub(two_s);
        let q_est_max = rem_wide.wrapping_mul(m_wide) >> shift;
        if q_est_max.saturating_mul(d_wide) > max_u32 {
            shift = shift.wrapping_add(1);
            continue;
        }
        let exact_err = rem_wide.saturating_mul(err);
        if exact_err < d_wide.saturating_mul(two_s) {
            let [b0, b1, b2, b3, ..] = m_wide.to_le_bytes();
            return Some((
                u32::from_le_bytes([b0, b1, b2, b3]),
                shift,
                exact_err >= two_s,
            ));
        }
        shift = shift.wrapping_add(1);
    }
    None
}

/// Compute exact Granlund-Montgomery `(mul, shift, add)` parameters for dividing
/// any value in `0..=max_scaled` by an odd `d_odd >= 3`.
#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
const fn find_mulhi_u32(d_odd: u32, max_scaled: u32) -> (u32, u32, bool) {
    let d_wide = widen_u64(widen_u32(d_odd));
    let max_scaled_wide = widen_u64(widen_u32(max_scaled));
    let max_u32 = widen_u64(widen_u32(u32::MAX));
    let mut shift = 0_u32;
    while shift < 32 {
        let two_32_s = 1_u128 << 32_u32.wrapping_add(shift);
        let m_wide = two_32_s.div_ceil(d_wide);
        let err = m_wide.wrapping_mul(d_wide).wrapping_sub(two_32_s);
        if m_wide <= max_u32 && max_scaled_wide.saturating_mul(err) < two_32_s {
            let [b0, b1, b2, b3, ..] = m_wide.to_le_bytes();
            return (u32::from_le_bytes([b0, b1, b2, b3]), shift, false);
        }
        shift = shift.wrapping_add(1);
    }
    // Every odd `d_odd >= 3` satisfies `2^(l - 1) < d_odd < 2^l` with `2 <= l <= 32`.
    let l = 32_u32.wrapping_sub(d_odd.leading_zeros());
    let two_32_l = 1_u128 << 32_u32.wrapping_add(l);
    let q = match two_32_l.checked_div(d_wide) {
        Some(q) => q,
        None => 0,
    };
    let m_wide = q.wrapping_add(1).wrapping_sub(1_u128 << 32);
    let [b0, b1, b2, b3, ..] = m_wide.to_le_bytes();
    (
        u32::from_le_bytes([b0, b1, b2, b3]),
        l.wrapping_sub(1),
        true,
    )
}

#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
const fn plan_div(divisor: u32, max_in: u32) -> DivPlan {
    assert!(divisor > 0, "divisor must be non-zero");
    if divisor == 1 {
        return DivPlan::One;
    }
    if divisor > max_in {
        return DivPlan::Zero;
    }
    let tz = divisor.trailing_zeros();
    let d_odd = divisor >> tz;
    if d_odd == 1 {
        return DivPlan::Shift { tz };
    }
    // Prefer unshifted single multiply when it already fits in `u32` (saves `lsrs` on even `u8` divisors).
    if let Some((mul, shift)) = find_ratio_floor(1, divisor, max_in) {
        return DivPlan::MulShift { tz: 0, mul, shift };
    }
    let max_scaled = max_in >> tz;
    if let Some((mul, shift)) = find_ratio_floor(1, d_odd, max_scaled) {
        return DivPlan::MulShift { tz, mul, shift };
    }
    // Single-split pure-32-bit plan.
    let candidates = [14_u32, 16, 12, 10, 8, 15, 13, 11, 9, 17, 18];
    let mut rem_candidates = candidates.as_slice();
    while let Some((&sb, rest)) = rem_candidates.split_first() {
        rem_candidates = rest;
        let base = 1_u32 << sb;
        if base > max_scaled {
            continue;
        }
        let hi_max = max_scaled >> sb;
        let lo_max = base.wrapping_sub(1);
        let (Some(q_hi), Some(rem_hi)) = (base.checked_div(d_odd), base.checked_rem(d_odd)) else {
            continue;
        };
        if rem_hi == 0 {
            continue;
        }
        let rem_max_wide = widen_u32(hi_max)
            .wrapping_mul(widen_u32(rem_hi))
            .wrapping_add(widen_u32(lo_max));
        let Some(rem_max) = u64_to_u32_checked(rem_max_wide) else {
            continue;
        };
        if let Some((mul, shift, needs_correction)) = find_mul_for_rem(d_odd, rem_max) {
            return DivPlan::Split {
                tz,
                d_odd,
                split_bits: sb,
                q_hi,
                rem_hi,
                mul,
                shift,
                needs_correction,
            };
        }
    }
    let (mul, shift, add) = find_mulhi_u32(d_odd, max_scaled);
    DivPlan::MulHi {
        tz,
        mul,
        shift,
        add,
    }
}

#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
macro_rules! eval_div_plan {
    ($plan:expr, $value:expr) => {{
        let value: u32 = $value;
        match $plan {
            DivPlan::One => value,
            DivPlan::Zero => 0,
            DivPlan::Shift { tz } => value >> tz,
            DivPlan::MulShift { tz, mul, shift } => (value >> tz).wrapping_mul(mul) >> shift,
            DivPlan::Split {
                tz,
                d_odd,
                split_bits,
                q_hi,
                rem_hi,
                mul,
                shift,
                needs_correction,
            } => {
                let scaled = value >> tz;
                let hi = scaled >> split_bits;
                let lo = scaled & ((1_u32 << split_bits).wrapping_sub(1));
                let rem = hi.wrapping_mul(rem_hi).wrapping_add(lo);
                let q_est = rem.wrapping_mul(mul) >> shift;
                let q_lo = if needs_correction && q_est.wrapping_mul(d_odd) > rem {
                    q_est.wrapping_sub(1)
                } else {
                    q_est
                };
                hi.wrapping_mul(q_hi).wrapping_add(q_lo)
            }
            DivPlan::MulHi {
                tz,
                mul,
                shift,
                add,
            } => {
                let x = value >> tz;
                let t = mulhi_u32_expr!(x, mul);
                if add {
                    t.wrapping_add(x.wrapping_sub(t) >> 1) >> shift
                } else {
                    t >> shift
                }
            }
        }
    }};
}

#[cfg(test)]
#[inline]
const fn eval_plan(plan: DivPlan, value: u32) -> u32 {
    eval_div_plan!(plan, value)
}

#[cfg(any(
    test,
    all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))
))]
#[inline]
const fn exec_div_u32_m0<const D: u32, const MAX_IN: u32>(value: u32) -> u32 {
    const {
        assert!(D > 0, "divisor must be non-zero");
    }
    eval_div_plan!(const { plan_div(D, MAX_IN) }, value)
}

/// Exact `floor(value / D)` for `u8`, usable in `const` contexts.
///
/// Uses a single `u32` multiply-shift on Cortex-M0 and native division (LLVM
/// optimal sequence) on targets with hardware `udiv` or wide multiplies.
#[inline]
#[must_use]
pub const fn div_const_u8<const D: u32>(value: u8) -> u8 {
    const {
        assert!(D > 0, "divisor must be non-zero");
    }
    #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
    {
        let q = exec_div_u32_m0::<D, 255>(u32::from_le_bytes([value, 0, 0, 0]));
        q.to_le_bytes()[0]
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
    {
        match u32::from_le_bytes([value, 0, 0, 0]).checked_div(D) {
            Some(q) => q.to_le_bytes()[0],
            None => 0,
        }
    }
}

/// Exact `value % D` for `u8`, derived from [`div_const_u8`], usable in `const` contexts.
#[inline]
#[must_use]
pub const fn rem_const_u8<const D: u32>(value: u8) -> u8 {
    div_rem_const_u8::<D>(value).1
}

/// Exact `(floor(value / D), value % D)` for `u8`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_rem_const_u8<const D: u32>(value: u8) -> (u8, u8) {
    let q = div_const_u8::<D>(value);
    let d_low = D.to_le_bytes()[0];
    // When `D > u8::MAX`, `q == 0` so `q * d_low == 0` and `r == value`.
    // When `D <= u8::MAX`, `q * D <= value <= u8::MAX`.
    let r = value.wrapping_sub(q.wrapping_mul(d_low));
    (q, r)
}

/// Exact `ceil(value / D)` for `u8`, overflow-free at `u8::MAX`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_ceil_const_u8<const D: u32>(value: u8) -> u8 {
    let (q, r) = div_rem_const_u8::<D>(value);
    if r == 0 { q } else { q.wrapping_add(1) }
}

/// Exact `floor(value / D)` for `u16`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_const_u16<const D: u32>(value: u16) -> u16 {
    const {
        assert!(D > 0, "divisor must be non-zero");
    }
    #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
    {
        let [v0, v1] = value.to_le_bytes();
        let q = exec_div_u32_m0::<D, 65_535>(u32::from_le_bytes([v0, v1, 0, 0]));
        let [lo, hi, _, _] = q.to_le_bytes();
        u16::from_le_bytes([lo, hi])
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
    {
        let [v0, v1] = value.to_le_bytes();
        match u32::from_le_bytes([v0, v1, 0, 0]).checked_div(D) {
            Some(q) => {
                let [lo, hi, _, _] = q.to_le_bytes();
                u16::from_le_bytes([lo, hi])
            }
            None => 0,
        }
    }
}

/// Exact `value % D` for `u16`, derived from [`div_const_u16`], usable in `const` contexts.
#[inline]
#[must_use]
pub const fn rem_const_u16<const D: u32>(value: u16) -> u16 {
    div_rem_const_u16::<D>(value).1
}

/// Exact `(floor(value / D), value % D)` for `u16`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_rem_const_u16<const D: u32>(value: u16) -> (u16, u16) {
    let q = div_const_u16::<D>(value);
    let [d0, d1, _, _] = D.to_le_bytes();
    let d_low = u16::from_le_bytes([d0, d1]);
    // When `D > u16::MAX`, `q == 0` so `q * d_low == 0` and `r == value`.
    // When `D <= u16::MAX`, `q * D <= value <= u16::MAX`.
    let r = value.wrapping_sub(q.wrapping_mul(d_low));
    (q, r)
}

/// Exact `ceil(value / D)` for `u16`, overflow-free at `u16::MAX`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_ceil_const_u16<const D: u32>(value: u16) -> u16 {
    let (q, r) = div_rem_const_u16::<D>(value);
    if r == 0 { q } else { q.wrapping_add(1) }
}

/// Exact `floor(value / D)` for `u32`, usable in `const` contexts.
///
/// Zero divisors are rejected at compile time:
///
/// ```compile_fail
/// use vesc_math::const_div::div_const_u32;
///
/// let _ = div_const_u32::<0>(10);
/// ```
#[inline]
#[must_use]
pub const fn div_const_u32<const D: u32>(value: u32) -> u32 {
    const {
        assert!(D > 0, "divisor must be non-zero");
    }
    #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
    {
        exec_div_u32_m0::<D, { u32::MAX }>(value)
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
    {
        match value.checked_div(D) {
            Some(q) => q,
            None => 0,
        }
    }
}

/// Exact `value % D` for `u32`, derived from [`div_const_u32`], usable in `const` contexts.
#[inline]
#[must_use]
pub const fn rem_const_u32<const D: u32>(value: u32) -> u32 {
    div_rem_const_u32::<D>(value).1
}

/// Exact `(floor(value / D), value % D)` for `u32`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_rem_const_u32<const D: u32>(value: u32) -> (u32, u32) {
    let q = div_const_u32::<D>(value);
    let r = value.wrapping_sub(q.wrapping_mul(D));
    (q, r)
}

/// Exact `ceil(value / D)` for `u32`, overflow-free at `u32::MAX`, usable in `const` contexts.
#[inline]
#[must_use]
pub const fn div_ceil_const_u32<const D: u32>(value: u32) -> u32 {
    let (q, r) = div_rem_const_u32::<D>(value);
    if r == 0 { q } else { q.wrapping_add(1) }
}

#[cfg(test)]
pub(crate) const fn exec_div_u32_m0_for_test<const D: u32, const MAX_IN: u32>(value: u32) -> u32 {
    exec_div_u32_m0::<D, MAX_IN>(value)
}

impl DivConst for u8 {
    #[inline]
    fn div_const<const D: u32>(self) -> Self {
        div_const_u8::<D>(self)
    }

    #[inline]
    fn rem_const<const D: u32>(self) -> Self {
        rem_const_u8::<D>(self)
    }

    #[inline]
    fn div_rem_const<const D: u32>(self) -> (Self, Self) {
        div_rem_const_u8::<D>(self)
    }

    #[inline]
    fn div_ceil_const<const D: u32>(self) -> Self {
        div_ceil_const_u8::<D>(self)
    }
}

impl DivConst for u16 {
    #[inline]
    fn div_const<const D: u32>(self) -> Self {
        div_const_u16::<D>(self)
    }

    #[inline]
    fn rem_const<const D: u32>(self) -> Self {
        rem_const_u16::<D>(self)
    }

    #[inline]
    fn div_rem_const<const D: u32>(self) -> (Self, Self) {
        div_rem_const_u16::<D>(self)
    }

    #[inline]
    fn div_ceil_const<const D: u32>(self) -> Self {
        div_ceil_const_u16::<D>(self)
    }
}

impl DivConst for u32 {
    #[inline]
    fn div_const<const D: u32>(self) -> Self {
        div_const_u32::<D>(self)
    }

    #[inline]
    fn rem_const<const D: u32>(self) -> Self {
        rem_const_u32::<D>(self)
    }

    #[inline]
    fn div_rem_const<const D: u32>(self) -> (Self, Self) {
        div_rem_const_u32::<D>(self)
    }

    #[inline]
    fn div_ceil_const<const D: u32>(self) -> Self {
        div_ceil_const_u32::<D>(self)
    }
}

macro_rules! impl_by_ops {
    ($($ty:ty),+ $(,)?) => {
        $(
            impl<const D: u32> Div<By<D>> for $ty {
                type Output = Self;

                #[inline]
                fn div(self, _: By<D>) -> Self {
                    self.div_const::<D>()
                }
            }

            impl<const D: u32> Rem<By<D>> for $ty {
                type Output = Self;

                #[inline]
                fn rem(self, _: By<D>) -> Self {
                    self.rem_const::<D>()
                }
            }
        )+
    };
}

impl_by_ops!(u8, u16, u32);

#[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
#[derive(Debug, Clone, Copy)]
enum RatioPlan {
    MulShift { mul: u32, shift: u32 },
    Narrow { n: u32, d: u32, plan: DivPlan },
}

#[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
#[derive(Debug, Clone, Copy)]
enum RatioPlan {
    MulShift { mul: u32, shift: u32 },
    Narrow { n: u32, d: u32 },
    Wide { n: u32, d: u32 },
}

#[inline]
const fn reduce_ratio(num: u32, den: u32) -> (u32, u32) {
    assert!(den > 0, "denominator must be non-zero");
    if num == 0 {
        return (0, 1);
    }
    let g = gcd_u32(num, den);
    let n = match num.checked_div(g) {
        Some(v) => v,
        None => 0,
    };
    let d = match den.checked_div(g) {
        Some(v) => v,
        None => 1,
    };
    (n, d)
}

#[inline]
const fn scale_ratio_floor_inner<const NUM: u32, const DEN: u32, const MAX_IN: u32>(
    bounded: u32,
) -> u32 {
    match const {
        let (n, d) = reduce_ratio(NUM, DEN);
        if let Some((mul, shift)) = find_ratio_floor(n, d, MAX_IN) {
            RatioPlan::MulShift { mul, shift }
        } else {
            let max_num_wide = widen_u32(MAX_IN).wrapping_mul(widen_u32(n));
            #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
            {
                assert!(
                    max_num_wide <= widen_u32(u32::MAX),
                    "bounded rational floor reduced MAX_IN * n exceeds 32-bit numerator on Cortex-M0"
                );
                let [b0, b1, b2, b3, ..] = max_num_wide.to_le_bytes();
                let max_num = u32::from_le_bytes([b0, b1, b2, b3]);
                RatioPlan::Narrow {
                    n,
                    d,
                    plan: plan_div(d, max_num),
                }
            }
            #[cfg(not(all(
                target_arch = "arm",
                target_os = "none",
                not(target_has_atomic = "32")
            )))]
            {
                if max_num_wide <= widen_u32(u32::MAX) {
                    RatioPlan::Narrow { n, d }
                } else {
                    let max_out = match max_num_wide.checked_div(widen_u32(d)) {
                        Some(q) => q,
                        None => 0,
                    };
                    assert!(
                        max_out <= widen_u32(u32::MAX),
                        "bounded rational floor output exceeds u32::MAX"
                    );
                    RatioPlan::Wide { n, d }
                }
            }
        }
    } {
        RatioPlan::MulShift { mul, shift } => bounded.wrapping_mul(mul) >> shift,
        #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
        RatioPlan::Narrow { n, d: _, plan } => eval_div_plan!(plan, bounded.wrapping_mul(n)),
        #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
        RatioPlan::Narrow { n, d } => match bounded.wrapping_mul(n).checked_div(d) {
            Some(q) => q,
            None => 0,
        },
        #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
        RatioPlan::Wide { n, d } => {
            let q = match widen_u32(bounded)
                .wrapping_mul(widen_u32(n))
                .checked_div(widen_u32(d))
            {
                Some(q) => q,
                None => 0,
            };
            let [b0, b1, b2, b3, ..] = q.to_le_bytes();
            u32::from_le_bytes([b0, b1, b2, b3])
        }
    }
}

#[inline]
const fn scale_ratio_round_inner<const NUM: u32, const DEN: u32, const MAX_IN: u32>(
    bounded: u32,
) -> u32 {
    match const {
        let (n, d) = reduce_ratio(NUM, DEN);
        if let Some((mul, shift)) = find_ratio_round(n, d, MAX_IN) {
            RatioPlan::MulShift { mul, shift }
        } else {
            let max_num_wide = widen_u32(MAX_IN)
                .wrapping_mul(widen_u32(n))
                .wrapping_add(widen_u32(d >> 1));
            #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
            {
                assert!(
                    max_num_wide <= widen_u32(u32::MAX),
                    "bounded rational round reduced MAX_IN * n + d / 2 exceeds 32-bit numerator on Cortex-M0"
                );
                let [b0, b1, b2, b3, ..] = max_num_wide.to_le_bytes();
                let max_num = u32::from_le_bytes([b0, b1, b2, b3]);
                RatioPlan::Narrow {
                    n,
                    d,
                    plan: plan_div(d, max_num),
                }
            }
            #[cfg(not(all(
                target_arch = "arm",
                target_os = "none",
                not(target_has_atomic = "32")
            )))]
            {
                if max_num_wide <= widen_u32(u32::MAX) {
                    RatioPlan::Narrow { n, d }
                } else {
                    let max_out = match max_num_wide.checked_div(widen_u32(d)) {
                        Some(q) => q,
                        None => 0,
                    };
                    assert!(
                        max_out <= widen_u32(u32::MAX),
                        "bounded rational round output exceeds u32::MAX"
                    );
                    RatioPlan::Wide { n, d }
                }
            }
        }
    } {
        RatioPlan::MulShift { mul, shift } => {
            if shift == 0 {
                bounded.wrapping_mul(mul)
            } else {
                let half = 1_u32 << shift.wrapping_sub(1);
                bounded.wrapping_mul(mul).wrapping_add(half) >> shift
            }
        }
        #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
        RatioPlan::Narrow { n, d, plan } => {
            eval_div_plan!(plan, bounded.wrapping_mul(n).wrapping_add(d >> 1))
        }
        #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
        RatioPlan::Narrow { n, d } => {
            match bounded.wrapping_mul(n).wrapping_add(d >> 1).checked_div(d) {
                Some(q) => q,
                None => 0,
            }
        }
        #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
        RatioPlan::Wide { n, d } => {
            let q = match widen_u32(bounded)
                .wrapping_mul(widen_u32(n))
                .wrapping_add(widen_u32(d >> 1))
                .checked_div(widen_u32(d))
            {
                Some(q) => q,
                None => 0,
            };
            let [b0, b1, b2, b3, ..] = q.to_le_bytes();
            u32::from_le_bytes([b0, b1, b2, b3])
        }
    }
}

/// Compute exact `floor(min(value, MAX_IN) * NUM / DEN)` using a compile-time-proven
/// single `u32` multiply-shift when available; otherwise reduces `(NUM, DEN)` by `gcd`
/// and uses pure 32-bit arithmetic when the reduced numerator fits in `u32` (falling
/// back to `u64` on non-M0 targets, or a compile error on Cortex-M0 if it exceeds
/// `u32::MAX`).
///
/// Zero denominators are rejected at compile time:
///
/// ```compile_fail
/// use vesc_math::const_div::scale_ratio_floor;
///
/// let _ = scale_ratio_floor::<1, 0, 100>(10);
/// ```
///
/// # Examples
///
/// ```
/// use vesc_math::scale_ratio_floor;
///
/// // centiamps * milliohms / 10_000 -> decivolts (clamped at 50.00 A)
/// let drop_dv = scale_ratio_floor::<180, 10_000, 5_000>(2_500);
/// assert_eq!(drop_dv, 45);
/// ```
#[inline]
#[must_use]
pub const fn scale_ratio_floor<const NUM: u32, const DEN: u32, const MAX_IN: u32>(
    value: u32,
) -> u32 {
    scale_ratio_floor_inner::<NUM, DEN, MAX_IN>(BoundedU32::<MAX_IN>::clamped(value).get())
}

/// Compute exact half-up `floor((min(value, MAX_IN) * NUM + DEN / 2) / DEN)` using a
/// compile-time-proven single `u32` multiply-shift when available; otherwise reduces
/// `(NUM, DEN)` by `gcd` and uses pure 32-bit arithmetic when the reduced numerator
/// fits in `u32` (falling back to `u64` on non-M0 targets, or a compile error on
/// Cortex-M0 if it exceeds `u32::MAX`).
///
/// Zero denominators are rejected at compile time:
///
/// ```compile_fail
/// use vesc_math::const_div::scale_ratio_round;
///
/// let _ = scale_ratio_round::<1, 0, 100>(10);
/// ```
///
/// # Examples
///
/// ```
/// use vesc_math::scale_ratio_round;
///
/// let drop_dv = scale_ratio_round::<180, 10_000, 5_000>(1_000);
/// assert_eq!(drop_dv, 18);
/// ```
#[inline]
#[must_use]
pub const fn scale_ratio_round<const NUM: u32, const DEN: u32, const MAX_IN: u32>(
    value: u32,
) -> u32 {
    scale_ratio_round_inner::<NUM, DEN, MAX_IN>(BoundedU32::<MAX_IN>::clamped(value).get())
}

#[cfg(test)]
mod tests {
    use super::{
        By, DivConst, div_ceil_const_u8, div_ceil_const_u16, div_ceil_const_u32, div_const_u8,
        div_const_u16, div_const_u32, div_rem_const_u8, div_rem_const_u16, div_rem_const_u32,
        eval_plan, exec_div_u32_m0_for_test, find_mul_for_rem, find_mulhi_u32, find_ratio_floor,
        find_ratio_round, mulhi_u32, plan_div, rem_const_u8, rem_const_u16, rem_const_u32,
        scale_ratio_floor, scale_ratio_round,
    };

    #[test]
    fn mulhi_u32_matches_u64_reference() {
        let corners = [
            0_u32,
            1,
            2,
            0x7fff,
            0x8000,
            0xffff,
            0x1_0000,
            0x1_0001,
            0x7fff_ffff,
            0x8000_0000,
            0x8000_0001,
            u32::MAX - 1,
            u32::MAX,
        ];
        for a in corners {
            for b in corners {
                let prod = u64::from(a) * u64::from(b);
                let expected = u32::try_from(prod >> 32).expect("high half fits in u32");
                assert_eq!(mulhi_u32(a, b), expected, "mulhi_u32({a:#x}, {b:#x})");
            }
        }
        // Deterministic LCG grid.
        let mut state = 0x1234_5678_9abc_def0_u64;
        for _ in 0..10_000 {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            let a = u32::try_from(state >> 32).expect("high half fits in u32");
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            let b = u32::try_from(state >> 32).expect("high half fits in u32");
            let prod = u64::from(a) * u64::from(b);
            let expected = u32::try_from(prod >> 32).expect("high half fits in u32");
            assert_eq!(mulhi_u32(a, b), expected, "mulhi_u32({a:#x}, {b:#x})");
        }
    }

    #[test]
    fn find_ratio_round_and_scale_ratio_round_odd_denominators() {
        macro_rules! check_ratio_round {
            ($num:literal, $den:literal, $max_in:literal) => {{
                let num: u32 = $num;
                let den: u32 = $den;
                let max_in: u32 = $max_in;
                let (mul, shift) = find_ratio_round(num, den, max_in)
                    .expect("ratio fits in single u32 multiply-shift");
                let num_u64 = u64::from(num);
                let den_u64 = u64::from(den);
                for x in 0_u32..=max_in {
                    let exact = (u64::from(x) * num_u64 + (den_u64 / 2)) / den_u64;
                    let exact = u32::try_from(exact).expect("fits in u32");
                    let approx = if shift == 0 {
                        x.wrapping_mul(mul)
                    } else {
                        let half = 1_u32 << shift.wrapping_sub(1);
                        x.wrapping_mul(mul).wrapping_add(half) >> shift
                    };
                    assert_eq!(
                        approx, exact,
                        "find_ratio_round({num}/{den}, max={max_in}) at x={x}: mul={mul}, shift={shift}"
                    );
                    assert_eq!(
                        scale_ratio_round::<$num, $den, $max_in>(x),
                        exact,
                        "scale_ratio_round<{num}/{den}, max={max_in}>({x})"
                    );
                }
            }};
        }

        check_ratio_round!(1, 3, 1_000);
        check_ratio_round!(2, 3, 1_000);
        check_ratio_round!(1, 5, 1_000);
        check_ratio_round!(3, 7, 1_000);
        check_ratio_round!(1, 9, 1_000);
        check_ratio_round!(7, 11, 1_000);
        check_ratio_round!(180, 10_000, 5_000);
        check_ratio_round!(240, 10_000, 5_000);
        // Non-coprime with odd reduced denominator.
        check_ratio_round!(2, 6, 1_000);
        check_ratio_round!(6, 14, 1_000);
        // Even reduced denominator, unit denominator, zero numerator.
        check_ratio_round!(3, 4, 1_000);
        check_ratio_round!(5, 1, 1_000);
        check_ratio_round!(0, 7, 1_000);
    }

    #[test]
    fn planners_never_select_shift_32() {
        for &(num, den, max_in) in &[
            (1_000_000_000_u32, 3_000_000_001_u32, 1_u32),
            (2_000_000_000, 3_000_000_001, 1),
            (1, 0x8000_0001, 1),
            (1, u32::MAX, 1),
        ] {
            if let Some((_, shift)) = find_ratio_floor(num, den, max_in) {
                assert!(
                    shift < 32,
                    "find_ratio_floor({num}/{den}, {max_in}) shift={shift}"
                );
            }
            if let Some((_, shift)) = find_ratio_round(num, den, max_in) {
                assert!(
                    shift < 32,
                    "find_ratio_round({num}/{den}, {max_in}) shift={shift}"
                );
            }
            if let Some((_, shift, _)) = find_mul_for_rem(den, max_in) {
                assert!(
                    shift < 32,
                    "find_mul_for_rem({den}, {max_in}) shift={shift}"
                );
            }
        }

        // Exact regression for the odd-denominator shift-32 edge case (now handled via fallback).
        assert_eq!(find_ratio_round(1_000_000_000, 3_000_000_001, 1), None);
        assert_eq!(scale_ratio_round::<1_000_000_000, 3_000_000_001, 1>(0), 0);
        assert_eq!(scale_ratio_round::<1_000_000_000, 3_000_000_001, 1>(1), 0);
        assert_eq!(scale_ratio_floor::<1_000_000_000, 3_000_000_001, 1>(1), 0);
        assert_eq!(scale_ratio_round::<2_000_000_000, 3_000_000_001, 1>(1), 1);
    }

    #[test]
    fn scale_ratio_fallback_handles_wide_ratios() {
        assert_eq!(find_ratio_floor(1_000_000, 3, 10_000), None);
        assert_eq!(find_ratio_round(1_000_000, 3, 10_000), None);
        // Reducible ratio whose unreduced product exceeds u32::MAX (`3_000_000 * 2_000`),
        // but reduced `(1, 5)` fits cleanly in pure 32-bit math on both M0 and M4F.
        for x in [0_u32, 1, 2, 3, 4, 5, 6, 2_999_999, 3_000_000, 5_000_000] {
            let clamped = x.min(3_000_000);
            assert_eq!(
                scale_ratio_floor::<2_000, 10_000, 3_000_000>(x),
                clamped / 5
            );
            assert_eq!(
                scale_ratio_round::<2_000, 10_000, 3_000_000>(x),
                (clamped + 2) / 5
            );
        }
        for x in [0_u32, 1, 2, 3, 7, 999, 10_000, 20_000] {
            let bounded = x.min(10_000);
            let floor_exact =
                u32::try_from((u64::from(bounded) * 1_000_000) / 3).expect("fits in u32");
            let round_exact =
                u32::try_from((u64::from(bounded) * 1_000_000 + 1) / 3).expect("fits in u32");
            assert_eq!(
                scale_ratio_floor::<1_000_000, 3, 10_000>(x),
                floor_exact,
                "floor fallback at x={x}"
            );
            assert_eq!(
                scale_ratio_round::<1_000_000, 3, 10_000>(x),
                round_exact,
                "round fallback at x={x}"
            );
        }
    }

    #[test]
    fn m0_handles_small_odd_u32_divisors() {
        macro_rules! check_m0 {
            ($($d:literal),+ $(,)?) => {
                $(
                    for x in (0_u32..=2_000).chain([
                        $d - 1,
                        $d,
                        $d + 1,
                        65_535,
                        65_536,
                        131_071,
                        131_072,
                        0x7fff_ffff,
                        u32::MAX - $d,
                        u32::MAX - 1,
                        u32::MAX,
                    ]) {
                        let d: u32 = $d;
                        assert_eq!(
                            exec_div_u32_m0_for_test::<$d, { u32::MAX }>(x),
                            x / d,
                            "m0 u32 {x} / {d}"
                        );
                    }
                )+
            };
        }

        check_m0!(
            3, 5, 6, 7, 9, 10, 11, 13, 18, 43, 60, 100, 1_000, 3_600, 10_000
        );
    }

    #[test]
    fn m0_mulhi_handles_large_and_arbitrary_divisors() {
        let mut saw_add_false = false;
        let mut saw_add_true = false;

        // Exercise `find_mulhi_u32` directly for every bit-length `l` in `2..=32` plus notable odds.
        let mut test_odds = [
            3_u32,
            5,
            7,
            9,
            11,
            13,
            19,
            65_537,
            100_003,
            1_000_003,
            0x7fff_ffff,
            0x8000_0001,
            u32::MAX,
        ]
        .to_vec();
        for l in 2_u32..=32 {
            let low = (1_u32 << (l - 1)) | 1;
            let high = if l == 32 { u32::MAX } else { (1_u32 << l) - 1 };
            test_odds.push(low);
            test_odds.push(high);
        }

        for d_odd in test_odds {
            let (mul, shift, add) = find_mulhi_u32(d_odd, u32::MAX);
            if add {
                saw_add_true = true;
            } else {
                saw_add_false = true;
            }
            for x in [
                0_u32,
                1,
                d_odd.saturating_sub(1),
                d_odd,
                d_odd.saturating_add(1),
                d_odd.saturating_mul(2).saturating_sub(1),
                d_odd.saturating_mul(2),
                65_535,
                65_536,
                0x7fff_ffff,
                0x8000_0000,
                u32::MAX.saturating_sub(d_odd),
                u32::MAX - 1,
                u32::MAX,
            ] {
                let t = mulhi_u32(x, mul);
                let q = if add {
                    t.wrapping_add(x.wrapping_sub(t) >> 1) >> shift
                } else {
                    t >> shift
                };
                assert_eq!(
                    q,
                    x / d_odd,
                    "mulhi {x} / {d_odd} (mul={mul:#x}, shift={shift}, add={add})"
                );
            }
        }
        assert!(saw_add_false, "expected at least one add == false case");
        assert!(saw_add_true, "expected at least one add == true case");
    }

    #[test]
    fn m0_large_divisors_match_reference_via_mulhi() {
        macro_rules! check_m0_large {
            ($($d:expr),+ $(,)?) => {
                $(
                    {
                        let d: u32 = $d;
                        for x in (0_u32..=256).chain([
                            d - 1,
                            d,
                            d.saturating_add(1),
                            d.saturating_mul(2).saturating_sub(1),
                            d.saturating_mul(2),
                            65_535,
                            65_536,
                            0x7fff_ffff,
                            0x8000_0000,
                            u32::MAX - d,
                            u32::MAX - 1,
                            u32::MAX,
                        ]) {
                            assert_eq!(
                                exec_div_u32_m0_for_test::<{ $d }, { u32::MAX }>(x),
                                x / d,
                                "m0 large u32 {x} / {d}"
                            );
                        }
                    }
                )+
            };
        }

        check_m0_large!(
            65_537,
            100_003,
            1_000_000,
            1_000_003,
            0x7fff_ffff,
            0x8000_0001,
            u32::MAX - 1,
            u32::MAX
        );
    }

    #[test]
    fn m0_plan_div_exact_for_all_u16_divisors() {
        for d in 1_u32..=65_535 {
            let plan = plan_div(d, 65_535);
            for x in [
                0_u32,
                1,
                d - 1,
                d,
                (d + 1).min(65_535),
                d.saturating_mul(2).saturating_sub(1).min(65_535),
                d.saturating_mul(2).min(65_535),
                65_535 - (65_535 % d),
                65_535,
            ] {
                assert_eq!(
                    eval_plan(plan, x),
                    x / d,
                    "plan_div({d}, 65_535) = {plan:?} failed at x={x}"
                );
            }
        }
    }

    #[test]
    fn div_rem_and_ceil_const_symmetric_and_oversized_divisors() {
        const Q8: u8 = div_const_u8::<10>(255);
        const R8: u8 = rem_const_u8::<10>(255);
        const QR8: (u8, u8) = div_rem_const_u8::<10>(255);
        const C8: u8 = div_ceil_const_u8::<10>(255);
        const Q16: u16 = div_const_u16::<100>(65_535);
        const R16: u16 = rem_const_u16::<100>(65_535);
        const QR16: (u16, u16) = div_rem_const_u16::<100>(65_535);
        const C16: u16 = div_ceil_const_u16::<100>(65_535);
        const Q32: u32 = div_const_u32::<10_000>(u32::MAX);
        const R32: u32 = rem_const_u32::<10_000>(u32::MAX);
        const QR32: (u32, u32) = div_rem_const_u32::<10_000>(u32::MAX);
        const C32: u32 = div_ceil_const_u32::<10_000>(u32::MAX);
        assert_eq!((Q8, R8, QR8, C8), (25, 5, (25, 5), 26));
        assert_eq!((Q16, R16, QR16, C16), (655, 35, (655, 35), 656));
        assert_eq!(
            (Q32, R32, QR32, C32),
            (429_496, 7_295, (429_496, 7_295), 429_497)
        );

        // Oversized divisors on `u8` and `u16` must return `(0, value)` and ceil `0`/`1`.
        for x in 0_u8..=u8::MAX {
            assert_eq!(div_rem_const_u8::<256>(x), (0, x));
            assert_eq!(div_rem_const_u8::<1_000>(x), (0, x));
            assert_eq!(div_ceil_const_u8::<256>(x), u8::from(x > 0));
            assert_eq!(x.div_rem_const::<256>(), (0, x));
            assert_eq!(x / By::<256>, 0);
            assert_eq!(x % By::<256>, x);
        }
        for x in [0_u16, 1, 255, 256, 32_767, 32_768, 65_534, 65_535] {
            assert_eq!(div_rem_const_u16::<65_536>(x), (0, x));
            assert_eq!(div_rem_const_u16::<100_000>(x), (0, x));
            assert_eq!(div_ceil_const_u16::<65_536>(x), u16::from(x > 0));
            assert_eq!(x.div_rem_const::<65_536>(), (0, x));
            assert_eq!(x / By::<65_536>, 0);
            assert_eq!(x % By::<65_536>, x);
        }

        // Ceiling at type maximums with D = 1, D = MAX - 1, D = MAX.
        assert_eq!(div_ceil_const_u8::<1>(u8::MAX), u8::MAX);
        assert_eq!(div_ceil_const_u8::<254>(u8::MAX), 2);
        assert_eq!(div_ceil_const_u8::<255>(u8::MAX), 1);
        assert_eq!(div_ceil_const_u16::<1>(u16::MAX), u16::MAX);
        assert_eq!(div_ceil_const_u16::<65_534>(u16::MAX), 2);
        assert_eq!(div_ceil_const_u16::<65_535>(u16::MAX), 1);
        assert_eq!(div_ceil_const_u32::<1>(u32::MAX), u32::MAX);
        assert_eq!(div_ceil_const_u32::<{ u32::MAX - 1 }>(u32::MAX), 2);
        assert_eq!(div_ceil_const_u32::<{ u32::MAX }>(u32::MAX), 1);
        assert_eq!(u32::MAX.div_ceil_const::<1>(), u32::MAX);
        assert_eq!(u32::MAX.rem_const::<10_000>(), 7_295);
        assert_eq!(u32::MAX / By::<10_000>, 429_496);
        assert_eq!(u32::MAX % By::<10_000>, 7_295);
    }
}
