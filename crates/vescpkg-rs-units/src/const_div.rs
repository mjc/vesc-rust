//! Compile-time constant division and bounded rational scaling for `no_std` targets.
//!
//! Selects the smallest provably exact pure-32-bit strategy at compile time:
//! - `D == 1` or `D > MAX_SELF`: trivial constant result.
//! - Power of two: single right shift / bitmask.
//! - Single `u32` multiply-shift: exact for every `u8` divisor (`1..=255`) and
//!   many `u16` / bounded rational ratios.
//! - Split pure-32-bit multiply-shift (with optional single comparison-subtract
//!   correction): avoids both `__aeabi_uidiv` and `__aeabi_lmul` on Cortex-M0
//!   for common `u32` divisors such as `6`, `10`, `18`, `43`, `60`, `100`,
//!   `1_000`, `3_600`, and `10_000`.
//! - Explicit fallback to normal Rust division (`self / D`) when no pure-32-bit
//!   proof exists (never silently claimed to be division-free).

use core::ops::{Div, Rem};

/// Zero-sized constant divisor operand enabling `x / By::<D>` and `x % By::<D>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct By<const D: u32>;

/// Compile-time constant division and remainder operations.
///
/// Rejects `D == 0` at compile time. Remainder and ceiling reuse the quotient
/// so callers pay for only one constant division.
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

#[derive(Debug, Clone, Copy)]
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
    Native,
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
const fn u64_to_u32_checked(value: u64) -> Option<u32> {
    if value <= widen_u32(u32::MAX) {
        let [b0, b1, b2, b3, _, _, _, _] = value.to_le_bytes();
        Some(u32::from_le_bytes([b0, b1, b2, b3]))
    } else {
        None
    }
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
    while shift <= 32 {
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
    while shift <= 32 {
        let two_s = 1_u128 << shift;
        let half = 1_u128 << shift.wrapping_sub(1);
        let scaled = n_wide << shift;
        let m_wide = scaled.div_ceil(d_wide);
        let err = m_wide.wrapping_mul(d_wide).wrapping_sub(scaled);
        if m_wide <= max_u32
            && max_x.saturating_mul(m_wide).saturating_add(half) <= max_u32
            && max_x.saturating_mul(err) < two_s
        {
            let [b0, b1, b2, b3, ..] = m_wide.to_le_bytes();
            return Some((u32::from_le_bytes([b0, b1, b2, b3]), shift));
        }
        shift = shift.wrapping_add(1);
    }
    None
}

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
    // Search split bit widths for an exact pure-32-bit `hi * q_hi + rem / d_odd` plan.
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
        let d_wide = widen_u64(widen_u32(d_odd));
        let rem_wide = widen_u64(widen_u32(rem_max));
        let max_u32 = widen_u64(widen_u32(u32::MAX));
        let mut shift = 1_u32;
        while shift <= 32 {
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
                return DivPlan::Split {
                    tz,
                    d_odd,
                    split_bits: sb,
                    q_hi,
                    rem_hi,
                    mul: u32::from_le_bytes([b0, b1, b2, b3]),
                    shift,
                    needs_correction: exact_err >= two_s,
                };
            }
            shift = shift.wrapping_add(1);
        }
    }
    DivPlan::Native
}

#[inline]
const fn exec_div_u32<const D: u32, const MAX_IN: u32>(value: u32) -> u32 {
    const {
        assert!(D > 0, "divisor must be non-zero");
    }
    match const { plan_div(D, MAX_IN) } {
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
        DivPlan::Native => match value.checked_div(D) {
            Some(q) => q,
            None => 0,
        },
    }
}

impl DivConst for u8 {
    #[inline]
    fn div_const<const D: u32>(self) -> Self {
        let q = exec_div_u32::<D, 255>(u32::from(self));
        q.to_le_bytes()[0]
    }

    #[inline]
    fn rem_const<const D: u32>(self) -> Self {
        self.div_rem_const::<D>().1
    }

    #[inline]
    fn div_rem_const<const D: u32>(self) -> (Self, Self) {
        let q = self.div_const::<D>();
        let d_low = D.to_le_bytes()[0];
        // Since `q == floor(self / D)`, `q * D <= self <= u8::MAX`.
        let r = self.wrapping_sub(q.wrapping_mul(d_low));
        (q, r)
    }

    #[inline]
    fn div_ceil_const<const D: u32>(self) -> Self {
        let (q, r) = self.div_rem_const::<D>();
        if r == 0 { q } else { q.wrapping_add(1) }
    }
}

impl DivConst for u16 {
    #[inline]
    fn div_const<const D: u32>(self) -> Self {
        let q = exec_div_u32::<D, 65_535>(u32::from(self));
        let [lo, hi, _, _] = q.to_le_bytes();
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    fn rem_const<const D: u32>(self) -> Self {
        self.div_rem_const::<D>().1
    }

    #[inline]
    fn div_rem_const<const D: u32>(self) -> (Self, Self) {
        let q = self.div_const::<D>();
        let [d0, d1, _, _] = D.to_le_bytes();
        let d_low = u16::from_le_bytes([d0, d1]);
        // Since `q == floor(self / D)`, `q * D <= self <= u16::MAX`.
        let r = self.wrapping_sub(q.wrapping_mul(d_low));
        (q, r)
    }

    #[inline]
    fn div_ceil_const<const D: u32>(self) -> Self {
        let (q, r) = self.div_rem_const::<D>();
        if r == 0 { q } else { q.wrapping_add(1) }
    }
}

impl DivConst for u32 {
    #[inline]
    fn div_const<const D: u32>(self) -> Self {
        exec_div_u32::<D, { u32::MAX }>(self)
    }

    #[inline]
    fn rem_const<const D: u32>(self) -> Self {
        self.div_rem_const::<D>().1
    }

    #[inline]
    fn div_rem_const<const D: u32>(self) -> (Self, Self) {
        let q = self.div_const::<D>();
        // Since `q == floor(self / D)`, `q * D <= self <= u32::MAX`.
        let r = self.wrapping_sub(q.wrapping_mul(D));
        (q, r)
    }

    #[inline]
    fn div_ceil_const<const D: u32>(self) -> Self {
        let (q, r) = self.div_rem_const::<D>();
        if r == 0 { q } else { q.wrapping_add(1) }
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

/// Compute exact `floor(min(value, MAX_IN) * NUM / DEN)` using a compile-time-proven
/// single `u32` multiply-shift.
///
/// Rejects `DEN == 0` and any `(NUM, DEN, MAX_IN)` triple that requires a wider
/// than 32-bit multiply at compile time.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::scale_ratio_floor;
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
    let (mul, shift) = const {
        assert!(DEN > 0, "denominator must be non-zero");
        match find_ratio_floor(NUM, DEN, MAX_IN) {
            Some(pair) => pair,
            None => panic!("bounded rational floor needs a wider multiply"),
        }
    };
    let bounded = if value > MAX_IN { MAX_IN } else { value };
    bounded.wrapping_mul(mul) >> shift
}

/// Compute exact half-up `floor((min(value, MAX_IN) * NUM + DEN / 2) / DEN)` using a
/// compile-time-proven single `u32` multiply-shift.
///
/// Rejects `DEN == 0` and any `(NUM, DEN, MAX_IN)` triple that requires a wider
/// than 32-bit multiply at compile time.
///
/// # Examples
///
/// ```
/// use vescpkg_rs_units::scale_ratio_round;
///
/// let drop_dv = scale_ratio_round::<180, 10_000, 5_000>(1_000);
/// assert_eq!(drop_dv, 18);
/// ```
#[inline]
#[must_use]
pub const fn scale_ratio_round<const NUM: u32, const DEN: u32, const MAX_IN: u32>(
    value: u32,
) -> u32 {
    let (mul, shift) = const {
        assert!(DEN > 0, "denominator must be non-zero");
        match find_ratio_round(NUM, DEN, MAX_IN) {
            Some(pair) => pair,
            None => panic!("bounded rational round needs a wider multiply"),
        }
    };
    let bounded = if value > MAX_IN { MAX_IN } else { value };
    if shift == 0 {
        bounded.wrapping_mul(mul)
    } else {
        let half = 1_u32 << shift.wrapping_sub(1);
        bounded.wrapping_mul(mul).wrapping_add(half) >> shift
    }
}
