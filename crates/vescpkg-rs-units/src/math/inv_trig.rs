//! Single-precision inverse trigonometric functions without `libm`.

use super::sqrt;

#[inline]
fn asin_poly(z: f32) -> f32 {
    ((((4.216_32e-2 * z + 2.418_131e-2) * z + 4.547_002_6e-2) * z + 7.495_300_3e-2) * z)
        + 1.666_675_2e-1
}

/// Computes arcsine for a single-precision input using a caller-supplied square root.
///
/// Allows Cortex-M4F callers (such as `vescpkg-rs`) to inject hardware `vsqrt.f32`
/// without pulling `unsafe` into `vescpkg-rs-units`.
#[inline]
#[must_use]
pub fn asin_with(x: f32, sqrt_fn: impl FnOnce(f32) -> f32) -> f32 {
    let ax = x.abs();
    if x.is_nan() || ax > 1.0 {
        return f32::NAN;
    }
    let z = if ax <= 0.5 { ax * ax } else { 0.5 * (1.0 - ax) };
    let p = asin_poly(z);
    let y = if ax <= 0.5 {
        ax + ax * z * p
    } else {
        let s = sqrt_fn(z);
        core::f32::consts::FRAC_PI_2 - 2.0 * (s + s * z * p)
    };
    y.copysign(x)
}

/// Computes arcsine for a single-precision input.
#[must_use]
pub fn asin(x: f32) -> f32 {
    asin_with(x, sqrt)
}

/// Computes arccosine for a single-precision input in radians using a caller-supplied square root.
#[inline]
#[must_use]
pub fn acos_with(x: f32, sqrt_fn: impl FnOnce(f32) -> f32) -> f32 {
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
        let s = sqrt_fn(z);
        let half = s + s * z * asin_poly(z);
        if x.is_sign_negative() {
            core::f32::consts::PI - 2.0 * half
        } else {
            2.0 * half
        }
    }
}

/// Computes arccosine for a single-precision input in radians.
#[must_use]
pub fn acos(x: f32) -> f32 {
    acos_with(x, sqrt)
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
/// polynomial (maximum error ~6.09e-4 rad / 0.035 deg). Intended for FOC/encoder
/// hot paths that tolerate ~0.035 deg error; use [`atan2`] for AHRS and Euler angles.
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
