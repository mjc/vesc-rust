//! Float math entrypoints for native package code.
//!
//! Rust `libm` keeps package math position-independent on both firmware and host.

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
const TRIG_FAST_LIMIT: f32 = 6_433.0; // |q| <= 4095 so qf * PI_2_{1,2} are exact in f32

fn reduce_pi_2(x: f32) -> (u32, f32) {
    let x = if x.abs() > TRIG_FAST_LIMIT {
        fmod(x, core::f32::consts::TAU)
    } else {
        x
    };
    let shifted = x * INV_PI_2 + TRIG_MAGIC_ROUND;
    let qf = shifted - TRIG_MAGIC_ROUND;
    let r = (((x - qf * PI_2_1) - qf * PI_2_2) - qf * PI_2_3) - qf * PI_2_4;
    (shifted.to_bits() & 3, r)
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

/// Rounds a single-precision input down toward negative infinity.
#[must_use]
pub fn floor(x: f32) -> f32 {
    libm::floorf(x)
}

/// Raises one single-precision value to a single-precision power.
#[must_use]
pub fn pow(base: f32, exponent: f32) -> f32 {
    libm::powf(base, exponent)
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

/// Rounds a single-precision input halfway away from zero.
#[must_use]
pub fn round(x: f32) -> f32 {
    libm::roundf(x)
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

/// Computes base-e exponential for a single-precision input.
#[must_use]
pub fn exp(x: f32) -> f32 {
    libm::expf(x)
}

/// Computes hyperbolic tangent for a single-precision input.
#[must_use]
pub fn tanh(x: f32) -> f32 {
    libm::tanhf(x)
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
    libm::sqrtf(x)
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
        for huge in [10_000.0_f32, -10_000.0] {
            assert!((sin(huge) - libm::sinf(huge)).abs() <= 1.0e-3);
            assert!((cos(huge) - libm::cosf(huge)).abs() <= 1.0e-3);
        }
        eprintln!("trig max_sin={max_sin:?} max_cos={max_cos:?} max_tan_rel={max_tan_rel:?}");
    }

    #[test]
    fn expf_and_tanhf_match_host_libm() {
        for value in [-3.0, -0.5, 0.0, 0.5, 2.0] {
            approx_eq(exp(value), libm::expf(value));
            approx_eq(tanh(value), libm::tanhf(value));
        }
    }
}
