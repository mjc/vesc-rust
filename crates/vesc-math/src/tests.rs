use super::{
    acos, asin, atan, atan2, cos, cos_bounded, exp, fast_atan2, floor, fmod, pow, round, sin,
    sin_cos, sin_cos_bounded, sqrt, tan, tan_bounded, tanh,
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
fn bounded_trig_matches_full_trig_bit_for_bit_and_rejects_out_of_range() {
    let limit = 16.0_f32 * core::f32::consts::PI;
    for index in -16_000_i16..=16_000_i16 {
        let x = (f32::from(index) / 16_000.0) * limit;
        assert_eq!(cos_bounded(x).to_bits(), cos(x).to_bits(), "cos({x:?})");
        let (sb, cb) = sin_cos_bounded(x);
        let (s, c) = sin_cos(x);
        assert_eq!(sb.to_bits(), s.to_bits(), "sin_cos.0({x:?})");
        assert_eq!(cb.to_bits(), c.to_bits(), "sin_cos.1({x:?})");
        assert_eq!(tan_bounded(x).to_bits(), tan(x).to_bits(), "tan({x:?})");
    }
    for boundary in [
        -6_433.0_f32,
        6_433.0,
        -core::f32::consts::TAU,
        -core::f32::consts::PI,
        -core::f32::consts::FRAC_PI_2,
        core::f32::consts::FRAC_PI_2,
        core::f32::consts::PI,
        core::f32::consts::TAU,
    ] {
        assert_eq!(
            cos_bounded(boundary).to_bits(),
            cos(boundary).to_bits(),
            "cos({boundary:?})"
        );
        let (sb, cb) = sin_cos_bounded(boundary);
        let (s, c) = sin_cos(boundary);
        assert_eq!(sb.to_bits(), s.to_bits(), "sin_cos.0({boundary:?})");
        assert_eq!(cb.to_bits(), c.to_bits(), "sin_cos.1({boundary:?})");
        assert_eq!(
            tan_bounded(boundary).to_bits(),
            tan(boundary).to_bits(),
            "tan({boundary:?})"
        );
    }
    assert_eq!(cos_bounded(0.0).to_bits(), 1.0_f32.to_bits());
    assert_eq!(cos_bounded(-0.0).to_bits(), 1.0_f32.to_bits());
    assert_eq!(sin_cos_bounded(0.0).0.to_bits(), 0.0_f32.to_bits());
    assert_eq!(sin_cos_bounded(0.0).1.to_bits(), 1.0_f32.to_bits());
    assert_eq!(sin_cos_bounded(-0.0).0.to_bits(), (-0.0_f32).to_bits());
    assert_eq!(sin_cos_bounded(-0.0).1.to_bits(), 1.0_f32.to_bits());
    assert_eq!(tan_bounded(0.0).to_bits(), 0.0_f32.to_bits());
    assert_eq!(tan_bounded(-0.0).to_bits(), (-0.0_f32).to_bits());
    for invalid in [
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::NAN,
        6_433.5,
        -6_433.5,
        10_000.0,
        -10_000.0,
        f32::MAX,
        -f32::MAX,
    ] {
        assert!(cos_bounded(invalid).is_nan(), "cos_bounded({invalid:?})");
        let (s, c) = sin_cos_bounded(invalid);
        assert!(s.is_nan() && c.is_nan(), "sin_cos_bounded({invalid:?})");
        assert!(tan_bounded(invalid).is_nan(), "tan_bounded({invalid:?})");
    }
}

#[test]
fn sin_cos_matches_individual_trig_and_handles_boundaries() {
    for value in [
        -1.0e9_f32,
        -10_000.0,
        -core::f32::consts::TAU,
        -core::f32::consts::PI,
        -core::f32::consts::FRAC_PI_2,
        -core::f32::consts::FRAC_PI_3,
        -core::f32::consts::FRAC_PI_4,
        -0.5,
        0.0,
        0.5,
        core::f32::consts::FRAC_PI_6,
        core::f32::consts::FRAC_PI_4,
        core::f32::consts::FRAC_PI_2,
        core::f32::consts::PI,
        core::f32::consts::TAU,
        10_000.0,
        1.0e9,
        f32::MAX,
        -f32::MAX,
    ] {
        let (s, c) = sin_cos(value);
        assert_eq!(s.to_bits(), sin(value).to_bits(), "sin({value:?})");
        assert_eq!(c.to_bits(), cos(value).to_bits(), "cos({value:?})");
        approx_eq(s, libm::sinf(value));
        approx_eq(c, libm::cosf(value));
    }
    let (neg_zero_sin, neg_zero_cos) = sin_cos(-0.0);
    assert_eq!(neg_zero_sin.to_bits(), (-0.0_f32).to_bits());
    assert_eq!(neg_zero_cos.to_bits(), 1.0_f32.to_bits());
    for non_finite in [f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
        let (s, c) = sin_cos(non_finite);
        assert!(s.is_nan() && c.is_nan());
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
        let value = -1.0 + 2.0 * (f32::from(u16::try_from(index).unwrap_or_default()) / 20_000.0);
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
        if value.to_bits() == 1.0_f32.to_bits() {
            assert_eq!(actual.to_bits(), expected.to_bits(), "value={value:?}");
        } else if value == 0.0 {
            // `core::f32::consts::FRAC_PI_2` is the nearest f32 to pi/2; `libm::acosf(±0.0)` is 1 ULP below.
            assert_eq!(actual.to_bits(), core::f32::consts::FRAC_PI_2.to_bits());
            assert!((actual - expected).abs() <= f32::EPSILON * core::f32::consts::FRAC_PI_2);
        } else if value.to_bits() == (-1.0_f32).to_bits() {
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
                || expected.abs().to_bits() == core::f32::consts::PI.to_bits()
                || expected.abs().to_bits() == core::f32::consts::FRAC_PI_2.to_bits()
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
    const CONST_FMOD_BITS: u32 = fmod(7.5, 2.0).to_bits();
    assert_eq!(CONST_FMOD_BITS, 1.5_f32.to_bits());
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
        f32::from_bits(3),
        -f32::from_bits(3),
        f32::from_bits(7),
        f32::from_bits(0x0012_3456),
        f32::from_bits(0x007f_ffff),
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
