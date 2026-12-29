//! Verification for `pow2_neg_quarter` against `f32::powf` across clamping,
//! normal, and underflow boundaries.

use vescpkg_rs_units::fixed_point::pow2_neg_quarter;

#[test]
fn clamps_non_positive_and_extreme_inputs_to_one() {
    for n in (-10..=0).chain([i32::MIN]) {
        assert_eq!(
            pow2_neg_quarter(n).to_bits(),
            1.0_f32.to_bits(),
            "n={n} should clamp to +1.0",
        );
    }
}

#[test]
fn clamps_504_and_above_to_positive_zero() {
    for n in (504..=512).chain([i32::MAX]) {
        assert_eq!(
            pow2_neg_quarter(n).to_bits(),
            0.0_f32.to_bits(),
            "n={n} should clamp to +0.0",
        );
    }

    // Document the PR #79 boundary: n=504 is still normal (f32::MIN_POSITIVE),
    // and subnormals start at n=505.
    assert_eq!(
        2.0_f32.powf(-504.0 * 0.25).to_bits(),
        f32::MIN_POSITIVE.to_bits(),
    );
    assert!(2.0_f32.powf(-505.0 * 0.25).is_subnormal());
}

#[test]
fn matches_powf_across_0_to_503_and_stays_normal() {
    let mut max_ulp: u32 = 0;

    for n in 0_i32..=503 {
        let actual = pow2_neg_quarter(n);
        let nf = f32::from(i16::try_from(n).expect("range fits in i16"));
        let expected = 2.0_f32.powf(-nf * 0.25);
        let ulp = actual.to_bits().abs_diff(expected.to_bits());
        if ulp > max_ulp {
            max_ulp = ulp;
        }

        assert!(
            actual.is_normal(),
            "n={n} produced non-normal value {actual:e} ({:#010x})",
            actual.to_bits(),
        );
        assert_eq!(
            ulp,
            0,
            "n={n}: got {actual:e} ({:#010x}), expected {expected:e} ({:#010x}), ulp={ulp}",
            actual.to_bits(),
            expected.to_bits(),
        );
    }

    assert_eq!(max_ulp, 0);

    // Explicitly verify the tail of the PR #79 range (n = 496..=503) has
    // biased exponent >= 1 (normal IEEE-754 f32, not subnormal).
    for n in 496_i32..=503 {
        let bits = pow2_neg_quarter(n).to_bits();
        let biased_exp = (bits >> 23) & 0xff;
        assert!(
            biased_exp >= 1,
            "n={n} has biased_exp={biased_exp} (bits={bits:#010x})",
        );
    }
}

#[test]
fn evaluates_in_const_context() {
    const NEG: f32 = pow2_neg_quarter(-4);
    const ZERO: f32 = pow2_neg_quarter(0);
    const ONE_STEP: f32 = pow2_neg_quarter(1);
    const HALF: f32 = pow2_neg_quarter(4);
    const LAST_NORMAL: f32 = pow2_neg_quarter(503);
    const CLAMPED_ZERO: f32 = pow2_neg_quarter(504);

    assert_eq!(NEG.to_bits(), 1.0_f32.to_bits());
    assert_eq!(ZERO.to_bits(), 1.0_f32.to_bits());
    assert_eq!(ONE_STEP.to_bits(), 0x3f57_44fd);
    assert_eq!(HALF.to_bits(), 0.5_f32.to_bits());
    assert_eq!(LAST_NORMAL.to_bits(), 0x0098_37f0);
    assert_eq!(CLAMPED_ZERO.to_bits(), 0.0_f32.to_bits());
}
