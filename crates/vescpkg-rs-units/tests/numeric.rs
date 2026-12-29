//! Boundary and wrapping checks for portable numeric helpers.

use vescpkg_rs_units::numeric::{
    FixedRingIndex, SmoothedAngleSlew, WrappedAngleMotion, angle_step, ema_alpha,
    ema_alpha_elapsed, ema_alpha_tau, slew_toward,
};
use vescpkg_rs_units::{Angle, AngularVelocity, Frequency, Ratio, SampleRate, VescSeconds};

#[test]
fn fixed_ring_index_replaces_values_and_wraps_at_capacity() {
    let mut slots = [10, 20, 30];
    let mut index = FixedRingIndex::default();
    assert_eq!(index.replace_and_advance(&mut slots, 11), 10);
    assert_eq!(index.replace_and_advance(&mut slots, 21), 20);
    assert_eq!(index.replace_and_advance(&mut slots, 31), 30);
    assert_eq!(index.replace_and_advance(&mut slots, 12), 11);
    assert_eq!(slots, [12, 21, 31]);
}

#[test]
fn fixed_ring_index_supports_maximum_capacity() {
    let mut slots = [0_u8; 256];
    let mut index = FixedRingIndex::default();
    for value in 0..=u8::MAX {
        assert_eq!(index.replace_and_advance(&mut slots, value), 0);
    }
    assert!(slots.iter().copied().eq(0..=u8::MAX));
}

#[test]
fn slew_toward_clamps_overshoot_and_preserves_typed_units() {
    assert_eq!(slew_toward(1.0_f32, 3.0, 0.5), 1.5);
    assert_eq!(slew_toward(3.0_f32, 1.0, 0.5), 2.5);
    assert_eq!(slew_toward(1.0_f32, 1.25, 0.5), 1.25);
    assert_eq!(slew_toward(1.0_f32, 0.75, 0.5), 0.75);
    assert_eq!(slew_toward(1.0_f32, f32::NAN, 0.5), 0.5);
    assert!(slew_toward(f32::NAN, 1.0, 0.5).is_nan());
    assert_eq!(
        slew_toward(
            Angle::from_degrees(1.0),
            Angle::from_degrees(3.0),
            Angle::from_degrees(0.5),
        ),
        Angle::from_degrees(1.5),
    );
    assert_eq!(
        slew_toward(
            Angle::from_degrees(3.0),
            Angle::from_degrees(1.0),
            Angle::from_degrees(0.5),
        ),
        Angle::from_degrees(2.5),
    );
    assert_eq!(
        slew_toward(
            Angle::from_degrees(1.0),
            Angle::from_degrees(1.25),
            Angle::from_degrees(0.5),
        ),
        Angle::from_degrees(1.25),
    );
    assert_eq!(
        slew_toward(
            Angle::from_degrees(1.0),
            Angle::from_degrees(f32::NAN),
            Angle::from_degrees(0.5),
        ),
        Angle::from_degrees(0.5),
    );
    assert!(
        slew_toward(
            Angle::from_degrees(f32::NAN),
            Angle::from_degrees(1.0),
            Angle::from_degrees(0.5),
        )
        .as_degrees()
        .is_nan()
    );
}

#[test]
fn angle_step_rejects_non_positive_or_non_finite_elapsed_time() {
    let speed = AngularVelocity::from_degrees_per_second(30.0);
    assert!(
        (angle_step(speed, VescSeconds::from_seconds(0.01)).as_degrees() - 0.3).abs()
            <= f32::EPSILON
    );
    for elapsed in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(
            angle_step(speed, VescSeconds::from_seconds(elapsed)),
            Angle::ZERO
        );
    }
}

#[test]
fn wrapped_angle_motion_crosses_both_degree_boundaries_and_limits_rate() {
    let mut clockwise = WrappedAngleMotion::default();
    clockwise.observe(
        Angle::from_degrees(179.9),
        VescSeconds::ZERO,
        AngularVelocity::from_degrees_per_second(5.0),
        Ratio::FULL,
        AngularVelocity::ZERO,
    );
    clockwise.observe(
        Angle::from_degrees(-179.9),
        VescSeconds::from_seconds(0.01),
        AngularVelocity::from_degrees_per_second(5.0),
        Ratio::FULL,
        AngularVelocity::ZERO,
    );
    assert_eq!(
        clockwise.rate(),
        AngularVelocity::from_degrees_per_second(5.0)
    );
    assert!((clockwise.aggregate().as_degrees() - 0.2).abs() < 0.001);

    let mut counterclockwise = WrappedAngleMotion::default();
    counterclockwise.observe(
        Angle::from_degrees(-179.9),
        VescSeconds::ZERO,
        AngularVelocity::from_degrees_per_second(5.0),
        Ratio::FULL,
        AngularVelocity::ZERO,
    );
    counterclockwise.observe(
        Angle::from_degrees(179.9),
        VescSeconds::from_seconds(0.01),
        AngularVelocity::from_degrees_per_second(5.0),
        Ratio::FULL,
        AngularVelocity::ZERO,
    );
    assert_eq!(
        counterclockwise.rate(),
        AngularVelocity::from_degrees_per_second(-5.0)
    );
    assert!((counterclockwise.aggregate().as_degrees() + 0.2).abs() < 0.001);
}

#[test]
fn wrapped_angle_motion_ignores_invalid_elapsed_and_resets_on_reversal() {
    let mut motion = WrappedAngleMotion::default();
    let speed_limit = AngularVelocity::from_degrees_per_second(10.0);
    let threshold = AngularVelocity::from_degrees_per_second(0.1);
    motion.observe(
        Angle::from_degrees(1.0),
        VescSeconds::from_seconds(1.0),
        speed_limit,
        Ratio::FULL,
        threshold,
    );
    let rate = motion.rate();
    let aggregate = motion.aggregate();
    motion.observe(
        Angle::from_degrees(2.0),
        VescSeconds::from_seconds(0.0),
        speed_limit,
        Ratio::FULL,
        threshold,
    );
    assert_eq!(motion.rate(), rate);
    assert_eq!(motion.aggregate(), aggregate);
    motion.observe(
        Angle::ZERO,
        VescSeconds::from_seconds(1.0),
        speed_limit,
        Ratio::FULL,
        threshold,
    );
    assert_eq!(
        motion.rate(),
        AngularVelocity::from_degrees_per_second(-2.0)
    );
    assert_eq!(motion.aggregate(), Angle::from_degrees(-2.0));
}

#[test]
fn ema_helpers_clamp_and_reject_invalid_inputs() {
    assert!(ema_alpha(Frequency::from_hertz(10.0), SampleRate::from_hertz(500.0)) > 0.0);
    assert_eq!(
        ema_alpha(Frequency::from_hertz(100.0), SampleRate::from_hertz(500.0)),
        0.375
    );
    for invalid in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(
            ema_alpha(
                Frequency::from_hertz(invalid),
                SampleRate::from_hertz(500.0)
            ),
            0.0
        );
        assert_eq!(
            ema_alpha(Frequency::from_hertz(10.0), SampleRate::from_hertz(invalid)),
            0.0
        );
    }
    assert_eq!(
        ema_alpha_elapsed(
            Frequency::from_hertz(2.0),
            VescSeconds::from_seconds(0.03125)
        ),
        ema_alpha(Frequency::from_hertz(2.0), SampleRate::from_hertz(32.0))
    );
    assert_eq!(
        ema_alpha_elapsed(Frequency::from_hertz(2.0), VescSeconds::from_seconds(0.0)),
        0.0
    );
}

#[test]
fn ema_alpha_tau_rejects_invalid_inputs_and_clamps_large_ratios() {
    let valid = VescSeconds::from_seconds(1.0);
    for invalid in [0.0, -0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(
            ema_alpha_tau(VescSeconds::from_seconds(invalid), valid),
            0.0
        );
        assert_eq!(
            ema_alpha_tau(valid, VescSeconds::from_seconds(invalid)),
            0.0
        );
    }
    // Overflowing elapsed / tau ratio returns 0.0.
    assert_eq!(
        ema_alpha_tau(
            VescSeconds::from_seconds(f32::MAX),
            VescSeconds::from_seconds(f32::MIN_POSITIVE)
        ),
        0.0
    );
    // Clamp matches mjc/bldc PR #33 for x >= 10.0.
    for x in [10.0, 10.001, 100.0, 1.0e6] {
        assert_eq!(ema_alpha_tau(VescSeconds::from_seconds(x), valid), 1.0);
    }
}

#[test]
fn ema_alpha_tau_matches_exact_exponential_and_is_continuous() {
    let tau = VescSeconds::from_seconds(1.0);
    let mut max_err_taylor = 0.0_f64;
    let mut max_err_exp = 0.0_f64;

    // Sweep [0.0002, 10.0) covering both Taylor and range-reduced exp paths.
    for i in 1_u16..50_000 {
        let x = f32::from(i) * 0.0002;
        if x >= 10.0 {
            continue;
        }
        let got = f64::from(ema_alpha_tau(VescSeconds::from_seconds(x), tau));
        let want = 1.0 - (-f64::from(x)).exp();
        let err = (got - want).abs();
        if x < 0.1 {
            max_err_taylor = max_err_taylor.max(err);
        } else {
            max_err_exp = max_err_exp.max(err);
        }
    }

    // Tiny positive values where naive 1 - exp(-x) loses precision.
    for x in [1.0e-7_f32, 1.0e-6, 1.0e-5, 1.0e-4, 1.0e-3] {
        let got = f64::from(ema_alpha_tau(VescSeconds::from_seconds(x), tau));
        let want = 1.0 - (-f64::from(x)).exp();
        assert!(
            (got - want).abs() <= want * 1.0e-6,
            "tiny x={x}: got={got}, want={want}"
        );
    }

    assert!(
        max_err_taylor < 1.0e-6,
        "Taylor branch max error {max_err_taylor:e} exceeded 1e-6"
    );
    assert!(
        max_err_exp < 1.0e-6,
        "exp_neg branch max error {max_err_exp:e} exceeded 1e-6"
    );

    // Continuity across the x = 0.1 switch.
    let below = ema_alpha_tau(VescSeconds::from_seconds(0.1_f32.next_down()), tau);
    let at = ema_alpha_tau(VescSeconds::from_seconds(0.1), tau);
    assert!(
        (at - below).abs() < 1.0e-6,
        "discontinuity at x=0.1: below={below}, at={at}"
    );

    // Non-unit tau uses elapsed / tau ratio.
    let ratio_match = ema_alpha_tau(
        VescSeconds::from_seconds(0.02),
        VescSeconds::from_seconds(0.08),
    );
    let unit_match = ema_alpha_tau(VescSeconds::from_seconds(0.25), tau);
    assert_eq!(ratio_match, unit_match);
}

#[test]
fn smoothed_angle_slew_advances_and_exposes_its_setpoint() {
    let mut slew = SmoothedAngleSlew::default();
    let output = slew.advance(
        Angle::from_degrees(3.0),
        Angle::from_degrees(0.3),
        Ratio::from_ratio_const(0.04),
        Angle::from_degrees(1.5),
    );
    assert_eq!(slew.setpoint(), output);
    assert!((output.as_degrees() - 0.012).abs() <= f32::EPSILON);
}
