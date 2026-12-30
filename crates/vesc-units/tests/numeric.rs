//! Boundary and wrapping checks for portable numeric helpers.

use vesc_units::numeric::{
    WrappedAngleMotion, angle_step, ema_alpha, ema_alpha_elapsed, slew_toward,
};
use vesc_units::{Angle, AngularVelocity, Frequency, Ratio, SampleRate, VescSeconds};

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
    assert_eq!(core::mem::size_of::<WrappedAngleMotion>(), 12);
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
