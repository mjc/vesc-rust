use super::*;
use vescpkg_rs::{Frequency, Rpm, SampleRate, VescSeconds};

fn tracker(sample_rate: SampleRate) -> MotorKinematicsTracker {
    let mut tracker = MotorKinematicsTracker::default();
    tracker.configure(sample_rate);
    tracker
}

#[test]
fn motor_data_smoothing_matches_ema_alpha_at_initial_and_reconfigured_rates() {
    let mut tracker = tracker(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE);
    let cutoff = Frequency::from_hertz(1.0);

    assert_f32_eq!(
        tracker.smoothing,
        vesc_units::numeric::ema_alpha(
            cutoff,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE
        ),
    );

    for frequency in [SampleRate::from_hertz(250.0), SampleRate::from_hertz(832.0)] {
        tracker.configure(frequency);
        assert_f32_eq!(
            tracker.smoothing,
            vesc_units::numeric::ema_alpha(cutoff, frequency),
        );
    }
}

#[test]
fn tracker_layout_covers_the_valid_config_range_without_unbounded_storage() {
    assert!(core::mem::size_of::<MotorKinematicsTracker>() <= 920);
}

#[test]
fn acceleration_is_normalized_to_elapsed_seconds() {
    let mut tracker = tracker(SampleRate::from_hertz(500.0));

    for step in 1_u8..=27 {
        tracker.motion.record(
            Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
            VescSeconds::from_seconds(0.002),
        );
    }

    assert_f32_eq!(tracker.motion.average().as_rpm_per_second(), 5_000.0);
}

#[test]
fn acceleration_window_tracks_refloat_eight_hertz_cutoff() {
    let mut at_500_hz = tracker(SampleRate::from_hertz(500.0));
    let mut at_832_hz = tracker(SampleRate::from_hertz(832.0));

    for step in 1_u8..=27 {
        at_500_hz.motion.record(
            Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
            VescSeconds::from_seconds(0.002),
        );
    }
    for step in 1_u8..=46 {
        at_832_hz.motion.record(
            Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
            VescSeconds::from_seconds(1.0 / 832.0),
        );
    }

    assert_f32_eq!(at_500_hz.motion.average().as_rpm_per_second(), 5_000.0);
    assert_f32_eq!(at_832_hz.motion.average().as_rpm_per_second(), 8_320.0);
}

#[test]
fn acceleration_window_averages_varying_samples_across_wraps() {
    for (rate, window) in [(500.0, 27_u16), (832.0, 46)] {
        let mut tracker = tracker(SampleRate::from_hertz(rate));
        let mut samples = vec![0.0_f32; usize::from(window)];
        let mut speed = 0.0;
        for step in 0..(window * 4 + 7) {
            let acceleration = f32::from(step % 13) - 6.0;
            speed += acceleration;
            samples[usize::from(step % window)] = acceleration;
            tracker.motion.record(
                Rpm::from_revolutions_per_minute(speed),
                VescSeconds::from_seconds(1.0),
            );
            let expected = samples.iter().sum::<f32>() / f32::from(window);
            let actual = tracker.motion.average().as_rpm_per_second();
            assert!(
                (actual - expected).abs() < 0.0001,
                "rate {rate}, step {step}: {actual} != {expected}"
            );
        }
    }
}

#[test]
fn varying_acceleration_survives_rate_reconfiguration_and_wraps() {
    // The established capacity provides a reference for a future, smaller
    // tracker, including the SDK's deferred window transition semantics.
    let mut tracker = tracker(SampleRate::from_hertz(500.0));
    let mut reference = vescpkg_rs::MotorKinematics::<222>::default();
    MOTOR_KINEMATICS_CONFIG.configure(&mut reference, SampleRate::from_hertz(500.0));
    let mut speed = 0.0;
    for step in 0_u16..400 {
        if step == 35 || step == 190 {
            let rate = SampleRate::from_hertz(if step == 35 { 832.0 } else { 500.0 });
            tracker.configure(rate);
            MOTOR_KINEMATICS_CONFIG.configure(&mut reference, rate);
        }
        speed += f32::from(step % 17) - 8.0;
        let rpm = Rpm::from_revolutions_per_minute(speed);
        let elapsed = VescSeconds::from_seconds(1.0);
        tracker.motion.record(rpm, elapsed);
        reference.record(rpm, elapsed);
        assert_f32_eq!(
            tracker.motion.average().as_rpm_per_second(),
            reference.average().as_rpm_per_second()
        );
    }
}

#[test]
fn absolute_erpm_uses_refloat_ten_hertz_ema() {
    let mut tracker = tracker(SampleRate::from_hertz(500.0));

    tracker.motion.record(
        Rpm::from_revolutions_per_minute(-1_000.0),
        VescSeconds::from_seconds(0.002),
    );

    assert_f32_eq!(
        tracker
            .motion
            .smoothed_abs_erpm()
            .as_revolutions_per_minute(),
        117.768_03,
    );
}
