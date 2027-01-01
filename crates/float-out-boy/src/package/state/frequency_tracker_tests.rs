use super::FloatOutBoyPackageState;
use super::frequency_tracker::*;
use crate::package::test_support::{run_stationary_imu_tick, sample_all_data_payloads};
use vescpkg_rs::{Ratio, SampleRate, SystemInstant, VescSeconds};

#[test]
fn firmware_602_zero_imu_rate_uses_refloat_settling_seed() {
    assert_eq!(
        imu_start_frequency(SampleRate::from_hertz(0.0)),
        SampleRate::from_hertz(620.0),
    );
    assert_eq!(
        imu_start_frequency(SampleRate::from_hertz(833.0)),
        SampleRate::from_hertz(833.0),
    );
}

#[test]
fn aux_observes_an_imu_rate_change_during_startup_without_resetting_each_tick() {
    use crate::package::test_support::FloatOutBoyPackageTestExt;
    use crate::package::threads::{
        aux_worker::FloatOutBoyAuxWorker, main_worker::FloatOutBoyMainWorker,
    };
    use vescpkg_rs::FirmwareFloatSetting::ImuSampleRate;
    use vescpkg_rs::test_support::FirmwareTest;

    let firmware = FirmwareTest::new();
    firmware.set_raw_float_setting(ImuSampleRate, 0.0);
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .unwrap();
    let mut main = package.worker::<FloatOutBoyMainWorker>().unwrap();
    let estimate = || package.with_state(|state| state.test_imu.imu_frequency.frequency());
    assert_eq!(estimate(), SampleRate::from_hertz(620.0));

    firmware.set_raw_float_setting(ImuSampleRate, 250.0);
    let mut aux = package.worker::<FloatOutBoyAuxWorker>().unwrap();
    assert!(aux.step().is_some());
    assert!(main.step().is_some());
    assert_eq!(estimate(), SampleRate::from_hertz(250.0));

    package.with_state_mut(|state| {
        state
            .test_imu
            .imu_frequency
            .update(VescSeconds::from_seconds(0.002));
    });
    let measured = estimate();
    assert_ne!(measured, SampleRate::from_hertz(250.0));
    let rate_epoch = package.with_state(|state| state.imu_events.imu_rate_epoch);
    assert!(aux.step().is_some());
    assert!(main.step().is_some());
    assert_eq!(
        package.with_state(|state| state.imu_events.imu_rate_epoch),
        rate_epoch
    );
    assert_eq!(estimate(), measured);
}

#[test]
fn imu_frequency_change_updates_balance_filter_accel_smoothing_and_recorder() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state
        .initialize_frequency_tracking(SampleRate::from_hertz(620.0), SystemInstant::from_ticks(0));
    run_stationary_imu_tick(&mut state, vescpkg_rs::Angle::ZERO);
    let initial = state.test_imu.balance_filter_accel_smoothing;

    for _ in 0..500 {
        state
            .test_imu
            .imu_frequency
            .update(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD);
    }
    for ticks in [5_001, 10_002, 15_003] {
        state.check_frequency_tracking(true, SystemInstant::from_ticks(ticks));
        // Main only requests a check. The next IMU sample supplies the new rate.
        assert_eq!(state.test_imu.balance_filter_accel_smoothing, initial);
        assert_eq!(state.take_changed_imu_filter_frequency(), None);
        run_stationary_imu_tick(&mut state, vescpkg_rs::Angle::ZERO);
    }
    assert_eq!(
        state.take_changed_imu_filter_frequency(),
        Some(state.test_imu.imu_frequency.filter_frequency())
    );
    assert_eq!(state.take_changed_imu_filter_frequency(), None);

    let expected = Ratio::from_ratio(vesc_units::numeric::ema_alpha(
        vescpkg_rs::Frequency::from_hertz(8.0),
        state.test_imu.imu_frequency.filter_frequency(),
    ))
    .unwrap();
    assert_eq!(state.test_imu.balance_filter_accel_smoothing, expected);
    assert!(state.test_imu.balance_filter_accel_smoothing > initial);
}

#[test]
fn latency_tracker_measures_excess_delivery_delay_and_resets_after_imu_restart() {
    let mut tracker = LatencyTracker::new();
    let dt = VescSeconds::from_seconds(0.001);

    tracker.update(true, vescpkg_rs::HighResInstant::from_ticks(0), dt);
    assert_f32_eq!(tracker.excess_ms(), 0.0);

    // 1.0 ms (14,000 ticks at 14 MHz) matching dt gives ~0 excess delay.
    tracker.update(true, vescpkg_rs::HighResInstant::from_ticks(14_000), dt);
    assert!(tracker.excess_ms().abs() < 1.0e-5);

    // A 2.0 ms delayed sample (+14,000 ticks) reports +1.0 ms excess latency.
    tracker.update(true, vescpkg_rs::HighResInstant::from_ticks(42_000), dt);
    assert!((tracker.excess_ms() - 1.0).abs() < 1.0e-4);

    // An IMU restart clears accumulated latency instead of baking in the gap.
    tracker.update(false, vescpkg_rs::HighResInstant::from_ticks(1_000_000), dt);
    assert_f32_eq!(tracker.excess_ms(), 0.0);

    tracker.update(true, vescpkg_rs::HighResInstant::from_ticks(2_000_000), dt);
    tracker.update(true, vescpkg_rs::HighResInstant::from_ticks(2_014_000), dt);
    assert!(tracker.excess_ms().abs() < 1.0e-5);
}
