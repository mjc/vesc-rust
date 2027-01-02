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
fn main_observes_imu_rate_changes_without_aux_or_repeated_resets() {
    use crate::package::test_support::FloatOutBoyPackageTestExt;
    use crate::package::threads::main_worker::FloatOutBoyMainWorker;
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
    assert!(main.step().is_some());
    assert_eq!(
        package.with_state(|state| state.imu_events.imu_rate_epoch),
        rate_epoch
    );
    assert_eq!(estimate(), measured);
    firmware.set_raw_float_setting(ImuSampleRate, 400.0);
    for _ in 2..16 {
        main.step().unwrap();
    }
    assert_eq!(estimate(), measured);
    main.step().unwrap();
    assert_eq!(estimate(), SampleRate::from_hertz(400.0));
}

#[test]
fn imu_frequency_change_updates_balance_filter_accel_smoothing_and_filter_rate() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state
        .initialize_frequency_tracking(SampleRate::from_hertz(620.0), SystemInstant::from_ticks(0));
    run_stationary_imu_tick(&mut state, vescpkg_rs::Angle::ZERO);
    let initial = state.test_imu.balance_filter_accel_smoothing;
    let initial_rate = state.imu_filter_frequency;

    for _ in 0..500 {
        state
            .test_imu
            .imu_frequency
            .update(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD);
    }
    for ticks in [5_001, 10_002, 15_003] {
        state.request_imu_frequency_check(true, SystemInstant::from_ticks(ticks));
        // Main only requests a check. The next IMU sample supplies the new rate.
        assert_eq!(state.test_imu.balance_filter_accel_smoothing, initial);
        assert_eq!(state.imu_filter_frequency, initial_rate);
        run_stationary_imu_tick(&mut state, vescpkg_rs::Angle::ZERO);
    }
    assert_ne!(state.imu_filter_frequency, initial_rate);
    assert_eq!(
        state.imu_filter_frequency,
        state.test_imu.imu_frequency.filter_frequency()
    );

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
    let mut tracker = LatencyTracker::default();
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

#[test]
fn latency_baseline_uses_the_first_interval_even_across_timer_wrap() {
    use vescpkg_rs::HighResInstant;

    let mut tracker = LatencyTracker::default();
    let dt = VescSeconds::from_seconds(0.001);
    tracker.update(true, HighResInstant::from_ticks(u32::MAX - 13_999), dt);
    // The first interval is 2 ms. Its extra millisecond is the baseline.
    tracker.update(true, HighResInstant::from_ticks(14_000), dt);
    assert_f32_eq!(tracker.excess_ms(), 0.0);
    tracker.update(true, HighResInstant::from_ticks(42_000), dt);
    assert!((tracker.excess_ms() - 1.0).abs() < 1.0e-4);
}

#[test]
fn imu_checks_follow_main_checks_by_eight_ticks() {
    use crate::package::test_support::FloatOutBoyPackageTestExt;
    use crate::package::threads::main_worker::FloatOutBoyMainWorker;
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    let package = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = package.worker::<FloatOutBoyMainWorker>().unwrap();
    let mut checks = Vec::new();
    let mut requests = Vec::new();
    let mut previous = package.with_state(|state| state.imu_events.imu_check_epoch);
    for tick in 0..41 {
        // Keep normal high-resolution sample periods, but advance the system
        // clock past the settling interval so every check records a reading.
        fw.advance_us(2_000);
        fw.set_clock_ticks((tick + 1) * 5_001);
        let mut unchecked = package.with_state(|state| state.main_frequency_tracker);
        assert!(main.step().is_some());
        let tracker = package.with_state(|state| state.main_frequency_tracker);
        unchecked.update(tracker.elapsed());
        if tracker != unchecked {
            checks.push(tick);
        }
        let events = package.shared().main_to_imu_events.try_read().unwrap();
        if events.imu_check_epoch != previous {
            requests.push(tick);
            assert_eq!(events.imu_check_now, fw.firmware().clock().now());
            previous = events.imu_check_epoch;
        }
    }
    assert_eq!(checks, [0, 16, 32]);
    assert_eq!(requests, [8, 24, 40]);
}

#[test]
fn delayed_imu_uses_the_latest_request_time_and_ride_state() {
    let mut state = FloatOutBoyPackageState::default();
    let mut imu = crate::package::imu_callback::ImuCore::new();
    let mut expected = imu.imu_frequency;
    let latest = SystemInstant::from_ticks(10_002);

    // Two requests pass before the next callback. The board has since stopped.
    state.request_imu_frequency_check(false, SystemInstant::from_ticks(5_001));
    state.request_imu_frequency_check(true, latest);
    state.set_run_state_for_test(crate::protocol::FloatOutBoyRunState::Ready);
    imu.apply_control(&state.main_to_imu_control());
    expected.check(true, latest, TRACKING_POLICY);
    assert_eq!(imu.imu_frequency, expected);
}
