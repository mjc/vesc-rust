use super::FloatOutBoyPackageState;
use super::threads::{FloatOutBoyAuxWorker, FloatOutBoyMainWorker};
use crate::package::test_support::{
    FloatOutBoyPackageTestExt, default_float_out_boy_config_bytes, stationary_imu_sample,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{Angle, PackageStopDisposition, SystemInstant, TickDuration};

#[test]
fn deadline_expires_only_after_the_last_allowed_tick() {
    let then = SystemInstant::from_ticks(10_000);

    assert!(
        SystemInstant::from_ticks(20_000).wrapping_duration_since(then)
            <= TickDuration::saturating_from_secs(1)
    );
    assert!(
        SystemInstant::from_ticks(20_001).wrapping_duration_since(then)
            > TickDuration::saturating_from_secs(1)
    );
}

#[test]
fn deadline_preserves_the_strict_boundary_across_wrap() {
    let then = SystemInstant::from_ticks(u32::MAX - 5_000);

    assert!(
        SystemInstant::from_ticks(4_999).wrapping_duration_since(then)
            <= TickDuration::saturating_from_secs(1)
    );
    assert!(
        SystemInstant::from_ticks(5_000).wrapping_duration_since(then)
            > TickDuration::saturating_from_secs(1)
    );
}

#[test]
fn start_rejects_failed_aux_spawn_before_registering_extensions() {
    let firmware = FirmwareTest::new();
    firmware.fail_second_thread_spawn();

    assert!(
        firmware
            .start_package::<crate::FloatOutBoyPackage>()
            .is_err()
    );
    assert_eq!(firmware.thread_spawn_count(), 2);
    assert_eq!(firmware.registered_extension_count(), 0);
}

#[test]
fn start_installs_state_and_returns_ok_with_loader() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start float-out-boy");

    assert_eq!(
        package.get_custom_config(false),
        default_float_out_boy_config_bytes().to_vec()
    );
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}

#[test]
fn firmware_test_starts_and_steps_float_out_boy_workers_and_callbacks() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");
    let mut aux = pkg
        .worker::<FloatOutBoyAuxWorker>()
        .expect("FOB aux worker");

    fw.advance_us(2_000);
    assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
    assert!(main.step().is_some());
    assert!(aux.step().is_some());

    let reply = pkg
        .dispatch_app_data(&[101, 31])
        .expect("registered app-data callback");
    let bytes = reply.as_bytes().expect("realtime response");
    assert_eq!(&bytes[..2], &[101, 31]);
    assert!(bytes.len() > 2, "realtime response has a payload");
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn package_stops_after_aux_worker_with_active_leds_exits() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    {
        let _main = pkg
            .worker::<FloatOutBoyMainWorker>()
            .expect("FOB main worker");
        let mut aux = pkg
            .worker::<FloatOutBoyAuxWorker>()
            .expect("FOB aux worker");
        assert!(aux.step().is_some());
        assert!(pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));
    }

    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}
