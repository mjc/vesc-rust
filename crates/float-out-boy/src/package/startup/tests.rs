use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::{FloatOutBoyPackageTestExt, sample_all_data_payloads};
use vescpkg_rs::PackageStopDisposition;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn package_start_installs_typed_float_out_boy_state_for_handler_retrieval() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("install state");
    package
        .with_state_mut(|state| *state = FloatOutBoyPackageState::new(sample_all_data_payloads()));
    // C map: Float Out Boy stores `Data *` in `info->arg` at
    // `third_party/float-out-boy/src/main.c:2432`; app-data/custom-config paths
    // recover package state through the same loader metadata boundary.
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::all_data_payloads),
        sample_all_data_payloads()
    );
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}

#[test]
fn package_start_installs_float_out_boy_state_before_callbacks_like_float_out_boy_startup() {
    let firmware = FirmwareTest::new();
    firmware.set_data_recorder_buffer_len(None);
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("install startup state");

    assert!(!package.shared().data_recorder_capable());
    // Upstream sets `info->stop_fun` and `info->arg` at `third_party/float-out-boy/src/main.c:2431-2432`,
    // before registering custom config/app-data/extensions at `third_party/float-out-boy/src/main.c:2455-2459`.
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}

#[test]
fn refloat_startup_and_main_thread_see_the_same_persisted_bms_settings() {
    use crate::config::{FloatOutBoyBmsConfig, FloatOutBoyConfigImage};
    use crate::package::state::store_persisted_config;
    for enabled in [false, true] {
        for gain in [1.0, 5.0, 10.0, 15.0] {
            let firmware = FirmwareTest::new();
            let mut config = FloatOutBoyConfigImage::defaults();
            let mut editor = config.editor();
            assert!(editor.set(FloatOutBoyBmsConfig::ENABLED_FIELD, enabled));
            assert!(editor.set(
                crate::config::FloatOutBoyBalanceConfig::ATR_ANGLE_LIMIT_FIELD,
                vescpkg_rs::Angle::from_degrees(gain)
            ));
            assert!(firmware.with_effects(|effects| store_persisted_config(effects, &config)));
            let package = firmware
                .start_package::<crate::FloatOutBoyPackage>()
                .unwrap();
            // Lisp can send the first sample before the main worker starts.
            let sample = [3, 4, -2, 43, 55, 1].map(vescpkg_rs::LispValue::from_i32);
            assert_eq!(
                package.dispatch_extension("ext-bms", &sample),
                Some(vescpkg_rs::LispValue::boolean(enabled))
            );
            // A successful load must survive EEPROM becoming unavailable before the worker runs.
            firmware.fail_eeprom_read(vescpkg_rs::EepromWordOffset::from_index(1));
            let _main = package
                .worker::<crate::package::threads::main_worker::FloatOutBoyMainWorker>()
                .unwrap();
            assert_eq!(
                package.with_state(FloatOutBoyPackageState::active_config_image),
                config
            );
            assert_eq!(
                package.with_state(|state| state.bms_sample_for_test().cell_low_voltage()),
                vescpkg_rs::Voltage::from_volts(if enabled { 3.0 } else { 0.0 })
            );
        }
    }
}

#[test]
fn main_retries_an_unavailable_startup_image() {
    use crate::config::{FloatOutBoyBmsConfig, FloatOutBoyConfigImage};
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .unwrap();
    let mut config = FloatOutBoyConfigImage::defaults();
    let enabled = !config.bms().enabled();
    assert!(
        config
            .editor()
            .set(FloatOutBoyBmsConfig::ENABLED_FIELD, enabled)
    );
    assert!(firmware.with_effects(|effects| {
        crate::package::state::store_persisted_config(effects, &config)
    }));
    let _main = package
        .worker::<crate::package::threads::main_worker::FloatOutBoyMainWorker>()
        .unwrap();
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::serialized_config),
        *config.as_bytes()
    );
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::bms_enabled),
        enabled
    );
}

#[test]
fn startup_publishes_only_complete_config_images() {
    use crate::config::{FloatOutBoyBmsConfig, FloatOutBoyConfigImage};
    use crate::package::state::store_persisted_config;

    let mut config = FloatOutBoyConfigImage::defaults();
    let enabled = !config.bms().enabled();
    assert!(
        config
            .editor()
            .set(FloatOutBoyBmsConfig::ENABLED_FIELD, enabled)
    );
    // The last two bytes are in word 70. Losing that word must leave
    // defaults intact, and a failure beyond the image must have no effect.
    for (missing, expected) in [(70, FloatOutBoyConfigImage::defaults()), (71, config)] {
        let firmware = FirmwareTest::new();
        assert!(firmware.with_effects(|effects| store_persisted_config(effects, &config)));
        firmware.fail_eeprom_read(vescpkg_rs::EepromWordOffset::from_index(missing));
        let package = firmware
            .start_package::<crate::FloatOutBoyPackage>()
            .unwrap();
        assert_eq!(
            package.with_state(FloatOutBoyPackageState::active_config_image),
            expected
        );
        let _main = package
            .worker::<crate::package::threads::main_worker::FloatOutBoyMainWorker>()
            .unwrap();
        assert_eq!(
            package.with_state(FloatOutBoyPackageState::active_config_image),
            expected
        );
    }
}
