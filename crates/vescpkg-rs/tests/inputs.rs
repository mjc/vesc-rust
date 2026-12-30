#![cfg(feature = "test-support")]
#![allow(clippy::float_cmp)]
//! Integration coverage for typed controller input and safety state.

use vescpkg_rs::{
    Firmware, FirmwareEffects, InputError, NoAppDataReply, PackageMutex, PackageStartContext,
    PackageStartError, PackageStopDisposition, PayloadInit, PpmInput, RemoteInputSnapshot,
    ShutdownInhibit, VescPackage,
};

struct PackageState {
    _inhibit: PackageMutex<Option<ShutdownInhibit>>,
}

struct InhibitPackage;

impl VescPackage for InhibitPackage {
    type Shared = PackageState;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        let inhibit = fw.inputs().inhibit_shutdown().expect("shutdown slot");
        payload.write_shared(PackageState {
            _inhibit: PackageMutex::new(Some(inhibit)),
        });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

#[test]
fn inputs_copy_remote_state_and_ppm_age() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let inputs = firmware.inputs();

    let remote: RemoteInputSnapshot = inputs.remote().expect("remote capability");
    assert_eq!(remote.joystick_x().ratio().as_ratio(), -0.25);
    assert_eq!(remote.joystick_y().ratio().as_ratio(), 0.75);
    assert!(remote.bluetooth_connected());
    assert!(remote.reverse());
    assert_eq!(remote.age().as_seconds(), 0.2);

    let ppm = inputs.ppm().expect("PPM capability");
    assert_eq!(
        ppm.value(),
        PpmInput::new(vescpkg_rs::SignedRatio::from_ratio_const(0.5))
    );
    assert_eq!(ppm.age().as_seconds(), 0.1);
}

#[test]
fn inputs_expose_output_disable_and_explicit_backup_store() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let inputs = firmware.inputs();

    assert!(!inputs.output_disabled().expect("output state capability"));
    firmware
        .effects()
        .inputs()
        .store_backup()
        .expect("backup store capability");
}

#[test]
fn backup_store_reports_absent_optional_slot() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_backup_available(false);

    assert!(matches!(
        firmware.effects().inputs().store_backup(),
        Err(InputError::Unsupported)
    ));
}

#[test]
fn ppm_reports_each_absent_optional_slot_independently() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_ppm_available(false);
    assert!(matches!(
        firmware.inputs().ppm(),
        Err(InputError::Unsupported)
    ));
    drop(firmware);

    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_ppm_age_available(false);
    assert!(matches!(
        firmware.inputs().ppm(),
        Err(InputError::Unsupported)
    ));
}

#[test]
fn output_disabled_reports_absent_optional_slot() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_output_disabled_available(false);

    assert!(matches!(
        firmware.inputs().output_disabled(),
        Err(InputError::Unsupported)
    ));
}

#[test]
fn inputs_expose_timeout_state_and_reset() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let inputs = firmware.inputs();
    let timeout = inputs.timeout().expect("timeout capability");

    assert!(timeout.has_timed_out());
    assert_eq!(timeout.since_update().as_seconds(), 1.5);
    inputs.reset_timeout();
    assert!(
        !inputs
            .timeout()
            .expect("timeout capability after reset")
            .has_timed_out()
    );
}

#[test]
fn input_error_is_non_exhaustive_for_absent_capabilities() {
    assert_eq!(
        InputError::Unsupported.to_string(),
        "firmware does not expose this input capability"
    );
}

#[test]
fn shutdown_inhibition_is_exclusive_and_restored_on_drop() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let inputs = firmware.inputs();
    let guard = inputs.inhibit_shutdown().expect("shutdown slot");
    assert!(firmware.shutdown_disabled());
    assert!(matches!(inputs.inhibit_shutdown(), Err(InputError::Busy)));
    drop(guard);
    assert!(!firmware.shutdown_disabled());

    firmware.set_shutdown_disable_supported(false);
    assert!(matches!(
        inputs.inhibit_shutdown(),
        Err(InputError::Unsupported)
    ));
}

#[test]
fn package_stop_restores_shutdown_inhibition_before_next_guard() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let package = firmware
        .start_package::<InhibitPackage>()
        .expect("start package with shutdown inhibition");
    assert!(firmware.shutdown_disabled());
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));
    assert!(!firmware.shutdown_disabled());

    let _reacquired = firmware
        .inputs()
        .inhibit_shutdown()
        .expect("stop restored shutdown inhibition");
}
