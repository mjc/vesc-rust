#![cfg(feature = "test-support")]
//! Integration coverage for typed PWM callback ownership.

use vescpkg_rs::{
    Firmware, FirmwareEffects, NoAppDataReply, PackageMutex, PackageStartContext,
    PackageStartError, PackageStopDisposition, PayloadInit, PwmCallbackHandler, PwmCallbackLease,
    TypedPwmCallbackLease, VescPackage,
};

struct Handler;

impl PwmCallbackHandler for Handler {
    fn on_pwm() {}
}

struct PackageState {
    _lease: PackageMutex<Option<TypedPwmCallbackLease<Handler>>>,
}

struct PwmPackage;

impl VescPackage for PwmPackage {
    type Shared = PackageState;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        let lease = PwmCallbackLease::register_typed::<Handler>().expect("typed PWM callback");
        payload.write_shared(PackageState {
            _lease: PackageMutex::new(Some(lease)),
        });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

#[test]
fn typed_pwm_registration_is_exclusive_and_released_on_drop() {
    let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let first = PwmCallbackLease::register_typed::<Handler>().expect("typed PWM callback");
    assert!(PwmCallbackLease::register_typed::<Handler>().is_err());
    drop(first);
    let _second =
        PwmCallbackLease::register_typed::<Handler>().expect("released typed PWM callback");
}

#[test]
fn package_stop_releases_typed_pwm_state_before_next_registration() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let package = firmware
        .start_package::<PwmPackage>()
        .expect("start package with typed PWM callback");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));
    let _reacquired =
        PwmCallbackLease::register_typed::<Handler>().expect("stop released typed PWM callback");
}
