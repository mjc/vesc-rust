#![cfg(feature = "test-support")]
//! Integration coverage for encoder callback ownership.

use core::ffi::CStr;
use vescpkg_rs::{
    Angle, EncoderHandler, EncoderRegistration, Firmware, FirmwareEffects, NoAppDataReply,
    PackageMutex, PackageStartContext, PackageStartError, PackageStopDisposition, PayloadInit,
    VescPackage, test_support::FirmwareTest,
};

struct Handler;

impl EncoderHandler for Handler {
    fn read_degrees() -> Angle {
        Angle::from_degrees(12.0)
    }
    fn has_fault() -> bool {
        false
    }
    fn info() -> &'static CStr {
        c"SDK encoder"
    }
}

struct PackageState {
    _registration: PackageMutex<Option<EncoderRegistration<Handler>>>,
}

struct EncoderPackage;

impl VescPackage for EncoderPackage {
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
        let registration = fw
            .encoder()
            .register::<Handler>()
            .expect("encoder callback");
        payload.write_shared(PackageState {
            _registration: PackageMutex::new(Some(registration)),
        });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

#[test]
fn encoder_registration_is_exclusive_and_clears_on_drop() {
    let firmware = FirmwareTest::new();
    let encoder = firmware.encoder();
    let registration = encoder.register::<Handler>().unwrap();
    assert!(encoder.register::<Handler>().is_err());
    drop(registration);
    assert!(encoder.register::<Handler>().is_ok());
}

#[test]
fn encoder_registration_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_encoder_available(false);

    assert!(matches!(
        firmware.encoder().register::<Handler>(),
        Err(vescpkg_rs::EncoderError::Unavailable)
    ));
}

#[test]
fn package_stop_releases_encoder_state_before_next_registration() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<EncoderPackage>()
        .expect("start package with encoder callback");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));

    let _reacquired = firmware
        .encoder()
        .register::<Handler>()
        .expect("stop released encoder callback");
}
