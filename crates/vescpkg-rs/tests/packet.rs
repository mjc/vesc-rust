#![cfg(feature = "test-support")]
//! Integration coverage for owned packet framing state.

#[cfg(feature = "alloc")]
use vescpkg_rs::{
    Firmware, FirmwareEffects, NoAppDataReply, OwnedPacketRegistration, PackageMutex,
    PackageStartContext, PackageStartError, PackageStopDisposition, PayloadInit, VescPackage,
};
use vescpkg_rs::{PacketCodec, PacketHandler, test_support::FirmwareTest};

struct Handler;

impl PacketHandler for Handler {
    fn send(_data: &[u8]) {}

    fn process(_data: &[u8]) {}
}

#[cfg(feature = "alloc")]
struct PackageState {
    _registration: PackageMutex<Option<OwnedPacketRegistration<Handler>>>,
}

#[cfg(feature = "alloc")]
struct OwnedPacketPackage;

#[cfg(feature = "alloc")]
impl VescPackage for OwnedPacketPackage {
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
        let registration = PacketCodec::<Handler>::new()
            .register_owned()
            .expect("owned packet registration");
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
fn packet_codec_registers_processes_and_resets_owned_state() {
    let _firmware = FirmwareTest::new();
    let mut codec = PacketCodec::<Handler>::new();
    let mut registration = codec.register().unwrap();
    registration.process_byte(0x42).unwrap();
    registration.send_packet(&[1, 2, 3]).unwrap();
    assert_eq!(
        registration.send_packet(&[0; 513]),
        Err(vescpkg_rs::PacketError::PacketTooLong)
    );
    drop(registration);
}

#[test]
fn packet_codec_rejects_empty_payloads() {
    let _firmware = FirmwareTest::new();
    let mut codec = PacketCodec::<Handler>::new();
    let mut registration = codec.register().unwrap();

    assert_eq!(
        registration.send_packet(&[]),
        Err(vescpkg_rs::PacketError::EmptyPacket)
    );
}

#[test]
fn packet_codec_registration_is_exclusive_and_released_on_drop() {
    let _firmware = FirmwareTest::new();
    let mut first = PacketCodec::<Handler>::new();
    let mut second = PacketCodec::<Handler>::new();
    let registration = first.register().unwrap();
    assert!(matches!(
        second.register(),
        Err(vescpkg_rs::PacketError::Busy)
    ));
    drop(registration);
    assert!(second.register().is_ok());
}

#[test]
fn packet_codec_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_packet_available(false);
    let mut codec = PacketCodec::<Handler>::new();

    assert!(matches!(
        codec.register(),
        Err(vescpkg_rs::PacketError::Unavailable)
    ));
    firmware.set_packet_available(true);
    assert!(codec.register().is_ok());
}

#[test]
#[cfg(feature = "alloc")]
fn owned_packet_registration_survives_into_package_state_and_stops_cleanly() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<OwnedPacketPackage>()
        .expect("start package with owned packet registration");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));

    let _reacquired = PacketCodec::<Handler>::new()
        .register_owned()
        .expect("stop released owned packet registration");
}
