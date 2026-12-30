#![cfg(feature = "test-support")]
//! Integration coverage for the exclusive UART capability.

use vescpkg_rs::{
    BaudRate, Firmware, FirmwareEffects, NoAppDataReply, PackageMutex, PackageStartContext,
    PackageStartError, PackageStopDisposition, PayloadInit, UartDuplexMode, UartSession,
    VescPackage, test_support::FirmwareTest,
};

struct PackageState {
    _session: PackageMutex<Option<UartSession>>,
}

struct UartPackage;

impl VescPackage for UartPackage {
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
        let baud = BaudRate::try_new(115_200).expect("valid baud");
        let session = fw
            .uart()
            .take_over(baud, UartDuplexMode::FullDuplex)
            .expect("UART session");
        payload.write_shared(PackageState {
            _session: PackageMutex::new(Some(session)),
        });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

#[test]
fn uart_duplex_mode_has_explicit_abi_mapping() {
    assert!(!UartDuplexMode::FullDuplex.is_half_duplex());
    assert!(UartDuplexMode::HalfDuplex.is_half_duplex());
}

#[test]
fn uart_takeover_forwards_checked_io_and_releases_sdk_ownership() {
    fn assert_send<T: Send>() {}
    assert_send::<UartSession>();

    let firmware = FirmwareTest::new();
    let uart = firmware.uart();
    let baud = BaudRate::try_new(115_200).unwrap();
    let mut session = uart.take_over(baud, UartDuplexMode::FullDuplex).unwrap();
    assert_eq!(session.write(b"").unwrap(), 0);
    assert_eq!(session.write(b"abc").unwrap(), 3);
    assert_eq!(session.read(), Ok(Some(b'A')));
    assert!(uart.take_over(baud, UartDuplexMode::HalfDuplex).is_err());

    firmware.set_uart_available(false);
    assert!(matches!(
        session.write(b""),
        Err(vescpkg_rs::UartError::Unavailable)
    ));
    firmware.set_uart_available(true);

    drop(session);
    assert!(uart.take_over(baud, UartDuplexMode::HalfDuplex).is_ok());
}

#[test]
fn uart_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_uart_available(false);
    let baud = BaudRate::try_new(115_200).unwrap();

    assert!(matches!(
        firmware.uart().take_over(baud, UartDuplexMode::FullDuplex),
        Err(vescpkg_rs::UartError::Unavailable)
    ));
}

#[test]
fn package_stop_releases_uart_state_before_next_takeover() {
    let firmware = FirmwareTest::new();
    let baud = BaudRate::try_new(115_200).unwrap();
    let package = firmware
        .start_package::<UartPackage>()
        .expect("start package with UART session");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));

    let _reacquired = firmware
        .uart()
        .take_over(baud, UartDuplexMode::HalfDuplex)
        .expect("stop released UART session");
}

#[cfg(feature = "embedded-io")]
#[test]
fn uart_session_implements_embedded_io_read_and_write() {
    use embedded_io::{Read, Write};

    let firmware = FirmwareTest::new();
    let baud = BaudRate::try_new(115_200).unwrap();
    let mut session = firmware
        .uart()
        .take_over(baud, UartDuplexMode::FullDuplex)
        .expect("UART session");

    assert_eq!(Write::write(&mut session, b"hi").unwrap(), 2);
    assert_eq!(Write::flush(&mut session), Ok(()));

    let mut buf = [0_u8; 3];
    assert_eq!(Read::read(&mut session, &mut buf).unwrap(), 3);
    assert_eq!(buf, [b'A'; 3]);
    assert_eq!(Read::read(&mut session, &mut []).unwrap(), 0);
}

#[test]
fn uart_read_nonblocking_drains_available_bytes_and_probes_empty_buffer() {
    let firmware = FirmwareTest::new();
    let baud = BaudRate::try_new(115_200).unwrap();
    let mut session = firmware
        .uart()
        .take_over(baud, UartDuplexMode::FullDuplex)
        .expect("UART session");

    let mut buf = [0_u8; 4];
    assert_eq!(session.read_nonblocking(&mut buf).unwrap(), 4);
    assert_eq!(buf, [b'A'; 4]);
    assert_eq!(session.read_nonblocking(&mut []).unwrap(), 0);

    firmware.set_uart_available(false);
    assert!(matches!(
        session.read_nonblocking(&mut []),
        Err(vescpkg_rs::UartError::Unavailable)
    ));
    assert!(matches!(
        session.read_nonblocking(&mut buf),
        Err(vescpkg_rs::UartError::Unavailable)
    ));
}
