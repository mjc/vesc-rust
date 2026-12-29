#![cfg(feature = "test-support")]
//! Integration coverage for terminal callback ownership.

use vescpkg_rs::{
    Firmware, FirmwareEffects, NoAppDataReply, PackageMutex, PackageStartContext,
    PackageStartError, PackageStopDisposition, PayloadInit, TerminalError, TerminalHandler,
    TerminalRegistration, VescPackage, test_support::FirmwareTest,
};

struct Handler;

impl TerminalHandler for Handler {
    fn run(mut args: vescpkg_rs::TerminalArgs<'_>) {
        assert_eq!(args.next().unwrap().to_bytes(), b"one");
    }
}

struct PackageState {
    _registration: PackageMutex<Option<TerminalRegistration<Handler>>>,
}

struct TerminalPackage;

impl VescPackage for TerminalPackage {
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
            .terminal()
            .register::<Handler>(c"sdk", c"SDK command", c"arg")
            .expect("terminal callback");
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
fn terminal_registration_owns_callback_until_drop() {
    let firmware = FirmwareTest::new();
    let terminal = firmware.terminal();
    let registration = terminal
        .register::<Handler>(c"sdk", c"SDK command", c"arg")
        .unwrap();
    assert!(matches!(
        terminal.register::<Handler>(c"other", c"Other command", c"arg"),
        Err(TerminalError::Busy)
    ));
    drop(registration);
}

#[test]
fn terminal_registration_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_terminal_available(false);

    assert!(matches!(
        firmware
            .terminal()
            .register::<Handler>(c"sdk", c"SDK command", c"arg"),
        Err(TerminalError::Unavailable)
    ));
}

#[test]
fn package_stop_releases_terminal_state_before_next_registration() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<TerminalPackage>()
        .expect("start package with terminal callback");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));

    let _reacquired = firmware
        .terminal()
        .register::<Handler>(c"sdk", c"SDK command", c"arg")
        .expect("stop released terminal callback");
}

#[test]
fn failed_unregister_during_terminal_drop_retains_ownership() {
    let firmware = FirmwareTest::new();
    let registration = firmware
        .terminal()
        .register::<Handler>(c"sdk", c"SDK command", c"arg")
        .expect("terminal callback");

    firmware.set_terminal_available(false);
    drop(registration);

    firmware.set_terminal_available(true);
    assert!(matches!(
        firmware
            .terminal()
            .register::<Handler>(c"other", c"Other command", c"arg"),
        Err(TerminalError::Busy)
    ));
}
