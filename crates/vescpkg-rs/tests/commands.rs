#![cfg(feature = "test-support")]
//! Integration coverage for command reply ownership.

use vescpkg_rs::{
    CommandError, CommandReplyHandler, CommandReplyLease, Firmware, FirmwareEffects,
    NoAppDataReply, PackageMutex, PackageStartContext, PackageStartError, PackageStopDisposition,
    PayloadInit, VescPackage, test_support::FirmwareTest,
};

struct Handler;

impl CommandReplyHandler for Handler {
    fn reply(_data: &[u8]) {}
}

struct PackageState {
    _lease: PackageMutex<Option<CommandReplyLease<Handler>>>,
}

struct CommandPackage;

impl VescPackage for CommandPackage {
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
        let mut packet = [1_u8];
        let lease = fw
            .commands()
            .process::<Handler>(&mut packet)
            .expect("command reply callback");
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
fn command_reply_lease_processes_packet_and_unregisters_on_drop() {
    let firmware = FirmwareTest::new();
    let commands = firmware.commands();
    let mut packet = [1_u8, 2, 3];
    let lease = commands.process::<Handler>(&mut packet).unwrap();
    drop(lease);
}

#[test]
fn command_reply_registration_is_exclusive() {
    let firmware = FirmwareTest::new();
    let commands = firmware.commands();
    let mut first_packet = [1_u8];
    let first = commands.process::<Handler>(&mut first_packet).unwrap();
    let mut second_packet = [2_u8];
    assert!(matches!(
        commands.process::<Handler>(&mut second_packet),
        Err(CommandError::Busy)
    ));
    drop(first);
    assert!(commands.process::<Handler>(&mut second_packet).is_ok());
}

#[test]
fn command_processing_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_commands_available(false);
    let mut packet = [1, 2, 3];

    assert!(matches!(
        firmware.commands().process::<Handler>(&mut packet),
        Err(vescpkg_rs::CommandError::Unavailable)
    ));
}

#[test]
fn command_processing_rejects_empty_packets_without_claiming_the_reply_slot() {
    let firmware = FirmwareTest::new();
    let commands = firmware.commands();

    assert!(matches!(
        commands.process::<Handler>(&mut []),
        Err(CommandError::EmptyPacket)
    ));
    assert!(commands.process::<Handler>(&mut [1]).is_ok());
}

#[test]
fn package_stop_releases_command_reply_state_before_next_registration() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<CommandPackage>()
        .expect("start package with command reply callback");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));

    let mut packet = [2_u8];
    let _reacquired = firmware
        .commands()
        .process::<Handler>(&mut packet)
        .expect("stop released command reply callback");
}

#[test]
fn terminal_submission_releases_the_reply_slot_without_waiting() {
    let firmware = FirmwareTest::new();
    firmware.set_terminal_reply(b"ok\n");
    let commands = firmware.commands();
    commands.try_submit_terminal_command(b"status").unwrap();
    let mut packet = [1_u8];
    let _lease = commands.process::<Handler>(&mut packet).unwrap();
}

#[cfg(feature = "runtime-probe")]
#[test]
fn terminal_probe_uses_firmware_timer_budget_across_advance_us() {
    let firmware = FirmwareTest::new();
    firmware.set_terminal_reply(b"Coverage   : 42.0 % (10 updates, 0 aborts, rest qualified)\n");
    let outcome = firmware.commands().probe_terminal_branch(
        firmware.threads(),
        b"status",
        vescpkg_rs::TerminalProbePatterns {
            primary_prefix: b"Coverage",
            primary_contains: Some(b"rest qualified"),
            secondary_prefix: None,
            reject_prefix: Some(b"Invalid command: status"),
        },
        5,
    );
    assert_eq!(outcome, Ok(vescpkg_rs::TerminalProbeBranchOutcome::Primary));

    firmware.advance_us(100_000);
    firmware.set_terminal_reply(b"-> status\n");
    let echo_ignored =
        firmware
            .commands()
            .probe_terminal_prefix(firmware.threads(), b"status", b"-> ", 2);
    assert_eq!(echo_ignored, Ok(vescpkg_rs::TerminalProbeOutcome::NoReply));
}
