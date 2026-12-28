use super::bundle::{BundleInput, prepare};
use super::probe::select_single_probe;
use super::*;
use crate::chip::FLASH_BASE;
use crate::firmware::dual_slot;
use crate::programmer;
use lcm_protocol::recovery::{ImageVersion, KEY_OFFSET, slot_base};

#[test]
fn writes_require_explicit_consent_probe_and_backup() {
    for (command, extras) in [
        (&["bundle", "install"][..], &["loader.bin"][..]),
        (&["flash"][..], &[][..]),
        (&["probe", "restore"][..], &["--sha256", "digest"][..]),
    ] {
        let mut args = vec!["lcm-flash"];
        args.extend_from_slice(command);
        args.push("image.bin");
        args.extend_from_slice(extras);
        assert!(Cli::try_parse_from(&args).is_err(), "{command:?} no flags");
        args.extend(["--probe", "0483:3748:123"]);
        assert!(
            Cli::try_parse_from(&args).is_err(),
            "{command:?} probe only"
        );
        args.extend(["--current", "before.bin"]);
        assert!(
            Cli::try_parse_from(&args).is_err(),
            "{command:?} missing --write"
        );
        args.push("--write");
        Cli::try_parse_from(args).unwrap();
    }
}

#[test]
fn read_commands_allow_optional_probe_and_flash_supports_dry_run() {
    Cli::try_parse_from(["lcm-flash", "probe", "list"]).unwrap();
    Cli::try_parse_from(["lcm-flash", "probe", "inspect"]).unwrap();
    Cli::try_parse_from(["lcm-flash", "probe", "inspect", "--json"]).unwrap();
    Cli::try_parse_from(["lcm-flash", "probe", "backup", "out.bin"]).unwrap();
    Cli::try_parse_from(["lcm-flash", "probe", "verify", "in.bin"]).unwrap();
    Cli::try_parse_from(["lcm-flash", "flash", "--dry-run", "fw.bin"]).unwrap();
    assert!(
        Cli::try_parse_from([
            "lcm-flash",
            "flash",
            "--dry-run",
            "--probe",
            "0483:3748:123",
            "fw.bin",
        ])
        .is_err()
    );
    assert!(Cli::try_parse_from(["lcm-flash", "flash", "--dry-run", "--write", "fw.bin"]).is_err());
}

#[test]
fn ota_subcommands_parse_shared_device_args_and_uart() {
    let parsed = Cli::try_parse_from([
        "lcm-flash",
        "ota",
        "ble",
        "--device",
        "VESC BLE UART",
        "--slot",
        "1",
        "--no-reboot",
        "bundle.bin",
        "2",
        "a.bin",
        "b.bin",
    ])
    .unwrap();
    assert!(matches!(
        parsed.command,
        Command::Ota(ota::OtaArgs {
            command: ota::OtaCommand::Ble(ota::BleOtaArgs {
                slot: 1,
                no_reboot: true,
                version: 2,
                ..
            })
        })
    ));

    Cli::try_parse_from([
        "lcm-flash",
        "ota",
        "ble",
        "--usb",
        "--slot",
        "0",
        "bundle.bin",
        "3",
        "a.bin",
        "b.bin",
    ])
    .unwrap();

    Cli::try_parse_from([
        "lcm-flash",
        "ota",
        "uart",
        "bundle.bin",
        "2",
        "a.bin",
        "b.bin",
        "/dev/ttyUSB0",
    ])
    .unwrap();
}

#[test]
fn single_probe_selection_handles_zero_one_and_many() {
    assert!(select_single_probe(&[]).is_err());
    let one = ["0483:3748:ABC".to_owned()];
    assert_eq!(select_single_probe(&one).unwrap(), "0483:3748:ABC");
    let two = ["0483:3748:ABC".to_owned(), "0483:374b:DEF".to_owned()];
    let err = select_single_probe(&two).unwrap_err().to_string();
    assert!(err.contains("0483:3748:ABC") && err.contains("0483:374b:DEF"));
}

#[test]
fn plan_checks_loader_code_and_padding_outside_the_app_tag() -> Result<()> {
    let directory = tempfile::tempdir()?;
    let input = BundleInput {
        bundle: directory.path().join("private"),
        loader: directory.path().join("loader"),
    };
    let loader = dual_slot::test_image(FLASH_BASE, *dual_slot::LOADER_MARKER, 256);
    let bytes = dual_slot::create_bundle(
        &loader,
        ImageVersion::try_new(1).unwrap(),
        &dual_slot::test_image(slot_base(0), *dual_slot::APP_MARKER, 256),
        &dual_slot::test_image(slot_base(1), *dual_slot::APP_MARKER, 256),
    )?;
    fs::write(&input.loader, &loader)?;
    programmer::save(&input.bundle, &bytes)?;
    assert!(prepare(&input).is_ok());
    for i in [210, KEY_OFFSET - 1] {
        let mut corrupted = bytes.clone();
        corrupted[i] ^= 1;
        fs::write(&input.bundle, corrupted)?;
        assert!(prepare(&input).is_err());
    }
    Ok(())
}
