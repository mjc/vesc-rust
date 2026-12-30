use crate::cli::{Command, parse_args};

#[test]
fn custom_config_export_preserves_response_bytes_exactly() {
    let directory = tempfile::tempdir().expect("temporary export directory");
    let path = directory.path().join("custom-config.bin");
    std::fs::write(&path, [0x11, 0x22, 0x33, 0x44, 0x55]).expect("seed existing export");
    let response = [0x00, 0x7f, 0x80, 0xff];

    super::write_file_atomically(&path, &response).expect("write raw config response");

    assert_eq!(
        std::fs::read(path).expect("read raw config export"),
        response
    );
}

#[test]
fn custom_config_export_propagates_missing_parent_error() {
    let directory = tempfile::tempdir().expect("temporary export directory");
    let path = directory.path().join("missing").join("output.bin");

    let error = super::write_file_atomically(&path, &[9])
        .expect_err("missing output parent must be reported");

    assert_eq!(error.kind(), std::io::ErrorKind::NotFound);
}

#[test]
fn custom_config_export_persist_failure_preserves_directory_and_cleans_temp_file() {
    let parent = tempfile::tempdir().expect("temporary export parent");
    let destination = parent.path().join("destination");
    std::fs::create_dir(&destination).expect("create destination directory");
    let sentinel = destination.join("sentinel.txt");
    let original = b"keep this file";
    std::fs::write(&sentinel, original).expect("seed destination sentinel");

    let error = super::write_file_atomically(&destination, &[0xaa, 0xbb])
        .expect_err("persisting a file over a non-empty directory must fail");

    assert!(
        matches!(
            error.kind(),
            std::io::ErrorKind::IsADirectory
                | std::io::ErrorKind::AlreadyExists
                | std::io::ErrorKind::PermissionDenied
        ),
        "unexpected persist error: {error}"
    );
    assert_eq!(
        std::fs::read(&sentinel).expect("read destination sentinel"),
        original
    );
    let parent_entries: Vec<_> = std::fs::read_dir(parent.path())
        .expect("list export parent")
        .map(|entry| entry.expect("parent entry").file_name())
        .collect();
    assert_eq!(parent_entries, [std::ffi::OsString::from("destination")]);
}

#[cfg(unix)]
#[test]
fn custom_config_export_replaces_a_symlink_without_changing_its_target() {
    let directory = tempfile::tempdir().expect("temporary export directory");
    let target = directory.path().join("target.bin");
    let path = directory.path().join("custom-config.bin");
    let original = [0x10, 0x20, 0x30];
    let response = [0xaa, 0xbb];
    std::fs::write(&target, original).expect("seed symlink target");
    std::os::unix::fs::symlink(&target, &path).expect("create export symlink");

    super::write_file_atomically(&path, &response).expect("replace symlink path");

    assert_eq!(std::fs::read(&path).expect("read exported bytes"), response);
    assert_eq!(
        std::fs::read(&target).expect("read original target"),
        original
    );
    assert!(
        !std::fs::symlink_metadata(path)
            .expect("inspect replaced export")
            .file_type()
            .is_symlink()
    );
}

#[test]
fn custom_config_export_replaces_a_hardlink_without_changing_its_sibling() {
    let directory = tempfile::tempdir().expect("temporary export directory");
    let original_path = directory.path().join("original.bin");
    let export_path = directory.path().join("custom-config.bin");
    let original = [0x10, 0x20, 0x30];
    let response = [0xaa, 0xbb];
    std::fs::write(&original_path, original).expect("seed hardlink target");
    std::fs::hard_link(&original_path, &export_path).expect("create export hardlink");

    super::write_file_atomically(&export_path, &response).expect("replace hardlink path");

    assert_eq!(
        std::fs::read(&export_path).expect("read exported bytes"),
        response
    );
    assert_eq!(
        std::fs::read(original_path).expect("read original hardlink sibling"),
        original
    );
}

#[test]
fn firmware_imu_outcome_distinguishes_ram_acceptance_from_store_ack() {
    use crate::deploy::ImuAction;
    use crate::package_transport::FirmwareImuSettings;

    let settings = FirmwareImuSettings::new(0.2, 0.0, 0.1);
    assert_eq!(super::firmware_imu_outcome(ImuAction::Read), "read only");
    assert_eq!(
        super::firmware_imu_outcome(ImuAction::SetLive(settings)),
        "accepted in RAM"
    );
    assert_eq!(
        super::firmware_imu_outcome(ImuAction::Store(settings)),
        "store request acknowledged; live readback matches"
    );
}

#[test]
fn parse_args_maps_serial_port_and_usb_flags_and_rejects_ble_conflicts() {
    let Command::PackageInstall(install_port) = parse_args([
        "cargo-vescpkg",
        "package-install",
        "foo.vescpkg",
        "--port",
        "/dev/cu.usbmodem303",
    ])
    .expect("package-install with --port") else {
        panic!("expected PackageInstall");
    };
    assert_eq!(
        install_port
            .device
            .try_into_target()
            .expect("valid install port"),
        vescpkg_client::DeviceTarget::SerialPort("/dev/cu.usbmodem303".to_owned())
    );

    let Command::Deploy(deploy_usb) = parse_args([
        "cargo-vescpkg",
        "deploy",
        "-p",
        "vesc-example-echo",
        "--usb",
    ])
    .expect("deploy with --usb") else {
        panic!("expected Deploy");
    };
    assert_eq!(
        deploy_usb
            .device
            .try_into_target()
            .expect("valid deploy USB"),
        vescpkg_client::DeviceTarget::Usb
    );

    for conflicting in [
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--port",
            "/dev/cu.usbmodem303",
            "--usb",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--port",
            "/dev/cu.usbmodem303",
            "--device",
            "VESC",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--port",
            "/dev/cu.usbmodem303",
            "--address",
            "AA:BB",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--usb",
            "--device",
            "VESC",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--usb",
            "--address",
            "AA:BB",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--device",
            "VESC",
            "--usb",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--device",
            "VESC",
            "--port",
            "/dev/ttyUSB0",
        ],
        vec![
            "cargo-vescpkg",
            "device",
            "firmware",
            "identity",
            "--address",
            "AA:BB",
            "--port",
            "/dev/ttyUSB0",
        ],
    ] {
        assert_eq!(
            parse_args(conflicting)
                .expect_err("serial selectors conflict with each other and BLE selectors")
                .kind(),
            clap::error::ErrorKind::ArgumentConflict
        );
    }
    assert_eq!(
        format_target_summary(&vescpkg_client::DeviceTarget::SerialPort(
            "/dev/cu.usbmodem303".to_owned()
        )),
        "port=/dev/cu.usbmodem303"
    );
    assert_eq!(
        format_target_summary(&vescpkg_client::DeviceTarget::Usb),
        "transport=usb"
    );
    assert_eq!(
        format_target_summary(&vescpkg_client::DeviceTarget::Ble(
            vescpkg_client::BleSelector::Name("Floatwheel PintV".to_owned())
        )),
        "device=Floatwheel PintV"
    );
    assert_eq!(
        format_target_summary(&vescpkg_client::DeviceTarget::Ble(
            vescpkg_client::BleSelector::Address("AA:BB:CC:DD:EE:FF".to_owned())
        )),
        "address=AA:BB:CC:DD:EE:FF"
    );
    assert_eq!(
        format_target_summary(&vescpkg_client::DeviceTarget::Ble(
            vescpkg_client::BleSelector::NameAndAddress {
                name: "Floatwheel PintV".to_owned(),
                address: "AA:BB:CC:DD:EE:FF".to_owned(),
            }
        )),
        "device=Floatwheel PintV address=AA:BB:CC:DD:EE:FF"
    );
}

fn format_target_summary(target: &vescpkg_client::DeviceTarget) -> String {
    if let Some(port) = target.serial_port_path() {
        format!("port={port}")
    } else if target.is_usb_auto() {
        "transport=usb".to_owned()
    } else if let (Some(name), Some(address)) = (target.ble_name(), target.address()) {
        format!("device={name} address={address}")
    } else if let Some(address) = target.address() {
        format!("address={address}")
    } else if let Some(name) = target.ble_name() {
        format!("device={name}")
    } else {
        format!(
            "device={} service={}",
            target.device_name_hint(),
            target.service_name_hint()
        )
    }
}
