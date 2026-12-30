use super::package_extension_descriptors;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{LispValue, PackageStopDisposition};

#[test]
fn extension_table_lists_official_float_out_boy_loader_extensions() {
    let mut descriptors = package_extension_descriptors().into_iter();
    let names = [
        vescpkg_rs::extension_name!("ext-set-fw-version"),
        vescpkg_rs::extension_name!("ext-bms"),
    ];
    assert_eq!(descriptors.len(), names.len());
    assert_eq!(
        descriptors
            .next()
            .map(vescpkg_rs::ExtensionDescriptor::name),
        Some(names[0])
    );
    assert_eq!(
        descriptors
            .next()
            .map(vescpkg_rs::ExtensionDescriptor::name),
        Some(names[1])
    );
    assert!(descriptors.next().is_none());
}

#[test]
fn package_lifecycle_registers_official_float_out_boy_loader_extensions() {
    let names = [
        vescpkg_rs::extension_name!("ext-set-fw-version"),
        vescpkg_rs::extension_name!("ext-bms"),
    ];
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("install state and register extensions");

    assert_eq!(firmware.registered_extension_count(), names.len());
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}

#[test]
fn registered_loader_extensions_dispatch_through_float_out_boy_package() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("Float Out Boy package must start in host tests");

    assert_eq!(firmware.registered_extension_count(), 2);
    assert_eq!(
        package.dispatch_extension(
            "ext-set-fw-version",
            &[LispValue::from_i32(6), LispValue::from_i32(5)],
        ),
        Some(LispValue::true_value())
    );
    assert_eq!(
        package.dispatch_extension(
            "ext-set-fw-version",
            &[
                LispValue::from_i32(6),
                LispValue::from_i32(6),
                LispValue::from_i32(0),
            ],
        ),
        Some(LispValue::true_value())
    );
    assert_eq!(package.dispatch_extension("ext-unknown", &[]), None);
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}
