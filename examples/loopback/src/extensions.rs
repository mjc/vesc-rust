//! POC-specific `LispBM` extensions for the BLE loopback package.
//!
//! `official_ext_test` ports VESC's official
//! [`c_libs/examples/extension`](https://github.com/vedderb/vesc_pkg/blob/ddf1e162d5b7d01d848263af317cc7f8f14c0d14/c_libs/examples/extension/code.c)
//! callback through the typed SDK surface.

use vescpkg_rs::NoSlowIo;
use vescpkg_rs::prelude::*;

/// `LispBM` extension name registered on device (`ext-rust-probe-diag-v4`).
const EXT_RUST_PROBE_DIAG_NAME: ExtensionName =
    vescpkg_rs::extension_name!("ext-rust-probe-diag-v4");
const EXT_TEST_NAME: ExtensionName = vescpkg_rs::extension_name!("ext-test");

/// Extension names exported by this loopback example package.
pub const PACKAGE_EXTENSION_NAMES: [ExtensionName; 2] = [EXT_RUST_PROBE_DIAG_NAME, EXT_TEST_NAME];

struct RustProbeDiag;

impl LbmExtension<()> for RustProbeDiag {
    fn call(_shared: &(), _args: LispArgs<'_>, _lock: &mut NoSlowIo) -> LispValue {
        LispValue::from(42_i16)
    }
}

/// Port of the official `c_libs/examples/extension` `LispBM` callback.
struct OfficialExtTest;

impl LbmExtension<()> for OfficialExtTest {
    fn call(_shared: &(), args: LispArgs<'_>, _lock: &mut NoSlowIo) -> LispValue {
        args.extract::<(i32,)>()
            .and_then(|(value,)| value.checked_mul(3))
            .and_then(|value| LispValue::try_from_immediate_i28(value).ok())
            .unwrap_or_else(LispValue::error_value)
    }
}

/// Register the package's `LispBM` extensions during startup.
///
/// # Errors
///
/// Returns [`PackageStartError`] when firmware rejects an extension.
pub fn register<P: VescPackage<Shared = ()>>(
    ctx: &mut PackageStartContext<'_, P>,
) -> Result<(), PackageStartError> {
    ctx.register_extension::<RustProbeDiag>(EXT_RUST_PROBE_DIAG_NAME)?;
    ctx.register_extension::<OfficialExtTest>(EXT_TEST_NAME)
}

#[cfg(test)]
pub(crate) fn rust_add(a: i32, b: i32) -> i32 {
    a + b
}

#[cfg(all(test, feature = "test-support"))]
fn rust_add_extension_value() -> LispValue {
    LispValue::from(i16::try_from(rust_add(20, 22)).expect("42 fits in i16"))
}

#[cfg(all(test, feature = "test-support"))]
mod tests {
    use super::{
        EXT_RUST_PROBE_DIAG_NAME, EXT_TEST_NAME, OfficialExtTest, PACKAGE_EXTENSION_NAMES,
        RustProbeDiag, rust_add_extension_value,
    };
    use crate::LoopbackPackage;
    use vescpkg_rs::prelude::*;
    use vescpkg_rs::test_support::FirmwareTest;

    #[test]
    fn package_extension_table_lists_the_device_probe_descriptor() {
        assert_eq!(PACKAGE_EXTENSION_NAMES[0], EXT_RUST_PROBE_DIAG_NAME);
    }

    #[test]
    fn package_start_registers_extension_descriptor_table() {
        let firmware = FirmwareTest::new();
        let package = firmware
            .start_package::<LoopbackPackage>()
            .expect("start loopback package");

        assert_eq!(firmware.registered_extension_count(), 2);
        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn package_extension_table_lists_every_rust_owned_extension() {
        assert_eq!(
            PACKAGE_EXTENSION_NAMES,
            [EXT_RUST_PROBE_DIAG_NAME, EXT_TEST_NAME]
        );
        assert!(
            PACKAGE_EXTENSION_NAMES
                .iter()
                .all(|name| name.as_str().starts_with("ext-"))
        );
    }

    #[test]
    fn rust_add_extension_returns_a_constant_encoded_probe_value() {
        assert_eq!(rust_add_extension_value(), LispValue::try_from(42).unwrap());
    }

    #[test]
    fn rust_probe_diag_ignores_lisp_arguments() {
        let firmware = FirmwareTest::new();
        let package = firmware
            .start_package::<LoopbackPackage>()
            .expect("start loopback package");

        assert_eq!(
            package.call_extension::<RustProbeDiag>(&[]),
            LispValue::try_from(42).unwrap()
        );
        assert_eq!(
            package.call_extension::<RustProbeDiag>(&[LispValue::try_from(7).unwrap()]),
            LispValue::try_from(42).unwrap()
        );
        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn official_extension_rejects_wrong_arity_with_canonical_error() {
        let firmware = FirmwareTest::new();
        let package = firmware
            .start_package::<LoopbackPackage>()
            .expect("start loopback package");

        assert_eq!(
            package.call_extension::<OfficialExtTest>(&[]),
            LispValue::error_value()
        );
        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }
}
