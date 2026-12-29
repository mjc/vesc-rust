//! BLE loopback VESC package payload.
//!
//! This crate is the Cargo-owned package program. Generic loader, lifecycle, and firmware
//! wrapper code lives in `vescpkg-rs`.
//!
//! Device builds must stay `no_std` and must not link `alloc` or `std`.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
// An embedded package cannot unwind or print a useful panic report. Keep
// explicit crash shortcuts out of the production entrypoint and its modules.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

mod app_data;
pub mod audio;
pub mod clock;
pub mod config;
pub mod custom_data;
pub mod display;
pub mod extensions;
pub mod sync;
pub mod threads;

use vesc_protocol::ble_loopback::MAX_LOOPBACK_FRAME_BYTES;
pub use vesc_protocol::{Frame as ProtocolFrame, WireCommand, WireVersion};
use vescpkg_rs::AppDataReplyBuffer;
use vescpkg_rs::prelude::*;

struct LoopbackPackage;

impl VescPackage for LoopbackPackage {
    type Shared = ();
    type Imu = ();
    type AppData = app_data::LoopbackAppData;
    type AppDataReply = AppDataReplyBuffer<MAX_LOOPBACK_FRAME_BYTES>;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(());
        payload.write_app_data(app_data::LoopbackAppData);
        Ok(())
    }

    fn start(ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        threads::register(ctx)?;
        extensions::register(ctx)
    }
}

vescpkg_rs::vesc_package!(LoopbackPackage);

#[cfg(test)]
mod tests {
    use super::extensions;
    use vescpkg_rs::PackageStopDisposition;
    use vescpkg_rs::test_support::FirmwareTest;

    #[test]
    fn rust_add_stays_a_plain_integer_function() {
        assert_eq!(extensions::rust_add(1, 2), 3);
        assert_eq!(extensions::rust_add(-8, 11), 3);
    }

    #[test]
    fn package_start_runs_the_device_loopback_entrypoint_path() {
        let firmware = FirmwareTest::new();
        let package = firmware
            .start_package::<super::LoopbackPackage>()
            .expect("start loopback package");

        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn loopback_start_returns_ok_without_duplicate_app_data_claim() {
        let firmware = FirmwareTest::new();
        let package = firmware
            .start_package::<super::LoopbackPackage>()
            .expect("start loopback");

        assert_eq!(firmware.registered_extension_count(), 2);
        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }
}
