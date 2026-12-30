//! Layer 4 example: opt-in Rust `alloc` backed by VESC's firmware allocator.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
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

extern crate alloc;

use alloc::vec::Vec;

use vescpkg_rs::prelude::*;

struct AllocPackage;
struct AllocAppData;

impl VescPackage for AllocPackage {
    type State = ();

    fn start(start: PackageStart<'_>) -> Result<StatefulPackageStart<'_, ()>, PackageStartError> {
        let mut started = start.install_stateless()?;
        started.register_app_data::<AllocAppData>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(AllocPackage, app_data = AllocAppData);

impl AppDataHandler for AllocAppData {
    type State = ();

    fn handle(
        _context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let bytes = packet.as_bytes();
        if bytes.is_empty() {
            return;
        }
        let reversed = reverse_on_heap(bytes);
        let _ = reply.write(&reversed);
    }
}

fn reverse_on_heap(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len());
    out.extend(bytes.iter().rev().copied());
    out
}

#[cfg(test)]
mod tests {
    use super::AllocPackage;
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn app_data_allocates_and_reverses_payload() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<AllocPackage>().expect("start alloc");

        let reply = pkg
            .dispatch_app_data(&[1, 2, 3, 4])
            .expect("dispatch app data");
        assert_eq!(reply.as_bytes(), Some(&[4, 3, 2, 1][..]));
        assert_eq!(pkg.dispatch_app_data(&[]).expect("empty").as_bytes(), None);
        assert!(pkg.stop());
    }
}
