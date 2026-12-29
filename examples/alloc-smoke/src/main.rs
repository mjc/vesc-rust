//! Target package proving ordinary Rust `alloc` use can run on the VESC allocator.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings)]
#![forbid(unsafe_code)]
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

extern crate alloc;

use alloc::vec::Vec;

use vesc_protocol::ble_loopback::{LoopbackError, MAX_LOOPBACK_FRAME_BYTES, handle_loopback_frame};
use vescpkg_rs::AppDataReplyBuffer;
use vescpkg_rs::prelude::*;

const ALLOC_SMOKE_CANDIDATES: usize = 5;

struct AllocSmokePackage;
struct AllocSmokeAppData;

impl VescPackage for AllocSmokePackage {
    type Shared = ();
    type Imu = ();
    type AppData = AllocSmokeAppData;
    type AppDataReply = AppDataReplyBuffer<MAX_LOOPBACK_FRAME_BYTES>;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(());
        payload.write_app_data(AllocSmokeAppData);
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

vescpkg_rs::vesc_package!(AllocSmokePackage);

impl AppDataHandler<()> for AllocSmokeAppData {
    fn handle(
        &mut self,
        _shared: &(),
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) {
        let now_ms = u64::from(fw.clock().now().since_wrap().as_millis());
        let Ok((bytes, response_len)) = alloc_smoke_loopback(packet.as_bytes(), now_ms) else {
            return;
        };
        let Some(response) = bytes.get(..response_len) else {
            return;
        };
        let _ = reply.write_bytes(response);
    }
}

fn alloc_smoke_loopback(
    packet: &[u8],
    now_ms: u64,
) -> Result<([u8; MAX_LOOPBACK_FRAME_BYTES], usize), LoopbackError> {
    let (response, response_len) = handle_loopback_frame(packet, now_ms)?;
    let response = response
        .get(..response_len)
        .ok_or(LoopbackError::BufferTooShort {
            len: response.len(),
            required: response_len,
        })?;
    let mut candidates = Vec::with_capacity(ALLOC_SMOKE_CANDIDATES);
    for _ in 0..ALLOC_SMOKE_CANDIDATES {
        candidates.push(response.to_vec());
    }

    let selected = candidates.first().map(Vec::as_slice).unwrap_or_default();
    let mut output = [0_u8; MAX_LOOPBACK_FRAME_BYTES];
    for (destination, source) in output.iter_mut().zip(selected) {
        *destination = *source;
    }
    Ok((output, selected.len()))
}

#[cfg(test)]
mod tests {
    use vescpkg_rs::PackageStopDisposition;
    use vescpkg_rs::test_support::{FirmwareTest, TestPackage};

    #[test]
    fn alloc_smoke_loopback_allocates_and_preserves_echo() {
        let request = [1, 2, 2, 9, 8];
        let (response, response_len) = super::alloc_smoke_loopback(&request, 0).expect("loopback");
        assert_eq!(&response[..response_len], &[1, 2, 2, 9, 8]);
    }

    #[test]
    fn package_start_runs_alloc_smoke_and_handles_app_data() {
        let firmware = FirmwareTest::new();
        let package =
            TestPackage::<super::AllocSmokePackage>::start(&firmware).expect("start alloc-smoke");

        let reply = package
            .dispatch_app_data(&[1, 2, 2, 9, 8])
            .expect("dispatch app data");
        assert_eq!(reply.as_bytes(), Some(&[1, 2, 2, 9, 8][..]));
        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }
}
