//! Layer 1 example: stateless VESC package with an app-data handler.
//!
//! Demonstrates the minimal modern package shape: [`VescPackage`] with
//! `State = ()`, [`vescpkg_rs::vesc_package!`], [`AppDataHandler`], and
//! host-side testing with `FirmwareTest`.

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

use vescpkg_rs::prelude::*;

const CMD_PING: u8 = 0;
const CMD_ECHO: u8 = 1;
const CMD_UPTIME_MS: u8 = 2;

struct EchoPackage;
struct EchoAppData;

impl VescPackage for EchoPackage {
    type State = ();

    fn start(start: PackageStart<'_>) -> Result<StatefulPackageStart<'_, ()>, PackageStartError> {
        let mut started = start.install_stateless()?;
        started.register_app_data::<EchoAppData>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(EchoPackage, app_data = EchoAppData);

impl AppDataHandler for EchoAppData {
    type State = ();

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let bytes = packet.as_bytes();
        match bytes {
            [CMD_PING] => {
                let _ = reply.write(&[CMD_PING]);
            }
            [CMD_ECHO, ..] => {
                let _ = reply.write(bytes);
            }
            [CMD_UPTIME_MS] => {
                let uptime_ms = context.firmware().clock().now().since_wrap().as_millis();
                let [b0, b1, b2, b3] = uptime_ms.to_le_bytes();
                let _ = reply.write(&[CMD_UPTIME_MS, b0, b1, b2, b3]);
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{CMD_ECHO, CMD_PING, CMD_UPTIME_MS, EchoPackage};
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn ping_echo_and_uptime_round_trip_through_app_data() {
        let fw = FirmwareTest::new();
        fw.set_clock_ticks(12_340);
        let pkg = fw.start_package::<EchoPackage>().expect("start echo");

        assert!(pkg.is_state_installed());
        assert_eq!(
            pkg.dispatch_app_data(&[CMD_PING]).expect("ping").as_bytes(),
            Some(&[CMD_PING][..])
        );
        assert_eq!(
            pkg.dispatch_app_data(&[CMD_ECHO, 9, 8, 7])
                .expect("echo")
                .as_bytes(),
            Some(&[CMD_ECHO, 9, 8, 7][..])
        );

        let expected_ms = 1_234_u32.to_le_bytes();
        assert_eq!(
            pkg.dispatch_app_data(&[CMD_UPTIME_MS])
                .expect("uptime")
                .as_bytes(),
            Some(
                &[
                    CMD_UPTIME_MS,
                    expected_ms[0],
                    expected_ms[1],
                    expected_ms[2],
                    expected_ms[3],
                ][..]
            )
        );
        assert_eq!(
            pkg.dispatch_app_data(&[99]).expect("unknown").as_bytes(),
            None
        );
        assert!(pkg.stop());
    }
}
