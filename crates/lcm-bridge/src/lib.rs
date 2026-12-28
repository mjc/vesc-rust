//! BLE-to-UART bridge and buffered OTA sender VESC package for the HK32F030M LCM.
//!
//! Takes over the controller's external UART (`HW_UART_DEV`, `USART3` on
//! Floatwheel `ADV200`) at 115200 8N1 full-duplex while leaving the internal
//! nRF BLE link (`HW_UART_P_DEV`, `UART4`) untouched.
//!
//! Host commands over `COMM_CUSTOM_APP_DATA`:
//! - `0x01`: Bridge status + latest valid VESC frame from LCM
//! - `0x02 <bytes...>`: Queue up to 160 raw bytes for TX on the LCM UART
//! - `0x03`: Drain up to 192 unread raw RX bytes from the LCM UART
//! - `0x04`: Reset bridge counters and clear RX/TX buffers
//! - `0x10 [slot: u8, version: u32 LE]`: Begin loading a 4 KiB packaged slot
//! - `0x11 [page: u8 (0..32), 128 B page]`: Upload one 128-byte page of the slot
//! - `0x12 [crc16_be: 2 B]`: Verify all 32 pages + CRC-16 and arm local UART OTA
//! - `0x13`: Query OTA progress (`[0x13, state, slot, pages_sent, req_slot, req_page, req_ver(4), confirm_ver(4)]`)

#![no_std]
#![deny(warnings, clippy::pedantic)]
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

#[cfg(test)]
extern crate std;

mod ota;
mod protocol;
mod ring;
mod state;

use core::time::Duration;

use lcm_protocol::recovery::RESPONSE_LEN;
use vescpkg_rs::prelude::*;
use vescpkg_rs::{BaudRate, UartDuplexMode, UartSession};

pub use protocol::{
    CMD_DRAIN_RX, CMD_OTA_ARM, CMD_OTA_BEGIN, CMD_OTA_PAGE, CMD_OTA_STATUS, CMD_RESET,
    CMD_SEND_RAW, CMD_STATUS, MAX_CAPTURED_FRAME, MAX_REPLY_LEN, MAX_TX_CHUNK, OtaState,
    RX_RING_CAP, UartStatus, handle_command,
};
pub use state::BridgeState;

const UART_BAUD_RATE: u32 = 115_200;
const UART_RX_CHUNK_LEN: usize = 64;
const WORKER_STACK_BYTES: usize = 2_048;
const UNAVAILABLE_POLL_INTERVAL: Duration = Duration::from_millis(50);
const IDLE_POLL_INTERVAL: Duration = Duration::from_millis(5);
const OTA_POLL_INTERVAL: Duration = Duration::from_millis(2);

/// Worker owning `HW_UART_DEV` (`USART3` on `ADV200`) at 115200 8N1.
pub struct LcmBridgeWorker {
    uart: Option<UartSession>,
}

impl LcmBridgeWorker {
    fn read_uart_chunk(uart: &mut UartSession, out: &mut [u8; UART_RX_CHUNK_LEN]) -> usize {
        let mut count = 0_usize;
        for slot in out {
            match uart.read() {
                Ok(Some(byte)) => {
                    *slot = byte;
                    count = count.saturating_add(1);
                }
                Ok(None) | Err(_) => break,
            }
        }
        count
    }

    fn write_uart_and_count(
        uart: &mut UartSession,
        ctx: &mut ThreadContext<BridgeState>,
        bytes: &[u8],
    ) {
        if let Ok(written) = uart.write(bytes) {
            let _ = ctx.with_state_mut(|state| {
                state.record_tx_bytes(written);
            });
        }
    }
}

impl Worker for LcmBridgeWorker {
    type State = BridgeState;

    fn start(ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        let baud = BaudRate::try_new(UART_BAUD_RATE).ok()?;
        let (uart, status) = match ctx
            .firmware()
            .uart()
            .take_over(baud, UartDuplexMode::FullDuplex)
        {
            Ok(session) => (Some(session), UartStatus::Ready),
            Err(err) => (None, UartStatus::from_error(err)),
        };
        let _ = ctx.with_state_mut(|state| {
            state.set_uart_status(status);
        });
        Some(Self { uart })
    }

    fn step(&mut self, ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        let Some(uart) = self.uart.as_mut() else {
            return Some(UNAVAILABLE_POLL_INTERVAL);
        };

        let mut rx_chunk = [0_u8; UART_RX_CHUNK_LEN];
        let rx_n = Self::read_uart_chunk(uart, &mut rx_chunk);

        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let mut tx_chunk = [0_u8; MAX_TX_CHUNK];
        let (send_ota, tx_n, ota_active) = ctx.with_state_mut(|state| {
            let mut should_send_ota = false;
            if let Some(bytes) = rx_chunk.get(..rx_n) {
                for &byte in bytes {
                    if state.push_rx_byte(byte, &mut ota_reply) {
                        should_send_ota = true;
                    }
                }
            }
            let pending = state.take_pending_tx(&mut tx_chunk);
            (should_send_ota, pending, state.is_ota_active())
        })?;

        if send_ota {
            Self::write_uart_and_count(uart, ctx, &ota_reply);
        }
        if tx_n > 0
            && let Some(bytes) = tx_chunk.get(..tx_n)
        {
            Self::write_uart_and_count(uart, ctx, bytes);
        }

        Some(if ota_active {
            OTA_POLL_INTERVAL
        } else {
            IDLE_POLL_INTERVAL
        })
    }
}

struct LcmBridgeAppData;

impl AppDataHandler for LcmBridgeAppData {
    type State = BridgeState;

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let mut bytes = [0_u8; MAX_REPLY_LEN];
        let Some(len) =
            context.with_state_mut(|state| handle_command(state, packet.as_bytes(), &mut bytes))
        else {
            return;
        };
        let _ = reply.write_prefix(&bytes, len);
    }
}

/// VESC package entrypoint for the LCM BLE-to-UART bridge.
pub struct LcmBridgePackage;

impl VescPackage for LcmBridgePackage {
    type State = BridgeState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut started = start.install_runtime_state_in_place(BridgeState::init_in_place())?;
        started.spawn_threads([ThreadSpec::worker::<LcmBridgeWorker, WORKER_STACK_BYTES>(
            vescpkg_rs::thread_name!("LCM Bridge"),
        )])?;
        started.register_app_data::<LcmBridgeAppData>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(
    LcmBridgePackage,
    state = BridgeState,
    app_data = LcmBridgeAppData,
    library
);

#[cfg(test)]
mod tests {
    use super::*;
    use lcm_protocol::recovery::{
        CONFIRM_LEN, PAGE_SIZE, REQUEST_LEN, SLOT_SIZE,
    };
    use protocol::{DONE_PAGE_INDEX, FRAME_PREFIX, PAGES_PER_SLOT};
    use vesc_protocol::seal_short_frame;
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn captures_valid_short_vesc_frame_and_reports_status() {
        let mut state = BridgeState::new();
        state.set_uart_status(UartStatus::Ready);
        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let payload = [36_u8, 101, 24];
        let crc = lcm_protocol::crc(&payload).to_be_bytes();
        let frame = [
            0x02, 3, payload[0], payload[1], payload[2], crc[0], crc[1], 0x03,
        ];
        assert!(!state.push_rx_byte(0xff, &mut ota_reply));
        for b in frame {
            assert!(!state.push_rx_byte(b, &mut ota_reply));
        }

        let mut reply = [0_u8; MAX_REPLY_LEN];
        let len = handle_command(&mut state, &[CMD_STATUS], &mut reply).unwrap();
        assert_eq!(len, 15 + frame.len());
        assert_eq!(reply[0], CMD_STATUS);
        assert_eq!(reply[1], UartStatus::Ready as u8);
        assert_eq!(u32::from_le_bytes(reply[2..6].try_into().unwrap()), 9);
        assert_eq!(u32::from_le_bytes(reply[10..14].try_into().unwrap()), 1);
        assert_eq!(&reply[15..len], &frame);
    }

    #[test]
    fn drains_rx_bytes_and_handles_short_reply_buffers() {
        let mut state = BridgeState::new();
        let mut ota_reply = [0_u8; RESPONSE_LEN];
        for b in [0x11_u8, 0x22, 0x33] {
            assert!(!state.push_rx_byte(b, &mut ota_reply));
        }

        // Reply buffer too short for header must not drop buffered RX bytes.
        let mut tiny = [0_u8; 1];
        assert_eq!(handle_command(&mut state, &[CMD_DRAIN_RX], &mut tiny), None);

        let mut reply = [0_u8; MAX_REPLY_LEN];
        assert_eq!(
            handle_command(&mut state, &[CMD_DRAIN_RX], &mut reply),
            Some(5)
        );
        assert_eq!(&reply[..5], &[CMD_DRAIN_RX, 3, 0x11, 0x22, 0x33]);

        assert_eq!(
            handle_command(&mut state, &[CMD_DRAIN_RX], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_DRAIN_RX, 0]);
    }

    #[test]
    fn send_raw_reports_busy_and_invalid_lengths_with_0xff() {
        let mut state = BridgeState::new();
        let mut reply = [0_u8; MAX_REPLY_LEN];

        // Empty payload rejected.
        assert_eq!(
            handle_command(&mut state, &[CMD_SEND_RAW], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_SEND_RAW, 0xff]);

        // First valid chunk accepted, second while pending rejected.
        assert_eq!(
            handle_command(&mut state, &[CMD_SEND_RAW, 0xaa, 0xbb], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_SEND_RAW, 2]);
        assert_eq!(
            handle_command(&mut state, &[CMD_SEND_RAW, 0xcc], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_SEND_RAW, 0xff]);
    }

    #[test]
    fn buffered_ota_serves_page_and_completes_on_confirm() {
        let mut state = BridgeState::new();
        let mut reply = [0_u8; MAX_REPLY_LEN];
        let mut slot_img = [0xaa_u8; SLOT_SIZE];
        slot_img[0] = 0x11;
        slot_img[SLOT_SIZE - 1] = 0x99;

        // Begin slot 1, version 2
        let mut begin = [0_u8; 6];
        begin[0] = CMD_OTA_BEGIN;
        begin[1] = 1;
        begin[2..6].copy_from_slice(&2_u32.to_le_bytes());
        assert_eq!(handle_command(&mut state, &begin, &mut reply), Some(2));
        assert_eq!(&reply[..2], &[CMD_OTA_BEGIN, 0]);

        // Upload all 32 pages
        for page in 0..PAGES_PER_SLOT {
            let mut pkt = [0_u8; 2 + PAGE_SIZE];
            pkt[0] = CMD_OTA_PAGE;
            pkt[1] = u8::try_from(page).unwrap();
            pkt[2..].copy_from_slice(&slot_img[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]);
            assert_eq!(handle_command(&mut state, &pkt, &mut reply), Some(2));
            assert_eq!(&reply[..2], &[CMD_OTA_PAGE, u8::try_from(page).unwrap()]);
        }

        // Arm with CRC-16
        let crc = lcm_protocol::crc(&slot_img).to_be_bytes();
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_ARM, crc[0], crc[1]], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_ARM, 0]);

        // Simulate loader REQUEST for slot 1, page 31 (manifest), current version 1
        let mut req = [0_u8; REQUEST_LEN];
        req[2..7].copy_from_slice(&FRAME_PREFIX);
        req[7] = 1;
        req[8] = 31;
        req[9..13].copy_from_slice(&1_u32.to_le_bytes());
        assert!(seal_short_frame(&mut req));

        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let mut triggered = false;
        for b in req {
            if state.push_rx_byte(b, &mut ota_reply) {
                triggered = true;
            }
        }
        assert!(triggered);
        assert_eq!(ota_reply[0], vesc_protocol::SHORT_FRAME_START);
        assert_eq!(ota_reply[1], u8::try_from(RESPONSE_LEN - 5).unwrap());
        assert_eq!(&ota_reply[2..13], &req[2..13]);
        assert_eq!(
            &ota_reply[13..141],
            &slot_img[31 * PAGE_SIZE..32 * PAGE_SIZE]
        );
        assert_eq!(
            u16::from_be_bytes([ota_reply[173], ota_reply[174]]),
            lcm_protocol::crc(&ota_reply[2..173])
        );
        assert_eq!(ota_reply[175], vesc_protocol::SHORT_FRAME_END);

        // Simulate loader CONFIRM for slot 1, version 2
        let mut confirm = [0_u8; CONFIRM_LEN];
        confirm[2..7].copy_from_slice(&FRAME_PREFIX);
        confirm[7] = 1;
        confirm[8] = DONE_PAGE_INDEX;
        confirm[9..13].copy_from_slice(&2_u32.to_le_bytes());
        assert!(seal_short_frame(&mut confirm));
        for b in confirm {
            assert!(!state.push_rx_byte(b, &mut ota_reply));
        }

        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_STATUS], &mut reply),
            Some(14)
        );
        assert_eq!(reply[1], OtaState::Done as u8);
        assert_eq!(reply[2], 1);
        assert_eq!(reply[3], 1);
        assert_eq!(u32::from_le_bytes(reply[10..14].try_into().unwrap()), 2);
    }

    #[test]
    fn ota_command_wire_error_codes_match_protocol() {
        let mut state = BridgeState::new();
        let mut reply = [0_u8; MAX_REPLY_LEN];

        // Bad slot / zero version -> [0x10, 1]
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_BEGIN, 2, 1, 0, 0, 0], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_BEGIN, 1]);
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_BEGIN, 0, 0, 0, 0, 0], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_BEGIN, 1]);

        // Page while idle -> [0x11, 0xff]; arm while idle -> [0x12, 1]
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_PAGE, 0, 0xaa], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_PAGE, 0xff]);
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_ARM, 0, 0], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_ARM, 1]);

        // Begin loading, wrong page length -> 0xfe, bad page index -> 0xff, missing pages -> 2
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_BEGIN, 0, 1, 0, 0, 0], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_BEGIN, 0]);
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_PAGE, 0, 0xaa], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_PAGE, 0xfe]);
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_PAGE, 32], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_PAGE, 0xff]);
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_ARM, 0, 0], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_ARM, 2]);

        // Fill all pages then send wrong CRC -> 3
        let img = [0x55_u8; SLOT_SIZE];
        for page in 0..PAGES_PER_SLOT {
            let mut pkt = [0_u8; 2 + PAGE_SIZE];
            pkt[0] = CMD_OTA_PAGE;
            pkt[1] = u8::try_from(page).unwrap();
            pkt[2..].copy_from_slice(&img[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]);
            assert_eq!(handle_command(&mut state, &pkt, &mut reply), Some(2));
        }
        let bad_crc = (lcm_protocol::crc(&img) ^ 0x00ff).to_be_bytes();
        assert_eq!(
            handle_command(
                &mut state,
                &[CMD_OTA_ARM, bad_crc[0], bad_crc[1]],
                &mut reply
            ),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_ARM, 3]);
    }

    #[test]
    fn queues_tx_bytes_and_runs_in_firmware_test() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<LcmBridgePackage>().unwrap();

        let ack = pkg
            .dispatch_app_data(&[CMD_SEND_RAW, 0x02, 0x01, 0xaa])
            .unwrap();
        assert_eq!(ack.as_bytes(), Some(&[CMD_SEND_RAW, 3][..]));

        let reset = pkg.dispatch_app_data(&[CMD_RESET]).unwrap();
        assert_eq!(reset.as_bytes(), Some(&[CMD_RESET, 0][..]));
        assert!(pkg.stop());
    }
}
