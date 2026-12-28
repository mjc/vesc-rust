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
use state::TxAction;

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
        let mut tx_buf = [0_u8; RESPONSE_LEN];

        let mut rx_offset = 0_usize;
        let rx_slice = rx_chunk.get(..rx_n).unwrap_or(&[]);
        while rx_offset < rx_n {
            let action = ctx.with_state_mut(|state| {
                state.process_rx_until_action(rx_slice, &mut rx_offset, &mut tx_buf)
            })?;
            match action {
                TxAction::Recovery { generation } => {
                    if let Ok(written) = uart.write(&tx_buf) {
                        let _ = ctx.with_state_mut(|state| {
                            state.record_recovery_sent(generation, written);
                        });
                    }
                }
                TxAction::None | TxAction::Raw { .. } => {}
            }
        }

        let (raw_action, ota_active) = ctx.with_state_mut(|state| {
            (
                state.take_pending_tx_action(&mut tx_buf),
                state.is_ota_active(),
            )
        })?;
        match raw_action {
            TxAction::Raw { len } => {
                if let Some(bytes) = tx_buf.get(..usize::from(len.get())) {
                    Self::write_uart_and_count(uart, ctx, bytes);
                }
            }
            TxAction::None | TxAction::Recovery { .. } => {}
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
        let _ = reply.write_with_scratch::<MAX_REPLY_LEN>(|bytes| {
            context.with_state_mut(|state| handle_command(state, packet.as_bytes(), bytes))
        });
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
    use lcm_protocol::recovery::PAGES_PER_SLOT;
    use lcm_protocol::recovery::{
        CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_PREFIX, PAGE_SIZE, REQUEST_LEN, SLOT_SIZE,
    };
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

    #[test]
    fn golden_vectors_for_all_eight_commands_with_stale_scratch() {
        let mut state = BridgeState::new();
        state.set_uart_status(UartStatus::Ready);
        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let payload = [36_u8, 101, 24];
        let frame_crc = lcm_protocol::crc(&payload).to_be_bytes();
        let frame = [
            0x02,
            3,
            payload[0],
            payload[1],
            payload[2],
            frame_crc[0],
            frame_crc[1],
            0x03,
        ];
        for b in frame {
            assert!(!state.push_rx_byte(b, &mut ota_reply));
        }
        state.record_tx_bytes(0x12);

        // Helper always pre-fills scratch with 0xa5 to catch uninitialized bytes.
        let run = |s: &mut BridgeState, cmd: &[u8]| -> std::vec::Vec<u8> {
            let mut scratch = [0xa5_u8; MAX_REPLY_LEN];
            let len = handle_command(s, cmd, &mut scratch).expect("expected reply");
            scratch[..len].to_vec()
        };

        // 0x01 STATUS
        assert_eq!(
            run(&mut state, &[CMD_STATUS]),
            [
                CMD_STATUS,
                UartStatus::Ready.id(),
                8,
                0,
                0,
                0,
                0x12,
                0,
                0,
                0,
                1,
                0,
                0,
                0,
                8,
                frame[0],
                frame[1],
                frame[2],
                frame[3],
                frame[4],
                frame[5],
                frame[6],
                frame[7],
            ]
        );

        // 0x02 SEND_RAW
        assert_eq!(
            run(&mut state, &[CMD_SEND_RAW, 0xde, 0xad]),
            [CMD_SEND_RAW, 2]
        );

        // 0x03 DRAIN_RX
        let mut expected_drain = std::vec![CMD_DRAIN_RX, 8];
        expected_drain.extend_from_slice(&frame);
        assert_eq!(run(&mut state, &[CMD_DRAIN_RX]), expected_drain);

        // 0x04 RESET
        assert_eq!(run(&mut state, &[CMD_RESET]), [CMD_RESET, 0]);

        // 0x10 OTA_BEGIN (slot 1, version 0x0403_0201)
        assert_eq!(
            run(&mut state, &[CMD_OTA_BEGIN, 1, 1, 2, 3, 4]),
            [CMD_OTA_BEGIN, 0]
        );

        // 0x11 OTA_PAGE (page 0..32)
        let img = [0x33_u8; SLOT_SIZE];
        for page in 0..PAGES_PER_SLOT {
            let mut pkt = [0_u8; 2 + PAGE_SIZE];
            pkt[0] = CMD_OTA_PAGE;
            pkt[1] = u8::try_from(page).unwrap();
            pkt[2..].copy_from_slice(&img[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]);
            assert_eq!(run(&mut state, &pkt), [CMD_OTA_PAGE, pkt[1]]);
        }

        // 0x12 OTA_ARM
        let crc = lcm_protocol::crc(&img).to_be_bytes();
        assert_eq!(
            run(&mut state, &[CMD_OTA_ARM, crc[0], crc[1]]),
            [CMD_OTA_ARM, 0]
        );

        // 0x13 OTA_STATUS (exact 14 bytes, no prior loader request -> 0xff/0xff/0)
        assert_eq!(
            run(&mut state, &[CMD_OTA_STATUS]),
            [
                CMD_OTA_STATUS,
                OtaState::Armed.id(),
                1,
                0,
                0xff,
                0xff,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            ]
        );
    }

    #[test]
    fn short_reply_buffer_preflights_without_mutating_state() {
        let mut state = BridgeState::new();
        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let mut reply = [0_u8; MAX_REPLY_LEN];

        // Seed RX bytes and counters.
        for b in [0x01_u8, 0x02, 0x03] {
            assert!(!state.push_rx_byte(b, &mut ota_reply));
        }

        let mut tiny1 = [0xa5_u8; 1];

        // RESET must not clear counters or RX ring.
        assert_eq!(handle_command(&mut state, &[CMD_RESET], &mut tiny1), None);
        assert_eq!(state.status_snapshot().rx_bytes, 3);

        // SEND_RAW must not enqueue pending TX.
        assert_eq!(
            handle_command(&mut state, &[CMD_SEND_RAW, 0xaa], &mut tiny1),
            None
        );
        let mut tx = [0_u8; MAX_TX_CHUNK];
        assert_eq!(state.take_pending_tx(&mut tx), 0);

        // DRAIN_RX must not drain bytes.
        assert_eq!(
            handle_command(&mut state, &[CMD_DRAIN_RX], &mut tiny1),
            None
        );

        // OTA_BEGIN must not transition from Idle to Loading.
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_BEGIN, 1, 5, 0, 0, 0], &mut tiny1),
            None
        );
        assert_eq!(state.ota().snapshot().state, OtaState::Idle);

        // OTA_STATUS requires 14 bytes.
        let mut tiny13 = [0xa5_u8; 13];
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_STATUS], &mut tiny13),
            None
        );

        // Start loading validly, fill 32 pages, then verify OTA_PAGE & OTA_ARM preflight.
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_BEGIN, 0, 1, 0, 0, 0], &mut reply),
            Some(2)
        );
        let img = [0x11_u8; SLOT_SIZE];
        for page in 0..PAGES_PER_SLOT {
            let mut pkt = [0_u8; 2 + PAGE_SIZE];
            pkt[0] = CMD_OTA_PAGE;
            pkt[1] = u8::try_from(page).unwrap();
            pkt[2..].copy_from_slice(&img[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]);
            if page == 0 {
                // Undersized reply rejects without accepting page 0.
                assert_eq!(handle_command(&mut state, &pkt, &mut tiny1), None);
                continue;
            }
            assert_eq!(handle_command(&mut state, &pkt, &mut reply), Some(2));
        }
        let crc = lcm_protocol::crc(&img).to_be_bytes();
        // Page 0 was never accepted because its reply buffer was too small.
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_ARM, crc[0], crc[1]], &mut reply),
            Some(2)
        );
        assert_eq!(&reply[..2], &[CMD_OTA_ARM, 2]);

        // Now upload page 0 and verify OTA_ARM with 1-byte buffer does not arm.
        let mut pkt0 = [0_u8; 2 + PAGE_SIZE];
        pkt0[0] = CMD_OTA_PAGE;
        pkt0[1] = 0;
        pkt0[2..].copy_from_slice(&img[..PAGE_SIZE]);
        assert_eq!(handle_command(&mut state, &pkt0, &mut reply), Some(2));
        assert_eq!(
            handle_command(&mut state, &[CMD_OTA_ARM, crc[0], crc[1]], &mut tiny1),
            None
        );
        assert_eq!(state.ota().snapshot().state, OtaState::Loading);

        // Verify RX bytes were preserved through the earlier failed DRAIN_RX / RESET.
        assert_eq!(
            handle_command(&mut state, &[CMD_DRAIN_RX], &mut reply),
            Some(5)
        );
        assert_eq!(&reply[..5], &[CMD_DRAIN_RX, 3, 0x01, 0x02, 0x03]);
    }

    #[test]
    fn firmware_test_preserves_none_reply_after_valid_reply() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<LcmBridgePackage>().unwrap();

        let status = pkg.dispatch_app_data(&[CMD_STATUS]).unwrap();
        assert_eq!(status.as_bytes().map(<[u8]>::len), Some(15));

        let unknown = pkg.dispatch_app_data(&[0x99]).unwrap();
        assert_eq!(unknown.as_bytes(), None);

        let ota = pkg.dispatch_app_data(&[CMD_OTA_STATUS]).unwrap();
        assert_eq!(ota.as_bytes().map(<[u8]>::len), Some(14));
        assert!(pkg.stop());
    }
}
