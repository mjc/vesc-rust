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

use core::time::Duration;

use lcm_protocol::recovery::{
    CONFIRM_LEN, FRAME_END, FRAME_START, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN, SLOT_SIZE,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::{BaudRate, UartDuplexMode, UartError, UartSession};

/// Command ID: read bridge status and the latest valid VESC frame seen from the LCM.
pub const CMD_STATUS: u8 = 0x01;
/// Command ID: queue raw bytes for transmission to the LCM over UART.
pub const CMD_SEND_RAW: u8 = 0x02;
/// Command ID: drain unread raw bytes received from the LCM over UART.
pub const CMD_DRAIN_RX: u8 = 0x03;
/// Command ID: reset counters and clear buffered RX/TX bytes.
pub const CMD_RESET: u8 = 0x04;
/// Command ID: begin buffering a 4 KiB packaged slot image in VESC RAM.
pub const CMD_OTA_BEGIN: u8 = 0x10;
/// Command ID: write one 128-byte page (`0..32`) into the buffered slot image.
pub const CMD_OTA_PAGE: u8 = 0x11;
/// Command ID: verify all 32 pages + CRC-16 and arm local UART OTA flashing.
pub const CMD_OTA_ARM: u8 = 0x12;
/// Command ID: query local UART OTA state and counters.
pub const CMD_OTA_STATUS: u8 = 0x13;

/// Maximum raw TX chunk queued in a single `CMD_SEND_RAW` call.
pub const MAX_TX_CHUNK: usize = 160;
/// Maximum raw RX bytes buffered for `CMD_DRAIN_RX`.
pub const RX_RING_CAP: usize = 192;
/// Maximum length of a captured short VESC frame (`0x02 <len> <payload> <crc16> 0x03`).
pub const MAX_CAPTURED_FRAME: usize = 64;
/// Maximum reply size returned by any command handler.
pub const MAX_REPLY_LEN: usize = 2 + RX_RING_CAP;

const PAGES_PER_SLOT: usize = SLOT_SIZE / PAGE_SIZE;
const RECOVERY_PREFIX: [u8; 5] = [36, 0xf5, b'P', b'V', 1];
const RECOVERY_DONE: u8 = 0xff;

/// Status code describing `HW_UART_DEV` initialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum UartStatus {
    /// Worker has not attempted `Uart::take_over` yet.
    NotStarted = 0,
    /// `HW_UART_DEV` is open at 115200 8N1 full-duplex.
    Ready = 1,
    /// Firmware did not expose the UART capability.
    Unavailable = 2,
    /// Another SDK owner already holds the UART.
    Busy = 3,
    /// Firmware rejected `uart_start`.
    Rejected = 4,
}

impl UartStatus {
    const fn from_error(err: UartError) -> Self {
        match err {
            UartError::Unavailable => Self::Unavailable,
            UartError::Busy => Self::Busy,
            _ => Self::Rejected,
        }
    }

    const fn as_u8(self) -> u8 {
        match self {
            Self::NotStarted => 0,
            Self::Ready => 1,
            Self::Unavailable => 2,
            Self::Busy => 3,
            Self::Rejected => 4,
        }
    }
}

/// State of the buffered local UART OTA sender.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum OtaState {
    /// No OTA image loaded.
    Idle = 0,
    /// Receiving 128-byte slot pages over BLE.
    Loading = 1,
    /// Verified 4 KiB slot buffered; waiting for `lcm-loader` `REQUEST` polls.
    Armed = 2,
    /// Actively serving pages to `lcm-loader` over UART.
    Sending = 3,
    /// Received valid `CONFIRM` from `lcm-loader` for the expected version.
    Done = 4,
    /// Loader requested a different slot or already has a newer/equal version.
    Error = 5,
}

impl OtaState {
    const fn as_u8(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::Loading => 1,
            Self::Armed => 2,
            Self::Sending => 3,
            Self::Done => 4,
            Self::Error => 5,
        }
    }
}

/// Incremental parser for short VESC frames (`0x02 <len> <payload> <crc16_be> 0x03`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct FrameParser {
    buf: [u8; MAX_CAPTURED_FRAME],
    len: usize,
    expected: usize,
}

impl FrameParser {
    const fn new() -> Self {
        Self {
            buf: [0; MAX_CAPTURED_FRAME],
            len: 0,
            expected: 0,
        }
    }

    fn reset(&mut self) {
        self.len = 0;
        self.expected = 0;
    }

    fn push(&mut self, byte: u8) -> Option<usize> {
        if self.len == 0 {
            if byte == FRAME_START
                && let Some(slot) = self.buf.first_mut()
            {
                *slot = byte;
                self.len = 1;
            }
            return None;
        }
        if self.len == 1 {
            let payload_len = usize::from(byte);
            let total = payload_len.saturating_add(5);
            if payload_len == 0 || total > MAX_CAPTURED_FRAME {
                self.reset();
                return None;
            }
            if let Some(slot) = self.buf.get_mut(1) {
                *slot = byte;
                self.len = 2;
                self.expected = total;
            }
            return None;
        }
        if let Some(slot) = self.buf.get_mut(self.len) {
            *slot = byte;
            self.len = self.len.saturating_add(1);
        } else {
            self.reset();
            return None;
        }
        if self.len < self.expected {
            return None;
        }
        let complete_len = self.expected;
        self.reset();
        let frame = self.buf.get(..complete_len)?;
        if *frame.last()? != FRAME_END {
            return None;
        }
        let payload_end = complete_len.checked_sub(3)?;
        let payload = frame.get(2..payload_end)?;
        let crc_hi = *frame.get(payload_end)?;
        let crc_lo = *frame.get(payload_end.checked_add(1)?)?;
        let wire_crc = u16::from_be_bytes([crc_hi, crc_lo]);
        if lcm_protocol::crc(payload) == wire_crc {
            Some(complete_len)
        } else {
            None
        }
    }
}

/// Shared state between the UART polling worker and BLE `COMM_CUSTOM_APP_DATA`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BridgeState {
    uart_status: UartStatus,
    rx_bytes: u32,
    tx_bytes: u32,
    rx_frames: u32,
    last_frame: [u8; MAX_CAPTURED_FRAME],
    last_frame_len: u8,
    parser: FrameParser,
    rx_ring: [u8; RX_RING_CAP],
    rx_head: usize,
    rx_count: usize,
    tx_buf: [u8; MAX_TX_CHUNK],
    tx_len: usize,
    ota_state: OtaState,
    ota_slot: u8,
    ota_version: u32,
    ota_chunks_mask: u32,
    ota_pages_sent: u8,
    ota_last_req_slot: u8,
    ota_last_req_page: u8,
    ota_last_req_ver: u32,
    ota_confirm_ver: u32,
    ota_slot_buf: [u8; SLOT_SIZE],
}

impl Default for BridgeState {
    fn default() -> Self {
        Self::new()
    }
}

impl BridgeState {
    /// Initialize [`BridgeState`] directly in loader-owned heap memory without
    /// staging the 4 KiB OTA slot buffer on the `LispBM` init thread stack.
    pub(crate) fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>
    {
        vescpkg_rs::init_in_place!(Self {
            uart_status: UartStatus::NotStarted,
            rx_bytes: 0,
            tx_bytes: 0,
            rx_frames: 0,
            last_frame: vescpkg_rs::init_zeroed_bytes(),
            last_frame_len: 0,
            parser: FrameParser::new(),
            rx_ring: vescpkg_rs::init_zeroed_bytes(),
            rx_head: 0,
            rx_count: 0,
            tx_buf: vescpkg_rs::init_zeroed_bytes(),
            tx_len: 0,
            ota_state: OtaState::Idle,
            ota_slot: 0,
            ota_version: 0,
            ota_chunks_mask: 0,
            ota_pages_sent: 0,
            ota_last_req_slot: 0xff,
            ota_last_req_page: 0xff,
            ota_last_req_ver: 0,
            ota_confirm_ver: 0,
            ota_slot_buf: vescpkg_rs::init_zeroed_bytes(),
        })
    }

    /// Create a fresh bridge state with empty buffers.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            uart_status: UartStatus::NotStarted,
            rx_bytes: 0,
            tx_bytes: 0,
            rx_frames: 0,
            last_frame: [0; MAX_CAPTURED_FRAME],
            last_frame_len: 0,
            parser: FrameParser::new(),
            rx_ring: [0; RX_RING_CAP],
            rx_head: 0,
            rx_count: 0,
            tx_buf: [0; MAX_TX_CHUNK],
            tx_len: 0,
            ota_state: OtaState::Idle,
            ota_slot: 0,
            ota_version: 0,
            ota_chunks_mask: 0,
            ota_pages_sent: 0,
            ota_last_req_slot: 0xff,
            ota_last_req_page: 0xff,
            ota_last_req_ver: 0,
            ota_confirm_ver: 0,
            ota_slot_buf: [0xff; SLOT_SIZE],
        }
    }

    /// Record one received byte from the LCM UART. Returns an immediate OTA
    /// `RESPONSE_LEN` frame if an armed/sending transfer matched a loader `REQUEST`.
    pub fn push_rx_byte(&mut self, byte: u8, ota_reply: &mut [u8; RESPONSE_LEN]) -> bool {
        self.rx_bytes = self.rx_bytes.wrapping_add(1);
        let tail = self
            .rx_head
            .wrapping_add(self.rx_count)
            .checked_rem(RX_RING_CAP)
            .unwrap_or(0);
        if let Some(slot) = self.rx_ring.get_mut(tail) {
            *slot = byte;
        }
        if self.rx_count == RX_RING_CAP {
            self.rx_head = self
                .rx_head
                .wrapping_add(1)
                .checked_rem(RX_RING_CAP)
                .unwrap_or(0);
        } else {
            self.rx_count = self.rx_count.saturating_add(1);
        }
        if let Some(frame_len) = self.parser.push(byte) {
            self.rx_frames = self.rx_frames.wrapping_add(1);
            if let (Some(src), Some(dst), Ok(len_u8)) = (
                self.parser.buf.get(..frame_len),
                self.last_frame.get_mut(..frame_len),
                u8::try_from(frame_len),
            ) {
                dst.copy_from_slice(src);
                self.last_frame_len = len_u8;
                return self.handle_recovery_frame(frame_len, ota_reply);
            }
        }
        false
    }

    fn handle_recovery_frame(
        &mut self,
        frame_len: usize,
        ota_reply: &mut [u8; RESPONSE_LEN],
    ) -> bool {
        let Some(frame) = self.last_frame.get(..frame_len) else {
            return false;
        };
        if frame.get(2..7) != Some(&RECOVERY_PREFIX) {
            return false;
        }
        let Some(&req_slot) = frame.get(7) else {
            return false;
        };
        let Some(&req_page) = frame.get(8) else {
            return false;
        };
        let Some(ver_slice) = frame.get(9..13) else {
            return false;
        };
        let Ok(ver_bytes) = <[u8; 4]>::try_from(ver_slice) else {
            return false;
        };
        let req_ver = u32::from_le_bytes(ver_bytes);

        if frame_len == CONFIRM_LEN && req_page == RECOVERY_DONE {
            if matches!(self.ota_state, OtaState::Armed | OtaState::Sending)
                && req_slot == self.ota_slot
                && req_ver == self.ota_version
            {
                self.ota_confirm_ver = req_ver;
                self.ota_state = OtaState::Done;
            }
            return false;
        }

        if frame_len != REQUEST_LEN {
            return false;
        }

        self.ota_last_req_slot = req_slot;
        self.ota_last_req_page = req_page;
        self.ota_last_req_ver = req_ver;

        if !matches!(self.ota_state, OtaState::Armed | OtaState::Sending) {
            return false;
        }
        if req_slot != self.ota_slot || usize::from(req_page) >= PAGES_PER_SLOT {
            self.ota_state = OtaState::Error;
            return false;
        }

        let Some(offset) = usize::from(req_page).checked_mul(PAGE_SIZE) else {
            return false;
        };
        let Some(end) = offset.checked_add(PAGE_SIZE) else {
            return false;
        };
        let Some(page_bytes) = self.ota_slot_buf.get(offset..end) else {
            return false;
        };
        let Some(header) = frame.get(2..13) else {
            return false;
        };

        ota_reply.fill(0);
        let Ok(payload_len) = u8::try_from(RESPONSE_LEN.saturating_sub(5)) else {
            return false;
        };
        if let Some(first) = ota_reply.first_mut() {
            *first = FRAME_START;
        }
        if let Some(len_slot) = ota_reply.get_mut(1) {
            *len_slot = payload_len;
        }
        if let Some(dst) = ota_reply.get_mut(2..13) {
            dst.copy_from_slice(header);
        }
        if let Some(dst) = ota_reply.get_mut(13..141) {
            dst.copy_from_slice(page_bytes);
        }
        if let Some(body) = ota_reply.get(2..173) {
            let crc = lcm_protocol::crc(body).to_be_bytes();
            if let Some(dst) = ota_reply.get_mut(173..175) {
                dst.copy_from_slice(&crc);
            }
        }
        if let Some(last) = ota_reply.get_mut(175) {
            *last = FRAME_END;
        }

        self.ota_state = OtaState::Sending;
        self.ota_pages_sent = self.ota_pages_sent.saturating_add(1);
        true
    }

    /// Queue raw bytes to be sent to the LCM UART on the next worker tick.
    pub fn queue_tx(&mut self, bytes: &[u8]) -> Option<u8> {
        if self.tx_len != 0 || bytes.is_empty() || bytes.len() > MAX_TX_CHUNK {
            return None;
        }
        let len_u8 = u8::try_from(bytes.len()).ok()?;
        let dst = self.tx_buf.get_mut(..bytes.len())?;
        dst.copy_from_slice(bytes);
        self.tx_len = bytes.len();
        Some(len_u8)
    }

    fn take_pending_tx(&mut self, out: &mut [u8; MAX_TX_CHUNK]) -> usize {
        let len = self.tx_len;
        if len == 0 {
            return 0;
        }
        if let (Some(src), Some(dst)) = (self.tx_buf.get(..len), out.get_mut(..len)) {
            dst.copy_from_slice(src);
        }
        self.tx_len = 0;
        len
    }

    fn drain_rx(&mut self, out: &mut [u8]) -> usize {
        let mut written = 0;
        while self.rx_count > 0 {
            let Some(dst) = out.get_mut(written) else {
                break;
            };
            if let Some(&byte) = self.rx_ring.get(self.rx_head) {
                *dst = byte;
            }
            self.rx_head = self
                .rx_head
                .wrapping_add(1)
                .checked_rem(RX_RING_CAP)
                .unwrap_or(0);
            self.rx_count = self.rx_count.saturating_sub(1);
            written = written.saturating_add(1);
        }
        written
    }

    fn reset_stats(&mut self) {
        self.rx_bytes = 0;
        self.tx_bytes = 0;
        self.rx_frames = 0;
        self.last_frame_len = 0;
        self.parser.reset();
        self.rx_head = 0;
        self.rx_count = 0;
        self.tx_len = 0;
        self.ota_state = OtaState::Idle;
        self.ota_chunks_mask = 0;
        self.ota_pages_sent = 0;
        self.ota_confirm_ver = 0;
    }

    fn ota_begin(&mut self, slot: u8, version: u32) -> u8 {
        if slot > 1 || version == 0 {
            return 1;
        }
        self.ota_slot = slot;
        self.ota_version = version;
        self.ota_chunks_mask = 0;
        self.ota_pages_sent = 0;
        self.ota_confirm_ver = 0;
        self.ota_slot_buf.fill(0xff);
        self.ota_state = OtaState::Loading;
        0
    }

    fn ota_page(&mut self, page: u8, data: &[u8]) -> u8 {
        if self.ota_state != OtaState::Loading || usize::from(page) >= PAGES_PER_SLOT {
            return 0xff;
        }
        if data.len() != PAGE_SIZE {
            return 0xfe;
        }
        let Some(offset) = usize::from(page).checked_mul(PAGE_SIZE) else {
            return 0xff;
        };
        let Some(end) = offset.checked_add(PAGE_SIZE) else {
            return 0xff;
        };
        let Some(dst) = self.ota_slot_buf.get_mut(offset..end) else {
            return 0xff;
        };
        dst.copy_from_slice(data);
        if let Some(bit) = 1_u32.checked_shl(u32::from(page)) {
            self.ota_chunks_mask |= bit;
        }
        page
    }

    fn ota_arm(&mut self, expected_crc: u16) -> u8 {
        if self.ota_state != OtaState::Loading {
            return 1;
        }
        if self.ota_chunks_mask != u32::MAX {
            return 2;
        }
        if lcm_protocol::crc(&self.ota_slot_buf) != expected_crc {
            return 3;
        }
        self.ota_pages_sent = 0;
        self.ota_confirm_ver = 0;
        self.ota_state = OtaState::Armed;
        0
    }
}

/// Handle one BLE `COMM_CUSTOM_APP_DATA` command against [`BridgeState`].
pub fn handle_command(state: &mut BridgeState, packet: &[u8], reply: &mut [u8]) -> Option<usize> {
    let &cmd = packet.first()?;
    match cmd {
        CMD_STATUS => {
            if packet.len() != 1 {
                return None;
            }
            let frame_len = usize::from(state.last_frame_len);
            let total = 15_usize.checked_add(frame_len)?;
            let out = reply.get_mut(..total)?;
            *out.first_mut()? = CMD_STATUS;
            *out.get_mut(1)? = state.uart_status.as_u8();
            out.get_mut(2..6)?
                .copy_from_slice(&state.rx_bytes.to_le_bytes());
            out.get_mut(6..10)?
                .copy_from_slice(&state.tx_bytes.to_le_bytes());
            out.get_mut(10..14)?
                .copy_from_slice(&state.rx_frames.to_le_bytes());
            *out.get_mut(14)? = state.last_frame_len;
            if frame_len > 0 {
                out.get_mut(15..total)?
                    .copy_from_slice(state.last_frame.get(..frame_len)?);
            }
            Some(total)
        }
        CMD_SEND_RAW => {
            let payload = packet.get(1..)?;
            let status_byte = state.queue_tx(payload).unwrap_or(0xff);
            let out = reply.get_mut(..2)?;
            out.copy_from_slice(&[CMD_SEND_RAW, status_byte]);
            Some(2)
        }
        CMD_DRAIN_RX => {
            if packet.len() != 1 {
                return None;
            }
            let body = reply.get_mut(2..)?;
            let count = state.drain_rx(body);
            let count_u8 = u8::try_from(count).ok()?;
            *reply.first_mut()? = CMD_DRAIN_RX;
            *reply.get_mut(1)? = count_u8;
            2_usize.checked_add(count)
        }
        CMD_RESET => {
            if packet.len() != 1 {
                return None;
            }
            state.reset_stats();
            let out = reply.get_mut(..2)?;
            out.copy_from_slice(&[CMD_RESET, 0]);
            Some(2)
        }
        CMD_OTA_BEGIN => {
            let &slot = packet.get(1)?;
            let ver_bytes: [u8; 4] = packet.get(2..6)?.try_into().ok()?;
            let status = state.ota_begin(slot, u32::from_le_bytes(ver_bytes));
            let out = reply.get_mut(..2)?;
            out.copy_from_slice(&[CMD_OTA_BEGIN, status]);
            Some(2)
        }
        CMD_OTA_PAGE => {
            let &page = packet.get(1)?;
            let data = packet.get(2..)?;
            let status = state.ota_page(page, data);
            let out = reply.get_mut(..2)?;
            out.copy_from_slice(&[CMD_OTA_PAGE, status]);
            Some(2)
        }
        CMD_OTA_ARM => {
            let crc_bytes: [u8; 2] = packet.get(1..3)?.try_into().ok()?;
            let status = state.ota_arm(u16::from_be_bytes(crc_bytes));
            let out = reply.get_mut(..2)?;
            out.copy_from_slice(&[CMD_OTA_ARM, status]);
            Some(2)
        }
        CMD_OTA_STATUS => {
            if packet.len() != 1 {
                return None;
            }
            let out = reply.get_mut(..14)?;
            *out.first_mut()? = CMD_OTA_STATUS;
            *out.get_mut(1)? = state.ota_state.as_u8();
            *out.get_mut(2)? = state.ota_slot;
            *out.get_mut(3)? = state.ota_pages_sent;
            *out.get_mut(4)? = state.ota_last_req_slot;
            *out.get_mut(5)? = state.ota_last_req_page;
            out.get_mut(6..10)?
                .copy_from_slice(&state.ota_last_req_ver.to_le_bytes());
            out.get_mut(10..14)?
                .copy_from_slice(&state.ota_confirm_ver.to_le_bytes());
            Some(14)
        }
        _ => None,
    }
}

/// Worker owning `HW_UART_DEV` (`USART3` on `ADV200`) at 115200 8N1.
pub struct LcmBridgeWorker {
    uart: Option<UartSession>,
}

impl Worker for LcmBridgeWorker {
    type State = BridgeState;

    fn start(ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        let baud = BaudRate::try_new(115_200).ok()?;
        let (uart, status) = match ctx
            .firmware()
            .uart()
            .take_over(baud, UartDuplexMode::FullDuplex)
        {
            Ok(session) => (Some(session), UartStatus::Ready),
            Err(err) => (None, UartStatus::from_error(err)),
        };
        let _ = ctx.with_state_mut(|state| {
            state.uart_status = status;
        });
        Some(Self { uart })
    }

    fn step(&mut self, ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        let Some(uart) = self.uart.as_mut() else {
            return Some(Duration::from_millis(50));
        };

        let mut rx_chunk = [0_u8; 64];
        let mut rx_n = 0_usize;
        for slot in &mut rx_chunk {
            match uart.read() {
                Ok(Some(byte)) => {
                    *slot = byte;
                    rx_n = rx_n.saturating_add(1);
                }
                Ok(None) | Err(_) => break,
            }
        }

        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let mut tx_chunk = [0_u8; MAX_TX_CHUNK];
        let (send_ota, tx_n, fast) = ctx.with_state_mut(|state| {
            let mut should_send_ota = false;
            if let Some(bytes) = rx_chunk.get(..rx_n) {
                for &b in bytes {
                    if state.push_rx_byte(b, &mut ota_reply) {
                        should_send_ota = true;
                    }
                }
            }
            let pending = state.take_pending_tx(&mut tx_chunk);
            let active = matches!(state.ota_state, OtaState::Armed | OtaState::Sending);
            (should_send_ota, pending, active)
        })?;

        if send_ota
            && let Ok(written) = uart.write(&ota_reply)
            && let Ok(written_u32) = u32::try_from(written)
        {
            let _ = ctx.with_state_mut(|state| {
                state.tx_bytes = state.tx_bytes.wrapping_add(written_u32);
            });
        }

        if tx_n > 0
            && let Some(bytes) = tx_chunk.get(..tx_n)
            && let Ok(written) = uart.write(bytes)
            && let Ok(written_u32) = u32::try_from(written)
        {
            let _ = ctx.with_state_mut(|state| {
                state.tx_bytes = state.tx_bytes.wrapping_add(written_u32);
            });
        }

        Some(Duration::from_millis(if fast { 2 } else { 5 }))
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
        const STACK_BYTES: usize = 2_048;
        let mut started = start.install_runtime_state_in_place(BridgeState::init_in_place())?;
        started.spawn_threads([ThreadSpec::worker::<LcmBridgeWorker, STACK_BYTES>(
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
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn captures_valid_short_vesc_frame_and_reports_status() {
        let mut state = BridgeState::new();
        state.uart_status = UartStatus::Ready;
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
        req[0] = FRAME_START;
        req[1] = 11;
        req[2..7].copy_from_slice(&RECOVERY_PREFIX);
        req[7] = 1;
        req[8] = 31;
        req[9..13].copy_from_slice(&1_u32.to_le_bytes());
        let req_crc = lcm_protocol::crc(&req[2..13]).to_be_bytes();
        req[13..15].copy_from_slice(&req_crc);
        req[15] = FRAME_END;

        let mut ota_reply = [0_u8; RESPONSE_LEN];
        let mut triggered = false;
        for b in req {
            if state.push_rx_byte(b, &mut ota_reply) {
                triggered = true;
            }
        }
        assert!(triggered);
        assert_eq!(ota_reply[0], FRAME_START);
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
        assert_eq!(ota_reply[175], FRAME_END);

        // Simulate loader CONFIRM for slot 1, version 2
        let mut confirm = [0_u8; CONFIRM_LEN];
        confirm[0] = FRAME_START;
        confirm[1] = 43;
        confirm[2..7].copy_from_slice(&RECOVERY_PREFIX);
        confirm[7] = 1;
        confirm[8] = RECOVERY_DONE;
        confirm[9..13].copy_from_slice(&2_u32.to_le_bytes());
        let confirm_crc = lcm_protocol::crc(&confirm[2..45]).to_be_bytes();
        confirm[45..47].copy_from_slice(&confirm_crc);
        confirm[47] = FRAME_END;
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
