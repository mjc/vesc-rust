//! Shared bridge state between the UART polling worker and BLE app-data handler.

use core::num::NonZeroU8;

use lcm_protocol::recovery::RESPONSE_LEN;
use vesc_protocol::ShortFrameDecoder;

use crate::ota::{OtaTransfer, SessionGen};
use crate::protocol::{MAX_CAPTURED_FRAME, MAX_TX_CHUNK, RX_RING_CAP, RecoveryEvent, UartStatus};
use crate::ring::RingBuffer;

/// Most recently captured valid short VESC frame seen on the LCM UART.
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct CapturedFrame {
    bytes: [u8; MAX_CAPTURED_FRAME],
    len: u8,
}

impl CapturedFrame {
    #[cfg(test)]
    const fn new() -> Self {
        Self {
            bytes: [0; MAX_CAPTURED_FRAME],
            len: 0,
        }
    }

    fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(Self {
            bytes: vescpkg_rs::init_zeroed_bytes(),
            len: 0,
        })
    }

    fn record(&mut self, frame: &[u8]) -> bool {
        let (Some(dst), Ok(len_u8)) =
            (self.bytes.get_mut(..frame.len()), u8::try_from(frame.len()))
        else {
            return false;
        };
        dst.copy_from_slice(frame);
        self.len = len_u8;
        true
    }

    fn as_slice(&self) -> &[u8] {
        self.bytes.get(..usize::from(self.len)).unwrap_or(&[])
    }

    fn clear(&mut self) {
        self.len = 0;
    }
}

/// Single-slot staging buffer for raw bytes queued by `CMD_SEND_RAW`.
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct PendingTx {
    buf: [u8; MAX_TX_CHUNK],
    len: Option<NonZeroU8>,
}

impl PendingTx {
    #[cfg(test)]
    const fn new() -> Self {
        Self {
            buf: [0; MAX_TX_CHUNK],
            len: None,
        }
    }

    fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(Self {
            buf: vescpkg_rs::init_zeroed_bytes(),
            len: None,
        })
    }

    fn queue(&mut self, bytes: &[u8]) -> Option<NonZeroU8> {
        if self.len.is_some() {
            return None;
        }
        let len = u8::try_from(bytes.len()).ok().and_then(NonZeroU8::new)?;
        let dst = self.buf.get_mut(..bytes.len())?;
        dst.copy_from_slice(bytes);
        self.len = Some(len);
        Some(len)
    }

    fn take_into(&mut self, out: &mut [u8; RESPONSE_LEN]) -> Option<NonZeroU8> {
        let len = self.len.take()?;
        let count = usize::from(len.get());
        if let (Some(src), Some(dst)) = (self.buf.get(..count), out.get_mut(..count)) {
            dst.copy_from_slice(src);
        }
        Some(len)
    }

    #[cfg(test)]
    fn take(&mut self, out: &mut [u8; MAX_TX_CHUNK]) -> usize {
        let Some(len) = self.len.take() else {
            return 0;
        };
        let len = usize::from(len.get());
        if let (Some(src), Some(dst)) = (self.buf.get(..len), out.get_mut(..len)) {
            dst.copy_from_slice(src);
        }
        len
    }

    fn clear(&mut self) {
        self.len = None;
    }
}

/// Compact TX action returned from a short worker state phase.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
pub(crate) enum TxAction {
    None,
    Recovery { generation: SessionGen },
    Raw { len: NonZeroU8 },
}

/// Read-only snapshot of bridge status counters and latest captured frame for `CMD_STATUS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct StatusSnapshot<'a> {
    pub(crate) uart_status: UartStatus,
    pub(crate) rx_bytes: u32,
    pub(crate) tx_bytes: u32,
    pub(crate) rx_frames: u32,
    pub(crate) last_frame: &'a [u8],
}

/// Shared state between the UART polling worker and BLE `COMM_CUSTOM_APP_DATA`.
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
pub struct BridgeState {
    uart_status: UartStatus,
    rx_bytes: u32,
    tx_bytes: u32,
    rx_frames: u32,
    last_frame: CapturedFrame,
    parser: ShortFrameDecoder<MAX_CAPTURED_FRAME>,
    rx_ring: RingBuffer<RX_RING_CAP>,
    pending_tx: PendingTx,
    ota: OtaTransfer,
}

#[cfg(test)]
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
            last_frame: CapturedFrame::init_in_place(),
            parser: ShortFrameDecoder::new(),
            rx_ring: RingBuffer::init_in_place(),
            pending_tx: PendingTx::init_in_place(),
            ota: OtaTransfer::init_in_place(),
        })
    }

    /// Create a fresh bridge state with empty buffers.
    #[cfg(test)]
    #[must_use]
    pub const fn new() -> Self {
        Self {
            uart_status: UartStatus::NotStarted,
            rx_bytes: 0,
            tx_bytes: 0,
            rx_frames: 0,
            last_frame: CapturedFrame::new(),
            parser: ShortFrameDecoder::new(),
            rx_ring: RingBuffer::new(),
            pending_tx: PendingTx::new(),
            ota: OtaTransfer::new(),
        }
    }

    /// Record one received byte from the LCM UART. Returns an immediate OTA
    /// `RESPONSE_LEN` frame if an armed/sending transfer matched a loader `REQUEST`.
    pub fn push_rx_byte(&mut self, byte: u8, ota_reply: &mut [u8; RESPONSE_LEN]) -> bool {
        if self.push_rx_byte_deferred(byte, ota_reply) {
            let generation = self.ota.generation();
            self.ota.record_response_sent(generation);
            true
        } else {
            false
        }
    }

    fn push_rx_byte_deferred(&mut self, byte: u8, ota_reply: &mut [u8; RESPONSE_LEN]) -> bool {
        self.rx_bytes = self.rx_bytes.wrapping_add(1);
        self.rx_ring.push(byte);
        let Ok(Some(frame)) = self.parser.push(byte) else {
            return false;
        };
        self.rx_frames = self.rx_frames.wrapping_add(1);
        let recorded = self.last_frame.record(frame);
        let Some(event) = recorded
            .then(|| RecoveryEvent::parse_verified_short_frame(self.last_frame.as_slice()))
            .flatten()
        else {
            return false;
        };
        self.ota.handle_recovery_event(event, ota_reply)
    }

    /// Advance through `chunk[*offset..]` until a recovery response is prepared
    /// in `tx_buf` or all bytes have been consumed. Returns the action carrying
    /// the session generation needed to account for a completed UART write.
    pub(crate) fn process_rx_until_action(
        &mut self,
        chunk: &[u8],
        offset: &mut usize,
        tx_buf: &mut [u8; RESPONSE_LEN],
    ) -> TxAction {
        let Some(remaining) = chunk.get(*offset..) else {
            return TxAction::None;
        };
        for &byte in remaining {
            *offset = offset.saturating_add(1);
            if self.push_rx_byte_deferred(byte, tx_buf) {
                return TxAction::Recovery {
                    generation: self.ota.generation(),
                };
            }
        }
        TxAction::None
    }

    /// Queue raw bytes to be sent to the LCM UART on the next worker tick.
    pub fn queue_tx(&mut self, bytes: &[u8]) -> Option<u8> {
        self.pending_tx.queue(bytes).map(NonZeroU8::get)
    }

    pub(crate) fn set_uart_status(&mut self, status: UartStatus) {
        self.uart_status = status;
    }

    pub(crate) fn record_tx_bytes(&mut self, written: usize) {
        if let Ok(written_u32) = u32::try_from(written) {
            self.tx_bytes = self.tx_bytes.wrapping_add(written_u32);
        }
    }

    pub(crate) fn record_recovery_sent(&mut self, generation: SessionGen, written: usize) {
        self.record_tx_bytes(written);
        self.ota.record_response_sent(generation);
    }

    pub(crate) fn take_pending_tx_action(&mut self, out: &mut [u8; RESPONSE_LEN]) -> TxAction {
        match self.pending_tx.take_into(out) {
            Some(len) => TxAction::Raw { len },
            None => TxAction::None,
        }
    }

    #[cfg(test)]
    pub(crate) fn take_pending_tx(&mut self, out: &mut [u8; MAX_TX_CHUNK]) -> usize {
        self.pending_tx.take(out)
    }

    pub(crate) fn drain_rx(&mut self, out: &mut [u8]) -> usize {
        self.rx_ring.drain(out)
    }

    pub(crate) fn reset_stats(&mut self) {
        self.rx_bytes = 0;
        self.tx_bytes = 0;
        self.rx_frames = 0;
        self.last_frame.clear();
        self.parser.reset();
        self.rx_ring.clear();
        self.pending_tx.clear();
        self.ota.reset();
    }

    pub(crate) const fn is_ota_active(&self) -> bool {
        self.ota.is_active()
    }

    pub(crate) fn status_snapshot(&self) -> StatusSnapshot<'_> {
        StatusSnapshot {
            uart_status: self.uart_status,
            rx_bytes: self.rx_bytes,
            tx_bytes: self.tx_bytes,
            rx_frames: self.rx_frames,
            last_frame: self.last_frame.as_slice(),
        }
    }

    pub(crate) const fn ota(&self) -> &OtaTransfer {
        &self.ota
    }

    pub(crate) fn ota_mut(&mut self) -> &mut OtaTransfer {
        &mut self.ota
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::pin_init::PtrPinWith;

    #[test]
    fn queue_tx_enforces_capacity_and_single_slot_busy_guard() {
        let mut state = BridgeState::new();
        assert_eq!(state.queue_tx(&[]), None);
        assert_eq!(state.queue_tx(&[0_u8; MAX_TX_CHUNK + 1]), None);

        assert_eq!(state.queue_tx(&[1, 2, 3]), Some(3));
        assert_eq!(state.queue_tx(&[4]), None);

        let mut out = [0_u8; MAX_TX_CHUNK];
        assert_eq!(state.take_pending_tx(&mut out), 3);
        assert_eq!(&out[..3], &[1, 2, 3]);
        assert_eq!(state.take_pending_tx(&mut out), 0);

        assert_eq!(state.queue_tx(&[4]), Some(1));
    }

    #[test]
    fn reset_stats_preserves_uart_status_and_clears_buffers() {
        let mut state = BridgeState::new();
        state.set_uart_status(UartStatus::Ready);
        let mut ota_reply = [0_u8; RESPONSE_LEN];
        assert!(!state.push_rx_byte(0xaa, &mut ota_reply));
        state.record_tx_bytes(12);
        assert_eq!(state.queue_tx(&[0x01, 0x02]), Some(2));

        state.reset_stats();
        let snap = state.status_snapshot();
        assert_eq!(snap.uart_status, UartStatus::Ready);
        assert_eq!(snap.rx_bytes, 0);
        assert_eq!(snap.tx_bytes, 0);
        assert_eq!(snap.rx_frames, 0);
        assert_eq!(snap.last_frame, []);

        let mut drained = [0_u8; 8];
        assert_eq!(state.drain_rx(&mut drained), 0);
        let mut tx = [0_u8; MAX_TX_CHUNK];
        assert_eq!(state.take_pending_tx(&mut tx), 0);
    }

    #[test]
    fn init_in_place_matches_new() {
        let pinned = std::boxed::Box::pin_with(BridgeState::init_in_place()).unwrap();
        assert_eq!(*pinned, BridgeState::new());
    }

    #[test]
    fn processes_two_recovery_requests_in_one_64_byte_chunk_and_defers_accounting() {
        use crate::protocol::{CMD_OTA_ARM, CMD_OTA_BEGIN, CMD_OTA_PAGE};
        use lcm_protocol::recovery::PAGES_PER_SLOT;
        use lcm_protocol::recovery::{FRAME_PREFIX, PAGE_SIZE, REQUEST_LEN, SLOT_SIZE};
        use vesc_protocol::seal_short_frame;

        let mut state = BridgeState::new();
        let mut reply = [0_u8; 2 + PAGE_SIZE];
        let mut image = [0_u8; SLOT_SIZE];
        for (idx, byte) in image.iter_mut().enumerate() {
            *byte = u8::try_from(idx / PAGE_SIZE).unwrap();
        }

        // Load and arm slot 1 version 7.
        let mut begin = [0_u8; 6];
        begin[0] = CMD_OTA_BEGIN;
        begin[1] = 1;
        begin[2..6].copy_from_slice(&7_u32.to_le_bytes());
        assert_eq!(
            crate::handle_command(&mut state, &begin, &mut reply),
            Some(2)
        );
        for page in 0..PAGES_PER_SLOT {
            let mut pkt = [0_u8; 2 + PAGE_SIZE];
            pkt[0] = CMD_OTA_PAGE;
            pkt[1] = u8::try_from(page).unwrap();
            pkt[2..].copy_from_slice(&image[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]);
            assert_eq!(crate::handle_command(&mut state, &pkt, &mut reply), Some(2));
        }
        let crc = lcm_protocol::crc(&image).to_be_bytes();
        assert_eq!(
            crate::handle_command(&mut state, &[CMD_OTA_ARM, crc[0], crc[1]], &mut reply),
            Some(2)
        );

        // Pack two complete 16-byte recovery requests into one 64-byte chunk.
        let mut chunk = [0xee_u8; 64];
        let make_req = |page: u8| {
            let mut req = [0_u8; REQUEST_LEN];
            req[2..7].copy_from_slice(&FRAME_PREFIX);
            req[7] = 1;
            req[8] = page;
            req[9..13].copy_from_slice(&6_u32.to_le_bytes());
            assert!(seal_short_frame(&mut req));
            req
        };
        let req1 = make_req(31);
        let req2 = make_req(0);
        chunk[..REQUEST_LEN].copy_from_slice(&req1);
        chunk[REQUEST_LEN..2 * REQUEST_LEN].copy_from_slice(&req2);

        let mut offset = 0_usize;
        let mut tx_buf = [0xa5_u8; RESPONSE_LEN];

        // First request prepared at offset 16; counter not yet incremented.
        let action1 = state.process_rx_until_action(&chunk, &mut offset, &mut tx_buf);
        assert_eq!(offset, REQUEST_LEN);
        let TxAction::Recovery { generation: gen1 } = action1 else {
            panic!("expected recovery action 1, got {action1:?}");
        };
        assert_eq!(tx_buf[7], 1);
        assert_eq!(tx_buf[8], 31);
        assert_eq!(&tx_buf[9..13], &6_u32.to_le_bytes());
        assert_eq!(&tx_buf[13..141], &[31_u8; PAGE_SIZE]);
        assert_eq!(state.ota().snapshot().pages_sent, 0);
        assert_eq!(state.status_snapshot().tx_bytes, 0);

        // Simulate successful UART write for request 1.
        state.record_recovery_sent(gen1, RESPONSE_LEN);
        assert_eq!(state.ota().snapshot().state, crate::OtaState::Sending);
        assert_eq!(state.ota().snapshot().pages_sent, 1);
        assert_eq!(
            state.status_snapshot().tx_bytes,
            u32::try_from(RESPONSE_LEN).unwrap()
        );

        // Second request prepared at offset 32.
        let action2 = state.process_rx_until_action(&chunk, &mut offset, &mut tx_buf);
        assert_eq!(offset, 2 * REQUEST_LEN);
        let TxAction::Recovery { generation: gen2 } = action2 else {
            panic!("expected recovery action 2, got {action2:?}");
        };
        assert_eq!(tx_buf[7], 1);
        assert_eq!(tx_buf[8], 0);
        assert_eq!(&tx_buf[9..13], &6_u32.to_le_bytes());
        assert_eq!(&tx_buf[13..141], &[0_u8; PAGE_SIZE]);

        // Simulate FAILED UART write: do not call record_recovery_sent.
        assert_eq!(state.ota().snapshot().pages_sent, 1);
        assert_eq!(
            state.status_snapshot().tx_bytes,
            u32::try_from(RESPONSE_LEN).unwrap()
        );
        let _ = gen2;

        // Remaining bytes in chunk produce no action and preserve offset progression.
        let action3 = state.process_rx_until_action(&chunk, &mut offset, &mut tx_buf);
        assert_eq!(action3, TxAction::None);
        assert_eq!(offset, chunk.len());
    }
}
