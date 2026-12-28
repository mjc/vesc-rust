//! Shared bridge state between the UART polling worker and BLE app-data handler.

use lcm_protocol::recovery::RESPONSE_LEN;
use vesc_protocol::ShortFrameDecoder;

use crate::ota::OtaTransfer;
use crate::protocol::{MAX_CAPTURED_FRAME, MAX_TX_CHUNK, RX_RING_CAP, RecoveryFrame, UartStatus};
use crate::ring::RingBuffer;

/// Most recently captured valid short VESC frame seen on the LCM UART.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CapturedFrame {
    bytes: [u8; MAX_CAPTURED_FRAME],
    len: u8,
}

impl CapturedFrame {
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PendingTx {
    buf: [u8; MAX_TX_CHUNK],
    len: usize,
}

impl PendingTx {
    const fn new() -> Self {
        Self {
            buf: [0; MAX_TX_CHUNK],
            len: 0,
        }
    }

    fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(Self {
            buf: vescpkg_rs::init_zeroed_bytes(),
            len: 0,
        })
    }

    fn queue(&mut self, bytes: &[u8]) -> Option<u8> {
        if self.len != 0 || bytes.is_empty() || bytes.len() > MAX_TX_CHUNK {
            return None;
        }
        let len_u8 = u8::try_from(bytes.len()).ok()?;
        let dst = self.buf.get_mut(..bytes.len())?;
        dst.copy_from_slice(bytes);
        self.len = bytes.len();
        Some(len_u8)
    }

    fn take(&mut self, out: &mut [u8; MAX_TX_CHUNK]) -> usize {
        let len = self.len;
        if len == 0 {
            return 0;
        }
        if let (Some(src), Some(dst)) = (self.buf.get(..len), out.get_mut(..len)) {
            dst.copy_from_slice(src);
        }
        self.len = 0;
        len
    }

    fn clear(&mut self) {
        self.len = 0;
    }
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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
        self.rx_bytes = self.rx_bytes.wrapping_add(1);
        self.rx_ring.push(byte);
        if let Ok(Some(frame)) = self.parser.push(byte) {
            self.rx_frames = self.rx_frames.wrapping_add(1);
            if self.last_frame.record(frame)
                && let Some(recovery) = RecoveryFrame::parse(self.last_frame.as_slice())
            {
                return self.ota.handle_recovery_frame(recovery, ota_reply);
            }
        }
        false
    }

    /// Queue raw bytes to be sent to the LCM UART on the next worker tick.
    pub fn queue_tx(&mut self, bytes: &[u8]) -> Option<u8> {
        self.pending_tx.queue(bytes)
    }

    pub(crate) fn set_uart_status(&mut self, status: UartStatus) {
        self.uart_status = status;
    }

    pub(crate) fn record_tx_bytes(&mut self, written: usize) {
        if let Ok(written_u32) = u32::try_from(written) {
            self.tx_bytes = self.tx_bytes.wrapping_add(written_u32);
        }
    }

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
}
