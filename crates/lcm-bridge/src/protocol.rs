//! Wire protocol types, BLE command parser, reply encoder, and UART recovery codec.

use core::ops::Range;

use lcm_protocol::recovery::{CONFIRM_LEN, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN, SLOT_SIZE};

// Matches lcm_protocol::recovery (not yet pub on main).
const DONE_PAGE_INDEX: u8 = 0xff;
const FRAME_PREFIX: [u8; 5] = [36, 0xf5, b'P', b'V', 1];
use vesc_protocol::{LeReader, seal_short_frame};
use vescpkg_rs::UartError;

use crate::state::BridgeState;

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

/// Number of 128-byte pages in a 4 KiB LCM application slot.
pub(crate) const PAGES_PER_SLOT: usize = SLOT_SIZE / PAGE_SIZE;
const PAGES_PER_SLOT_U8: u8 = 32;
const SHORT_FRAME_HEADER_LEN: usize = 2;
const SHORT_FRAME_TRAILER_LEN: usize = 3;
const RECOVERY_HEADER_LEN: usize = FRAME_PREFIX.len() + 1 + 1 + 4;
const RECOVERY_TAG_LEN: usize = 32;

const _: () = assert!(PAGES_PER_SLOT == 32 && PAGES_PER_SLOT_U8 == 32);
const _: () =
    assert!(REQUEST_LEN == SHORT_FRAME_HEADER_LEN + RECOVERY_HEADER_LEN + SHORT_FRAME_TRAILER_LEN);
const _: () = assert!(
    RESPONSE_LEN
        == SHORT_FRAME_HEADER_LEN
            + RECOVERY_HEADER_LEN
            + PAGE_SIZE
            + RECOVERY_TAG_LEN
            + SHORT_FRAME_TRAILER_LEN
);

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
    pub(crate) const fn from_error(err: UartError) -> Self {
        match err {
            UartError::Unavailable => Self::Unavailable,
            UartError::Busy => Self::Busy,
            _ => Self::Rejected,
        }
    }

    /// Return the wire status code byte for `CMD_STATUS`.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::NotStarted => 0,
            Self::Ready => 1,
            Self::Unavailable => 2,
            Self::Busy => 3,
            Self::Rejected => 4,
        }
    }
}

impl From<UartStatus> for u8 {
    fn from(status: UartStatus) -> Self {
        status.as_u8()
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
    /// Return the wire state byte for `CMD_OTA_STATUS`.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::Loading => 1,
            Self::Armed => 2,
            Self::Sending => 3,
            Self::Done => 4,
            Self::Error => 5,
        }
    }

    /// Return `true` when the bridge is actively waiting for or serving loader requests.
    #[must_use]
    pub const fn is_active(self) -> bool {
        match self {
            Self::Armed | Self::Sending => true,
            Self::Idle | Self::Loading | Self::Done | Self::Error => false,
        }
    }
}

impl From<OtaState> for u8 {
    fn from(state: OtaState) -> Self {
        state.as_u8()
    }
}

/// Validated dual-slot application target (`0` = slot A, `1` = slot B).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum SlotId {
    A = 0,
    B = 1,
}

impl SlotId {
    pub(crate) const fn try_from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::A),
            1 => Some(Self::B),
            _ => None,
        }
    }

    pub(crate) const fn as_u8(self) -> u8 {
        match self {
            Self::A => 0,
            Self::B => 1,
        }
    }
}

/// Validated 128-byte page index within a 4 KiB application slot (`0..32`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct PageIndex(u8);

impl PageIndex {
    pub(crate) const fn try_new(raw: u8) -> Option<Self> {
        if raw < PAGES_PER_SLOT_U8 {
            Some(Self(raw))
        } else {
            None
        }
    }

    pub(crate) const fn as_u8(self) -> u8 {
        self.0
    }

    pub(crate) fn byte_range(self) -> Option<Range<usize>> {
        let start = usize::from(self.0).checked_mul(PAGE_SIZE)?;
        let end = start.checked_add(PAGE_SIZE)?;
        Some(start..end)
    }

    pub(crate) fn mask_bit(self) -> u32 {
        1_u32.checked_shl(u32::from(self.0)).unwrap_or(0)
    }
}

/// Failure returned by `CMD_OTA_BEGIN`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum OtaBeginError {
    /// Slot index was outside `0..=1` or version was zero.
    InvalidArgs = 1,
}

impl OtaBeginError {
    pub(crate) const fn as_u8(self) -> u8 {
        match self {
            Self::InvalidArgs => 1,
        }
    }
}

/// Wire reply code returned by `CMD_OTA_PAGE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum OtaPageStatus {
    /// Page accepted into the slot buffer; echoes the page index (`0..32`).
    Accepted(PageIndex),
    /// Payload length did not equal [`PAGE_SIZE`].
    InvalidLength,
    /// Bridge was not in `Loading` state or page index was out of range.
    Rejected,
}

impl OtaPageStatus {
    pub(crate) const fn as_u8(self) -> u8 {
        match self {
            Self::Accepted(page) => page.as_u8(),
            Self::InvalidLength => 0xfe,
            Self::Rejected => 0xff,
        }
    }
}

/// Failure returned by `CMD_OTA_ARM`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum OtaArmError {
    /// Bridge was not in `Loading` state.
    NotLoading = 1,
    /// Not all 32 slot pages have been uploaded.
    IncompletePages = 2,
    /// Full-slot CRC-16/XMODEM did not match the host's expected CRC.
    CrcMismatch = 3,
}

impl OtaArmError {
    pub(crate) const fn as_u8(self) -> u8 {
        match self {
            Self::NotLoading => 1,
            Self::IncompletePages => 2,
            Self::CrcMismatch => 3,
        }
    }
}

/// Decoded `COMM_CUSTOM_APP_DATA` bridge command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Command<'a> {
    Status,
    SendRaw(&'a [u8]),
    DrainRx,
    Reset,
    OtaBegin { slot: u8, version: u32 },
    OtaPage { page: u8, data: &'a [u8] },
    OtaArm { expected_crc: u16 },
    OtaStatus,
}

impl<'a> Command<'a> {
    pub(crate) fn parse(packet: &'a [u8]) -> Option<Self> {
        let mut reader = LeReader::new(packet);
        match reader.read_u8().ok()? {
            CMD_STATUS => reader.is_empty().then_some(Self::Status),
            CMD_SEND_RAW => Some(Self::SendRaw(reader.rest())),
            CMD_DRAIN_RX => reader.is_empty().then_some(Self::DrainRx),
            CMD_RESET => reader.is_empty().then_some(Self::Reset),
            CMD_OTA_BEGIN => {
                let slot = reader.read_u8().ok()?;
                let version = reader.read_u32().ok()?;
                reader
                    .is_empty()
                    .then_some(Self::OtaBegin { slot, version })
            }
            CMD_OTA_PAGE => {
                let page = reader.read_u8().ok()?;
                Some(Self::OtaPage {
                    page,
                    data: reader.rest(),
                })
            }
            CMD_OTA_ARM => {
                let crc_bytes = reader.read_array::<2>().ok()?;
                reader.is_empty().then_some(Self::OtaArm {
                    expected_crc: u16::from_be_bytes(crc_bytes),
                })
            }
            CMD_OTA_STATUS => reader.is_empty().then_some(Self::OtaStatus),
            _ => None,
        }
    }
}

/// Checked cursor for encoding variable-length bridge replies without raw offset indexing.
pub(crate) struct ReplyWriter<'a> {
    buf: &'a mut [u8],
    written: usize,
}

impl<'a> ReplyWriter<'a> {
    pub(crate) const fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, written: 0 }
    }

    pub(crate) fn write_u8(&mut self, value: u8) -> Option<()> {
        let buf = core::mem::take(&mut self.buf);
        let (head, tail) = buf.split_first_mut()?;
        *head = value;
        self.buf = tail;
        self.written = self.written.wrapping_add(1);
        Some(())
    }

    pub(crate) fn write_u32_le(&mut self, value: u32) -> Option<()> {
        self.write_bytes(&value.to_le_bytes())
    }

    pub(crate) fn write_bytes(&mut self, src: &[u8]) -> Option<()> {
        let buf = core::mem::take(&mut self.buf);
        let (head, tail) = buf.split_at_mut_checked(src.len())?;
        head.copy_from_slice(src);
        self.buf = tail;
        self.written = self.written.wrapping_add(src.len());
        Some(())
    }

    pub(crate) fn write_ack(mut self, cmd: u8, status: u8) -> Option<usize> {
        self.write_u8(cmd)?;
        self.write_u8(status)?;
        Some(self.finish())
    }

    /// Reserve one `u8` length prefix, let `fill` write into the remaining slice,
    /// and backfill the actual written byte count.
    pub(crate) fn write_u8_len_prefixed(
        &mut self,
        fill: impl FnOnce(&mut [u8]) -> usize,
    ) -> Option<()> {
        let buf = core::mem::take(&mut self.buf);
        let (len_slot, body) = buf.split_first_mut()?;
        let count = fill(body);
        let count_u8 = u8::try_from(count).ok()?;
        let (_, tail) = body.split_at_mut_checked(count)?;
        *len_slot = count_u8;
        self.buf = tail;
        self.written = self.written.wrapping_add(1).wrapping_add(count);
        Some(())
    }

    pub(crate) const fn finish(self) -> usize {
        self.written
    }
}

/// Decoded header fields shared by `lcm-loader` `REQUEST` and `CONFIRM` frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct RecoveryHeader {
    pub(crate) slot: u8,
    pub(crate) page: u8,
    pub(crate) version: u32,
}

impl RecoveryHeader {
    /// Encode a complete sealed `RESPONSE_LEN` short VESC frame for `page_bytes`
    /// with a zeroed 32-byte tag region (matching the Cortex-M0 bootloader).
    pub(crate) fn encode_response(
        self,
        page_bytes: &[u8; PAGE_SIZE],
        out: &mut [u8; RESPONSE_LEN],
    ) -> bool {
        out.fill(0);
        let Some(payload_dst) = out.get_mut(SHORT_FRAME_HEADER_LEN..) else {
            return false;
        };
        let mut writer = ReplyWriter::new(payload_dst);
        let encoded = writer.write_bytes(&FRAME_PREFIX).is_some()
            && writer.write_u8(self.slot).is_some()
            && writer.write_u8(self.page).is_some()
            && writer.write_u32_le(self.version).is_some()
            && writer.write_bytes(page_bytes).is_some();
        encoded && seal_short_frame(out)
    }
}

/// Validated `lcm-loader` UART recovery frame parsed from a short VESC frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RecoveryFrame {
    /// Loader poll requesting one 128-byte page for an inactive slot.
    Request(RecoveryHeader),
    /// Loader completion confirmation after committing and verifying the slot.
    Confirm(RecoveryHeader),
}

impl RecoveryFrame {
    /// Parse a CRC-verified short VESC frame into a loader recovery frame, if applicable.
    pub(crate) fn parse(short_frame: &[u8]) -> Option<Self> {
        let mut reader = LeReader::new(short_frame);
        let _frame_header = reader.read_array::<SHORT_FRAME_HEADER_LEN>().ok()?;
        let prefix = reader.read_array::<{ FRAME_PREFIX.len() }>().ok()?;
        if prefix != FRAME_PREFIX {
            return None;
        }
        let header = RecoveryHeader {
            slot: reader.read_u8().ok()?,
            page: reader.read_u8().ok()?,
            version: reader.read_u32().ok()?,
        };
        if short_frame.len() == CONFIRM_LEN && header.page == DONE_PAGE_INDEX {
            Some(Self::Confirm(header))
        } else if short_frame.len() == REQUEST_LEN {
            Some(Self::Request(header))
        } else {
            None
        }
    }
}

/// Handle one BLE `COMM_CUSTOM_APP_DATA` command against [`BridgeState`].
pub fn handle_command(state: &mut BridgeState, packet: &[u8], reply: &mut [u8]) -> Option<usize> {
    let command = Command::parse(packet)?;
    let mut writer = ReplyWriter::new(reply);
    match command {
        Command::Status => {
            let status = state.status_snapshot();
            let frame_len = u8::try_from(status.last_frame.len()).ok()?;
            writer.write_u8(CMD_STATUS)?;
            writer.write_u8(status.uart_status.as_u8())?;
            writer.write_u32_le(status.rx_bytes)?;
            writer.write_u32_le(status.tx_bytes)?;
            writer.write_u32_le(status.rx_frames)?;
            writer.write_u8(frame_len)?;
            writer.write_bytes(status.last_frame)?;
            Some(writer.finish())
        }
        Command::SendRaw(payload) => {
            let status_byte = state.queue_tx(payload).unwrap_or(0xff);
            writer.write_ack(CMD_SEND_RAW, status_byte)
        }
        Command::DrainRx => {
            writer.write_u8(CMD_DRAIN_RX)?;
            writer.write_u8_len_prefixed(|dst| state.drain_rx(dst))?;
            Some(writer.finish())
        }
        Command::Reset => {
            state.reset_stats();
            writer.write_ack(CMD_RESET, 0)
        }
        Command::OtaBegin { slot, version } => {
            let status_byte = match state.ota_mut().begin(slot, version) {
                Ok(()) => 0,
                Err(err) => err.as_u8(),
            };
            writer.write_ack(CMD_OTA_BEGIN, status_byte)
        }
        Command::OtaPage { page, data } => {
            let status_byte = state.ota_mut().write_page(page, data).as_u8();
            writer.write_ack(CMD_OTA_PAGE, status_byte)
        }
        Command::OtaArm { expected_crc } => {
            let status_byte = match state.ota_mut().arm(expected_crc) {
                Ok(()) => 0,
                Err(err) => err.as_u8(),
            };
            writer.write_ack(CMD_OTA_ARM, status_byte)
        }
        Command::OtaStatus => {
            let ota = state.ota().snapshot();
            writer.write_u8(CMD_OTA_STATUS)?;
            writer.write_u8(ota.state.as_u8())?;
            writer.write_u8(ota.slot)?;
            writer.write_u8(ota.pages_sent)?;
            writer.write_u8(ota.last_request.slot)?;
            writer.write_u8(ota.last_request.page)?;
            writer.write_u32_le(ota.last_request.version)?;
            writer.write_u32_le(ota.confirm_version)?;
            Some(writer.finish())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_all_valid_commands_and_rejects_malformed_inputs() {
        assert_eq!(Command::parse(&[]), None);
        assert_eq!(Command::parse(&[0x99]), None);

        assert_eq!(Command::parse(&[CMD_STATUS]), Some(Command::Status));
        assert_eq!(Command::parse(&[CMD_STATUS, 0]), None);

        assert_eq!(
            Command::parse(&[CMD_SEND_RAW]),
            Some(Command::SendRaw(&[][..]))
        );
        assert_eq!(
            Command::parse(&[CMD_SEND_RAW, 1, 2, 3]),
            Some(Command::SendRaw(&[1, 2, 3][..]))
        );

        assert_eq!(Command::parse(&[CMD_DRAIN_RX]), Some(Command::DrainRx));
        assert_eq!(Command::parse(&[CMD_DRAIN_RX, 1]), None);

        assert_eq!(Command::parse(&[CMD_RESET]), Some(Command::Reset));
        assert_eq!(Command::parse(&[CMD_RESET, 1]), None);

        assert_eq!(
            Command::parse(&[CMD_OTA_BEGIN, 1, 0x78, 0x56, 0x34, 0x12]),
            Some(Command::OtaBegin {
                slot: 1,
                version: 0x1234_5678,
            })
        );
        assert_eq!(Command::parse(&[CMD_OTA_BEGIN, 1, 0, 0, 0]), None);
        assert_eq!(Command::parse(&[CMD_OTA_BEGIN, 1, 0, 0, 0, 0, 0]), None);

        assert_eq!(
            Command::parse(&[CMD_OTA_PAGE, 7, 0xaa, 0xbb]),
            Some(Command::OtaPage {
                page: 7,
                data: &[0xaa, 0xbb][..],
            })
        );
        assert_eq!(Command::parse(&[CMD_OTA_PAGE]), None);

        assert_eq!(
            Command::parse(&[CMD_OTA_ARM, 0x12, 0x34]),
            Some(Command::OtaArm {
                expected_crc: 0x1234,
            })
        );
        assert_eq!(Command::parse(&[CMD_OTA_ARM, 0x12]), None);
        assert_eq!(Command::parse(&[CMD_OTA_ARM, 0x12, 0x34, 0x56]), None);

        assert_eq!(Command::parse(&[CMD_OTA_STATUS]), Some(Command::OtaStatus));
        assert_eq!(Command::parse(&[CMD_OTA_STATUS, 0]), None);
    }

    #[test]
    fn reply_writer_enforces_bounds_without_panicking() {
        let mut small = [0_u8; 3];
        let mut writer = ReplyWriter::new(&mut small);
        assert_eq!(writer.write_u8(0x01), Some(()));
        assert_eq!(writer.write_u32_le(0x1122_3344), None);

        let mut exact = [0_u8; 5];
        let mut writer = ReplyWriter::new(&mut exact);
        assert_eq!(writer.write_u8(0xaa), Some(()));
        assert_eq!(writer.write_u32_le(0x1122_3344), Some(()));
        assert_eq!(writer.finish(), 5);
        assert_eq!(exact, [0xaa, 0x44, 0x33, 0x22, 0x11]);

        let mut prefixed = [0_u8; 4];
        let mut writer = ReplyWriter::new(&mut prefixed);
        assert_eq!(writer.write_u8(CMD_DRAIN_RX), Some(()));
        assert_eq!(
            writer.write_u8_len_prefixed(|dst| {
                dst[0] = 0x10;
                dst[1] = 0x20;
                2
            }),
            Some(())
        );
        assert_eq!(writer.finish(), 4);
        assert_eq!(prefixed, [CMD_DRAIN_RX, 2, 0x10, 0x20]);
    }

    #[test]
    fn parses_recovery_request_and_confirm_and_encodes_response() {
        let mut req = [0_u8; REQUEST_LEN];
        req[2..7].copy_from_slice(&FRAME_PREFIX);
        req[7] = 1;
        req[8] = 5;
        req[9..13].copy_from_slice(&42_u32.to_le_bytes());
        assert!(seal_short_frame(&mut req));

        let parsed = RecoveryFrame::parse(&req);
        assert_eq!(
            parsed,
            Some(RecoveryFrame::Request(RecoveryHeader {
                slot: 1,
                page: 5,
                version: 42,
            }))
        );

        let mut confirm = [0_u8; CONFIRM_LEN];
        confirm[2..7].copy_from_slice(&FRAME_PREFIX);
        confirm[7] = 0;
        confirm[8] = DONE_PAGE_INDEX;
        confirm[9..13].copy_from_slice(&99_u32.to_le_bytes());
        assert!(seal_short_frame(&mut confirm));
        assert_eq!(
            RecoveryFrame::parse(&confirm),
            Some(RecoveryFrame::Confirm(RecoveryHeader {
                slot: 0,
                page: DONE_PAGE_INDEX,
                version: 99,
            }))
        );

        // Wrong prefix or length is ignored.
        let mut bad_prefix = req;
        bad_prefix[6] = 0xfe;
        assert_eq!(RecoveryFrame::parse(&bad_prefix), None);
        assert_eq!(RecoveryFrame::parse(&req[..10]), None);

        // Encode response and verify CRC + zeroed tag region.
        let page = [0x5a_u8; PAGE_SIZE];
        let mut out = [0xff_u8; RESPONSE_LEN];
        let header = RecoveryHeader {
            slot: 1,
            page: 5,
            version: 42,
        };
        assert!(header.encode_response(&page, &mut out));
        assert_eq!(out[0], vesc_protocol::SHORT_FRAME_START);
        assert_eq!(out[1], u8::try_from(RESPONSE_LEN - 5).unwrap());
        assert_eq!(&out[2..13], &req[2..13]);
        assert_eq!(&out[13..141], &page);
        assert_eq!(&out[141..173], &[0_u8; 32]);
        assert_eq!(
            u16::from_be_bytes([out[173], out[174]]),
            lcm_protocol::crc(&out[2..173])
        );
        assert_eq!(out[175], vesc_protocol::SHORT_FRAME_END);
    }

    #[test]
    fn enum_wire_codes_match_protocol() {
        assert_eq!(u8::from(UartStatus::NotStarted), 0);
        assert_eq!(u8::from(UartStatus::Ready), 1);
        assert_eq!(u8::from(UartStatus::Unavailable), 2);
        assert_eq!(u8::from(UartStatus::Busy), 3);
        assert_eq!(u8::from(UartStatus::Rejected), 4);

        assert_eq!(u8::from(OtaState::Idle), 0);
        assert_eq!(u8::from(OtaState::Loading), 1);
        assert_eq!(u8::from(OtaState::Armed), 2);
        assert_eq!(u8::from(OtaState::Sending), 3);
        assert_eq!(u8::from(OtaState::Done), 4);
        assert_eq!(u8::from(OtaState::Error), 5);

        assert!(!OtaState::Idle.is_active());
        assert!(!OtaState::Loading.is_active());
        assert!(OtaState::Armed.is_active());
        assert!(OtaState::Sending.is_active());
        assert!(!OtaState::Done.is_active());
        assert!(!OtaState::Error.is_active());
    }
}
