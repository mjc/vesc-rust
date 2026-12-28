//! Wire protocol types, BLE command parser, reply encoder, and UART recovery codec.

use lcm_protocol::recovery::{
    CONFIRM_PAYLOAD_LEN, Confirmation, ImageVersion, PageIndex, REQUEST_PAYLOAD_LEN, RawHeader,
    RequestHeader, SlotId, decode_confirmation_from_validated_payload,
    decode_request_from_validated_payload,
};
use vesc_protocol::{LeReader, LeWriter, SHORT_FRAME_OVERHEAD, wire_enum};
use vescpkg_rs::UartError;

use crate::ota::OtaSnapshot;
use crate::state::{BridgeState, StatusSnapshot};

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

const ACK_LEN: usize = 2;
const STATUS_HEADER_LEN: usize = 15;
const OTA_STATUS_LEN: usize = 14;

const _: () = assert!(MAX_TX_CHUNK <= lcm_protocol::recovery::RESPONSE_LEN && MAX_TX_CHUNK <= 0xff);

wire_enum! {
    /// Status code describing `HW_UART_DEV` initialization.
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
        self.id()
    }
}

wire_enum! {
    /// State of the buffered local UART OTA sender.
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
}

impl OtaState {
    /// Return the wire state byte for `CMD_OTA_STATUS`.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.id()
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
    OtaBegin(Result<(SlotId, ImageVersion), OtaBeginError>),
    OtaPage {
        page: Option<PageIndex>,
        data: &'a [u8],
    },
    OtaArm {
        expected_crc: u16,
    },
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
                if !reader.is_empty() {
                    return None;
                }
                let args = SlotId::try_from_u8(slot)
                    .zip(ImageVersion::try_new(version))
                    .ok_or(OtaBeginError::InvalidArgs);
                Some(Self::OtaBegin(args))
            }
            CMD_OTA_PAGE => {
                let page = PageIndex::try_new(reader.read_u8().ok()?);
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

/// Recovery event decoded from a CRC-verified short VESC frame using the shared
/// `lcm-protocol` codec while preserving raw diagnostics for invalid requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RecoveryEvent {
    /// Valid loader poll requesting one 128-byte page for an inactive slot.
    Request(RequestHeader),
    /// Prefix-matched `REQUEST`-length frame with an invalid slot or page byte.
    InvalidRequest(RawHeader),
    /// Valid loader completion confirmation after committing and verifying the slot.
    Confirm(Confirmation),
}

impl RecoveryEvent {
    /// Parse a CRC-verified short VESC frame into a loader recovery event, if applicable.
    pub(crate) fn parse_verified_short_frame(short_frame: &[u8]) -> Option<Self> {
        let payload_len = short_frame.len().checked_sub(SHORT_FRAME_OVERHEAD)?;
        let payload = short_frame.get(2..2_usize.checked_add(payload_len)?)?;
        if let Ok(req) = <&[u8; REQUEST_PAYLOAD_LEN]>::try_from(payload) {
            return match decode_request_from_validated_payload(req) {
                Ok(header) => Some(Self::Request(header)),
                Err(err) => err.raw_header().map(Self::InvalidRequest),
            };
        }
        if let Ok(confirm) = <&[u8; CONFIRM_PAYLOAD_LEN]>::try_from(payload) {
            return decode_confirmation_from_validated_payload(confirm)
                .ok()
                .map(Self::Confirm);
        }
        None
    }
}

pub(crate) const fn observed_from_request(header: RequestHeader) -> (u8, u8, u32) {
    (
        header.slot.as_u8(),
        header.page.as_u8(),
        ImageVersion::option_to_raw(header.previous),
    )
}

#[cfg(test)]
pub(crate) use lcm_protocol::recovery::{
    CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_PREFIX, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN,
    RequestedPage, encode_loader_response_into,
};

fn encode_ack(dst: &mut [u8; ACK_LEN], cmd: u8, status: u8) -> usize {
    *dst = [cmd, status];
    ACK_LEN
}

fn encode_status(reply: &mut [u8], status: &StatusSnapshot<'_>) -> Option<usize> {
    let frame_len = u8::try_from(status.last_frame.len()).ok()?;
    let total_len = STATUS_HEADER_LEN.checked_add(status.last_frame.len())?;
    if reply.len() < total_len {
        return None;
    }
    let mut writer = LeWriter::new(reply);
    writer.write_u8(CMD_STATUS).ok()?;
    writer.write_u8(status.uart_status.id()).ok()?;
    writer.write_u32(status.rx_bytes).ok()?;
    writer.write_u32(status.tx_bytes).ok()?;
    writer.write_u32(status.rx_frames).ok()?;
    writer.write_u8(frame_len).ok()?;
    writer.write_bytes(status.last_frame).ok()?;
    Some(writer.written())
}

fn encode_ota_status(reply: &mut [u8], ota: &OtaSnapshot) -> Option<usize> {
    let (dst, _) = reply.split_first_chunk_mut::<OTA_STATUS_LEN>()?;
    let mut writer = LeWriter::new(dst);
    writer.write_u8(CMD_OTA_STATUS).ok()?;
    writer.write_u8(ota.state.id()).ok()?;
    writer.write_u8(ota.slot).ok()?;
    writer.write_u8(ota.pages_sent).ok()?;
    writer.write_u8(ota.last_request.slot).ok()?;
    writer.write_u8(ota.last_request.page).ok()?;
    writer.write_u32(ota.last_request.version).ok()?;
    writer.write_u32(ota.confirm_version).ok()?;
    Some(writer.written())
}

/// Handle one BLE `COMM_CUSTOM_APP_DATA` command against [`BridgeState`].
pub fn handle_command(state: &mut BridgeState, packet: &[u8], reply: &mut [u8]) -> Option<usize> {
    let command = Command::parse(packet)?;
    match command {
        Command::Status => {
            let status = state.status_snapshot();
            encode_status(reply, &status)
        }
        Command::SendRaw(payload) => {
            let (ack, _) = reply.split_first_chunk_mut::<ACK_LEN>()?;
            let status_byte = state.queue_tx(payload).unwrap_or(0xff);
            Some(encode_ack(ack, CMD_SEND_RAW, status_byte))
        }
        Command::DrainRx => {
            let (hdr, body) = reply.split_first_chunk_mut::<ACK_LEN>()?;
            let count = state.drain_rx(body);
            let count_u8 = u8::try_from(count).ok()?;
            *hdr = [CMD_DRAIN_RX, count_u8];
            Some(ACK_LEN.wrapping_add(count))
        }
        Command::Reset => {
            let (ack, _) = reply.split_first_chunk_mut::<ACK_LEN>()?;
            state.reset_stats();
            Some(encode_ack(ack, CMD_RESET, 0))
        }
        Command::OtaBegin(args) => {
            let (ack, _) = reply.split_first_chunk_mut::<ACK_LEN>()?;
            let status_byte = match args {
                Ok((slot, version)) => {
                    state.ota_mut().begin(slot, version);
                    0
                }
                Err(err) => err.as_u8(),
            };
            Some(encode_ack(ack, CMD_OTA_BEGIN, status_byte))
        }
        Command::OtaPage { page, data } => {
            let (ack, _) = reply.split_first_chunk_mut::<ACK_LEN>()?;
            let status_byte = match page {
                Some(page_index) => state.ota_mut().write_page(page_index, data),
                None => OtaPageStatus::Rejected,
            }
            .as_u8();
            Some(encode_ack(ack, CMD_OTA_PAGE, status_byte))
        }
        Command::OtaArm { expected_crc } => {
            let (ack, _) = reply.split_first_chunk_mut::<ACK_LEN>()?;
            let status_byte = match state.ota_mut().arm(expected_crc) {
                Ok(()) => 0,
                Err(err) => err.as_u8(),
            };
            Some(encode_ack(ack, CMD_OTA_ARM, status_byte))
        }
        Command::OtaStatus => {
            let ota = state.ota().snapshot();
            encode_ota_status(reply, &ota)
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
            Some(Command::OtaBegin(Ok((
                SlotId::B,
                ImageVersion::try_new(0x1234_5678).unwrap(),
            ))))
        );
        assert_eq!(
            Command::parse(&[CMD_OTA_BEGIN, 2, 1, 0, 0, 0]),
            Some(Command::OtaBegin(Err(OtaBeginError::InvalidArgs)))
        );
        assert_eq!(
            Command::parse(&[CMD_OTA_BEGIN, 0, 0, 0, 0, 0]),
            Some(Command::OtaBegin(Err(OtaBeginError::InvalidArgs)))
        );
        assert_eq!(Command::parse(&[CMD_OTA_BEGIN, 1, 0, 0, 0]), None);
        assert_eq!(Command::parse(&[CMD_OTA_BEGIN, 1, 0, 0, 0, 0, 0]), None);

        assert_eq!(
            Command::parse(&[CMD_OTA_PAGE, 7, 0xaa, 0xbb]),
            Some(Command::OtaPage {
                page: PageIndex::try_new(7),
                data: &[0xaa, 0xbb][..],
            })
        );
        assert_eq!(
            Command::parse(&[CMD_OTA_PAGE, 32, 0xaa]),
            Some(Command::OtaPage {
                page: None,
                data: &[0xaa][..],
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
    fn encode_ack_and_status_enforces_bounds_without_panicking() {
        let mut ack = [0xa5_u8; ACK_LEN];
        assert_eq!(encode_ack(&mut ack, CMD_RESET, 0), ACK_LEN);
        assert_eq!(ack, [CMD_RESET, 0]);

        let status = StatusSnapshot {
            uart_status: UartStatus::Ready,
            rx_bytes: 0x0102_0304,
            tx_bytes: 0x0506_0708,
            rx_frames: 0x090a_0b0c,
            last_frame: &[0x02, 0x01, 0xaa, 0xbb, 0xcc, 0x03],
        };
        let mut tiny = [0xa5_u8; STATUS_HEADER_LEN + 5];
        assert_eq!(encode_status(&mut tiny, &status), None);
        assert!(tiny.iter().all(|&b| b == 0xa5));

        let mut exact = [0xa5_u8; STATUS_HEADER_LEN + 6];
        assert_eq!(encode_status(&mut exact, &status), Some(exact.len()));
        assert_eq!(
            exact,
            [
                CMD_STATUS,
                UartStatus::Ready.id(),
                0x04,
                0x03,
                0x02,
                0x01,
                0x08,
                0x07,
                0x06,
                0x05,
                0x0c,
                0x0b,
                0x0a,
                0x09,
                6,
                0x02,
                0x01,
                0xaa,
                0xbb,
                0xcc,
                0x03,
            ]
        );
    }

    #[test]
    fn parses_recovery_request_and_confirm_and_encodes_response() {
        use vesc_protocol::seal_short_frame;

        let mut req = [0_u8; REQUEST_LEN];
        req[2..7].copy_from_slice(&FRAME_PREFIX);
        req[7] = 1;
        req[8] = 5;
        req[9..13].copy_from_slice(&42_u32.to_le_bytes());
        assert!(seal_short_frame(&mut req));

        let header = RequestHeader {
            slot: SlotId::B,
            page: RequestedPage::try_from_u8(5).unwrap(),
            previous: ImageVersion::try_new(42),
        };
        assert_eq!(
            RecoveryEvent::parse_verified_short_frame(&req),
            Some(RecoveryEvent::Request(header))
        );

        let mut bad_page_req = req;
        bad_page_req[8] = 32;
        assert!(seal_short_frame(&mut bad_page_req));
        assert_eq!(
            RecoveryEvent::parse_verified_short_frame(&bad_page_req),
            Some(RecoveryEvent::InvalidRequest(RawHeader {
                slot: 1,
                page: 32,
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
            RecoveryEvent::parse_verified_short_frame(&confirm),
            Some(RecoveryEvent::Confirm(Confirmation {
                slot: SlotId::A,
                version: ImageVersion::try_new(99).unwrap(),
            }))
        );

        // Wrong prefix or length is ignored.
        let mut bad_prefix = req;
        bad_prefix[6] = 0xfe;
        assert_eq!(RecoveryEvent::parse_verified_short_frame(&bad_prefix), None);
        assert_eq!(RecoveryEvent::parse_verified_short_frame(&req[..10]), None);

        // Encode response using shared lcm-protocol encoder and verify CRC + zeroed tag region.
        let page = [0x5a_u8; PAGE_SIZE];
        let mut out = [0xff_u8; RESPONSE_LEN];
        encode_loader_response_into(header, &page, &mut out);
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
