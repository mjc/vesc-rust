//! Shared fixed-size recovery frame codec (`REQUEST`, `RESPONSE`, and `CONFIRM`).

use super::{
    CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_DATA_OFFSET, FRAME_PREFIX, FRAME_PREFIX_OFFSET,
    FRAME_TAG_OFFSET, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN,
    layout::{ImageVersion, RequestedPage, SlotId},
    read_u32_le_from_array, seal_frame,
};

/// Payload byte length inside a [`REQUEST_LEN`] short frame (`11`).
pub const REQUEST_PAYLOAD_LEN: usize = REQUEST_LEN - vesc_protocol::SHORT_FRAME_OVERHEAD;
/// Payload byte length inside a [`CONFIRM_LEN`] short frame (`43`).
pub const CONFIRM_PAYLOAD_LEN: usize = CONFIRM_LEN - vesc_protocol::SHORT_FRAME_OVERHEAD;
/// Payload byte length inside a [`RESPONSE_LEN`] short frame (`171`).
pub const RESPONSE_PAYLOAD_LEN: usize = RESPONSE_LEN - vesc_protocol::SHORT_FRAME_OVERHEAD;
/// Byte length of the common recovery header (`prefix[5] + slot[1] + page[1] + version[4]`).
const HEADER_LEN: usize = FRAME_PREFIX.len() + 1 + 1 + 4;
const TAG_LEN: usize = 32;

const _: () = assert!(HEADER_LEN == REQUEST_PAYLOAD_LEN);
const _: () = assert!(REQUEST_PAYLOAD_LEN == 11);
const _: () = assert!(FRAME_PREFIX_OFFSET + HEADER_LEN == FRAME_DATA_OFFSET);
const _: () = assert!(FRAME_DATA_OFFSET == 13);
const _: () = assert!(CONFIRM_PAYLOAD_LEN == REQUEST_PAYLOAD_LEN + TAG_LEN);
const _: () = assert!(RESPONSE_PAYLOAD_LEN == REQUEST_PAYLOAD_LEN + PAGE_SIZE + TAG_LEN);

/// Unvalidated header bytes captured from a prefix-matched recovery frame.
///
/// Preserves raw slot/page/version values so callers such as `lcm-bridge` can
/// retain diagnostics when typed validation rejects a request.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RawHeader {
    /// Raw wire slot byte.
    pub slot: u8,
    /// Raw wire page byte.
    pub page: u8,
    /// Raw little-endian version word.
    pub version: u32,
}

/// Decoded header shared by recovery `REQUEST` and `RESPONSE` frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RequestHeader {
    /// Target application slot for the update.
    pub slot: SlotId,
    /// Requested page (`Manifest` or body page `0..31`).
    pub page: RequestedPage,
    /// Currently installed version in the active slot (`0` on the wire when absent).
    pub previous: Option<ImageVersion>,
}

/// Decoded payload header of a loader `CONFIRM` frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Confirmation {
    /// Newly committed and verified application slot.
    pub slot: SlotId,
    /// Newly committed non-zero RFC 1982 image version.
    pub version: ImageVersion,
}

impl Confirmation {
    /// Write a CRC-framed 48-byte completion frame into `out`.
    ///
    /// Tag bytes are zeroed because the bootloader omits HMAC.
    pub fn encode_into(self, out: &mut [u8; CONFIRM_LEN]) {
        encode_confirmation_into(self, out);
    }

    /// Build a CRC-framed 48-byte completion frame.
    #[must_use]
    pub fn encode(self) -> [u8; CONFIRM_LEN] {
        let mut out = [0u8; CONFIRM_LEN];
        self.encode_into(&mut out);
        out
    }
}

/// Request header with validated slot and raw page byte (which may be `DONE_PAGE_INDEX`).
#[cfg(not(target_os = "none"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ValidatedSlotHeader {
    pub(crate) slot: SlotId,
    pub(crate) page: u8,
    pub(crate) previous: Option<ImageVersion>,
}

/// Parsed recovery frame emitted by `lcm-loader` over UART.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RecoveryMessage {
    /// Poll requesting one 128-byte page for an inactive slot.
    Request(RequestHeader),
    /// Completion frame emitted after manifest commit and readback.
    Confirm(Confirmation),
}

/// Borrowed view of a validated 176-byte recovery `RESPONSE` frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResponseView<'a> {
    /// Request header echoed by the sender.
    pub header: RequestHeader,
    /// 128-byte page payload (manifest page or body page).
    pub page: &'a [u8; PAGE_SIZE],
    /// 32-byte tag region (HMAC-SHA256 from host sender, or zeroed from bridge).
    pub tag: &'a [u8; TAG_LEN],
}

/// Reason a recovery wire frame could not be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// Short-frame delimiters, declared length, or CRC-16/XMODEM was invalid.
    InvalidFraming,
    /// Payload length did not match a recovery message size.
    InvalidLength {
        /// Actual payload length in bytes.
        actual: usize,
    },
    /// Payload did not begin with [`FRAME_PREFIX`].
    WrongPrefix,
    /// Slot byte was neither `0` (slot A) nor `1` (slot B).
    InvalidSlot(RawHeader),
    /// Page byte was invalid for the message type.
    InvalidPage(RawHeader),
    /// Confirmation frame carried version `0`.
    ZeroVersion {
        /// Validated slot byte from the confirmation header.
        slot: SlotId,
    },
}

impl FrameError {
    /// Return the raw unvalidated header when the error was an invalid slot or page byte.
    #[must_use]
    pub const fn raw_header(self) -> Option<RawHeader> {
        match self {
            Self::InvalidSlot(raw) | Self::InvalidPage(raw) => Some(raw),
            Self::InvalidFraming
            | Self::InvalidLength { .. }
            | Self::WrongPrefix
            | Self::ZeroVersion { .. } => None,
        }
    }
}

#[cfg(not(target_os = "none"))]
impl core::fmt::Display for FrameError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidFraming => f.write_str("invalid short-frame delimiters or CRC"),
            Self::InvalidLength { actual } => {
                write!(f, "unexpected recovery payload length: {actual}")
            }
            Self::WrongPrefix => f.write_str("unexpected recovery frame prefix"),
            Self::InvalidSlot(raw) => write!(f, "invalid recovery slot byte: {}", raw.slot),
            Self::InvalidPage(raw) => write!(f, "invalid recovery page byte: {}", raw.page),
            Self::ZeroVersion { .. } => f.write_str("confirmation version must be non-zero"),
        }
    }
}

#[cfg(not(target_os = "none"))]
impl core::error::Error for FrameError {}

const fn parse_raw_header(header: &[u8; HEADER_LEN]) -> Result<RawHeader, FrameError> {
    let Some((prefix, rest)) = header.split_first_chunk::<{ FRAME_PREFIX.len() }>() else {
        unreachable!()
    };
    if prefix[0] != FRAME_PREFIX[0]
        || prefix[1] != FRAME_PREFIX[1]
        || prefix[2] != FRAME_PREFIX[2]
        || prefix[3] != FRAME_PREFIX[3]
        || prefix[4] != FRAME_PREFIX[4]
    {
        return Err(FrameError::WrongPrefix);
    }
    let Some((&[slot, page], version_bytes)) = rest.split_first_chunk::<2>() else {
        unreachable!()
    };
    let Some((version_arr, _)) = version_bytes.split_first_chunk::<4>() else {
        unreachable!()
    };
    Ok(RawHeader {
        slot,
        page,
        version: u32::from_le_bytes(*version_arr),
    })
}

fn validate_request_header(raw: RawHeader) -> Result<RequestHeader, FrameError> {
    let Some(slot) = SlotId::try_from_u8(raw.slot) else {
        return Err(FrameError::InvalidSlot(raw));
    };
    let Some(page) = RequestedPage::try_from_u8(raw.page) else {
        return Err(FrameError::InvalidPage(raw));
    };
    Ok(RequestHeader {
        slot,
        page,
        previous: ImageVersion::try_new(raw.version),
    })
}

fn validate_confirmation_header(raw: RawHeader) -> Result<Confirmation, FrameError> {
    let Some(slot) = SlotId::try_from_u8(raw.slot) else {
        return Err(FrameError::InvalidSlot(raw));
    };
    if raw.page != DONE_PAGE_INDEX {
        return Err(FrameError::InvalidPage(raw));
    }
    let Some(version) = ImageVersion::try_new(raw.version) else {
        return Err(FrameError::ZeroVersion { slot });
    };
    Ok(Confirmation { slot, version })
}

fn verify_fixed_frame<const FRAME_LEN: usize, const PAYLOAD_LEN: usize>(
    frame: &[u8; FRAME_LEN],
) -> Option<&[u8; PAYLOAD_LEN]> {
    const {
        assert!(PAYLOAD_LEN > 0);
        assert!(PAYLOAD_LEN <= 255);
        assert!(FRAME_LEN == PAYLOAD_LEN + vesc_protocol::SHORT_FRAME_OVERHEAD);
    }
    vesc_protocol::parse_short_frame(frame)?.try_into().ok()
}

/// Decode a `REQUEST` from an already CRC-validated 11-byte VESC short-frame payload.
///
/// Use [`decode_request`] when the input is an unvalidated 16-byte wire frame.
///
/// # Errors
///
/// Returns [`FrameError`] if the prefix, slot byte, or page byte is invalid.
pub fn decode_request_from_validated_payload(
    payload: &[u8; REQUEST_PAYLOAD_LEN],
) -> Result<RequestHeader, FrameError> {
    let raw = parse_raw_header(payload)?;
    validate_request_header(raw)
}

/// Decode a `CONFIRM` from an already CRC-validated 43-byte VESC short-frame payload.
///
/// Use [`decode_confirmation`] when the input is an unvalidated 48-byte wire frame.
///
/// # Errors
///
/// Returns [`FrameError`] if the prefix, slot byte, page byte, or version is invalid.
pub fn decode_confirmation_from_validated_payload(
    payload: &[u8; CONFIRM_PAYLOAD_LEN],
) -> Result<Confirmation, FrameError> {
    let Some((header, _)) = payload.split_first_chunk::<HEADER_LEN>() else {
        unreachable!()
    };
    let raw = parse_raw_header(header)?;
    validate_confirmation_header(raw)
}

/// Decode a `RESPONSE` from an already CRC-validated 171-byte VESC short-frame payload.
///
/// Use [`decode_response`] when the input is an unvalidated 176-byte wire frame.
///
/// # Errors
///
/// Returns [`FrameError`] if the prefix, slot byte, or page byte is invalid.
pub fn decode_response_from_validated_payload(
    payload: &[u8; RESPONSE_PAYLOAD_LEN],
) -> Result<ResponseView<'_>, FrameError> {
    let Some((header_bytes, rest)) = payload.split_first_chunk::<HEADER_LEN>() else {
        unreachable!()
    };
    let Some((page, rest)) = rest.split_first_chunk::<PAGE_SIZE>() else {
        unreachable!()
    };
    let Some((tag, _)) = rest.split_first_chunk::<TAG_LEN>() else {
        unreachable!()
    };
    let raw = parse_raw_header(header_bytes)?;
    let header = validate_request_header(raw)?;
    Ok(ResponseView { header, page, tag })
}

/// Decode a loader [`RecoveryMessage`] (`REQUEST` or `CONFIRM`) from an already
/// CRC-validated VESC short-frame payload slice.
///
/// Avoids checking CRC-16 a second time when a caller such as `lcm-bridge` has
/// already verified the surrounding short frame.
///
/// # Errors
///
/// Returns [`FrameError`] if the payload length, prefix, slot, page, or version is invalid.
pub fn decode_message_from_validated_payload(
    payload: &[u8],
) -> Result<RecoveryMessage, FrameError> {
    if let Ok(req) = <&[u8; REQUEST_PAYLOAD_LEN]>::try_from(payload) {
        return decode_request_from_validated_payload(req).map(RecoveryMessage::Request);
    }
    if let Ok(confirm) = <&[u8; CONFIRM_PAYLOAD_LEN]>::try_from(payload) {
        return decode_confirmation_from_validated_payload(confirm).map(RecoveryMessage::Confirm);
    }
    Err(FrameError::InvalidLength {
        actual: payload.len(),
    })
}

/// Validate framing, CRC-16, prefix, slot, and page on a 16-byte loader `REQUEST`.
///
/// # Errors
///
/// Returns [`FrameError`] if framing, CRC, prefix, slot byte, or page byte is invalid.
pub fn decode_request(bytes: &[u8; REQUEST_LEN]) -> Result<RequestHeader, FrameError> {
    let Some(payload) = verify_fixed_frame::<REQUEST_LEN, REQUEST_PAYLOAD_LEN>(bytes) else {
        return Err(FrameError::InvalidFraming);
    };
    decode_request_from_validated_payload(payload)
}

/// Validate framing, CRC-16, prefix, slot, `DONE` page byte, and version on a
/// 48-byte loader `CONFIRM`.
///
/// # Errors
///
/// Returns [`FrameError`] if framing, CRC, prefix, slot byte, page byte, or version is invalid.
pub fn decode_confirmation(bytes: &[u8; CONFIRM_LEN]) -> Result<Confirmation, FrameError> {
    let Some(payload) = verify_fixed_frame::<CONFIRM_LEN, CONFIRM_PAYLOAD_LEN>(bytes) else {
        return Err(FrameError::InvalidFraming);
    };
    decode_confirmation_from_validated_payload(payload)
}

/// Validate framing, CRC-16, prefix, slot, and page on a 176-byte `RESPONSE`.
///
/// # Errors
///
/// Returns [`FrameError`] if framing, CRC, prefix, slot byte, or page byte is invalid.
pub fn decode_response(bytes: &[u8; RESPONSE_LEN]) -> Result<ResponseView<'_>, FrameError> {
    let Some(payload) = verify_fixed_frame::<RESPONSE_LEN, RESPONSE_PAYLOAD_LEN>(bytes) else {
        return Err(FrameError::InvalidFraming);
    };
    decode_response_from_validated_payload(payload)
}

/// Validate framing, CRC-16, prefix, and slot on a 16-byte frame, returning the
/// validated slot alongside the raw page byte (`0..=31` or [`DONE_PAGE_INDEX`]).
#[cfg(not(target_os = "none"))]
pub(crate) fn decode_raw_request(
    bytes: &[u8; REQUEST_LEN],
) -> Result<ValidatedSlotHeader, FrameError> {
    let Some(payload) = verify_fixed_frame::<REQUEST_LEN, REQUEST_PAYLOAD_LEN>(bytes) else {
        return Err(FrameError::InvalidFraming);
    };
    let raw = parse_raw_header(payload)?;
    let Some(slot) = SlotId::try_from_u8(raw.slot) else {
        return Err(FrameError::InvalidSlot(raw));
    };
    Ok(ValidatedSlotHeader {
        slot,
        page: raw.page,
        previous: ImageVersion::try_new(raw.version),
    })
}

/// Validate framing, CRC-16, prefix, slot, page, and previous version on a
/// 176-byte `RESPONSE` without constructing diagnostic [`FrameError`] values.
pub(crate) fn match_response_page(
    frame: &[u8; RESPONSE_LEN],
    expected_slot: SlotId,
    expected_page: RequestedPage,
    expected_previous: Option<ImageVersion>,
) -> Option<&[u8; PAGE_SIZE]> {
    let payload = verify_fixed_frame::<RESPONSE_LEN, RESPONSE_PAYLOAD_LEN>(frame)?;
    let (header_bytes, rest) = payload.split_first_chunk::<HEADER_LEN>()?;
    let (page, _) = rest.split_first_chunk::<PAGE_SIZE>()?;
    if !header_bytes[..FRAME_PREFIX.len()]
        .iter()
        .zip(FRAME_PREFIX.iter())
        .all(|(a, b)| a == b)
        || header_bytes[FRAME_PREFIX.len()] != expected_slot.as_u8()
        || header_bytes[FRAME_PREFIX.len() + 1] != expected_page.as_u8()
        || read_u32_le_from_array::<HEADER_LEN, { FRAME_PREFIX.len() + 2 }>(header_bytes)
            != ImageVersion::option_to_raw(expected_previous)
    {
        return None;
    }
    Some(page)
}

/// Write raw recovery header bytes into `out[2..13]` without sealing the frame.
#[inline(never)]
pub(crate) fn encode_raw_header_into(
    slot: SlotId,
    page: u8,
    version: u32,
    out: &mut [u8; FRAME_DATA_OFFSET],
) {
    let [p0, p1, p2, p3, p4] = FRAME_PREFIX;
    let [v0, v1, v2, v3] = version.to_le_bytes();
    out[FRAME_PREFIX_OFFSET] = p0;
    out[FRAME_PREFIX_OFFSET + 1] = p1;
    out[FRAME_PREFIX_OFFSET + 2] = p2;
    out[FRAME_PREFIX_OFFSET + 3] = p3;
    out[FRAME_PREFIX_OFFSET + 4] = p4;
    out[FRAME_PREFIX_OFFSET + 5] = slot.as_u8();
    out[FRAME_PREFIX_OFFSET + 6] = page;
    out[FRAME_PREFIX_OFFSET + 7] = v0;
    out[FRAME_PREFIX_OFFSET + 8] = v1;
    out[FRAME_PREFIX_OFFSET + 9] = v2;
    out[FRAME_PREFIX_OFFSET + 10] = v3;
}

/// Encode and seal a 16-byte loader `REQUEST` frame into `out`.
pub fn encode_request_into(header: RequestHeader, out: &mut [u8; REQUEST_LEN]) {
    let Some((hdr, _)) = out.split_first_chunk_mut::<FRAME_DATA_OFFSET>() else {
        unreachable!()
    };
    encode_raw_header_into(
        header.slot,
        header.page.as_u8(),
        ImageVersion::option_to_raw(header.previous),
        hdr,
    );
    seal_frame(out);
}

/// Encode and seal a 48-byte loader `CONFIRM` frame with zeroed tag bytes into `out`.
pub fn encode_confirmation_into(confirm: Confirmation, out: &mut [u8; CONFIRM_LEN]) {
    let Some((hdr, rest)) = out.split_first_chunk_mut::<FRAME_DATA_OFFSET>() else {
        unreachable!()
    };
    encode_raw_header_into(confirm.slot, DONE_PAGE_INDEX, confirm.version.get(), hdr);
    let Some((tag_dst, _)) = rest.split_first_chunk_mut::<TAG_LEN>() else {
        unreachable!()
    };
    tag_dst.fill(0);
    seal_frame(out);
}

/// Write a `RESPONSE` header and 128-byte page payload into `out`, leaving tag
/// bytes and framing trailer for the caller (zero-tag bridge vs HMAC-signed host).
pub(crate) fn write_response_body_into(
    request: RequestHeader,
    page: &[u8; PAGE_SIZE],
    out: &mut [u8; RESPONSE_LEN],
) {
    let Some((hdr, rest)) = out.split_first_chunk_mut::<FRAME_DATA_OFFSET>() else {
        unreachable!()
    };
    encode_raw_header_into(
        request.slot,
        request.page.as_u8(),
        ImageVersion::option_to_raw(request.previous),
        hdr,
    );
    let Some((page_dst, _)) = rest.split_first_chunk_mut::<PAGE_SIZE>() else {
        unreachable!()
    };
    page_dst.copy_from_slice(page);
}

/// Encode and seal a 176-byte loader `RESPONSE` frame with a zeroed 32-byte tag region.
///
/// Used by `lcm-bridge` to forward pre-validated slot pages over local UART
/// without pulling HMAC or SHA-256 into embedded targets.
pub fn encode_loader_response_into(
    request: RequestHeader,
    page: &[u8; PAGE_SIZE],
    out: &mut [u8; RESPONSE_LEN],
) {
    write_response_body_into(request, page, out);
    let Some((_, rest)) = out.split_first_chunk_mut::<FRAME_TAG_OFFSET>() else {
        unreachable!()
    };
    let Some((tag_dst, _)) = rest.split_first_chunk_mut::<TAG_LEN>() else {
        unreachable!()
    };
    tag_dst.fill(0);
    seal_frame(out);
}
