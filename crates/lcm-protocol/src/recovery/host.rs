//! Host-side slot packaging, frame reply generation, and UART sender state machine.

use core::fmt;

use super::{
    APP_BODY_SIZE, COMMIT_CRC_OFFSET, CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_PREFIX_OFFSET,
    FRAME_TAG_OFFSET, Key, MANIFEST_FIELDS_LEN, MANIFEST_HEADER_LEN, MANIFEST_MAGIC,
    MANIFEST_SIZE_OFFSET, MANIFEST_SLOT_BASE_OFFSET, MANIFEST_VERSION_OFFSET, PAGE_SIZE,
    REQUEST_LEN, RESPONSE_LEN, SLOT_SIZE, Slots,
    frame::{
        FrameError, RequestHeader, decode_confirmation, decode_raw_request,
        write_response_body_into,
    },
    layout::{BodyPage, ImageVersion, RequestedPage, SlotId},
    manifest::{SlotView, image_crc, verify_manifest_and_body, verify_slot_view},
    provisioned, seal_frame, sign, slot_base,
};

/// Error returned by host-side recovery response builders.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SendError {
    /// Request framing, CRC-16, prefix, or slot byte was invalid.
    InvalidRequest,
    /// Target packaged slot image failed manifest, vector, CRC-16, or HMAC verification.
    InvalidImage,
    /// Requested page byte was outside valid request range (`0..=31` or matching `0xff`).
    InvalidPage,
    /// Candidate image version is not strictly newer than the loader's current version.
    NonIncreasingVersion,
}

impl fmt::Display for SendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidRequest => f.write_str("invalid loader request"),
            Self::InvalidImage => f.write_str("invalid image"),
            Self::InvalidPage => f.write_str("invalid requested page"),
            Self::NonIncreasingVersion => f.write_str("non-increasing version"),
        }
    }
}

impl core::error::Error for SendError {}

/// Borrowed pair of host-packaged slot images verified once against a device key.
///
/// Reusing `VerifiedImages` across a transfer session avoids repeating full-slot
/// CRC-16 and HMAC-SHA256 image verification on every poll while still signing
/// every outgoing response frame individually.
#[derive(Clone, Copy)]
pub struct VerifiedImages<'a> {
    slots: &'a Slots,
    versions: [ImageVersion; 2],
}

impl<'a> VerifiedImages<'a> {
    /// Verify both packaged slots against `key` once for a host transfer session.
    ///
    /// # Errors
    ///
    /// Returns [`SendError::InvalidImage`] if `key` is unprovisioned or either
    /// packaged slot fails verification.
    pub fn verify(key: &Key, slots: &'a Slots) -> Result<Self, SendError> {
        if !provisioned(key) {
            return Err(SendError::InvalidImage);
        }
        let [slot_a, slot_b] = slots;
        let ver_a = verify_slot_view(key, SlotId::A, SlotView::from_slot(slot_a))
            .ok_or(SendError::InvalidImage)?;
        let ver_b = verify_slot_view(key, SlotId::B, SlotView::from_slot(slot_b))
            .ok_or(SendError::InvalidImage)?;
        Ok(Self {
            slots,
            versions: [ver_a, ver_b],
        })
    }

    /// Return the verified non-zero version of `slot`.
    #[must_use]
    pub const fn version(&self, slot: SlotId) -> ImageVersion {
        match slot {
            SlotId::A => self.versions[0],
            SlotId::B => self.versions[1],
        }
    }

    /// Borrow the underlying packaged slot arrays.
    #[must_use]
    pub const fn slots(&self) -> &'a Slots {
        self.slots
    }

    fn slot_view(&self, slot: SlotId) -> SlotView<'a> {
        let [slot_a, slot_b] = self.slots;
        let bytes = match slot {
            SlotId::A => slot_a,
            SlotId::B => slot_b,
        };
        SlotView::from_slot(bytes)
    }
}

/// Package a raw application binary into a full [`SLOT_SIZE`]-byte slot image
/// with its manifest header, host HMAC-SHA256 tag, and trailing commit CRC-16.
#[must_use]
pub fn package_slot(key: &Key, slot: u8, version: u32, app: &[u8]) -> Option<[u8; SLOT_SIZE]> {
    let slot_id = SlotId::try_from_u8(slot)?;
    if app.len() > APP_BODY_SIZE || !provisioned(key) {
        return None;
    }
    let app_len = u32::try_from(app.len()).ok()?;
    let mut out = [0xff; SLOT_SIZE];
    let (body_slice, manifest) = out.split_at_mut(APP_BODY_SIZE);
    body_slice[..app.len()].copy_from_slice(app);
    manifest[..MANIFEST_SLOT_BASE_OFFSET].copy_from_slice(MANIFEST_MAGIC);
    manifest[MANIFEST_SLOT_BASE_OFFSET..MANIFEST_VERSION_OFFSET]
        .copy_from_slice(&slot_base(slot).to_le_bytes());
    manifest[MANIFEST_VERSION_OFFSET..MANIFEST_SIZE_OFFSET].copy_from_slice(&version.to_le_bytes());
    manifest[MANIFEST_SIZE_OFFSET..MANIFEST_FIELDS_LEN].copy_from_slice(&app_len.to_le_bytes());
    let body: &[u8; APP_BODY_SIZE] = (&*body_slice).try_into().ok()?;
    let fields: &[u8; MANIFEST_FIELDS_LEN] = (&manifest[..MANIFEST_FIELDS_LEN]).try_into().ok()?;
    let tag = sign(key, fields, body);
    let crc = image_crc(fields, body);
    manifest[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN].copy_from_slice(&tag);
    manifest[COMMIT_CRC_OFFSET..PAGE_SIZE].copy_from_slice(&crc.to_be_bytes());
    verify_manifest_and_body(key, slot_id, body, manifest)?;
    Some(out)
}

fn encode_signed_response(
    key: &Key,
    request: RequestHeader,
    slot_view: SlotView<'_>,
) -> [u8; RESPONSE_LEN] {
    let page = slot_view.page(request.page.as_page_index());
    let mut out = [0u8; RESPONSE_LEN];
    write_response_body_into(request, page, &mut out);
    let context = match request.page {
        RequestedPage::Manifest => &[][..],
        RequestedPage::Body(_) => slot_view.manifest().tag().as_slice(),
    };
    let tag = sign(key, &out[FRAME_PREFIX_OFFSET..FRAME_TAG_OFFSET], context);
    out[FRAME_TAG_OFFSET..RESPONSE_LEN - 3].copy_from_slice(&tag);
    seal_frame(&mut out);
    out
}

fn build_response_inner(
    key: &Key,
    slot_view: SlotView<'_>,
    new_version: ImageVersion,
    slot: SlotId,
    raw_page: u8,
    raw_version: u32,
) -> Result<Option<[u8; RESPONSE_LEN]>, SendError> {
    let previous = ImageVersion::try_new(raw_version);
    if raw_page == DONE_PAGE_INDEX {
        if previous == Some(new_version) {
            return Ok(None);
        }
        return Err(SendError::InvalidPage);
    }
    let Some(page) = RequestedPage::try_from_u8(raw_page) else {
        return Err(SendError::InvalidPage);
    };
    if !new_version.is_newer_than(previous) {
        return Err(SendError::NonIncreasingVersion);
    }
    let header = RequestHeader {
        slot,
        page,
        previous,
    };
    Ok(Some(encode_signed_response(key, header, slot_view)))
}

fn map_raw_request_error(_err: FrameError) -> SendError {
    SendError::InvalidRequest
}

/// Reply to a matching loader poll frame using pre-verified packaged slot images.
///
/// Returns `Ok(None)` when the loader reports `DONE` for the expected version
/// after commit and readback.
///
/// # Errors
///
/// Returns [`SendError`] if the request frame is malformed, the requested page
/// is out of range, or the candidate version is not strictly newer.
pub fn reply_verified(
    key: &Key,
    images: &VerifiedImages<'_>,
    request: &[u8; REQUEST_LEN],
) -> Result<Option<[u8; RESPONSE_LEN]>, SendError> {
    let raw = decode_raw_request(request).map_err(map_raw_request_error)?;
    let slot = SlotId::try_from_u8(raw.slot).ok_or(SendError::InvalidRequest)?;
    build_response_inner(
        key,
        images.slot_view(slot),
        images.version(slot),
        slot,
        raw.page,
        raw.version,
    )
}

/// Reply to a matching loader poll frame.
///
/// Returns `Ok(None)` when the loader reports `DONE` for the expected version
/// after commit and readback.
///
/// # Errors
///
/// Returns [`SendError`] if the request frame is malformed, the target slot
/// image fails verification, or the requested page/version is out of order or
/// non-increasing.
pub fn reply(
    key: &Key,
    images: &Slots,
    request: &[u8; REQUEST_LEN],
) -> Result<Option<[u8; RESPONSE_LEN]>, SendError> {
    let raw = decode_raw_request(request).map_err(map_raw_request_error)?;
    let slot = SlotId::try_from_u8(raw.slot).ok_or(SendError::InvalidRequest)?;
    if !provisioned(key) {
        return Err(SendError::InvalidImage);
    }
    let [slot_a, slot_b] = images;
    let slot_bytes = match slot {
        SlotId::A => slot_a,
        SlotId::B => slot_b,
    };
    let slot_view = SlotView::from_slot(slot_bytes);
    let new_version = verify_slot_view(key, slot, slot_view).ok_or(SendError::InvalidImage)?;
    build_response_inner(key, slot_view, new_version, slot, raw.page, raw.version)
}

/// Host progress tracker for one UART update session.
///
/// Retries of the last served page are idempotent.
#[derive(Default)]
pub struct Sender {
    active: Option<SendProgress>,
}

struct SendProgress {
    slot: SlotId,
    previous: Option<ImageVersion>,
    next_page: BodyPage,
    all_body_pages_sent: bool,
}

/// Host action after inspecting one loader poll frame.
pub enum SendStep {
    /// Wait for another poll after noise or an out-of-sequence request.
    Ignore,
    /// Transmit and flush this response before processing the next poll.
    Write([u8; RESPONSE_LEN]),
}

impl Sender {
    fn respond_inner(
        &mut self,
        key: &Key,
        slot: SlotId,
        raw_page: u8,
        raw_version: u32,
        slot_view: SlotView<'_>,
        new_version: ImageVersion,
    ) -> Result<SendStep, SendError> {
        if raw_page == DONE_PAGE_INDEX {
            return Ok(SendStep::Ignore);
        }
        let Some(frame) =
            build_response_inner(key, slot_view, new_version, slot, raw_page, raw_version)?
        else {
            return Ok(SendStep::Ignore);
        };
        let previous = ImageVersion::try_new(raw_version);
        let Some(page) = RequestedPage::try_from_u8(raw_page) else {
            return Err(SendError::InvalidPage);
        };
        match page {
            RequestedPage::Manifest => {
                self.active = Some(SendProgress {
                    slot,
                    previous,
                    next_page: BodyPage::FIRST,
                    all_body_pages_sent: false,
                });
            }
            RequestedPage::Body(body_page) => {
                let Some(active) = &mut self.active else {
                    return Ok(SendStep::Ignore);
                };
                if active.slot != slot || active.previous != previous {
                    return Ok(SendStep::Ignore);
                }
                if !active.all_body_pages_sent && body_page == active.next_page {
                    match active.next_page.next() {
                        Some(next) => active.next_page = next,
                        None => active.all_body_pages_sent = true,
                    }
                } else if active.all_body_pages_sent {
                    if body_page != active.next_page {
                        return Ok(SendStep::Ignore);
                    }
                } else if Some(body_page) != active.next_page.previous() {
                    return Ok(SendStep::Ignore);
                }
            }
        }
        Ok(SendStep::Write(frame))
    }

    /// Serve the manifest page and then all body pages in order using
    /// pre-verified packaged slot images.
    ///
    /// Unauthenticated 16-byte `DONE` polls are ignored; callers must verify
    /// completion framing with [`Self::confirm_verified`].
    ///
    /// # Errors
    ///
    /// Returns [`SendError`] if the poll requests an invalid page or
    /// non-increasing version.
    pub fn respond_verified(
        &mut self,
        key: &Key,
        images: &VerifiedImages<'_>,
        poll: &[u8; REQUEST_LEN],
    ) -> Result<SendStep, SendError> {
        let Ok(raw) = decode_raw_request(poll) else {
            return Ok(SendStep::Ignore);
        };
        let Some(slot) = SlotId::try_from_u8(raw.slot) else {
            return Ok(SendStep::Ignore);
        };
        self.respond_inner(
            key,
            slot,
            raw.page,
            raw.version,
            images.slot_view(slot),
            images.version(slot),
        )
    }

    /// Serve the manifest page and then all body pages in order.
    ///
    /// Unauthenticated 16-byte `DONE` polls are ignored; callers must verify
    /// completion framing with [`Self::confirm`].
    ///
    /// # Errors
    ///
    /// Returns [`SendError`] if the target image fails verification or the poll
    /// requests an invalid page or non-increasing version.
    pub fn respond(
        &mut self,
        key: &Key,
        images: &Slots,
        poll: &[u8; REQUEST_LEN],
    ) -> Result<SendStep, SendError> {
        let Ok(raw) = decode_raw_request(poll) else {
            return Ok(SendStep::Ignore);
        };
        let Some(slot) = SlotId::try_from_u8(raw.slot) else {
            return Ok(SendStep::Ignore);
        };
        if raw.page == DONE_PAGE_INDEX {
            return Ok(SendStep::Ignore);
        }
        if !provisioned(key) {
            return Err(SendError::InvalidImage);
        }
        let [slot_a, slot_b] = images;
        let slot_bytes = match slot {
            SlotId::A => slot_a,
            SlotId::B => slot_b,
        };
        let slot_view = SlotView::from_slot(slot_bytes);
        let new_version = verify_slot_view(key, slot, slot_view).ok_or(SendError::InvalidImage)?;
        self.respond_inner(key, slot, raw.page, raw.version, slot_view, new_version)
    }

    /// Accept a CRC-framed 48-byte completion frame only after every body page
    /// for the same slot has been served, using pre-verified packaged images.
    ///
    /// Note: the confirmation frame itself is CRC-framed with zero tag bytes
    /// because the Cortex-M0 bootloader omits HMAC.
    #[must_use]
    pub fn confirm_verified(&self, images: &VerifiedImages<'_>, frame: &[u8; CONFIRM_LEN]) -> bool {
        let Ok(confirm) = decode_confirmation(frame) else {
            return false;
        };
        match &self.active {
            Some(progress) if progress.slot == confirm.slot && progress.all_body_pages_sent => {
                images.version(confirm.slot) == confirm.version
            }
            _ => false,
        }
    }

    /// Accept a CRC-framed 48-byte completion frame only after every body page
    /// for the same slot has been served. The bootloader omits HMAC computation.
    #[must_use]
    pub fn confirm(&self, key: &Key, images: &Slots, frame: &[u8; CONFIRM_LEN]) -> bool {
        let Ok(confirm) = decode_confirmation(frame) else {
            return false;
        };
        let Some(progress) = &self.active else {
            return false;
        };
        if progress.slot != confirm.slot || !progress.all_body_pages_sent || !provisioned(key) {
            return false;
        }
        let [slot_a, slot_b] = images;
        let slot_bytes = match confirm.slot {
            SlotId::A => slot_a,
            SlotId::B => slot_b,
        };
        verify_slot_view(key, confirm.slot, SlotView::from_slot(slot_bytes))
            == Some(confirm.version)
    }
}
