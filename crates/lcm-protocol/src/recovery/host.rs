//! Host-side slot packaging, frame reply generation, and UART sender state machine.

use super::{
    APP_BODY_SIZE, COMMIT_CRC_OFFSET, CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_PREFIX, Key,
    MANIFEST_FIELDS_LEN, MANIFEST_HEADER_LEN, MANIFEST_MAGIC, MANIFEST_PAGE_INDEX, PAGE_SIZE,
    REQUEST_LEN, RESPONSE_LEN, SLOT_SIZE, Slots, image_crc, is_newer_version, is_valid_frame,
    provisioned, read_u32_le, seal_frame, sign, slot_base, verify_manifest_and_body,
};

/// Package a raw application binary into a full [`SLOT_SIZE`]-byte slot image
/// with its manifest header, host HMAC-SHA256 tag, and trailing commit CRC-16.
#[must_use]
pub fn package_slot(key: &Key, slot: u8, version: u32, app: &[u8]) -> Option<[u8; SLOT_SIZE]> {
    if slot > 1 || app.len() > APP_BODY_SIZE || !provisioned(key) {
        return None;
    }
    let app_len = u32::try_from(app.len()).ok()?;
    let mut out = [0xff; SLOT_SIZE];
    let (body, manifest) = out.split_at_mut(APP_BODY_SIZE);
    body[..app.len()].copy_from_slice(app);
    manifest[..8].copy_from_slice(MANIFEST_MAGIC);
    manifest[8..12].copy_from_slice(&slot_base(slot).to_le_bytes());
    manifest[12..16].copy_from_slice(&version.to_le_bytes());
    manifest[16..20].copy_from_slice(&app_len.to_le_bytes());
    let tag = sign(key, &manifest[..MANIFEST_FIELDS_LEN], body);
    manifest[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN].copy_from_slice(&tag);
    let crc = image_crc(manifest, body);
    manifest[COMMIT_CRC_OFFSET..PAGE_SIZE].copy_from_slice(&crc.to_be_bytes());
    verify_manifest_and_body(key, slot, body, manifest)?;
    Some(out)
}

/// Reply to a matching loader poll frame.
///
/// Returns `Ok(None)` when the loader reports `DONE` for the expected version
/// after commit and readback.
///
/// # Errors
///
/// Returns a static error message if the request frame is malformed, the
/// target slot image fails verification, or the requested page/version is out
/// of order or non-increasing.
pub fn reply(
    key: &Key,
    images: &Slots,
    request: &[u8; REQUEST_LEN],
) -> Result<Option<[u8; RESPONSE_LEN]>, &'static str> {
    if !is_valid_header(request) {
        return Err("invalid loader request");
    }
    build_response(key, images, request)
}

fn is_valid_header(frame: &[u8]) -> bool {
    is_valid_frame(frame) && frame[2..7] == FRAME_PREFIX && frame[7] <= 1
}

fn build_response(
    key: &Key,
    images: &Slots,
    request: &[u8; REQUEST_LEN],
) -> Result<Option<[u8; RESPONSE_LEN]>, &'static str> {
    let slot = request[7];
    let page = request[8];
    let app = &images[usize::from(slot)];
    let manifest = &app[APP_BODY_SIZE..];
    let new_version = verify_manifest_and_body(key, slot, &app[..APP_BODY_SIZE], manifest)
        .ok_or("invalid image")?;
    let current_version = read_u32_le(request, 9);
    if page == DONE_PAGE_INDEX && current_version == new_version {
        return Ok(None);
    }
    if page > MANIFEST_PAGE_INDEX || !is_newer_version(current_version, new_version) {
        return Err("wrong page or non-increasing version");
    }
    let mut out = [0; RESPONSE_LEN];
    out[2..13].copy_from_slice(&request[2..13]);
    let offset = usize::from(page) * PAGE_SIZE;
    out[13..141].copy_from_slice(&app[offset..offset + PAGE_SIZE]);
    let context = if page == MANIFEST_PAGE_INDEX {
        &[][..]
    } else {
        &manifest[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN]
    };
    let tag = sign(key, &out[2..141], context);
    out[141..173].copy_from_slice(&tag);
    seal_frame(&mut out);
    Ok(Some(out))
}

/// Host progress tracker for one UART update session.
/// Retries of the last served page are idempotent.
#[derive(Default)]
pub struct Sender {
    active: Option<SendProgress>,
}

struct SendProgress {
    slot: u8,
    previous_version: u32,
    next_page: u8,
}

/// Host action after inspecting one loader poll frame.
pub enum SendStep {
    /// Wait for another poll after noise or an out-of-sequence request.
    Ignore,
    /// Transmit and flush this response before processing the next poll.
    Write([u8; RESPONSE_LEN]),
}

impl Sender {
    /// Serve the manifest page and then all body pages in order.
    ///
    /// Unauthenticated `DONE` polls are ignored; callers must verify completion
    /// with [`Self::confirm`].
    ///
    /// # Errors
    ///
    /// Returns a static error message if the target image fails verification or
    /// the poll requests an invalid page or non-increasing version.
    pub fn respond(
        &mut self,
        key: &Key,
        images: &Slots,
        poll: &[u8; REQUEST_LEN],
    ) -> Result<SendStep, &'static str> {
        if !is_valid_header(poll) {
            return Ok(SendStep::Ignore);
        }
        let slot = poll[7];
        let page = poll[8];
        let previous_version = read_u32_le(poll, 9);
        if page == DONE_PAGE_INDEX {
            return Ok(SendStep::Ignore);
        }
        let Some(frame) = build_response(key, images, poll)? else {
            return Ok(SendStep::Ignore);
        };
        if page == MANIFEST_PAGE_INDEX {
            self.active = Some(SendProgress {
                slot,
                previous_version,
                next_page: 0,
            });
        } else {
            let Some(active) = &mut self.active else {
                return Ok(SendStep::Ignore);
            };
            if active.slot != slot || active.previous_version != previous_version {
                return Ok(SendStep::Ignore);
            }
            if page == active.next_page {
                active.next_page += 1;
            } else if page + 1 != active.next_page {
                return Ok(SendStep::Ignore);
            }
        }
        Ok(SendStep::Write(frame))
    }

    /// Accept a CRC-framed 48-byte completion frame only after every body page
    /// for the same slot has been served. The bootloader omits HMAC computation.
    #[must_use]
    pub fn confirm(&self, key: &Key, images: &Slots, frame: &[u8; CONFIRM_LEN]) -> bool {
        if !is_valid_header(frame) || frame[8] != DONE_PAGE_INDEX {
            return false;
        }
        let slot = frame[7];
        if !self
            .active
            .as_ref()
            .is_some_and(|p| p.slot == slot && p.next_page == MANIFEST_PAGE_INDEX)
        {
            return false;
        }
        let app = &images[usize::from(slot)];
        let manifest = &app[APP_BODY_SIZE..];
        let Some(new_version) =
            verify_manifest_and_body(key, slot, &app[..APP_BODY_SIZE], manifest)
        else {
            return false;
        };
        read_u32_le(frame, 9) == new_version
    }
}
