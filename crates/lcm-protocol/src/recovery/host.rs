use super::*;

/// Package a slot-specific binary, binding the vector address and version.
pub fn image(key: &Key, slot: u8, version: u32, app: &[u8]) -> Option<[u8; SLOT]> {
    if slot > 1 || app.len() > BODY || !provisioned(key) {
        return None;
    }
    let mut out = [0xff; SLOT];
    let (body, meta) = out.split_at_mut(BODY);
    body[..app.len()].copy_from_slice(app);
    meta[..8].copy_from_slice(MAGIC);
    meta[8..12].copy_from_slice(&base(slot).to_le_bytes());
    meta[12..16].copy_from_slice(&version.to_le_bytes());
    meta[16..20].copy_from_slice(&(app.len() as u32).to_le_bytes());
    let tag = sign(key, &meta[..20], body);
    meta[20..52].copy_from_slice(&tag);
    verify(key, slot, body, meta)?;
    Some(out)
}

/// Reply only to a matching loader poll. An empty reply means the loader
/// reported the expected version after readback.
pub fn reply(
    key: &Key,
    images: &Slots,
    r: &[u8; REQUEST],
) -> Result<Option<[u8; RESPONSE]>, &'static str> {
    if !valid_request(r) {
        return Err("invalid loader request");
    }
    response(key, images, r)
}

fn valid_request(r: &[u8; REQUEST]) -> bool {
    valid(r) && r[2..7] == PREFIX && r[7] <= 1
}

fn response(
    key: &Key,
    images: &Slots,
    r: &[u8; REQUEST],
) -> Result<Option<[u8; RESPONSE]>, &'static str> {
    let slot = r[7];
    let page = r[8];
    let app = &images[usize::from(slot)];
    let meta = &app[BODY..];
    let new = verify(key, slot, &app[..BODY], meta).ok_or("invalid image")?;
    let current = le32(r, 9);
    if page == DONE && current == new {
        return Ok(None);
    }
    if page > MANIFEST || !newer(current, new) {
        return Err("wrong page or non-increasing version");
    }
    let mut out = [0; RESPONSE];
    out[2..13].copy_from_slice(&r[2..13]);
    let offset = usize::from(page) * PAGE;
    out[13..141].copy_from_slice(&app[offset..offset + PAGE]);
    let context = if page == MANIFEST {
        &[][..]
    } else {
        &meta[20..52]
    };
    let tag = sign(key, &out[2..141], context);
    out[141..173].copy_from_slice(&tag);
    seal(&mut out);
    Ok(Some(out))
}

/// Progress for one UART sender. Retries of the last page are idempotent.
#[derive(Default)]
pub struct Sender {
    active: Option<SendProgress>,
}

struct SendProgress {
    slot: u8,
    previous_version: u32,
    next_page: u8,
}

/// What the host should do in response to a loader poll.
pub enum SendStep {
    /// Wait for another poll after noise or an out-of-sequence request.
    Ignore,
    /// Transmit and flush this response before processing the next poll.
    Write([u8; RESPONSE]),
}

impl Sender {
    /// Serve a manifest and all body pages in order. Unauthenticated `DONE`
    /// polls are ignored; callers must verify completion with [`Self::confirm`].
    pub fn respond(
        &mut self,
        key: &Key,
        images: &Slots,
        poll: &[u8; REQUEST],
    ) -> Result<SendStep, &'static str> {
        if !valid_request(poll) {
            return Ok(SendStep::Ignore);
        }
        let slot = poll[7];
        let page = poll[8];
        let previous_version = le32(poll, 9);
        if page == DONE {
            return Ok(SendStep::Ignore);
        }
        let Some(frame) = response(key, images, poll)? else {
            return Ok(SendStep::Ignore);
        };
        if page == MANIFEST {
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

    /// Accept an authenticated completion frame only after every body page for
    /// the same slot was served. Proves commit and readback on the keyed
    /// device, not that the new application booted.
    pub fn confirm(&self, key: &Key, images: &Slots, frame: &[u8; CONFIRM]) -> bool {
        if !valid(frame) || frame[2..7] != PREFIX || frame[7] > 1 || frame[8] != DONE {
            return false;
        }
        let slot = frame[7];
        if !self
            .active
            .as_ref()
            .is_some_and(|p| p.slot == slot && p.next_page == MANIFEST)
        {
            return false;
        }
        let app = &images[usize::from(slot)];
        let meta = &app[BODY..];
        let Some(new) = verify(key, slot, &app[..BODY], meta) else {
            return false;
        };
        if le32(frame, 9) != new {
            return false;
        }
        let tag: &[u8; 32] = frame[13..45].try_into().unwrap();
        authenticated(key, &frame[2..13], &meta[20..52], tag)
    }
}
