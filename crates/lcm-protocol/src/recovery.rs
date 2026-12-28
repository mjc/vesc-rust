//! LCM bench loader. All images have fixed-size padded bodies and a final
//! manifest page. Only the inactive slot may change during a transfer.
//!
//! Host builds keep HMAC-SHA256 for factory image packaging and host-side
//! checks. The `target_os = "none"` bootloader performs no SHA-256 or HMAC:
//! it validates CRC-16/XMODEM framing, header fields, vectors, RFC 1982
//! version ordering, flash readback, and commit-last manifest writes.
#[cfg(not(target_os = "none"))]
use hmac::{Hmac, Mac};
#[cfg(not(target_os = "none"))]
use sha2::Sha256;

/// Start of the HK32F030MF4P6 main flash.
pub const FLASH_BASE: u32 = 0x0800_0000;
/// Size of the loader region preceding application slot A.
pub const LOADER_SIZE: usize = 8192;
/// The first 8 KiB hold the loader and its provisioned key.
#[allow(clippy::cast_possible_truncation)]
pub const BASE: u32 = FLASH_BASE + LOADER_SIZE as u32;
/// Size of each of the two independently linked slots.
pub const SLOT: usize = 4096;
/// Total HK32F030MF4P6 main flash size (loader + two slots).
pub const FLASH_SIZE: usize = LOADER_SIZE + 2 * SLOT;
/// One HK32F030M erase page.
pub const PAGE: usize = 128;
/// Maximum application bytes including vectors.
pub const BODY: usize = SLOT - PAGE;
/// Last 32 bytes of the loader, provisioned by the owner at initial install.
pub const KEY_OFFSET: usize = LOADER_SIZE - 32;
/// Initial MSP at the top of the 2 KiB HK32F030M SRAM.
pub const INITIAL_MSP: u32 = 0x2000_0800;
/// Length in bytes of the Cortex-M0 vector table (48 words).
pub const VECTORS_LEN: usize = 192;
/// Minimum application length: full vector table plus one 16-bit Thumb instruction.
pub const MIN_APP_LEN: usize = VECTORS_LEN + 2;
/// Length of the fixed manifest fields excluding the HMAC tag.
pub(crate) const META_PREFIX_LEN: usize = 20;
/// Total host manifest header length including the 32-byte HMAC-SHA256 tag.
pub const MANIFEST_HEADER_LEN: usize = META_PREFIX_LEN + 32;
/// Wire frame start delimiter.
pub const FRAME_START: u8 = 2;
/// Wire frame end delimiter.
pub const FRAME_END: u8 = 3;
/// Short VESC packet with a dedicated maintenance payload.
pub const REQUEST: usize = 16;
/// Reply echoes the request payload and adds a page and authentication tag.
pub const RESPONSE: usize = REQUEST + PAGE + 32;
/// Authenticated completion frame sent after flash commit and readback.
pub const CONFIRM: usize = REQUEST + 32;
#[allow(clippy::cast_possible_truncation)]
const MANIFEST: u8 = (BODY / PAGE) as u8;
// Keep only the required manifest header fields in RAM between polls. The
// target bootloader omits the 32-byte HMAC tag and checks a trailing CRC-16
// stored in the last two bytes of the manifest page so torn writes are caught.
#[cfg(target_os = "none")]
const META_LEN: usize = META_PREFIX_LEN;
#[cfg(not(target_os = "none"))]
const META_LEN: usize = MANIFEST_HEADER_LEN;
const COMMIT_CRC_OFFSET: usize = PAGE - 2;
const DONE: u8 = 0xff;
const PREFIX: [u8; 5] = [36, 0xf5, b'P', b'V', 1];
const MAGIC: &[u8; 8] = b"PINTV001";

const _: () = assert!(FLASH_SIZE == 16_384);
const _: () = assert!(BODY / PAGE <= u8::MAX as usize);

#[cfg(not(target_os = "none"))]
type Auth = Hmac<Sha256>;
/// Device-specific HMAC key. Never transmit it on UART.
pub type Key = [u8; 32];
/// Page-aligned contents of both application slots.
pub type Slots = [[u8; SLOT]; 2];

#[inline(always)]
fn le32(bytes: &[u8], offset: usize) -> u32 {
    // Keep bounds checks at the fixed-offset call sites and share the M0's
    // four byte loads and shifts for unaligned words.
    #[inline(never)]
    fn read(word: [u8; 4]) -> u32 {
        u32::from_le_bytes(word)
    }
    let word: [u8; 4] = bytes[offset..offset + 4].try_into().unwrap();
    read(word)
}
/// Base flash address for application `slot` (0 or 1).
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub const fn slot_base(slot: u8) -> u32 {
    BASE + (slot as u32) * SLOT as u32
}

// RFC 1982 serial-number comparison for non-zero versions. Exact half-space
// (diff == 0x8000_0000) is rejected so ordering stays strictly antisymmetric.
fn newer(current: u32, candidate: u32) -> bool {
    current == 0 || candidate.wrapping_sub(current).wrapping_sub(1) < 0x7fff_ffff
}

#[cfg(not(target_os = "none"))]
fn sign(key: &Key, first: &[u8], second: &[u8]) -> [u8; 32] {
    let mut h = Auth::new_from_slice(key).unwrap();
    h.update(first);
    h.update(second);
    h.finalize().into_bytes().into()
}

#[cfg(not(target_os = "none"))]
fn authenticated(key: &Key, first: &[u8], second: &[u8], tag: &[u8; 32]) -> bool {
    let expected = sign(key, first, second);
    let mut diff = 0u8;
    for (a, b) in expected.iter().zip(tag.iter()) {
        diff |= a ^ b;
    }
    diff == 0
}

/// Reject unprovisioned loaders.
#[must_use]
pub fn provisioned(key: &Key) -> bool {
    // Also reject the erased-byte pattern declared in HKMicroChip DFP 1.0.17.
    let first = key[0];
    !matches!(first, 0x00 | 0xaa | 0xff) || key.iter().any(|&b| b != first)
}

#[allow(clippy::cast_possible_truncation)]
fn header(slot: u8, meta: &[u8; META_LEN]) -> Option<(u32, u32)> {
    let size = le32(meta, 16);
    let version = le32(meta, 12);
    (meta.iter().zip(MAGIC).all(|(a, b)| a == b)
        && le32(meta, 8) == slot_base(slot)
        && (MIN_APP_LEN as u32..=BODY as u32).contains(&size)
        && version != 0)
        .then_some((version, size))
}

fn image_crc(meta: &[u8], body: &[u8]) -> u16 {
    crate::crc_from(crate::crc(&meta[..META_PREFIX_LEN]), body)
}

#[inline(never)]
#[allow(clippy::cast_possible_truncation)]
fn verify_slot(
    key: &Key,
    slot: u8,
    body: &[u8; BODY],
    meta: &[u8; META_LEN],
    commit_crc: u16,
) -> Option<u32> {
    #[cfg(target_os = "none")]
    let _ = key;
    let (version, size) = header(slot, meta)?;
    let start = slot_base(slot);
    let reset = le32(body, 4);
    if le32(body, 0) != INITIAL_MSP
        || reset & 1 == 0
        || !(start + VECTORS_LEN as u32..start + size).contains(&(reset & !1))
        || image_crc(meta, body) != commit_crc
    {
        return None;
    }
    #[cfg(not(target_os = "none"))]
    {
        let tag: &[u8; 32] = meta[META_PREFIX_LEN..MANIFEST_HEADER_LEN]
            .try_into()
            .unwrap();
        if !authenticated(key, &meta[..META_PREFIX_LEN], body, tag) {
            return None;
        }
    }
    Some(version)
}

#[cfg(not(target_os = "none"))]
fn verify(key: &Key, slot: u8, body: &[u8], meta: &[u8]) -> Option<u32> {
    let body: &[u8; BODY] = body.try_into().ok()?;
    let hdr: &[u8; META_LEN] = meta.get(..META_LEN)?.try_into().ok()?;
    let commit_crc = u16::from_be_bytes([
        *meta.get(COMMIT_CRC_OFFSET)?,
        *meta.get(COMMIT_CRC_OFFSET + 1)?,
    ]);
    verify_slot(key, slot, body, hdr, commit_crc)
}

/// Choose the newest complete image. Always recheck at reset.
#[must_use]
#[allow(clippy::missing_panics_doc)]
pub fn selected(key: &Key, slots: &Slots) -> Option<(u8, u32)> {
    #[cfg(not(target_os = "none"))]
    if !provisioned(key) {
        return None;
    }
    let mut best = None;
    for i in 0u8..2 {
        let slot = &slots[usize::from(i)];
        let body: &[u8; BODY] = slot[..BODY].try_into().unwrap();
        let meta: &[u8; META_LEN] = slot[BODY..BODY + META_LEN].try_into().unwrap();
        let commit_crc = u16::from_be_bytes([slot[SLOT - 2], slot[SLOT - 1]]);
        if let Some(version) = verify_slot(key, i, body, meta, commit_crc)
            && best.is_none_or(|(_, v)| newer(v, version))
        {
            best = Some((i, version));
        }
    }
    best
}

/// Return the older complete image when both slots hold valid firmware.
#[must_use]
#[allow(clippy::missing_panics_doc)]
pub fn fallback(key: &Key, slots: &Slots) -> Option<(u8, u32)> {
    let (newest, _) = selected(key, slots)?;
    let other = newest ^ 1;
    let slot = &slots[usize::from(other)];
    let body: &[u8; BODY] = slot[..BODY].try_into().unwrap();
    let meta: &[u8; META_LEN] = slot[BODY..BODY + META_LEN].try_into().unwrap();
    let commit_crc = u16::from_be_bytes([slot[SLOT - 2], slot[SLOT - 1]]);
    verify_slot(key, other, body, meta, commit_crc).map(|version| (other, version))
}

#[inline(never)]
#[allow(clippy::cast_possible_truncation)]
fn seal(frame: &mut [u8]) {
    let end = frame.len() - 3;
    frame[0] = FRAME_START;
    frame[1] = (end - 2) as u8;
    let crc = crate::crc(&frame[2..end]);
    frame[end] = (crc >> 8) as u8;
    frame[end + 1] = crc as u8;
    frame[end + 2] = FRAME_END;
}

#[cfg(not(target_os = "none"))]
fn valid(frame: &[u8]) -> bool {
    let end = frame.len() - 3;
    frame[0] == FRAME_START
        && usize::from(frame[1]) == end - 2
        && frame[end + 2] == FRAME_END
        && crate::crc(&frame[2..end]) == u16::from_be_bytes([frame[end], frame[end + 1]])
}

/// Physical storage with no operation for erasing a whole chip.
pub trait Storage {
    /// Borrow the two application slots only while the flash is idle.
    fn slots(&self) -> &Slots;
    /// Replace one page, failing on write or readback errors.
    fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE]) -> bool;
}

/// One maintenance session. The loader requests the manifest before any writes.
pub struct Transfer {
    slot: u8,
    version: u32,
    page: u8,
    commit_crc: u16,
    meta: [u8; META_LEN],
}

/// A damaged frame is retryable. Storage failures require re-selection at reset.
#[derive(Debug, PartialEq, Eq)]
pub enum Step {
    /// Ignore the bad response and repeat the current request.
    Retry,
    /// Ask for the next page.
    Next,
    /// Verified the new image in flash.
    Installed,
    /// Flash or image verification failed.
    Failed,
}

#[inline(never)]
fn commit(flash: &mut impl Storage, slot: u8, meta: &[u8; META_LEN], commit_crc: u16) -> bool {
    let mut page = [0xff; PAGE];
    page[..META_LEN].copy_from_slice(meta);
    page[COMMIT_CRC_OFFSET..PAGE].copy_from_slice(&commit_crc.to_be_bytes());
    flash.replace(slot, MANIFEST, &page)
}

impl Transfer {
    /// Call once after physical maintenance authorization.
    #[must_use]
    pub fn start(key: &Key, slots: &Slots) -> Option<Self> {
        #[cfg(not(target_os = "none"))]
        if !provisioned(key) {
            return None;
        }
        let (active, version) = selected(key, slots).unwrap_or((1, 0));
        Some(Self {
            slot: active ^ 1,
            version,
            page: MANIFEST,
            commit_crc: 0,
            meta: [0; META_LEN],
        })
    }

    fn fill_header(&self, out: &mut [u8]) {
        out[2..7].copy_from_slice(&PREFIX);
        out[7] = self.slot;
        out[8] = self.page;
        out[9..13].copy_from_slice(&self.version.to_le_bytes());
    }

    /// Write a poll for the next page into `out`.
    pub fn request_into(&self, out: &mut [u8; REQUEST]) {
        self.fill_header(out);
        seal(out);
    }

    /// Ask for the next page or announce the installed version.
    #[must_use]
    pub fn request(&self) -> [u8; REQUEST] {
        let mut out = [0u8; REQUEST];
        self.request_into(&mut out);
        out
    }

    /// Write a CRC-framed completion frame into `out` after flash commit and
    /// readback. Tag bytes are zeroed; no HMAC is computed in the bootloader.
    pub fn confirm_into(&self, key: &Key, out: &mut [u8; CONFIRM]) -> bool {
        let _ = key;
        if self.page != DONE {
            return false;
        }
        self.fill_header(out);
        out[13..45].fill(0);
        seal(out);
        true
    }

    /// Build a CRC-framed completion frame after flash commit and readback.
    #[must_use]
    pub fn confirm(&self, key: &Key) -> Option<[u8; CONFIRM]> {
        let mut out = [0u8; CONFIRM];
        self.confirm_into(key, &mut out).then_some(out)
    }

    /// Check the current slot, version, page and CRC before touching flash.
    /// Host builds also verify the frame HMAC.
    #[allow(clippy::cast_possible_truncation, clippy::missing_panics_doc)]
    pub fn accept(&mut self, key: &Key, flash: &mut impl Storage, frame: &[u8; RESPONSE]) -> Step {
        let end = RESPONSE - 3;
        if self.page == DONE
            || frame[0] != FRAME_START
            || frame[1] != (end - 2) as u8
            || frame[end + 2] != FRAME_END
            || frame[2..7] != PREFIX
            || frame[7] != self.slot
            || frame[8] != self.page
            || le32(frame, 9) != self.version
            || crate::crc(&frame[2..end]) != u16::from_be_bytes([frame[end], frame[end + 1]])
        {
            return Step::Retry;
        }
        #[cfg(not(target_os = "none"))]
        {
            let context = if self.page == MANIFEST {
                &[][..]
            } else {
                &self.meta[META_PREFIX_LEN..MANIFEST_HEADER_LEN]
            };
            let tag: &[u8; 32] = frame[141..173].try_into().unwrap();
            if !authenticated(key, &frame[2..141], context, tag) {
                return Step::Retry;
            }
        }
        let data: &[u8; PAGE] = frame[13..141].try_into().unwrap();
        if self.page == MANIFEST {
            let hdr: &[u8; META_LEN] = data[..META_LEN].try_into().unwrap();
            if header(self.slot, hdr).is_none_or(|(v, _)| !newer(self.version, v)) {
                return Step::Retry;
            }
            self.meta = *hdr;
            self.commit_crc =
                u16::from_be_bytes([data[COMMIT_CRC_OFFSET], data[COMMIT_CRC_OFFSET + 1]]);
            self.page = 0;
            return Step::Next;
        }
        if !flash.replace(self.slot, self.page, data) {
            return Step::Failed;
        }
        self.page += 1;
        if self.page < MANIFEST {
            return Step::Next;
        }
        let Some(slot_bytes) = flash.slots().get(usize::from(self.slot)) else {
            return Step::Failed;
        };
        let body: &[u8; BODY] = slot_bytes[..BODY].try_into().unwrap();
        let Some(version) = verify_slot(key, self.slot, body, &self.meta, self.commit_crc) else {
            return Step::Failed;
        };
        if !commit(flash, self.slot, &self.meta, self.commit_crc)
            || selected(key, flash.slots()) != Some((self.slot, version))
        {
            return Step::Failed;
        }
        self.version = version;
        self.page = DONE;
        Step::Installed
    }
}

#[cfg(not(target_os = "none"))]
mod host;
#[cfg(not(target_os = "none"))]
pub use host::{SendStep, Sender, image, reply};
#[cfg(test)]
mod tests;
