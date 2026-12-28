//! LCM dual-slot recovery protocol and boot-selection rules.
//!
//! Flash layout on the 16 KiB HK32F030MF4P6:
//!
//! | Region | Address range | Size |
//! |---|---|---|
//! | Loader + provisioned key | `0x0800_0000..0x0800_2000` | 8 KiB (`LOADER_SIZE`) |
//! | Application slot A (0) | `0x0800_2000..0x0800_3000` | 4 KiB (`SLOT_SIZE`) |
//! | Application slot B (1) | `0x0800_3000..0x0800_4000` | 4 KiB (`SLOT_SIZE`) |
//!
//! Each 4 KiB slot stores a fixed-size padded application body
//! (`APP_BODY_SIZE`, 3968 bytes) followed by a 128-byte manifest page
//! (`PAGE_SIZE`). The loader commits the manifest page last so a torn flash
//! write never replaces the previously valid slot.
//!
//! ## Wire compatibility (`PV` / `PINTV001`)
//!
//! The wire frame prefix (`[36, 0xf5, b'P', b'V', 1]`) and manifest magic
//! (`b"PINTV001"`) retain their original PintV tags purely for on-wire
//! compatibility with already-deployed loaders. The protocol itself does not
//! depend on board-specific pinout or lighting policy.
//!
//! ## Host vs. target verification
//!
//! Host builds (`not(target_os = "none")`) retain HMAC-SHA256 for factory
//! bundle packaging and host-side checks. The Cortex-M0 bootloader omits
//! SHA-256 and HMAC to fit in flash and RAM; instead it checks CRC-16/XMODEM
//! framing, manifest fields, Cortex-M0 reset vector bounds, RFC 1982 version
//! ordering, flash readback, and the manifest page's trailing CRC-16.
#[cfg(not(target_os = "none"))]
use hmac::{Hmac, Mac};
#[cfg(not(target_os = "none"))]
use sha2::Sha256;

pub use hk32f030m::{FLASH_BASE, FLASH_SIZE, INITIAL_MSP, PAGE_SIZE, VECTORS_LEN};
/// Size of the loader region preceding application slot A (8 KiB).
pub const LOADER_SIZE: usize = 8192;
/// Base address of application slot A (immediately after the 8 KiB loader).
#[allow(clippy::cast_possible_truncation)]
pub const SLOTS_BASE: u32 = FLASH_BASE + LOADER_SIZE as u32;
/// Size of each of the two independently linked application slots (4 KiB).
pub const SLOT_SIZE: usize = 4096;
/// Maximum application image length inside a slot, including its vector table.
/// The final [`PAGE_SIZE`] bytes of each slot hold the manifest page.
pub const APP_BODY_SIZE: usize = SLOT_SIZE - PAGE_SIZE;
/// Byte offset of the 32-byte device key at the end of the loader region.
pub const KEY_OFFSET: usize = LOADER_SIZE - 32;
/// Minimum valid application length: vector table plus one 16-bit Thumb instruction.
pub const MIN_APP_LEN: usize = VECTORS_LEN + 2;
/// Length of the fixed manifest header fields before the HMAC tag.
pub(crate) const MANIFEST_FIELDS_LEN: usize = 20;
/// Manifest header offset of the expected slot base address (`u32` LE).
pub(crate) const MANIFEST_SLOT_BASE_OFFSET: usize = 8;
/// Manifest header offset of the RFC 1982 version (`u32` LE).
pub(crate) const MANIFEST_VERSION_OFFSET: usize = 12;
/// Manifest header offset of the application image size (`u32` LE).
pub(crate) const MANIFEST_SIZE_OFFSET: usize = 16;
/// Byte offset of the reset vector inside the Cortex-M0 vector table (`u32` LE).
const RESET_VECTOR_OFFSET: usize = 4;
/// Byte offset of the short-frame payload prefix (`[36, 0xf5, b'P', b'V', 1]`).
pub(crate) const FRAME_PREFIX_OFFSET: usize = 2;
/// Byte offset of the target slot index inside a recovery frame.
pub(crate) const FRAME_SLOT_OFFSET: usize = 7;
/// Byte offset of the page index inside a recovery frame.
pub(crate) const FRAME_PAGE_OFFSET: usize = 8;
/// Byte offset of the current/expected version (`u32` LE) inside a recovery frame.
pub(crate) const FRAME_VERSION_OFFSET: usize = 9;
/// Byte offset of the page payload (or confirm tag) inside a recovery frame.
pub(crate) const FRAME_DATA_OFFSET: usize = 13;
/// Byte offset of the trailing HMAC-SHA256 tag inside a response frame.
pub(crate) const FRAME_TAG_OFFSET: usize = FRAME_DATA_OFFSET + PAGE_SIZE;
/// Byte offset of the CRC-16 inside a response frame.
const RESPONSE_BODY_END: usize = RESPONSE_LEN - 3;
/// Number of application slots in dual-slot flash.
const SLOT_COUNT: u8 = 2;
/// Strict half-space bound for RFC 1982 32-bit serial comparisons.
const VERSION_HALF_SPACE: u32 = 0x7fff_ffff;
/// Total host manifest header length including the 32-byte HMAC-SHA256 tag.
pub const MANIFEST_HEADER_LEN: usize = MANIFEST_FIELDS_LEN + 32;
/// VESC short-frame start delimiter (`0x02`).
pub const FRAME_START: u8 = vesc_protocol::SHORT_FRAME_START;
/// VESC short-frame end delimiter (`0x03`).
pub const FRAME_END: u8 = vesc_protocol::SHORT_FRAME_END;
/// Total wire length of a loader page-request frame.
pub const REQUEST_LEN: usize = 16;
/// Total wire length of a host page-response frame (`REQUEST_LEN` + page + 32-byte HMAC tag).
pub const RESPONSE_LEN: usize = REQUEST_LEN + PAGE_SIZE + 32;
/// Total wire length of the loader's commit-completion frame (`REQUEST_LEN` + 32 zero/tag bytes).
pub const CONFIRM_LEN: usize = REQUEST_LEN + 32;
/// Identity marker embedded immediately after `.vectors` in dual-slot loader binaries.
pub const LOADER_MARKER: &[u8; 8] = b"PVLDR001";
/// Identity marker embedded immediately after `.vectors` in dual-slot application binaries.
pub const APP_MARKER: &[u8; 8] = b"PVAPP001";
/// Page index carried in the loader's commit-completion (`CONFIRM`) frame.
pub const DONE_PAGE_INDEX: u8 = 0xff;
/// Wire prefix for recovery request, response, and confirmation frames.
/// Original `PV` tag retained for wire compatibility with deployed loaders.
pub const FRAME_PREFIX: [u8; 5] = [36, 0xf5, b'P', b'V', 1];
/// Bench-only UART frame instructing a `bench-ota` app to perform a soft reset
/// into the loader (`[0x02, 5, 36, 0xf5, b'P', b'V', 0xfe, crc_hi, crc_lo, 0x03]`).
pub const BENCH_REBOOT_FRAME: [u8; 10] = {
    let mut frame = [0, 0, 36, 0xf5, b'P', b'V', 0xfe, 0, 0, 0];
    assert!(vesc_protocol::seal_short_frame(&mut frame));
    frame
};
#[allow(clippy::cast_possible_truncation)]
const MANIFEST_PAGE_INDEX: u8 = (APP_BODY_SIZE / PAGE_SIZE) as u8;
// Keep only the required manifest header fields in RAM between polls. The
// target bootloader omits the 32-byte HMAC tag and checks a trailing CRC-16
// stored in the last two bytes of the manifest page so torn writes are caught.
#[cfg(target_os = "none")]
const MANIFEST_LEN: usize = MANIFEST_FIELDS_LEN;
#[cfg(not(target_os = "none"))]
const MANIFEST_LEN: usize = MANIFEST_HEADER_LEN;
const COMMIT_CRC_OFFSET: usize = PAGE_SIZE - 2;
// Original `PINTV001` magic retained for wire compatibility with deployed loaders.
const MANIFEST_MAGIC: &[u8; 8] = b"PINTV001";

const _: () = assert!(FLASH_SIZE == LOADER_SIZE + 2 * SLOT_SIZE);
const _: () = assert!(APP_BODY_SIZE / PAGE_SIZE <= u8::MAX as usize);

#[cfg(not(target_os = "none"))]
type Auth = Hmac<Sha256>;
/// Device-specific 32-byte HMAC key provisioned into the loader. Never send over UART.
pub type Key = [u8; 32];
/// Full contents of both 4 KiB application slots (slot 0 = A, slot 1 = B).
pub type Slots = [[u8; SLOT_SIZE]; 2];

#[inline(always)]
fn read_u32_le(bytes: &[u8], offset: usize) -> u32 {
    // Keep bounds checks at the fixed-offset call sites and share the M0's
    // four byte loads and shifts for unaligned words.
    #[inline(never)]
    fn read(word: [u8; 4]) -> u32 {
        u32::from_le_bytes(word)
    }
    let word: [u8; 4] = bytes[offset..offset + 4].try_into().unwrap();
    read(word)
}

/// Base flash address for application `slot` (`0` = slot A, `1` = slot B).
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub const fn slot_base(slot: u8) -> u32 {
    SLOTS_BASE + (slot as u32) * SLOT_SIZE as u32
}

// RFC 1982 serial-number comparison for non-zero versions. Exact half-space
// (diff == 0x8000_0000) is rejected so ordering stays strictly antisymmetric.
fn is_newer_version(current: u32, candidate: u32) -> bool {
    current == 0 || candidate.wrapping_sub(current).wrapping_sub(1) < VERSION_HALF_SPACE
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

/// Return `true` when `key` is neither erased (`0xff` / `0xaa`) nor all zeroes.
#[must_use]
pub fn provisioned(key: &Key) -> bool {
    // Also reject the erased-byte pattern declared in HKMicroChip DFP 1.0.17.
    let first = key[0];
    let is_blank = first == 0x00 || first == 0xaa || first == 0xff;
    !is_blank || key.iter().any(|&b| b != first)
}

#[allow(clippy::cast_possible_truncation)]
fn parse_manifest_header(slot: u8, manifest: &[u8; MANIFEST_LEN]) -> Option<(u32, u32)> {
    let size = read_u32_le(manifest, MANIFEST_SIZE_OFFSET);
    let version = read_u32_le(manifest, MANIFEST_VERSION_OFFSET);
    (manifest.iter().zip(MANIFEST_MAGIC).all(|(a, b)| a == b)
        && read_u32_le(manifest, MANIFEST_SLOT_BASE_OFFSET) == slot_base(slot)
        && (MIN_APP_LEN as u32..=APP_BODY_SIZE as u32).contains(&size)
        && version != 0)
        .then_some((version, size))
}

fn image_crc(manifest: &[u8], body: &[u8]) -> u16 {
    crate::crc_from(crate::crc(&manifest[..MANIFEST_FIELDS_LEN]), body)
}

#[inline(never)]
#[allow(clippy::cast_possible_truncation)]
fn verify_slot(
    key: &Key,
    slot: u8,
    body: &[u8; APP_BODY_SIZE],
    manifest: &[u8; MANIFEST_LEN],
    commit_crc: u16,
) -> Option<u32> {
    #[cfg(target_os = "none")]
    let _ = key;
    let (version, size) = parse_manifest_header(slot, manifest)?;
    let start = slot_base(slot);
    let reset = read_u32_le(body, RESET_VECTOR_OFFSET);
    if read_u32_le(body, 0) != INITIAL_MSP
        || reset & 1 == 0
        || !(start + VECTORS_LEN as u32..start + size).contains(&(reset & !1))
        || image_crc(manifest, body) != commit_crc
    {
        return None;
    }
    #[cfg(not(target_os = "none"))]
    {
        let tag: &[u8; 32] = manifest[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN]
            .try_into()
            .unwrap();
        if !authenticated(key, &manifest[..MANIFEST_FIELDS_LEN], body, tag) {
            return None;
        }
    }
    Some(version)
}

#[cfg(not(target_os = "none"))]
fn verify_manifest_and_body(key: &Key, slot: u8, body: &[u8], manifest: &[u8]) -> Option<u32> {
    let body: &[u8; APP_BODY_SIZE] = body.try_into().ok()?;
    let hdr: &[u8; MANIFEST_LEN] = manifest.get(..MANIFEST_LEN)?.try_into().ok()?;
    let commit_crc = u16::from_be_bytes([
        *manifest.get(COMMIT_CRC_OFFSET)?,
        *manifest.get(COMMIT_CRC_OFFSET + 1)?,
    ]);
    verify_slot(key, slot, body, hdr, commit_crc)
}

/// Choose the slot holding the newest valid application image, returning `(slot, version)`.
/// Always recheck at reset rather than trusting cached state.
#[must_use]
#[allow(clippy::missing_panics_doc)]
pub fn selected(key: &Key, slots: &Slots) -> Option<(u8, u32)> {
    #[cfg(not(target_os = "none"))]
    if !provisioned(key) {
        return None;
    }
    let mut best = None;
    for i in 0u8..SLOT_COUNT {
        let slot = &slots[usize::from(i)];
        let body: &[u8; APP_BODY_SIZE] = slot[..APP_BODY_SIZE].try_into().unwrap();
        let manifest: &[u8; MANIFEST_LEN] = slot[APP_BODY_SIZE..APP_BODY_SIZE + MANIFEST_LEN]
            .try_into()
            .unwrap();
        let commit_crc = u16::from_be_bytes([slot[SLOT_SIZE - 2], slot[SLOT_SIZE - 1]]);
        if let Some(version) = verify_slot(key, i, body, manifest, commit_crc)
            && best.is_none_or(|(_, v)| is_newer_version(v, version))
        {
            best = Some((i, version));
        }
    }
    best
}

/// Return the older valid slot and version when both slots hold valid firmware.
#[must_use]
#[allow(clippy::missing_panics_doc)]
pub fn fallback(key: &Key, slots: &Slots) -> Option<(u8, u32)> {
    let (newest, _) = selected(key, slots)?;
    let other = newest ^ 1;
    let slot = &slots[usize::from(other)];
    let body: &[u8; APP_BODY_SIZE] = slot[..APP_BODY_SIZE].try_into().unwrap();
    let manifest: &[u8; MANIFEST_LEN] = slot[APP_BODY_SIZE..APP_BODY_SIZE + MANIFEST_LEN]
        .try_into()
        .unwrap();
    let commit_crc = u16::from_be_bytes([slot[SLOT_SIZE - 2], slot[SLOT_SIZE - 1]]);
    verify_slot(key, other, body, manifest, commit_crc).map(|version| (other, version))
}

#[inline(never)]
fn seal_frame(frame: &mut [u8]) {
    let _ = vesc_protocol::seal_short_frame(frame);
}

#[cfg(not(target_os = "none"))]
fn is_valid_frame(frame: &[u8]) -> bool {
    vesc_protocol::parse_short_frame(frame).is_some()
}

/// Physical slot storage with single-page replacement only (no chip erase).
pub trait Storage {
    /// Borrow the two application slots while flash is idle.
    fn slots(&self) -> &Slots;
    /// Erase, program, and read back one [`PAGE_SIZE`]-byte page.
    /// Returns `false` on any write or readback error.
    fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE_SIZE]) -> bool;
}

/// State machine for one inactive-slot update session on the loader.
/// The loader always requests the manifest page before writing any body page,
/// and commits the manifest page only after every body page is verified.
pub struct Transfer {
    slot: u8,
    version: u32,
    page: u8,
    commit_crc: u16,
    manifest: [u8; MANIFEST_LEN],
}

/// Outcome of feeding one host response frame into [`Transfer::accept`].
#[derive(Debug, PartialEq, Eq)]
pub enum Step {
    /// Damaged or unexpected frame; repeat the current request.
    Retry,
    /// Accepted; request the next page.
    Next,
    /// All pages written, read back, and manifest committed.
    Installed,
    /// Flash write or post-write verification failed.
    Failed,
}

#[inline(never)]
fn commit_manifest(
    flash: &mut impl Storage,
    slot: u8,
    manifest: &[u8; MANIFEST_LEN],
    commit_crc: u16,
) -> bool {
    let mut page = [0xff; PAGE_SIZE];
    page[..MANIFEST_LEN].copy_from_slice(manifest);
    page[COMMIT_CRC_OFFSET..PAGE_SIZE].copy_from_slice(&commit_crc.to_be_bytes());
    flash.replace(slot, MANIFEST_PAGE_INDEX, &page)
}

impl Transfer {
    /// Start an update targeting the inactive slot.
    /// Call once after physical maintenance authorization.
    #[must_use]
    pub fn start(key: &Key, slots: &Slots) -> Option<Self> {
        #[cfg(not(target_os = "none"))]
        if !provisioned(key) {
            return None;
        }
        let (slot, version) = match selected(key, slots) {
            Some((active, version)) => (active ^ 1, version),
            None => (0, 0),
        };
        Some(Self {
            slot,
            version,
            page: MANIFEST_PAGE_INDEX,
            commit_crc: 0,
            manifest: [0; MANIFEST_LEN],
        })
    }

    fn fill_header(&self, out: &mut [u8]) {
        out[FRAME_PREFIX_OFFSET..FRAME_SLOT_OFFSET].copy_from_slice(&FRAME_PREFIX);
        out[FRAME_SLOT_OFFSET] = self.slot;
        out[FRAME_PAGE_OFFSET] = self.page;
        out[FRAME_VERSION_OFFSET..FRAME_DATA_OFFSET].copy_from_slice(&self.version.to_le_bytes());
    }

    /// Encode a poll frame for the next needed page into `out`.
    pub fn request_into(&self, out: &mut [u8; REQUEST_LEN]) {
        self.fill_header(out);
        seal_frame(out);
    }

    /// Build a poll frame requesting the next needed page (or announcing `DONE`).
    #[must_use]
    pub fn request(&self) -> [u8; REQUEST_LEN] {
        let mut out = [0u8; REQUEST_LEN];
        self.request_into(&mut out);
        out
    }

    /// Write a CRC-framed completion frame into `out` after flash commit and
    /// readback. Tag bytes are zeroed because the bootloader omits HMAC.
    pub fn confirm_into(&self, key: &Key, out: &mut [u8; CONFIRM_LEN]) -> bool {
        let _ = key;
        if self.page != DONE_PAGE_INDEX {
            return false;
        }
        self.fill_header(out);
        out[FRAME_DATA_OFFSET..CONFIRM_LEN - 3].fill(0);
        seal_frame(out);
        true
    }

    /// Build a CRC-framed completion frame after flash commit and readback.
    #[must_use]
    pub fn confirm(&self, key: &Key) -> Option<[u8; CONFIRM_LEN]> {
        let mut out = [0u8; CONFIRM_LEN];
        self.confirm_into(key, &mut out).then_some(out)
    }

    /// Validate `frame` against the current slot, version, page, and CRC
    /// before touching flash. Host builds also verify the frame HMAC.
    #[allow(clippy::cast_possible_truncation, clippy::missing_panics_doc)]
    pub fn accept(
        &mut self,
        key: &Key,
        flash: &mut impl Storage,
        frame: &[u8; RESPONSE_LEN],
    ) -> Step {
        if self.page == DONE_PAGE_INDEX
            || frame[0] != FRAME_START
            || frame[1] != (RESPONSE_BODY_END - FRAME_PREFIX_OFFSET) as u8
            || frame[RESPONSE_BODY_END + 2] != FRAME_END
            || frame[FRAME_PREFIX_OFFSET..FRAME_SLOT_OFFSET] != FRAME_PREFIX
            || frame[FRAME_SLOT_OFFSET] != self.slot
            || frame[FRAME_PAGE_OFFSET] != self.page
            || read_u32_le(frame, FRAME_VERSION_OFFSET) != self.version
            || crate::crc(&frame[FRAME_PREFIX_OFFSET..RESPONSE_BODY_END])
                != u16::from_be_bytes([frame[RESPONSE_BODY_END], frame[RESPONSE_BODY_END + 1]])
        {
            return Step::Retry;
        }
        #[cfg(not(target_os = "none"))]
        {
            let context = if self.page == MANIFEST_PAGE_INDEX {
                &[][..]
            } else {
                &self.manifest[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN]
            };
            let tag: &[u8; 32] = frame[FRAME_TAG_OFFSET..RESPONSE_BODY_END]
                .try_into()
                .unwrap();
            if !authenticated(
                key,
                &frame[FRAME_PREFIX_OFFSET..FRAME_TAG_OFFSET],
                context,
                tag,
            ) {
                return Step::Retry;
            }
        }
        let data: &[u8; PAGE_SIZE] = frame[FRAME_DATA_OFFSET..FRAME_TAG_OFFSET]
            .try_into()
            .unwrap();
        if self.page == MANIFEST_PAGE_INDEX {
            let hdr: &[u8; MANIFEST_LEN] = data[..MANIFEST_LEN].try_into().unwrap();
            if parse_manifest_header(self.slot, hdr)
                .is_none_or(|(v, _)| !is_newer_version(self.version, v))
            {
                return Step::Retry;
            }
            self.manifest = *hdr;
            self.commit_crc =
                u16::from_be_bytes([data[COMMIT_CRC_OFFSET], data[COMMIT_CRC_OFFSET + 1]]);
            self.page = 0;
            return Step::Next;
        }
        if !flash.replace(self.slot, self.page, data) {
            return Step::Failed;
        }
        self.page += 1;
        if self.page < MANIFEST_PAGE_INDEX {
            return Step::Next;
        }
        let Some(slot_bytes) = flash.slots().get(usize::from(self.slot)) else {
            return Step::Failed;
        };
        let body: &[u8; APP_BODY_SIZE] = slot_bytes[..APP_BODY_SIZE].try_into().unwrap();
        let Some(version) = verify_slot(key, self.slot, body, &self.manifest, self.commit_crc)
        else {
            return Step::Failed;
        };
        if !commit_manifest(flash, self.slot, &self.manifest, self.commit_crc)
            || selected(key, flash.slots()) != Some((self.slot, version))
        {
            return Step::Failed;
        }
        self.version = version;
        self.page = DONE_PAGE_INDEX;
        Step::Installed
    }
}

#[cfg(not(target_os = "none"))]
mod host;
#[cfg(not(target_os = "none"))]
pub use host::{SendStep, Sender, package_slot, reply};
#[cfg(test)]
mod tests;
