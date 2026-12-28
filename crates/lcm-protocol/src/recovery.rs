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

pub use hk32f030m::memory::{
    FLASH_BASE, FLASH_SIZE, INITIAL_MSP, PAGE_SIZE, PAGE_SIZE_U32, VECTORS_LEN, VECTORS_LEN_U32,
};

/// Size of the loader region preceding application slot A in bytes (`u32`, 8 KiB).
pub const LOADER_SIZE_U32: u32 = 8192;
/// Size of the loader region preceding application slot A (8 KiB).
pub const LOADER_SIZE: usize = 8192;
/// Base address of application slot A (immediately after the 8 KiB loader).
pub const SLOTS_BASE: u32 = FLASH_BASE + LOADER_SIZE_U32;
/// Size of each of the two independently linked application slots in bytes (`u32`, 4 KiB).
pub const SLOT_SIZE_U32: u32 = 4096;
/// Size of each of the two independently linked application slots (4 KiB).
pub const SLOT_SIZE: usize = 4096;
/// Maximum application image length inside a slot in bytes (`u32`).
pub const APP_BODY_SIZE_U32: u32 = SLOT_SIZE_U32 - PAGE_SIZE_U32;
/// Maximum application image length inside a slot, including its vector table.
/// The final [`PAGE_SIZE`] bytes of each slot hold the manifest page.
pub const APP_BODY_SIZE: usize = SLOT_SIZE - PAGE_SIZE;
/// Byte offset of the 32-byte device key at the end of the loader region.
pub const KEY_OFFSET: usize = LOADER_SIZE - 32;
/// Minimum valid application length in bytes (`u32`).
pub const MIN_APP_LEN_U32: u32 = VECTORS_LEN_U32 + 2;
/// Minimum valid application length: vector table plus one 16-bit Thumb instruction.
pub const MIN_APP_LEN: usize = VECTORS_LEN + 2;

const _: () = assert!(LOADER_SIZE == 8192 && LOADER_SIZE_U32 == 8192);
const _: () = assert!(SLOT_SIZE == 4096 && SLOT_SIZE_U32 == 4096);
const _: () = assert!(APP_BODY_SIZE == 3968 && APP_BODY_SIZE_U32 == 3968);
const _: () = assert!(MIN_APP_LEN == 194 && MIN_APP_LEN_U32 == 194);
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
/// Byte offset of the page payload (or confirm tag) inside a recovery frame.
pub(crate) const FRAME_DATA_OFFSET: usize = 13;
/// Byte offset of the trailing HMAC-SHA256 tag inside a response frame.
pub(crate) const FRAME_TAG_OFFSET: usize = FRAME_DATA_OFFSET + PAGE_SIZE;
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
// Keep only the required manifest header fields in RAM between polls. The
// target bootloader omits the 32-byte HMAC tag and checks a trailing CRC-16
// stored in the last two bytes of the manifest page so torn writes are caught.
#[cfg(target_os = "none")]
const MANIFEST_LEN: usize = MANIFEST_FIELDS_LEN;
#[cfg(not(target_os = "none"))]
const MANIFEST_LEN: usize = MANIFEST_HEADER_LEN;
#[cfg(not(target_os = "none"))]
const COMMIT_CRC_OFFSET: usize = PAGE_SIZE - 2;
// Original `PINTV001` magic retained for wire compatibility with deployed loaders.
const MANIFEST_MAGIC: &[u8; 8] = b"PINTV001";

const _: () = assert!(FLASH_SIZE == LOADER_SIZE + 2 * SLOT_SIZE);

#[cfg(not(target_os = "none"))]
type Auth = Hmac<Sha256>;
/// Device-specific 32-byte HMAC key provisioned into the loader. Never send over UART.
pub type Key = [u8; 32];

/// Validated 32-byte device HMAC key proven to be neither blank (`0x00`) nor
/// erased (`0xaa` / `0xff`).
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct ProvisionedKey(Key);

impl ProvisionedKey {
    /// Construct a validated key if `key` passes [`provisioned`].
    #[must_use]
    pub fn try_new(key: Key) -> Option<Self> {
        provisioned(&key).then_some(Self(key))
    }

    /// Borrow the underlying 32-byte key material.
    #[must_use]
    pub const fn as_bytes(&self) -> &Key {
        &self.0
    }
}

impl core::fmt::Debug for ProvisionedKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("ProvisionedKey([REDACTED])")
    }
}

/// Full contents of both 4 KiB application slots (slot 0 = A, slot 1 = B).
pub type Slots = [[u8; SLOT_SIZE]; 2];

mod frame;
mod layout;
mod manifest;
mod transfer;

pub use frame::{
    CONFIRM_PAYLOAD_LEN, Confirmation, FrameError, REQUEST_PAYLOAD_LEN, RESPONSE_PAYLOAD_LEN,
    RawHeader, RecoveryMessage, RequestHeader, ResponseView, decode_confirmation,
    decode_confirmation_from_validated_payload, decode_message_from_validated_payload,
    decode_request, decode_request_from_validated_payload, decode_response,
    decode_response_from_validated_payload, encode_confirmation_into, encode_loader_response_into,
    encode_request_into,
};
pub use layout::{
    BODY_PAGES_PER_SLOT, BodyPage, ImageVersion, PAGES_PER_SLOT, PageIndex, RequestedPage, SlotId,
};
pub use manifest::{
    BootCandidates, ManifestView, PendingManifest, SlotView, VerifiedSlot, inspect_slots,
};
pub use transfer::{Step, Transfer};

#[inline(always)]
fn read_u32_le_from_array<const N: usize, const OFFSET: usize>(bytes: &[u8; N]) -> u32 {
    // Share the Cortex-M0's four byte loads and shifts for unaligned words while
    // proving the offset bounds statically at compile time.
    const {
        assert!(OFFSET + 4 <= N);
    }
    #[inline(never)]
    fn read(word: [u8; 4]) -> u32 {
        u32::from_le_bytes(word)
    }
    let Some((_, rest)) = bytes.split_first_chunk::<OFFSET>() else {
        unreachable!()
    };
    let Some((word, _)) = rest.split_first_chunk::<4>() else {
        unreachable!()
    };
    read(*word)
}

/// Base flash address for application `slot` (`0` = slot A, `1` = slot B).
#[must_use]
pub const fn slot_base(slot: u8) -> u32 {
    SLOTS_BASE + u32::from_le_bytes([slot, 0, 0, 0]) * SLOT_SIZE_U32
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
    let mut h = Auth::new_from_slice(key).unwrap();
    h.update(first);
    h.update(second);
    h.verify_slice(tag).is_ok()
}

/// Return `true` when `key` is neither erased (`0xff` / `0xaa`) nor all zeroes.
#[must_use]
pub fn provisioned(key: &Key) -> bool {
    // Also reject the erased-byte pattern declared in HKMicroChip DFP 1.0.17.
    let first = key[0];
    let is_blank = first == 0x00 || first == 0xaa || first == 0xff;
    !is_blank || key.iter().any(|&b| b != first)
}

/// Choose the slot holding the newest valid application image, returning `(slot, version)`.
///
/// Prefer [`inspect_slots`] when both primary and fallback candidates are needed so
/// each slot is verified only once. Always recheck at reset rather than trusting cached state.
#[must_use]
pub fn selected(key: &Key, slots: &Slots) -> Option<(u8, u32)> {
    inspect_slots(key, slots)
        .primary()
        .map(|slot| (slot.id().as_u8(), slot.version().get()))
}

/// Return the older valid slot and version when both slots hold valid firmware.
///
/// Prefer [`inspect_slots`] when both primary and fallback candidates are needed so
/// each slot is verified only once.
#[must_use]
pub fn fallback(key: &Key, slots: &Slots) -> Option<(u8, u32)> {
    inspect_slots(key, slots)
        .fallback()
        .map(|slot| (slot.id().as_u8(), slot.version().get()))
}

#[inline(never)]
fn seal_frame(frame: &mut [u8]) {
    let _ = vesc_protocol::seal_short_frame(frame);
}

/// Physical slot storage with single-page replacement only (no chip erase).
pub trait Storage {
    /// Borrow the two application slots while flash is idle.
    fn slots(&self) -> &Slots;
    /// Erase, program, and read back one [`PAGE_SIZE`]-byte page.
    /// Returns `false` on any write or readback error.
    fn replace(&mut self, slot: SlotId, page: PageIndex, data: &[u8; PAGE_SIZE]) -> bool;
}

#[cfg(not(target_os = "none"))]
mod host;
#[cfg(not(target_os = "none"))]
pub use host::{SendError, SendStep, Sender, VerifiedImages, package_slot, reply, reply_verified};
#[cfg(test)]
mod tests;
