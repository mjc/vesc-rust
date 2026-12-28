//! Canonical dual-slot geometry, page indices, and RFC 1982 image version types.

use core::ops::Range;
use hk32f030m::MainFlashPage;

use super::{
    APP_BODY_SIZE, DONE_PAGE_INDEX, LOADER_SIZE, PAGE_SIZE, PAGE_SIZE_U32, SLOT_SIZE,
    SLOT_SIZE_U32, SLOTS_BASE, VERSION_HALF_SPACE,
};

/// Number of 128-byte pages in each 4 KiB application slot (`32`).
pub const PAGES_PER_SLOT: usize = SLOT_SIZE / PAGE_SIZE;
/// Number of writable application body pages preceding the manifest page (`31`).
pub const BODY_PAGES_PER_SLOT: usize = APP_BODY_SIZE / PAGE_SIZE;
pub(crate) const MANIFEST_PAGE_INDEX: u8 = 31;
const PAGES_PER_SLOT_U8: u8 = 32;
const LOADER_PAGES_U8: u8 = 64;

const _: () = assert!(LOADER_SIZE / PAGE_SIZE == 64 && LOADER_PAGES_U8 == 64);
const _: () = assert!(PAGES_PER_SLOT == 32 && PAGES_PER_SLOT_U8 == 32);
const _: () = assert!(BODY_PAGES_PER_SLOT == 31 && MANIFEST_PAGE_INDEX == 31);
const _: () = assert!(APP_BODY_SIZE.is_multiple_of(PAGE_SIZE));
const _: () = assert!(SLOT_SIZE == APP_BODY_SIZE + PAGE_SIZE);
const _: () = assert!(PAGES_PER_SLOT_U8 < DONE_PAGE_INDEX);

#[inline]
const fn widen_u8_to_usize(v: u8) -> usize {
    #[cfg(target_pointer_width = "16")]
    {
        usize::from_le_bytes([v, 0])
    }
    #[cfg(target_pointer_width = "32")]
    {
        usize::from_le_bytes([v, 0, 0, 0])
    }
    #[cfg(target_pointer_width = "64")]
    {
        usize::from_le_bytes([v, 0, 0, 0, 0, 0, 0, 0])
    }
}

#[inline]
const fn widen_u8_to_u32(v: u8) -> u32 {
    u32::from_le_bytes([v, 0, 0, 0])
}

/// Validated dual-slot application target (`0` = slot A, `1` = slot B).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum SlotId {
    /// Application slot A (`0x0800_2000..0x0800_3000`).
    A = 0,
    /// Application slot B (`0x0800_3000..0x0800_4000`).
    B = 1,
}

impl SlotId {
    /// Return the statically validated 128-byte-aligned [`MainFlashPage`] for `page` in this slot.
    #[must_use]
    pub const fn flash_page(self, page: PageIndex) -> MainFlashPage {
        // Masking with 31 (`0..32`, a no-op for every valid `PageIndex`) lets LLVM
        // prove `index < 128` statically and elide the `None` branch on Cortex-M0.
        let index = LOADER_PAGES_U8 + self.as_u8() * PAGES_PER_SLOT_U8 + (page.as_u8() & 31);
        match MainFlashPage::from_index(index) {
            Some(flash_page) => flash_page,
            None => unreachable!(),
        }
    }

    /// Return the base [`MainFlashPage`] of this slot's vector table (`page 0`).
    #[must_use]
    pub const fn base_page(self) -> MainFlashPage {
        self.flash_page(PageIndex::FIRST)
    }

    /// Decode a raw wire slot byte (`0` or `1`).
    #[must_use]
    pub const fn try_from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::A),
            1 => Some(Self::B),
            _ => None,
        }
    }

    /// Return the opposite application slot.
    #[must_use]
    pub const fn other(self) -> Self {
        match self {
            Self::A => Self::B,
            Self::B => Self::A,
        }
    }

    /// Return the wire slot byte (`0` or `1`).
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::A => 0,
            Self::B => 1,
        }
    }

    /// Return the array index (`0` or `1`) into [`super::Slots`].
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::A => 0,
            Self::B => 1,
        }
    }

    /// Return the flash base address for this slot.
    #[must_use]
    pub const fn base(self) -> u32 {
        SLOTS_BASE + widen_u8_to_u32(self.as_u8()) * SLOT_SIZE_U32
    }
}

/// Validated 128-byte page index within a 4 KiB application slot (`0..32`).
///
/// Covers all 31 writable body pages (`0..31`) plus the commit manifest page (`31`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct PageIndex(u8);

impl PageIndex {
    /// First page in a slot (`0`).
    pub const FIRST: Self = Self(0);

    /// Index of the manifest commit page (`31`).
    pub const MANIFEST: Self = Self(MANIFEST_PAGE_INDEX);

    /// Construct a page index from a raw wire byte (`0..32`).
    #[must_use]
    pub const fn try_new(raw: u8) -> Option<Self> {
        if raw < PAGES_PER_SLOT_U8 {
            Some(Self(raw))
        } else {
            None
        }
    }

    /// Convert a validated [`BodyPage`] into a [`PageIndex`].
    #[must_use]
    pub const fn from_body(page: BodyPage) -> Self {
        Self(page.as_u8())
    }

    /// Return the raw page index (`0..32`).
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.0
    }

    /// Return the byte offset of this page inside a [`SLOT_SIZE`]-byte slot.
    #[must_use]
    pub const fn offset(self) -> usize {
        widen_u8_to_usize(self.0) * PAGE_SIZE
    }

    /// Return the byte offset of this page inside a [`SLOT_SIZE`]-byte slot as `u32`.
    #[must_use]
    pub const fn offset_u32(self) -> u32 {
        widen_u8_to_u32(self.0) * PAGE_SIZE_U32
    }

    /// Return the byte range `offset..offset + PAGE_SIZE` inside a slot image.
    #[must_use]
    pub const fn byte_range(self) -> Range<usize> {
        let start = self.offset();
        start..(start + PAGE_SIZE)
    }

    /// Return the single-bit mask (`1 << self`) for tracking uploaded pages.
    #[must_use]
    pub const fn mask_bit(self) -> u32 {
        1u32 << self.0
    }

    /// Return `true` when this index addresses the manifest page (`31`).
    #[must_use]
    pub const fn is_manifest(self) -> bool {
        self.0 == MANIFEST_PAGE_INDEX
    }

    /// Return `Some(BodyPage)` when this index addresses a writable body page (`0..31`).
    #[must_use]
    pub const fn body_page(self) -> Option<BodyPage> {
        BodyPage::try_new(self.0)
    }
}

/// Validated writable application body page index (`0..31`).
///
/// Unlike raw `u8` wire values, `BodyPage` can never represent the manifest page
/// (`31`) or the completion wire code (`0xff`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct BodyPage(u8);

impl BodyPage {
    /// First writable body page (`0`).
    pub const FIRST: Self = Self(0);

    /// Last writable body page (`30`).
    pub const LAST: Self = Self(MANIFEST_PAGE_INDEX - 1);

    /// Construct a writable body page index (`0..31`).
    #[must_use]
    pub const fn try_new(raw: u8) -> Option<Self> {
        if raw < MANIFEST_PAGE_INDEX {
            Some(Self(raw))
        } else {
            None
        }
    }

    /// Return the raw page index (`0..31`).
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.0
    }

    /// Return the byte offset of this page inside a slot image.
    #[must_use]
    pub const fn offset(self) -> usize {
        widen_u8_to_usize(self.0) * PAGE_SIZE
    }

    /// Widen this body page into a general [`PageIndex`].
    #[must_use]
    pub const fn as_page_index(self) -> PageIndex {
        PageIndex(self.0)
    }

    /// Advance to the next body page, returning `None` after page `30`.
    #[must_use]
    pub const fn next(self) -> Option<Self> {
        let next = self.0 + 1;
        if next < MANIFEST_PAGE_INDEX {
            Some(Self(next))
        } else {
            None
        }
    }

    /// Return the immediately preceding body page, returning `None` for page `0`.
    #[must_use]
    pub const fn previous(self) -> Option<Self> {
        match self.0.checked_sub(1) {
            Some(prev) => Some(Self(prev)),
            None => None,
        }
    }
}

/// Non-zero RFC 1982 serial image version (`1..=u32::MAX`).
///
/// Absent prior installed versions are represented as `Option<ImageVersion>` and
/// encoded as `0` on the wire in loader request frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct ImageVersion(core::num::NonZeroU32);

impl ImageVersion {
    /// Wrap a validated [`core::num::NonZeroU32`].
    #[must_use]
    pub const fn new(version: core::num::NonZeroU32) -> Self {
        Self(version)
    }

    /// Construct a version from a raw wire word, rejecting `0`.
    #[must_use]
    pub const fn try_new(raw: u32) -> Option<Self> {
        match core::num::NonZeroU32::new(raw) {
            Some(v) => Some(Self(v)),
            None => None,
        }
    }

    /// Return the underlying non-zero `u32` version.
    #[must_use]
    pub const fn get(self) -> u32 {
        self.0.get()
    }

    /// Return the little-endian wire encoding of this version.
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; 4] {
        self.0.get().to_le_bytes()
    }

    /// Serialize an optional version (`None` encodes as `0`).
    #[must_use]
    pub const fn option_to_raw(version: Option<Self>) -> u32 {
        match version {
            Some(v) => v.get(),
            None => 0,
        }
    }

    /// RFC 1982 strictly antisymmetric ordering against an optional prior version.
    ///
    /// Any valid version is newer than `None`. Exact half-space differences
    /// (`diff == 0x8000_0000`) return `false` so ordering stays strictly antisymmetric.
    #[must_use]
    pub const fn is_newer_than(self, previous: Option<Self>) -> bool {
        match previous {
            None => true,
            Some(current) => {
                self.get().wrapping_sub(current.get()).wrapping_sub(1) < VERSION_HALF_SPACE
            }
        }
    }
}

/// Page addressed by a loader `REQUEST` or sender `RESPONSE` frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RequestedPage {
    /// Manifest commit page (`31`).
    Manifest,
    /// Writable application body page (`0..31`).
    Body(BodyPage),
}

impl RequestedPage {
    /// Decode a raw wire page byte (`0..=31`).
    ///
    /// Rejects `32..=255`, including the completion code [`DONE_PAGE_INDEX`].
    #[must_use]
    pub const fn try_from_u8(raw: u8) -> Option<Self> {
        if raw == MANIFEST_PAGE_INDEX {
            Some(Self::Manifest)
        } else {
            match BodyPage::try_new(raw) {
                Some(body) => Some(Self::Body(body)),
                None => None,
            }
        }
    }

    /// Convert to the unified [`PageIndex`] (`0..32`).
    #[must_use]
    pub const fn as_page_index(self) -> PageIndex {
        match self {
            Self::Manifest => PageIndex::MANIFEST,
            Self::Body(body) => body.as_page_index(),
        }
    }

    /// Return the raw wire page byte (`0..=31`).
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.as_page_index().as_u8()
    }

    /// Return the byte offset of this page inside a slot image.
    #[must_use]
    pub const fn offset(self) -> usize {
        self.as_page_index().offset()
    }
}
