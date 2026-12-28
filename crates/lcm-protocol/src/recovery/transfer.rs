//! Loader-side inactive-slot recovery transfer state machine.

use super::{
    CONFIRM_LEN, DONE_PAGE_INDEX, Key, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN, Storage,
    frame::{Confirmation, encode_confirmation_into, encode_raw_header_into, match_response_page},
    layout::{BodyPage, ImageVersion, PageIndex, RequestedPage, SlotId},
    manifest::{PendingManifest, SlotView, inspect_slots, parse_manifest_header, verify_pending},
    seal_frame,
};

#[cfg(not(target_os = "none"))]
use super::{FRAME_PREFIX_OFFSET, FRAME_TAG_OFFSET, authenticated, provisioned};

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

enum Phase {
    AwaitManifest,
    Receiving {
        page: BodyPage,
        manifest: PendingManifest,
    },
    Installed(ImageVersion),
    Failed,
}

/// State machine for one inactive-slot update session on the loader.
///
/// The loader always requests the manifest page before writing any body page,
/// and commits the manifest page only after every body page is verified.
pub struct Transfer {
    destination: SlotId,
    previous: Option<ImageVersion>,
    phase: Phase,
}

/// Proof handle returned by [`Transfer::installed`] after commit and readback succeed.
pub struct Installed<'a> {
    destination: SlotId,
    version: ImageVersion,
    _session: &'a Transfer,
}

impl Installed<'_> {
    /// Return the destination slot that was committed and verified.
    #[must_use]
    pub const fn slot(&self) -> SlotId {
        self.destination
    }

    /// Return the newly committed non-zero image version.
    #[must_use]
    pub const fn version(&self) -> ImageVersion {
        self.version
    }

    /// Write a CRC-framed 48-byte completion frame into `out`.
    ///
    /// Tag bytes are zeroed because the bootloader omits HMAC.
    pub fn confirm_into(&self, out: &mut [u8; CONFIRM_LEN]) {
        encode_confirmation_into(
            Confirmation {
                slot: self.destination,
                version: self.version,
            },
            out,
        );
    }

    /// Build a CRC-framed 48-byte completion frame.
    #[must_use]
    pub fn confirm(&self) -> [u8; CONFIRM_LEN] {
        let mut out = [0u8; CONFIRM_LEN];
        self.confirm_into(&mut out);
        out
    }
}

#[inline(never)]
fn commit_manifest(flash: &mut impl Storage, slot: SlotId, manifest: &PendingManifest) -> bool {
    let mut page = [0xff; PAGE_SIZE];
    manifest.write_commit_page(&mut page);
    flash.replace(slot.as_u8(), PageIndex::MANIFEST.as_u8(), &page)
}

impl Transfer {
    /// Start an update targeting the inactive slot.
    ///
    /// Call once after physical maintenance authorization.
    #[must_use]
    pub fn start(key: &Key, slots: &Slots) -> Option<Self> {
        #[cfg(not(target_os = "none"))]
        if !provisioned(key) {
            return None;
        }
        let (destination, previous) = match inspect_slots(key, slots).primary() {
            Some(active) => (active.id().other(), Some(active.version())),
            None => (SlotId::A, None),
        };
        Some(Self {
            destination,
            previous,
            phase: Phase::AwaitManifest,
        })
    }

    /// Return the inactive destination slot targeted by this session.
    #[must_use]
    pub const fn destination(&self) -> SlotId {
        self.destination
    }

    /// Return the prior active slot version, if one was present at start.
    #[must_use]
    pub const fn previous_version(&self) -> Option<ImageVersion> {
        self.previous
    }

    /// Return a confirmation handle only after manifest commit and readback succeed.
    #[must_use]
    pub const fn installed(&self) -> Option<Installed<'_>> {
        match self.phase {
            Phase::Installed(version) => Some(Installed {
                destination: self.destination,
                version,
                _session: self,
            }),
            Phase::AwaitManifest | Phase::Receiving { .. } | Phase::Failed => None,
        }
    }

    /// Encode a poll frame for the next needed page (or `DONE` after install) into `out`.
    pub fn request_into(&self, out: &mut [u8; REQUEST_LEN]) {
        let (page, version) = match self.phase {
            Phase::AwaitManifest => (
                PageIndex::MANIFEST.as_u8(),
                ImageVersion::option_to_raw(self.previous),
            ),
            Phase::Receiving { page, .. } => {
                (page.as_u8(), ImageVersion::option_to_raw(self.previous))
            }
            Phase::Installed(installed_version) => (DONE_PAGE_INDEX, installed_version.get()),
            Phase::Failed => (DONE_PAGE_INDEX, ImageVersion::option_to_raw(self.previous)),
        };
        encode_raw_header_into(self.destination, page, version, out);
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
        match self.installed() {
            Some(installed) => {
                installed.confirm_into(out);
                true
            }
            None => false,
        }
    }

    /// Build a CRC-framed completion frame after flash commit and readback.
    #[must_use]
    pub fn confirm(&self, key: &Key) -> Option<[u8; CONFIRM_LEN]> {
        let mut out = [0u8; CONFIRM_LEN];
        self.confirm_into(key, &mut out).then_some(out)
    }

    /// Validate `frame` against the current slot, version, page, and CRC
    /// before touching flash. Host builds also verify the frame HMAC.
    ///
    /// Once [`Step::Failed`] is returned, the session enters terminal failure and
    /// every subsequent call returns [`Step::Failed`] without touching flash.
    pub fn accept(
        &mut self,
        key: &Key,
        flash: &mut impl Storage,
        frame: &[u8; RESPONSE_LEN],
    ) -> Step {
        let expected_page = match self.phase {
            Phase::AwaitManifest => RequestedPage::Manifest,
            Phase::Receiving { page, .. } => RequestedPage::Body(page),
            Phase::Installed(_) => return Step::Retry,
            Phase::Failed => return Step::Failed,
        };
        let Some(page_bytes) =
            match_response_page(frame, self.destination, expected_page, self.previous)
        else {
            return Step::Retry;
        };
        #[cfg(not(target_os = "none"))]
        {
            let context = match &self.phase {
                Phase::AwaitManifest => &[][..],
                Phase::Receiving { manifest, .. } => manifest.tag().as_slice(),
                Phase::Installed(_) | Phase::Failed => return Step::Retry,
            };
            let tag: &[u8; 32] = &frame[FRAME_TAG_OFFSET..FRAME_TAG_OFFSET + 32]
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
        match &mut self.phase {
            Phase::AwaitManifest => {
                let pending = PendingManifest::from_page(page_bytes);
                let Some((candidate_version, _)) =
                    parse_manifest_header(self.destination, pending.header_fields())
                else {
                    return Step::Retry;
                };
                if !candidate_version.is_newer_than(self.previous) {
                    return Step::Retry;
                }
                self.phase = Phase::Receiving {
                    page: BodyPage::FIRST,
                    manifest: pending,
                };
                Step::Next
            }
            Phase::Receiving { page, manifest } => {
                if !flash.replace(self.destination.as_u8(), page.as_u8(), page_bytes) {
                    self.phase = Phase::Failed;
                    return Step::Failed;
                }
                if let Some(next_page) = page.next() {
                    *page = next_page;
                    return Step::Next;
                }
                let [slot_a, slot_b] = flash.slots();
                let slot_bytes = match self.destination {
                    SlotId::A => slot_a,
                    SlotId::B => slot_b,
                };
                let body = SlotView::from_slot(slot_bytes).body();
                let Some(version) = verify_pending(key, self.destination, body, manifest) else {
                    self.phase = Phase::Failed;
                    return Step::Failed;
                };
                let pending = *manifest;
                if !commit_manifest(flash, self.destination, &pending) {
                    self.phase = Phase::Failed;
                    return Step::Failed;
                }
                let confirmed = match inspect_slots(key, flash.slots()).primary() {
                    Some(slot) => slot.id() == self.destination && slot.version() == version,
                    None => false,
                };
                if !confirmed {
                    self.phase = Phase::Failed;
                    return Step::Failed;
                }
                self.phase = Phase::Installed(version);
                Step::Installed
            }
            Phase::Installed(_) | Phase::Failed => Step::Failed,
        }
    }
}

use super::Slots;
