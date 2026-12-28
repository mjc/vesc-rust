//! Loader-side inactive-slot recovery transfer state machine.

use super::{
    CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_DATA_OFFSET, Key, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN,
    Storage,
    frame::{Confirmation, encode_confirmation_into, encode_raw_header_into, match_response_page},
    layout::{BodyPage, ImageVersion, PageIndex, RequestedPage, SlotId},
    manifest::{
        BootCandidates, PendingManifest, SlotView, inspect_slots, parse_manifest_header,
        verify_pending,
    },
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
    protected_version: Option<ImageVersion>,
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

enum AcceptOutcome {
    Done(Step),
    Commit(ImageVersion),
}

#[inline(never)]
fn commit_manifest(
    flash: &mut impl Storage,
    slot: SlotId,
    manifest: &PendingManifest,
    scratch: &mut [u8; PAGE_SIZE],
) -> bool {
    manifest.write_commit_page(scratch);
    flash.replace(slot.as_u8(), PageIndex::MANIFEST.as_u8(), scratch)
}

impl Transfer {
    /// Start an update targeting the inactive slot.
    ///
    /// Call once after physical maintenance authorization.
    #[must_use]
    pub fn start(key: &Key, slots: &Slots) -> Option<Self> {
        Self::start_with_protected(key, slots, None)
    }

    /// Start an update targeting the inactive slot while optionally protecting
    /// a known-good working fallback slot after an `IWDG` fallback reset.
    ///
    /// When both slots are valid and `protected_slot` is `Some(id)`, the
    /// transfer overwrites `id.other()` (the failed newer image) while
    /// requiring the incoming version to be strictly newer than both the
    /// newest installed image and `protected_slot`'s version so non-transitive
    /// RFC 1982 half-space wraparound cannot invert slot ranking on commit.
    #[must_use]
    pub fn start_with_protected(
        key: &Key,
        slots: &Slots,
        protected_slot: Option<SlotId>,
    ) -> Option<Self> {
        #[cfg(not(target_os = "none"))]
        if !provisioned(key) {
            return None;
        }
        let (destination, previous, protected_version) = match inspect_slots(key, slots) {
            BootCandidates::Empty => (SlotId::A, None, None),
            BootCandidates::One(active) => (active.id().other(), Some(active.version()), None),
            BootCandidates::Two { primary, fallback } => match protected_slot {
                Some(protected) => {
                    let protected_version = if protected == primary.id() {
                        primary.version()
                    } else {
                        fallback.version()
                    };
                    (
                        protected.other(),
                        Some(primary.version()),
                        Some(protected_version),
                    )
                }
                None => (fallback.id(), Some(primary.version()), None),
            },
        };
        Some(Self {
            destination,
            previous,
            protected_version,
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
        let Some((hdr, _)) = out.split_first_chunk_mut::<FRAME_DATA_OFFSET>() else {
            return;
        };
        encode_raw_header_into(self.destination, page, version, hdr);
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
        match self.accept_body(key, flash, frame) {
            AcceptOutcome::Done(step) => step,
            AcceptOutcome::Commit(version) => {
                let mut scratch = [0xff; PAGE_SIZE];
                self.finish_commit(key, flash, version, &mut scratch)
            }
        }
    }

    /// Like [`Self::accept`], but reuses the front [`PAGE_SIZE`] bytes of `frame`
    /// as scratch storage when committing the manifest page to flash.
    pub fn accept_in_place(
        &mut self,
        key: &Key,
        flash: &mut impl Storage,
        frame: &mut [u8; RESPONSE_LEN],
    ) -> Step {
        match self.accept_body(key, flash, frame) {
            AcceptOutcome::Done(step) => step,
            AcceptOutcome::Commit(version) => {
                let Some(scratch) = frame.first_chunk_mut::<PAGE_SIZE>() else {
                    self.phase = Phase::Failed;
                    return Step::Failed;
                };
                self.finish_commit(key, flash, version, scratch)
            }
        }
    }

    fn accept_body(
        &mut self,
        key: &Key,
        flash: &mut impl Storage,
        frame: &[u8; RESPONSE_LEN],
    ) -> AcceptOutcome {
        let expected_page = match self.phase {
            Phase::AwaitManifest => RequestedPage::Manifest,
            Phase::Receiving { page, .. } => RequestedPage::Body(page),
            Phase::Installed(_) => return AcceptOutcome::Done(Step::Retry),
            Phase::Failed => return AcceptOutcome::Done(Step::Failed),
        };
        let Some(page_bytes) =
            match_response_page(frame, self.destination, expected_page, self.previous)
        else {
            return AcceptOutcome::Done(Step::Retry);
        };
        #[cfg(not(target_os = "none"))]
        {
            let context = match &self.phase {
                Phase::AwaitManifest => &[][..],
                Phase::Receiving { manifest, .. } => manifest.tag().as_slice(),
                Phase::Installed(_) | Phase::Failed => return AcceptOutcome::Done(Step::Retry),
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
                return AcceptOutcome::Done(Step::Retry);
            }
        }
        match &mut self.phase {
            Phase::AwaitManifest => {
                let pending = PendingManifest::from_page(page_bytes);
                let Some((candidate_version, _)) =
                    parse_manifest_header(self.destination, pending.header_fields())
                else {
                    return AcceptOutcome::Done(Step::Retry);
                };
                if !candidate_version.is_newer_than(self.previous)
                    || !candidate_version.is_newer_than(self.protected_version)
                {
                    return AcceptOutcome::Done(Step::Retry);
                }
                self.phase = Phase::Receiving {
                    page: BodyPage::FIRST,
                    manifest: pending,
                };
                AcceptOutcome::Done(Step::Next)
            }
            Phase::Receiving { page, manifest } => {
                if !flash.replace(self.destination.as_u8(), page.as_u8(), page_bytes) {
                    self.phase = Phase::Failed;
                    return AcceptOutcome::Done(Step::Failed);
                }
                if let Some(next_page) = page.next() {
                    *page = next_page;
                    return AcceptOutcome::Done(Step::Next);
                }
                let [slot_a, slot_b] = flash.slots();
                let slot_bytes = match self.destination {
                    SlotId::A => slot_a,
                    SlotId::B => slot_b,
                };
                let body = SlotView::from_slot(slot_bytes).body();
                let Some(version) = verify_pending(key, self.destination, body, manifest) else {
                    self.phase = Phase::Failed;
                    return AcceptOutcome::Done(Step::Failed);
                };
                AcceptOutcome::Commit(version)
            }
            Phase::Installed(_) | Phase::Failed => AcceptOutcome::Done(Step::Failed),
        }
    }

    fn finish_commit(
        &mut self,
        key: &Key,
        flash: &mut impl Storage,
        version: ImageVersion,
        scratch: &mut [u8; PAGE_SIZE],
    ) -> Step {
        let Phase::Receiving { manifest, .. } = &self.phase else {
            self.phase = Phase::Failed;
            return Step::Failed;
        };
        let pending = *manifest;
        if !commit_manifest(flash, self.destination, &pending, scratch) {
            self.phase = Phase::Failed;
            return Step::Failed;
        }
        let confirmed = inspect_slots(key, flash.slots())
            .primary()
            .is_some_and(|slot| slot.id() == self.destination && slot.version() == version);
        if !confirmed {
            self.phase = Phase::Failed;
            return Step::Failed;
        }
        self.phase = Phase::Installed(version);
        Step::Installed
    }
}

use super::Slots;
