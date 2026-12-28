//! Buffered local UART OTA transfer state machine and 4 KiB slot buffer.

use core::num::NonZeroU8;

use lcm_protocol::recovery::{
    ImageVersion, PAGE_SIZE, PageIndex, RESPONSE_LEN, SLOT_SIZE, SlotId,
    encode_loader_response_into,
};

use crate::protocol::{
    OtaArmError, OtaBeginError, OtaPageStatus, OtaState, RecoveryEvent, observed_from_request,
};

const UNSET_REQUEST_FIELD: u8 = 0xff;

/// Monotonic OTA session generation counter preventing stale UART completions
/// from mutating a newer transfer session.
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(test, derive(Debug))]
pub(crate) struct SessionGen(u32);

impl SessionGen {
    const ZERO: Self = Self(0);

    const fn next(self) -> Self {
        Self(self.0.wrapping_add(1))
    }
}

/// Most recent `lcm-loader` `REQUEST` header observed on the LCM UART (wire format).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct LastRequest {
    pub(crate) slot: u8,
    pub(crate) page: u8,
    pub(crate) version: u32,
}

impl LastRequest {
    pub(crate) const NONE: Self = Self {
        slot: UNSET_REQUEST_FIELD,
        page: UNSET_REQUEST_FIELD,
        version: 0,
    };
}

/// Validated identity of a buffered OTA slot image.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct ImageId {
    slot: SlotId,
    version: ImageVersion,
}

/// Bitmask tracking which of the 32 pages have been uploaded since `CMD_OTA_BEGIN`.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct PageMask(u32);

impl PageMask {
    const EMPTY: Self = Self(0);

    fn mark(&mut self, page: PageIndex) {
        self.0 |= page.mask_bit();
    }

    const fn is_complete(self) -> bool {
        self.0 == u32::MAX
    }
}

/// Observed `lcm-loader` request diagnostic metadata before wire sentinel encoding.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct ObservedRequest {
    slot: u8,
    page: u8,
    version: u32,
}

impl ObservedRequest {
    const fn to_wire(self) -> LastRequest {
        LastRequest {
            slot: self.slot,
            page: self.page,
            version: self.version,
        }
    }
}

/// Compact mutable OTA phase kept strictly separate from the 4 KiB `slot_buf`.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
enum OtaPhase {
    Idle {
        last_slot: SlotId,
    },
    Loading {
        image: ImageId,
        received: PageMask,
    },
    Armed {
        image: ImageId,
    },
    Sending {
        image: ImageId,
        pages_sent: NonZeroU8,
    },
    Done {
        image: ImageId,
        pages_sent: u8,
    },
    Error {
        image: ImageId,
        pages_sent: u8,
    },
}

impl OtaPhase {
    const fn state(self) -> OtaState {
        match self {
            Self::Idle { .. } => OtaState::Idle,
            Self::Loading { .. } => OtaState::Loading,
            Self::Armed { .. } => OtaState::Armed,
            Self::Sending { .. } => OtaState::Sending,
            Self::Done { .. } => OtaState::Done,
            Self::Error { .. } => OtaState::Error,
        }
    }

    const fn slot(self) -> SlotId {
        match self {
            Self::Idle { last_slot } => last_slot,
            Self::Loading { image, .. }
            | Self::Armed { image }
            | Self::Sending { image, .. }
            | Self::Done { image, .. }
            | Self::Error { image, .. } => image.slot,
        }
    }

    const fn pages_sent(self) -> u8 {
        match self {
            Self::Sending { pages_sent, .. } => pages_sent.get(),
            Self::Done { pages_sent, .. } | Self::Error { pages_sent, .. } => pages_sent,
            Self::Idle { .. } | Self::Loading { .. } | Self::Armed { .. } => 0,
        }
    }

    const fn confirm_version(self) -> u32 {
        match self {
            Self::Done { image, .. } => image.version.get(),
            Self::Idle { .. }
            | Self::Loading { .. }
            | Self::Armed { .. }
            | Self::Sending { .. }
            | Self::Error { .. } => 0,
        }
    }

    const fn is_active(self) -> bool {
        self.state().is_active()
    }
}

/// Read-only snapshot of [`OtaTransfer`] fields serialized by `CMD_OTA_STATUS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct OtaSnapshot {
    pub(crate) state: OtaState,
    pub(crate) slot: u8,
    pub(crate) pages_sent: u8,
    pub(crate) last_request: LastRequest,
    pub(crate) confirm_version: u32,
}

/// Buffered 4 KiB slot image and state machine for local UART OTA delivery.
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
pub(crate) struct OtaTransfer {
    phase: OtaPhase,
    last_request: Option<ObservedRequest>,
    generation: SessionGen,
    slot_buf: [u8; SLOT_SIZE],
}

impl OtaTransfer {
    /// Create an idle OTA transfer state.
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self {
            phase: OtaPhase::Idle {
                last_slot: SlotId::A,
            },
            last_request: None,
            generation: SessionGen::ZERO,
            slot_buf: [0; SLOT_SIZE],
        }
    }

    /// Initialize [`OtaTransfer`] directly in heap memory so the 4 KiB slot
    /// buffer is never staged on the `LispBM` init thread stack.
    pub(crate) fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>
    {
        vescpkg_rs::init_in_place!(Self {
            phase: OtaPhase::Idle {
                last_slot: SlotId::A,
            },
            last_request: None,
            generation: SessionGen::ZERO,
            slot_buf: vescpkg_rs::init_zeroed_bytes(),
        })
    }

    /// Return `true` while armed or actively serving pages to `lcm-loader`.
    #[must_use]
    pub(crate) const fn is_active(&self) -> bool {
        self.phase.is_active()
    }

    /// Return the current session generation counter.
    #[must_use]
    pub(crate) const fn generation(&self) -> SessionGen {
        self.generation
    }

    /// Return a snapshot of the OTA state and counters for `CMD_OTA_STATUS`.
    #[must_use]
    pub(crate) const fn snapshot(&self) -> OtaSnapshot {
        let last_request = match self.last_request {
            Some(req) => req.to_wire(),
            None => LastRequest::NONE,
        };
        OtaSnapshot {
            state: self.phase.state(),
            slot: self.phase.slot().as_u8(),
            pages_sent: self.phase.pages_sent(),
            last_request,
            confirm_version: self.phase.confirm_version(),
        }
    }

    /// Reset active OTA transfer state on `CMD_RESET`.
    pub(crate) fn reset(&mut self) {
        self.phase = OtaPhase::Idle {
            last_slot: self.phase.slot(),
        };
        self.generation = self.generation.next();
    }

    /// Begin receiving a 4 KiB slot image for `slot` (`0` or `1`) and non-zero `version`.
    pub(crate) fn begin(&mut self, slot: u8, version: u32) -> Result<(), OtaBeginError> {
        let Some(slot_id) = SlotId::try_from_u8(slot) else {
            return Err(OtaBeginError::InvalidArgs);
        };
        let Some(nonzero_version) = ImageVersion::try_new(version) else {
            return Err(OtaBeginError::InvalidArgs);
        };
        self.phase = OtaPhase::Loading {
            image: ImageId {
                slot: slot_id,
                version: nonzero_version,
            },
            received: PageMask::EMPTY,
        };
        self.generation = self.generation.next();
        Ok(())
    }

    /// Store one 128-byte page into the buffered slot image while loading.
    pub(crate) fn write_page(&mut self, page: u8, data: &[u8]) -> OtaPageStatus {
        let OtaPhase::Loading {
            image,
            mut received,
        } = self.phase
        else {
            return OtaPageStatus::Rejected;
        };
        let Some(page_index) = PageIndex::try_new(page) else {
            return OtaPageStatus::Rejected;
        };
        let Ok(page_bytes): Result<&[u8; PAGE_SIZE], _> = data.try_into() else {
            return OtaPageStatus::InvalidLength;
        };
        let Some(dst) = self.page_slot_mut(page_index) else {
            return OtaPageStatus::Rejected;
        };
        dst.copy_from_slice(page_bytes);
        received.mark(page_index);
        self.phase = OtaPhase::Loading { image, received };
        OtaPageStatus::Accepted(page_index)
    }

    /// Verify all 32 pages and full-slot CRC-16/XMODEM, then arm local UART OTA.
    pub(crate) fn arm(&mut self, expected_crc: u16) -> Result<(), OtaArmError> {
        let OtaPhase::Loading { image, received } = self.phase else {
            return Err(OtaArmError::NotLoading);
        };
        if !received.is_complete() {
            return Err(OtaArmError::IncompletePages);
        }
        if lcm_protocol::crc(&self.slot_buf) != expected_crc {
            return Err(OtaArmError::CrcMismatch);
        }
        self.phase = OtaPhase::Armed { image };
        Ok(())
    }

    /// Process a validated `lcm-loader` recovery event, populating `ota_reply`
    /// and returning `true` when a UART response must be transmitted. Call
    /// [`Self::record_response_sent`] with the session generation captured at
    /// preparation time only after UART write succeeds.
    pub(crate) fn handle_recovery_event(
        &mut self,
        event: RecoveryEvent,
        ota_reply: &mut [u8; RESPONSE_LEN],
    ) -> bool {
        match event {
            RecoveryEvent::Confirm(confirm) => {
                match self.phase {
                    OtaPhase::Armed { image } | OtaPhase::Sending { image, .. }
                        if confirm.slot == image.slot && confirm.version == image.version =>
                    {
                        self.phase = OtaPhase::Done {
                            image,
                            pages_sent: self.phase.pages_sent(),
                        };
                    }
                    OtaPhase::Idle { .. }
                    | OtaPhase::Loading { .. }
                    | OtaPhase::Armed { .. }
                    | OtaPhase::Sending { .. }
                    | OtaPhase::Done { .. }
                    | OtaPhase::Error { .. } => {}
                }
                false
            }
            RecoveryEvent::InvalidRequest(raw) => {
                self.last_request = Some(ObservedRequest {
                    slot: raw.slot,
                    page: raw.page,
                    version: raw.version,
                });
                match self.phase {
                    OtaPhase::Armed { image } => {
                        self.phase = OtaPhase::Error {
                            image,
                            pages_sent: 0,
                        };
                    }
                    OtaPhase::Sending { image, pages_sent } => {
                        self.phase = OtaPhase::Error {
                            image,
                            pages_sent: pages_sent.get(),
                        };
                    }
                    OtaPhase::Idle { .. }
                    | OtaPhase::Loading { .. }
                    | OtaPhase::Done { .. }
                    | OtaPhase::Error { .. } => {}
                }
                false
            }
            RecoveryEvent::Request(header) => {
                let (slot, page, version) = observed_from_request(header);
                self.last_request = Some(ObservedRequest {
                    slot,
                    page,
                    version,
                });
                let (image, pages_sent) = match self.phase {
                    OtaPhase::Armed { image } => (image, 0),
                    OtaPhase::Sending { image, pages_sent } => (image, pages_sent.get()),
                    OtaPhase::Idle { .. }
                    | OtaPhase::Loading { .. }
                    | OtaPhase::Done { .. }
                    | OtaPhase::Error { .. } => return false,
                };
                if header.slot != image.slot || !image.version.is_newer_than(header.previous) {
                    self.phase = OtaPhase::Error { image, pages_sent };
                    return false;
                }
                let Some(page_bytes) = self.page_slot(header.page.as_page_index()) else {
                    return false;
                };
                encode_loader_response_into(header, page_bytes, ota_reply);
                true
            }
        }
    }

    /// Record a completed UART transmission of a recovery response for `generation`.
    /// Stale completions from an earlier session are ignored.
    pub(crate) fn record_response_sent(&mut self, generation: SessionGen) {
        if self.generation != generation {
            return;
        }
        match self.phase {
            OtaPhase::Armed { image } => {
                self.phase = OtaPhase::Sending {
                    image,
                    pages_sent: NonZeroU8::MIN,
                };
            }
            OtaPhase::Sending { image, pages_sent } => {
                self.phase = OtaPhase::Sending {
                    image,
                    pages_sent: pages_sent.saturating_add(1),
                };
            }
            OtaPhase::Idle { .. }
            | OtaPhase::Loading { .. }
            | OtaPhase::Done { .. }
            | OtaPhase::Error { .. } => {}
        }
    }

    fn page_slot(&self, page: PageIndex) -> Option<&[u8; PAGE_SIZE]> {
        self.slot_buf.get(page.byte_range())?.try_into().ok()
    }

    fn page_slot_mut(&mut self, page: PageIndex) -> Option<&mut [u8; PAGE_SIZE]> {
        self.slot_buf.get_mut(page.byte_range())?.try_into().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lcm_protocol::recovery::{
        Confirmation, PAGES_PER_SLOT, RawHeader, RequestHeader, RequestedPage,
    };
    use vescpkg_rs::pin_init::PtrPinWith;

    fn load_and_arm(ota: &mut OtaTransfer, slot: u8, version: u32, image: &[u8; SLOT_SIZE]) {
        assert_eq!(ota.begin(slot, version), Ok(()));
        for page in 0..PAGES_PER_SLOT {
            let page_u8 = u8::try_from(page).unwrap();
            let slice = &image[page * PAGE_SIZE..(page + 1) * PAGE_SIZE];
            assert_eq!(
                ota.write_page(page_u8, slice),
                OtaPageStatus::Accepted(PageIndex::try_new(page_u8).unwrap())
            );
        }
        assert_eq!(ota.arm(lcm_protocol::crc(image)), Ok(()));
    }

    #[test]
    fn rejects_invalid_begin_arguments_without_changing_state() {
        let mut ota = OtaTransfer::new();
        assert_eq!(ota.begin(2, 1), Err(OtaBeginError::InvalidArgs));
        assert_eq!(ota.begin(0, 0), Err(OtaBeginError::InvalidArgs));
        assert_eq!(ota.snapshot().state, OtaState::Idle);
    }

    #[test]
    fn rejects_pages_when_idle_out_of_range_or_wrong_length() {
        let mut ota = OtaTransfer::new();
        let page = [0x11_u8; PAGE_SIZE];
        assert_eq!(ota.write_page(0, &page), OtaPageStatus::Rejected);

        assert_eq!(ota.begin(0, 7), Ok(()));
        assert_eq!(ota.write_page(32, &page), OtaPageStatus::Rejected);
        assert_eq!(
            ota.write_page(0, &page[..PAGE_SIZE - 1]),
            OtaPageStatus::InvalidLength
        );
        assert_eq!(ota.write_page(0, &[0_u8; 0]), OtaPageStatus::InvalidLength);
    }

    #[test]
    fn reports_arm_error_reasons_in_order() {
        let mut ota = OtaTransfer::new();
        assert_eq!(ota.arm(0), Err(OtaArmError::NotLoading));

        assert_eq!(ota.begin(1, 3), Ok(()));
        assert_eq!(ota.arm(0), Err(OtaArmError::IncompletePages));

        let image = [0x42_u8; SLOT_SIZE];
        for page in 0..(PAGES_PER_SLOT - 1) {
            let page_u8 = u8::try_from(page).unwrap();
            assert_eq!(
                ota.write_page(page_u8, &image[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]),
                OtaPageStatus::Accepted(PageIndex::try_new(page_u8).unwrap())
            );
        }
        assert_eq!(
            ota.arm(lcm_protocol::crc(&image)),
            Err(OtaArmError::IncompletePages)
        );

        assert_eq!(
            ota.write_page(31, &image[31 * PAGE_SIZE..]),
            OtaPageStatus::Accepted(PageIndex::try_new(31).unwrap())
        );
        let bad_crc = lcm_protocol::crc(&image) ^ 0x0001;
        assert_eq!(ota.arm(bad_crc), Err(OtaArmError::CrcMismatch));
        assert_eq!(ota.snapshot().state, OtaState::Loading);

        assert_eq!(ota.arm(lcm_protocol::crc(&image)), Ok(()));
        assert_eq!(ota.snapshot().state, OtaState::Armed);
    }

    #[test]
    fn transitions_to_error_on_wrong_slot_or_invalid_page_request() {
        let image = [0xab_u8; SLOT_SIZE];
        let mut ota = OtaTransfer::new();
        load_and_arm(&mut ota, 1, 5, &image);

        let mut reply = [0_u8; RESPONSE_LEN];
        assert!(!ota.handle_recovery_event(
            RecoveryEvent::Request(RequestHeader {
                slot: SlotId::A,
                page: RequestedPage::Manifest,
                previous: ImageVersion::try_new(4),
            }),
            &mut reply,
        ));
        let snap = ota.snapshot();
        assert_eq!(snap.state, OtaState::Error);
        assert_eq!(
            snap.last_request,
            LastRequest {
                slot: 0,
                page: 31,
                version: 4,
            }
        );

        // Invalid page index (>= 32) also transitions to Error.
        load_and_arm(&mut ota, 0, 6, &image);
        assert!(!ota.handle_recovery_event(
            RecoveryEvent::InvalidRequest(RawHeader {
                slot: 0,
                page: 32,
                version: 5,
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Error);
    }

    #[test]
    fn transitions_to_error_on_equal_older_or_half_space_version_request() {
        let image = [0xab_u8; SLOT_SIZE];
        let mut ota = OtaTransfer::new();
        let mut reply = [0_u8; RESPONSE_LEN];

        for (candidate, previous) in [
            (5u32, Some(5u32)),
            (5, Some(6)),
            (0x7fff_ffff, Some(u32::MAX)),
            (u32::MAX, Some(1)),
            (0x8000_0001, Some(1)),
        ] {
            load_and_arm(&mut ota, 1, candidate, &image);
            assert!(
                !ota.handle_recovery_event(
                    RecoveryEvent::Request(RequestHeader {
                        slot: SlotId::B,
                        page: RequestedPage::Manifest,
                        previous: previous.and_then(ImageVersion::try_new),
                    }),
                    &mut reply,
                ),
                "candidate={candidate:#x} previous={previous:?} should be rejected"
            );
            assert_eq!(ota.snapshot().state, OtaState::Error);
        }

        // Valid RFC 1982 wraparound (u32::MAX -> 1) is accepted.
        load_and_arm(&mut ota, 1, 1, &image);
        assert!(ota.handle_recovery_event(
            RecoveryEvent::Request(RequestHeader {
                slot: SlotId::B,
                page: RequestedPage::Manifest,
                previous: ImageVersion::try_new(u32::MAX),
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Armed);
    }

    #[test]
    fn ignores_confirm_with_mismatched_version_or_slot() {
        let image = [0xcd_u8; SLOT_SIZE];
        let mut ota = OtaTransfer::new();
        load_and_arm(&mut ota, 1, 9, &image);

        let mut reply = [0_u8; RESPONSE_LEN];
        assert!(!ota.handle_recovery_event(
            RecoveryEvent::Confirm(Confirmation {
                slot: SlotId::B,
                version: ImageVersion::try_new(8).unwrap(),
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Armed);
        assert_eq!(ota.snapshot().confirm_version, 0);

        assert!(!ota.handle_recovery_event(
            RecoveryEvent::Confirm(Confirmation {
                slot: SlotId::A,
                version: ImageVersion::try_new(9).unwrap(),
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Armed);

        assert!(!ota.handle_recovery_event(
            RecoveryEvent::Confirm(Confirmation {
                slot: SlotId::B,
                version: ImageVersion::try_new(9).unwrap(),
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Done);
        assert_eq!(ota.snapshot().confirm_version, 9);
    }

    #[test]
    fn records_last_request_even_while_idle() {
        let mut ota = OtaTransfer::new();
        let mut reply = [0_u8; RESPONSE_LEN];
        assert!(!ota.handle_recovery_event(
            RecoveryEvent::Request(RequestHeader {
                slot: SlotId::B,
                page: RequestedPage::Manifest,
                previous: ImageVersion::try_new(1),
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Idle);
        assert_eq!(
            ota.snapshot().last_request,
            LastRequest {
                slot: 1,
                page: 31,
                version: 1,
            }
        );
    }

    #[test]
    fn init_in_place_matches_new() {
        let pinned = std::boxed::Box::pin_with(OtaTransfer::init_in_place()).unwrap();
        assert_eq!(*pinned, OtaTransfer::new());
    }

    #[test]
    fn previous_complete_upload_and_matching_crc_cannot_arm_new_session() {
        let mut ota = OtaTransfer::new();
        let prev_image = [0x3c_u8; SLOT_SIZE];
        load_and_arm(&mut ota, 0, 1, &prev_image);

        // Starting a new session clears the page mask even though slot_buf still holds prev_image.
        assert_eq!(ota.begin(1, 2), Ok(()));
        assert_eq!(ota.snapshot().state, OtaState::Loading);
        assert_eq!(
            ota.arm(lcm_protocol::crc(&prev_image)),
            Err(OtaArmError::IncompletePages)
        );
        assert_eq!(ota.snapshot().state, OtaState::Loading);

        // Page data cannot be served from Loading.
        let mut reply = [0_u8; RESPONSE_LEN];
        assert!(!ota.handle_recovery_event(
            RecoveryEvent::Request(RequestHeader {
                slot: SlotId::B,
                page: RequestedPage::try_from_u8(0).unwrap(),
                previous: ImageVersion::try_new(1),
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Loading);
    }

    #[test]
    fn repeating_one_page_cannot_complete_mask() {
        let mut ota = OtaTransfer::new();
        let page0 = [0x77_u8; PAGE_SIZE];
        assert_eq!(ota.begin(0, 4), Ok(()));
        for _ in 0..PAGES_PER_SLOT {
            assert_eq!(
                ota.write_page(0, &page0),
                OtaPageStatus::Accepted(PageIndex::try_new(0).unwrap())
            );
        }
        assert_eq!(
            ota.arm(lcm_protocol::crc(&[0x77_u8; SLOT_SIZE])),
            Err(OtaArmError::IncompletePages)
        );
    }

    #[test]
    fn every_missing_page_independently_prevents_arming() {
        let image = [0x5a_u8; SLOT_SIZE];
        let crc = lcm_protocol::crc(&image);
        for missing in 0..PAGES_PER_SLOT {
            let mut ota = OtaTransfer::new();
            assert_eq!(ota.begin(0, 10), Ok(()));
            for page in 0..PAGES_PER_SLOT {
                if page == missing {
                    continue;
                }
                let page_u8 = u8::try_from(page).unwrap();
                assert_eq!(
                    ota.write_page(page_u8, &image[page * PAGE_SIZE..(page + 1) * PAGE_SIZE]),
                    OtaPageStatus::Accepted(PageIndex::try_new(page_u8).unwrap())
                );
            }
            assert_eq!(
                ota.arm(crc),
                Err(OtaArmError::IncompletePages),
                "missing page {missing} unexpectedly allowed arming"
            );
        }
    }

    #[test]
    fn stale_generation_completion_does_not_advance_new_session() {
        let image = [0x21_u8; SLOT_SIZE];
        let mut ota = OtaTransfer::new();
        load_and_arm(&mut ota, 1, 5, &image);
        let gen1 = ota.generation();

        let mut reply = [0_u8; RESPONSE_LEN];
        assert!(ota.handle_recovery_event(
            RecoveryEvent::Request(RequestHeader {
                slot: SlotId::B,
                page: RequestedPage::Manifest,
                previous: ImageVersion::try_new(4),
            }),
            &mut reply,
        ));
        // Before UART write completes, pages_sent is still 0 and state is still Armed.
        assert_eq!(ota.snapshot().state, OtaState::Armed);
        assert_eq!(ota.snapshot().pages_sent, 0);

        // Concurrent begin() advances generation and starts a new session.
        load_and_arm(&mut ota, 0, 6, &image);
        assert_ne!(ota.generation(), gen1);
        ota.record_response_sent(gen1);
        assert_eq!(ota.snapshot().state, OtaState::Armed);
        assert_eq!(ota.snapshot().pages_sent, 0);

        // Concurrent reset() also invalidates prepared generation.
        let gen2 = ota.generation();
        ota.reset();
        ota.record_response_sent(gen2);
        assert_eq!(ota.snapshot().state, OtaState::Idle);
        assert_eq!(ota.snapshot().pages_sent, 0);
    }

    #[test]
    fn ota_phase_layout_stays_compact() {
        assert!(core::mem::size_of::<OtaPhase>() <= 16);
    }
}
