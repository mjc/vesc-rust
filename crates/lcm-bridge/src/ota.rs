//! Buffered local UART OTA transfer state machine and 4 KiB slot buffer.

use core::num::NonZeroU32;

use lcm_protocol::recovery::{PAGE_SIZE, RESPONSE_LEN, SLOT_SIZE};

use crate::protocol::{
    OtaArmError, OtaBeginError, OtaPageStatus, OtaState, PageIndex, RecoveryFrame, SlotId,
};

const UNSET_REQUEST_FIELD: u8 = 0xff;
const ERASED_FLASH_BYTE: u8 = 0xff;

/// Most recent `lcm-loader` `REQUEST` header observed on the LCM UART.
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct OtaTransfer {
    state: OtaState,
    slot: SlotId,
    version: Option<NonZeroU32>,
    chunks_mask: u32,
    pages_sent: u8,
    last_request: LastRequest,
    confirm_version: u32,
    slot_buf: [u8; SLOT_SIZE],
}

impl OtaTransfer {
    /// Create an idle OTA transfer state.
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self {
            state: OtaState::Idle,
            slot: SlotId::A,
            version: None,
            chunks_mask: 0,
            pages_sent: 0,
            last_request: LastRequest::NONE,
            confirm_version: 0,
            slot_buf: [0; SLOT_SIZE],
        }
    }

    /// Initialize [`OtaTransfer`] directly in heap memory so the 4 KiB slot
    /// buffer is never staged on the `LispBM` init thread stack.
    pub(crate) fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>
    {
        vescpkg_rs::init_in_place!(Self {
            state: OtaState::Idle,
            slot: SlotId::A,
            version: None,
            chunks_mask: 0,
            pages_sent: 0,
            last_request: LastRequest::NONE,
            confirm_version: 0,
            slot_buf: vescpkg_rs::init_zeroed_bytes(),
        })
    }

    /// Return `true` while armed or actively serving pages to `lcm-loader`.
    #[must_use]
    pub(crate) const fn is_active(&self) -> bool {
        self.state.is_active()
    }

    /// Return a snapshot of the OTA state and counters for `CMD_OTA_STATUS`.
    #[must_use]
    pub(crate) const fn snapshot(&self) -> OtaSnapshot {
        OtaSnapshot {
            state: self.state,
            slot: self.slot.as_u8(),
            pages_sent: self.pages_sent,
            last_request: self.last_request,
            confirm_version: self.confirm_version,
        }
    }

    /// Reset active OTA transfer state on `CMD_RESET`.
    pub(crate) fn reset(&mut self) {
        self.state = OtaState::Idle;
        self.chunks_mask = 0;
        self.pages_sent = 0;
        self.confirm_version = 0;
    }

    /// Begin receiving a 4 KiB slot image for `slot` (`0` or `1`) and non-zero `version`.
    pub(crate) fn begin(&mut self, slot: u8, version: u32) -> Result<(), OtaBeginError> {
        let Some(slot_id) = SlotId::try_from_u8(slot) else {
            return Err(OtaBeginError::InvalidArgs);
        };
        let Some(nonzero_version) = NonZeroU32::new(version) else {
            return Err(OtaBeginError::InvalidArgs);
        };
        self.slot = slot_id;
        self.version = Some(nonzero_version);
        self.chunks_mask = 0;
        self.pages_sent = 0;
        self.confirm_version = 0;
        self.slot_buf.fill(ERASED_FLASH_BYTE);
        self.state = OtaState::Loading;
        Ok(())
    }

    /// Store one 128-byte page into the buffered slot image while loading.
    pub(crate) fn write_page(&mut self, page: u8, data: &[u8]) -> OtaPageStatus {
        if self.state != OtaState::Loading {
            return OtaPageStatus::Rejected;
        }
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
        self.chunks_mask |= page_index.mask_bit();
        OtaPageStatus::Accepted(page_index)
    }

    /// Verify all 32 pages and full-slot CRC-16/XMODEM, then arm local UART OTA.
    pub(crate) fn arm(&mut self, expected_crc: u16) -> Result<(), OtaArmError> {
        if self.state != OtaState::Loading {
            return Err(OtaArmError::NotLoading);
        }
        if self.chunks_mask != u32::MAX {
            return Err(OtaArmError::IncompletePages);
        }
        if lcm_protocol::crc(&self.slot_buf) != expected_crc {
            return Err(OtaArmError::CrcMismatch);
        }
        self.pages_sent = 0;
        self.confirm_version = 0;
        self.state = OtaState::Armed;
        Ok(())
    }

    /// Process a validated `lcm-loader` recovery frame, populating `ota_reply`
    /// and returning `true` when an immediate UART page response must be sent.
    pub(crate) fn handle_recovery_frame(
        &mut self,
        frame: RecoveryFrame,
        ota_reply: &mut [u8; RESPONSE_LEN],
    ) -> bool {
        match frame {
            RecoveryFrame::Confirm(header) => {
                if self.state.is_active()
                    && header.slot == self.slot.as_u8()
                    && self.version.is_some_and(|v| v.get() == header.version)
                {
                    self.confirm_version = header.version;
                    self.state = OtaState::Done;
                }
                false
            }
            RecoveryFrame::Request(header) => {
                self.last_request = LastRequest {
                    slot: header.slot,
                    page: header.page,
                    version: header.version,
                };
                if !self.state.is_active() {
                    return false;
                }
                let Some(page_index) = PageIndex::try_new(header.page) else {
                    self.state = OtaState::Error;
                    return false;
                };
                if header.slot != self.slot.as_u8() {
                    self.state = OtaState::Error;
                    return false;
                }
                let Some(page_bytes) = self.page_slot(page_index) else {
                    return false;
                };
                if !header.encode_response(page_bytes, ota_reply) {
                    return false;
                }
                self.state = OtaState::Sending;
                self.pages_sent = self.pages_sent.saturating_add(1);
                true
            }
        }
    }

    fn page_slot(&self, page: PageIndex) -> Option<&[u8; PAGE_SIZE]> {
        let range = page.byte_range()?;
        self.slot_buf.get(range)?.try_into().ok()
    }

    fn page_slot_mut(&mut self, page: PageIndex) -> Option<&mut [u8; PAGE_SIZE]> {
        let range = page.byte_range()?;
        self.slot_buf.get_mut(range)?.try_into().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{DONE_PAGE_INDEX, PAGES_PER_SLOT, RecoveryHeader};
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
        assert!(!ota.handle_recovery_frame(
            RecoveryFrame::Request(RecoveryHeader {
                slot: 0,
                page: 31,
                version: 4,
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
        assert!(!ota.handle_recovery_frame(
            RecoveryFrame::Request(RecoveryHeader {
                slot: 0,
                page: 32,
                version: 5,
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Error);
    }

    #[test]
    fn ignores_confirm_with_mismatched_version_or_slot() {
        let image = [0xcd_u8; SLOT_SIZE];
        let mut ota = OtaTransfer::new();
        load_and_arm(&mut ota, 1, 9, &image);

        let mut reply = [0_u8; RESPONSE_LEN];
        assert!(!ota.handle_recovery_frame(
            RecoveryFrame::Confirm(RecoveryHeader {
                slot: 1,
                page: DONE_PAGE_INDEX,
                version: 8,
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Armed);
        assert_eq!(ota.snapshot().confirm_version, 0);

        assert!(!ota.handle_recovery_frame(
            RecoveryFrame::Confirm(RecoveryHeader {
                slot: 0,
                page: DONE_PAGE_INDEX,
                version: 9,
            }),
            &mut reply,
        ));
        assert_eq!(ota.snapshot().state, OtaState::Armed);

        assert!(!ota.handle_recovery_frame(
            RecoveryFrame::Confirm(RecoveryHeader {
                slot: 1,
                page: DONE_PAGE_INDEX,
                version: 9,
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
        assert!(!ota.handle_recovery_frame(
            RecoveryFrame::Request(RecoveryHeader {
                slot: 1,
                page: 31,
                version: 1,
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
}
