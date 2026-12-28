use super::*;
use core::fmt::Write as _;
use hmac::{Mac, SimpleHmac};
use sha2::Sha256;

struct StackFmt {
    buf: [u8; 128],
    len: usize,
}

impl StackFmt {
    fn new() -> Self {
        Self {
            buf: [0; 128],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap()
    }
}

impl core::fmt::Write for StackFmt {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let end = self.len + bytes.len();
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
        Ok(())
    }
}

fn display_non_empty(value: &impl core::fmt::Display) -> bool {
    let mut out = StackFmt::new();
    write!(&mut out, "{value}").unwrap();
    !out.as_str().is_empty()
}

const KEY: [u8; 32] = [7; 32];

fn provisioned_key() -> ProvisionedKey {
    ProvisionedKey::try_new(KEY).unwrap()
}

fn ver(version: u32) -> ImageVersion {
    ImageVersion::try_new(version).unwrap()
}

fn fixture(slot: u8, version: u32) -> [u8; SLOT_SIZE] {
    let mut image = [0xff; SLOT_SIZE];
    let base = slot_base(slot);
    image[..4].copy_from_slice(&INITIAL_MSP.to_le_bytes());
    image[4..8].copy_from_slice(&(base + u32::try_from(VECTORS_LEN).unwrap() + 1).to_le_bytes());
    image[VECTORS_LEN..MIN_APP_LEN].copy_from_slice(&[0xfe, 0xe7]);
    let (app_slice, meta) = image.split_at_mut(APP_BODY_SIZE);
    meta[..8].copy_from_slice(MANIFEST_MAGIC);
    meta[8..12].copy_from_slice(&base.to_le_bytes());
    meta[12..16].copy_from_slice(&version.to_le_bytes());
    meta[16..20].copy_from_slice(&u32::try_from(MIN_APP_LEN).unwrap().to_le_bytes());
    let mut mac = SimpleHmac::<Sha256>::new_from_slice(&KEY).unwrap();
    mac.update(&meta[..MANIFEST_FIELDS_LEN]);
    mac.update(app_slice);
    meta[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN].copy_from_slice(&mac.finalize().into_bytes());
    let app: &[u8; APP_BODY_SIZE] = (&*app_slice).try_into().unwrap();
    let fields: &[u8; MANIFEST_FIELDS_LEN] = meta[..MANIFEST_FIELDS_LEN].try_into().unwrap();
    let crc = manifest::image_crc(fields, app);
    meta[COMMIT_CRC_OFFSET..PAGE_SIZE].copy_from_slice(&crc.to_be_bytes());
    image
}

fn raw_sealed_request(slot: u8, page: u8, version: u32) -> [u8; REQUEST_LEN] {
    let mut out = [0u8; REQUEST_LEN];
    out[2..7].copy_from_slice(&FRAME_PREFIX);
    out[7] = slot;
    out[8] = page;
    out[9..13].copy_from_slice(&version.to_le_bytes());
    seal_frame(&mut out);
    out
}

fn raw_sealed_confirmation(slot: u8, page: u8, version: u32) -> [u8; CONFIRM_LEN] {
    let mut out = [0u8; CONFIRM_LEN];
    out[2..7].copy_from_slice(&FRAME_PREFIX);
    out[7] = slot;
    out[8] = page;
    out[9..13].copy_from_slice(&version.to_le_bytes());
    seal_frame(&mut out);
    out
}

fn raw_sealed_response(
    slot: u8,
    page: u8,
    version: u32,
    data: &[u8; PAGE_SIZE],
    tag: &[u8; 32],
) -> [u8; RESPONSE_LEN] {
    let mut out = [0u8; RESPONSE_LEN];
    out[2..7].copy_from_slice(&FRAME_PREFIX);
    out[7] = slot;
    out[8] = page;
    out[9..13].copy_from_slice(&version.to_le_bytes());
    out[13..13 + PAGE_SIZE].copy_from_slice(data);
    out[13 + PAGE_SIZE..13 + PAGE_SIZE + 32].copy_from_slice(tag);
    seal_frame(&mut out);
    out
}

#[test]
fn highest_verified_slot_wins() {
    let mut slots = [fixture(0, 7), fixture(1, 9)];
    assert_eq!(selected(&KEY, &slots), Some((1, 9)));
    slots[1][192] ^= 1;
    assert_eq!(selected(&KEY, &slots), Some((0, 7)));
    slots.swap(0, 1);
    assert_eq!(selected(&KEY, &slots), None);
}

#[test]
fn inspect_slots_covers_empty_invalid_single_dual_tied_and_wrapping() {
    let erased = [0xffu8; SLOT_SIZE];
    let mut corrupt_a = fixture(0, 5);
    corrupt_a[VECTORS_LEN] ^= 1;
    let mut corrupt_b = fixture(1, 6);
    corrupt_b[SLOT_SIZE - 1] ^= 1;

    // Unprovisioned key always yields Empty.
    assert_eq!(
        inspect_slots(&[0u8; 32], &[fixture(0, 1), fixture(1, 2)]),
        BootCandidates::Empty
    );

    // Empty / invalid combinations.
    for slots in [
        [erased, erased],
        [corrupt_a, erased],
        [erased, corrupt_b],
        [corrupt_a, corrupt_b],
    ] {
        assert_eq!(inspect_slots(&KEY, &slots), BootCandidates::Empty);
        assert_eq!(selected(&KEY, &slots), None);
        assert_eq!(fallback(&KEY, &slots), None);
    }

    // Single valid slot.
    let only_a = inspect_slots(&KEY, &[fixture(0, 4), erased]);
    assert_eq!(
        only_a.primary().map(|s| (s.id(), s.version().get())),
        Some((SlotId::A, 4))
    );
    assert_eq!(only_a.fallback(), None);
    assert_eq!(fallback(&KEY, &[fixture(0, 4), erased]), None);

    let only_b = inspect_slots(&KEY, &[corrupt_a, fixture(1, 8)]);
    assert_eq!(
        only_b.primary().map(|s| (s.id(), s.version().get())),
        Some((SlotId::B, 8))
    );
    assert_eq!(only_b.fallback(), None);
    assert_eq!(fallback(&KEY, &[corrupt_a, fixture(1, 8)]), None);

    // Dual valid slots ordered both ways.
    let a_newer = inspect_slots(&KEY, &[fixture(0, 10), fixture(1, 9)]);
    assert_eq!(
        (
            a_newer.primary().map(|s| (s.id(), s.version().get())),
            a_newer.fallback().map(|s| (s.id(), s.version().get())),
        ),
        (Some((SlotId::A, 10)), Some((SlotId::B, 9)))
    );

    let b_newer = inspect_slots(&KEY, &[fixture(0, 9), fixture(1, 10)]);
    assert_eq!(
        (
            b_newer.primary().map(|s| (s.id(), s.version().get())),
            b_newer.fallback().map(|s| (s.id(), s.version().get())),
        ),
        (Some((SlotId::B, 10)), Some((SlotId::A, 9)))
    );

    // Tie: slot A wins as primary, slot B is fallback.
    let tied = inspect_slots(&KEY, &[fixture(0, 7), fixture(1, 7)]);
    assert_eq!(
        (
            tied.primary().map(|s| (s.id(), s.version().get())),
            tied.fallback().map(|s| (s.id(), s.version().get())),
        ),
        (Some((SlotId::A, 7)), Some((SlotId::B, 7)))
    );
    assert_eq!(
        selected(&KEY, &[fixture(0, 7), fixture(1, 7)]),
        Some((0, 7))
    );
    assert_eq!(
        fallback(&KEY, &[fixture(0, 7), fixture(1, 7)]),
        Some((1, 7))
    );

    // Exact half-space ambiguity (diff == 0x8000_0000): slot A stays primary.
    let half_a = [fixture(0, 1), fixture(1, 0x8000_0001)];
    assert_eq!(selected(&KEY, &half_a), Some((0, 1)));
    assert_eq!(fallback(&KEY, &half_a), Some((1, 0x8000_0001)));

    let half_b = [fixture(0, 0x8000_0001), fixture(1, 1)];
    assert_eq!(selected(&KEY, &half_b), Some((0, 0x8000_0001)));
    assert_eq!(fallback(&KEY, &half_b), Some((1, 1)));

    // Wrapping u32::MAX -> 1 both directions.
    let wrap_ab = [fixture(0, u32::MAX), fixture(1, 1)];
    assert_eq!(selected(&KEY, &wrap_ab), Some((1, 1)));
    assert_eq!(fallback(&KEY, &wrap_ab), Some((0, u32::MAX)));

    let wrap_ba = [fixture(0, 1), fixture(1, u32::MAX)];
    assert_eq!(selected(&KEY, &wrap_ba), Some((0, 1)));
    assert_eq!(fallback(&KEY, &wrap_ba), Some((1, u32::MAX)));
}

#[test]
fn layout_vocabulary_validates_all_raw_bytes() {
    for raw in 0..=u8::MAX {
        match SlotId::try_from_u8(raw) {
            Some(SlotId::A) => {
                assert_eq!(raw, 0);
                assert_eq!(SlotId::A.other(), SlotId::B);
                assert_eq!(SlotId::A.index(), 0);
                assert_eq!(SlotId::A.base(), slot_base(0));
            }
            Some(SlotId::B) => {
                assert_eq!(raw, 1);
                assert_eq!(SlotId::B.other(), SlotId::A);
                assert_eq!(SlotId::B.index(), 1);
                assert_eq!(SlotId::B.base(), slot_base(1));
            }
            None => assert!(raw >= 2),
        }

        match PageIndex::try_new(raw) {
            Some(idx) => {
                assert!(raw < 32);
                assert_eq!(idx.as_u8(), raw);
                assert_eq!(idx.offset(), usize::from(raw) * PAGE_SIZE);
                assert_eq!(
                    idx.byte_range(),
                    (usize::from(raw) * PAGE_SIZE)..((usize::from(raw) + 1) * PAGE_SIZE)
                );
                assert_eq!(idx.mask_bit(), 1u32 << raw);
                assert_eq!(idx.is_manifest(), raw == 31);
                assert_eq!(
                    idx.body_page().map(BodyPage::as_u8),
                    (raw < 31).then_some(raw)
                );
            }
            None => assert!(raw >= 32),
        }

        match BodyPage::try_new(raw) {
            Some(body) => {
                assert!(raw < 31);
                assert_eq!(body.as_u8(), raw);
                assert_eq!(body.offset(), usize::from(raw) * PAGE_SIZE);
                assert_eq!(
                    body.next().map(BodyPage::as_u8),
                    (raw < 30).then_some(raw + 1)
                );
                assert_eq!(body.previous().map(BodyPage::as_u8), raw.checked_sub(1));
            }
            None => assert!(raw >= 31),
        }

        match RequestedPage::try_from_u8(raw) {
            Some(RequestedPage::Body(b)) => assert_eq!(b.as_u8(), raw),
            Some(RequestedPage::Manifest) => assert_eq!(raw, 31),
            None => assert!(raw >= 32),
        }
    }
    assert_eq!(BodyPage::try_new(DONE_PAGE_INDEX), None);
    assert_eq!(PageIndex::try_new(DONE_PAGE_INDEX), None);
    assert_eq!(RequestedPage::try_from_u8(DONE_PAGE_INDEX), None);
    assert_eq!(ImageVersion::try_new(0), None);
    assert_eq!(ProvisionedKey::try_new([0u8; 32]), None);
    assert_eq!(ProvisionedKey::try_new([0xaa; 32]), None);
    assert_eq!(ProvisionedKey::try_new([0xff; 32]), None);
    assert_eq!(SlotId::try_from_u8(2), None);
    assert_eq!(ImageVersion::option_to_raw(None), 0);
    assert_eq!(ImageVersion::option_to_raw(ImageVersion::try_new(42)), 42);
}

#[test]
fn is_newer_wraps_with_strictly_antisymmetric_half_space() {
    let newer = |current: u32, candidate: u32| {
        ImageVersion::try_new(candidate)
            .unwrap()
            .is_newer_than(ImageVersion::try_new(current))
    };
    assert!(newer(0, 1));
    assert!(newer(0, u32::MAX));
    assert!(newer(u32::MAX, 1));
    assert!(!newer(1, u32::MAX));
    assert!(!newer(1, 1));
    assert!(!newer(u32::MAX, u32::MAX));
    assert!(newer(u32::MAX, 0x7fff_fffe));
    assert!(!newer(u32::MAX, 0x7fff_ffff));
    assert!(!newer(0x7fff_ffff, u32::MAX));
    assert!(newer(1, 0x8000_0000));
    assert!(!newer(1, 0x8000_0001));
    assert!(!newer(0x8000_0001, 1));
    assert!(newer(0x8000_0001, u32::MAX));
    assert!(newer(0x8000_0002, 1));

    let forward = [fixture(0, u32::MAX), fixture(1, 1)];
    let reversed = [fixture(0, 1), fixture(1, u32::MAX)];
    assert_eq!(selected(&KEY, &forward), Some((1, 1)));
    assert_eq!(selected(&KEY, &reversed), Some((0, 1)));
}

#[test]
fn odd_length_app_rejects_reset_vector_at_final_byte() {
    let make_odd_slot = |reset_offset: u32| {
        let size = MIN_APP_LEN + 1;
        let base = slot_base(0);
        let mut image = [0xff; SLOT_SIZE];
        image[..4].copy_from_slice(&INITIAL_MSP.to_le_bytes());
        image[4..8].copy_from_slice(&((base + reset_offset) | 1).to_le_bytes());
        image[VECTORS_LEN..size].copy_from_slice(&[0xfe, 0xe7, 0x00]);
        let (app_slice, meta) = image.split_at_mut(APP_BODY_SIZE);
        meta[..8].copy_from_slice(MANIFEST_MAGIC);
        meta[8..12].copy_from_slice(&base.to_le_bytes());
        meta[12..16].copy_from_slice(&1u32.to_le_bytes());
        meta[16..20].copy_from_slice(&u32::try_from(size).unwrap().to_le_bytes());
        let mut mac = SimpleHmac::<Sha256>::new_from_slice(&KEY).unwrap();
        mac.update(&meta[..MANIFEST_FIELDS_LEN]);
        mac.update(app_slice);
        meta[MANIFEST_FIELDS_LEN..MANIFEST_HEADER_LEN]
            .copy_from_slice(&mac.finalize().into_bytes());
        let app: &[u8; APP_BODY_SIZE] = (&*app_slice).try_into().unwrap();
        let fields: &[u8; MANIFEST_FIELDS_LEN] = meta[..MANIFEST_FIELDS_LEN].try_into().unwrap();
        let crc = manifest::image_crc(fields, app);
        meta[COMMIT_CRC_OFFSET..PAGE_SIZE].copy_from_slice(&crc.to_be_bytes());
        image
    };
    let erased = [0xffu8; SLOT_SIZE];
    // Last byte offset (MIN_APP_LEN) cannot hold a 2-byte Thumb instruction.
    let at_final_byte = make_odd_slot(u32::try_from(MIN_APP_LEN).unwrap());
    assert_eq!(
        inspect_slots(&KEY, &[at_final_byte, erased]),
        BootCandidates::Empty
    );

    // Two bytes before the end (VECTORS_LEN) fits a 2-byte Thumb instruction.
    let fits = make_odd_slot(u32::try_from(VECTORS_LEN).unwrap());
    assert_eq!(selected(&KEY, &[fits, erased]), Some((0, 1)));
}

#[test]
fn frame_codec_exact_wire_vectors_and_all_raw_slot_page_bytes() {
    // 16-byte REQUEST exact wire vector.
    let mut req = [0u8; REQUEST_LEN];
    encode_request_into(
        RequestHeader {
            slot: SlotId::B,
            page: RequestedPage::Body(BodyPage::try_new(5).unwrap()),
            previous: ImageVersion::try_new(0x1234_5678),
        },
        &mut req,
    );
    assert_eq!(req, raw_sealed_request(1, 5, 0x1234_5678));
    assert_eq!(
        decode_request(&req),
        Ok(RequestHeader {
            slot: SlotId::B,
            page: RequestedPage::Body(BodyPage::try_new(5).unwrap()),
            previous: ImageVersion::try_new(0x1234_5678),
        })
    );
    let req_payload: &[u8; REQUEST_PAYLOAD_LEN] = req[2..13].try_into().unwrap();
    assert_eq!(
        decode_message_from_validated_payload(req_payload),
        Ok(RecoveryMessage::Request(RequestHeader {
            slot: SlotId::B,
            page: RequestedPage::Body(BodyPage::try_new(5).unwrap()),
            previous: ImageVersion::try_new(0x1234_5678),
        }))
    );

    // 48-byte CONFIRM exact wire vector (zeroed 32-byte tag).
    let mut confirm = [0xaa; CONFIRM_LEN];
    encode_confirmation_into(
        Confirmation {
            slot: SlotId::A,
            version: ImageVersion::try_new(99).unwrap(),
        },
        &mut confirm,
    );
    assert_eq!(confirm, raw_sealed_confirmation(0, DONE_PAGE_INDEX, 99));
    assert_eq!(&confirm[13..45], &[0u8; 32]);
    assert_eq!(
        decode_confirmation(&confirm),
        Ok(Confirmation {
            slot: SlotId::A,
            version: ImageVersion::try_new(99).unwrap(),
        })
    );
    let confirm_payload: &[u8; CONFIRM_PAYLOAD_LEN] = confirm[2..45].try_into().unwrap();
    assert_eq!(
        decode_message_from_validated_payload(confirm_payload),
        Ok(RecoveryMessage::Confirm(Confirmation {
            slot: SlotId::A,
            version: ImageVersion::try_new(99).unwrap(),
        }))
    );

    // 176-byte zero-tag bridge RESPONSE exact wire vector.
    let page = [0x5au8; PAGE_SIZE];
    let mut resp = [0xff; RESPONSE_LEN];
    let req_hdr = RequestHeader {
        slot: SlotId::B,
        page: RequestedPage::Manifest,
        previous: None,
    };
    encode_loader_response_into(req_hdr, &page, &mut resp);
    assert_eq!(resp, raw_sealed_response(1, 31, 0, &page, &[0u8; 32]));
    let view = decode_response(&resp).unwrap();
    assert_eq!(view.header, req_hdr);
    assert_eq!(view.page, &page);
    assert_eq!(view.tag, &[0u8; 32]);

    // Exhaustive slot bytes (0..=255) preserve raw diagnostics on failure.
    for slot in 0..=u8::MAX {
        let req_bytes = raw_sealed_request(slot, 3, 7);
        let res = decode_request(&req_bytes);
        if slot <= 1 {
            assert!(res.is_ok(), "slot={slot}");
        } else {
            assert_eq!(
                res,
                Err(FrameError::InvalidSlot(RawHeader {
                    slot,
                    page: 3,
                    version: 7,
                }))
            );
            assert_eq!(
                res.unwrap_err().raw_header(),
                Some(RawHeader {
                    slot,
                    page: 3,
                    version: 7,
                })
            );
        }

        let conf_bytes = raw_sealed_confirmation(slot, DONE_PAGE_INDEX, 7);
        let conf_res = decode_confirmation(&conf_bytes);
        if slot <= 1 {
            assert!(conf_res.is_ok(), "confirm slot={slot}");
        } else {
            assert_eq!(
                conf_res,
                Err(FrameError::InvalidSlot(RawHeader {
                    slot,
                    page: DONE_PAGE_INDEX,
                    version: 7,
                }))
            );
        }
    }

    // Exhaustive page bytes (0..=255) preserve raw diagnostics on failure.
    for page_raw in 0..=u8::MAX {
        let req_bytes = raw_sealed_request(0, page_raw, 11);
        let res = decode_request(&req_bytes);
        if page_raw < 32 {
            assert_eq!(res.unwrap().page.as_u8(), page_raw);
        } else {
            assert_eq!(
                res,
                Err(FrameError::InvalidPage(RawHeader {
                    slot: 0,
                    page: page_raw,
                    version: 11,
                }))
            );
        }

        let conf_bytes = raw_sealed_confirmation(1, page_raw, 11);
        let conf_res = decode_confirmation(&conf_bytes);
        if page_raw == DONE_PAGE_INDEX {
            assert!(conf_res.is_ok());
        } else {
            assert_eq!(
                conf_res,
                Err(FrameError::InvalidPage(RawHeader {
                    slot: 1,
                    page: page_raw,
                    version: 11,
                }))
            );
        }

        let resp_bytes = raw_sealed_response(0, page_raw, 11, &page, &[0u8; 32]);
        let resp_res = decode_response(&resp_bytes);
        if page_raw < 32 {
            assert_eq!(resp_res.unwrap().header.page.as_u8(), page_raw);
        } else {
            assert_eq!(
                resp_res,
                Err(FrameError::InvalidPage(RawHeader {
                    slot: 0,
                    page: page_raw,
                    version: 11,
                }))
            );
        }
    }

    // Confirmation with version 0 is rejected.
    let zero_conf = raw_sealed_confirmation(0, DONE_PAGE_INDEX, 0);
    assert_eq!(
        decode_confirmation(&zero_conf),
        Err(FrameError::ZeroVersion { slot: SlotId::A })
    );

    // Unexpected validated payload length & wrong prefix & bad CRC.
    assert_eq!(
        decode_message_from_validated_payload(&[0u8; 5]),
        Err(FrameError::InvalidLength { actual: 5 })
    );
    let mut bad_prefix = req;
    bad_prefix[2] ^= 1;
    seal_frame(&mut bad_prefix);
    assert_eq!(decode_request(&bad_prefix), Err(FrameError::WrongPrefix));
    let mut bad_crc = req;
    bad_crc[REQUEST_LEN - 2] ^= 1;
    assert_eq!(decode_request(&bad_crc), Err(FrameError::InvalidFraming));

    // Display formatting works on all FrameError variants.
    assert!(display_non_empty(&FrameError::InvalidFraming));
    assert!(display_non_empty(&FrameError::InvalidLength { actual: 5 }));
    assert!(display_non_empty(&FrameError::WrongPrefix));
    assert!(display_non_empty(&FrameError::InvalidSlot(RawHeader {
        slot: 9,
        page: 0,
        version: 1,
    })));
    assert!(display_non_empty(&FrameError::InvalidPage(RawHeader {
        slot: 0,
        page: 99,
        version: 1,
    })));
    assert!(display_non_empty(&FrameError::ZeroVersion {
        slot: SlotId::A,
    }));
}

#[test]
fn borrowed_slot_and_manifest_views_match_raw_offsets() {
    let raw = fixture(1, 123);
    let view = SlotView::from_slot(&raw);
    assert_eq!(view.body(), &raw[..APP_BODY_SIZE]);
    assert_eq!(view.manifest_page(), &raw[APP_BODY_SIZE..]);
    assert!(SlotView::try_from_slice(&raw[..SLOT_SIZE - 1]).is_none());
    assert!(SlotView::try_from_slice(&raw).is_some());

    for page_raw in 0..32u8 {
        let idx = PageIndex::try_new(page_raw).unwrap();
        assert_eq!(view.page(idx), &raw[idx.byte_range()]);
    }

    let manifest = view.manifest();
    assert_eq!(
        manifest.fields(),
        &raw[APP_BODY_SIZE..APP_BODY_SIZE + MANIFEST_FIELDS_LEN]
    );
    assert_eq!(
        manifest.tag(),
        &raw[APP_BODY_SIZE + MANIFEST_FIELDS_LEN..APP_BODY_SIZE + MANIFEST_HEADER_LEN]
    );
    assert_eq!(
        manifest.commit_crc(),
        u16::from_be_bytes([raw[SLOT_SIZE - 2], raw[SLOT_SIZE - 1]])
    );

    let pending = PendingManifest::from_page(view.manifest_page());
    assert_eq!(pending.header_fields(), manifest.fields());
    assert_eq!(pending.tag(), manifest.tag());
    assert_eq!(pending.commit_crc(), manifest.commit_crc());
    assert_eq!(pending.to_commit_page(), *view.manifest_page());
}

#[test]
fn transfer_wraps_from_u32_max_to_one() {
    let images = [fixture(0, 1), fixture(1, 1)];
    let mut flash = Flash {
        slots: [fixture(0, u32::MAX - 1), fixture(1, u32::MAX)],
        writes: 0,
        cut: 0,
    };
    let mut session = Transfer::start(&KEY, &flash.slots).unwrap();
    assert!(session.confirm(&KEY).is_none());
    assert!(session.installed().is_none());
    let key = provisioned_key();
    let (result, final_frame) = loop {
        let poll = session.request();
        let frame = reply(&key, &images, &poll).unwrap().unwrap();
        let step = session.accept(&KEY, &mut flash, &frame);
        if step != Step::Next {
            break (step, frame);
        }
    };
    let Step::Installed(installed) = result else {
        panic!("expected Step::Installed, got {result:?}");
    };
    assert_eq!(selected(&KEY, &flash.slots), Some((0, 1)));
    assert_eq!(session.installed(), Some(installed));
    assert_eq!(installed.slot, SlotId::A);
    assert_eq!(installed.version.get(), 1);
    let mut confirm_buf = [0u8; CONFIRM_LEN];
    installed.encode_into(&mut confirm_buf);
    assert_eq!(Some(confirm_buf), session.confirm(&KEY));

    // A delayed duplicate of the last page cannot write again or change the completion.
    let writes = flash.writes;
    assert_eq!(session.accept(&KEY, &mut flash, &final_frame), Step::Retry);
    assert_eq!(flash.writes, writes);
    assert_eq!(session.request(), raw_sealed_request(0, DONE_PAGE_INDEX, 1));
    assert_eq!(session.confirm(&KEY), Some(confirm_buf));

    // Half-space jump (u32::MAX -> 0x7fff_ffff) is rejected.
    let half_space = [fixture(0, 0x7fff_ffff), fixture(1, 0x7fff_ffff)];
    let flash_max = Flash {
        slots: [fixture(0, u32::MAX - 1), fixture(1, u32::MAX)],
        writes: 0,
        cut: 0,
    };
    let session = Transfer::start(&KEY, &flash_max.slots).unwrap();
    assert_eq!(
        reply(&key, &half_space, &session.request()),
        Err(SendError::NonIncreasingVersion)
    );

    // Rollback (1 -> u32::MAX) is rejected.
    let rollback = [fixture(0, u32::MAX), fixture(1, u32::MAX)];
    let session = Transfer::start(&KEY, &flash.slots).unwrap();
    assert_eq!(
        reply(&key, &rollback, &session.request()),
        Err(SendError::NonIncreasingVersion)
    );
}

#[test]
fn sender_requires_valid_crc_framed_confirm_after_all_pages() {
    let key = provisioned_key();
    let other_key = ProvisionedKey::try_new([9; 32]).unwrap();
    let images = [fixture(0, 10), fixture(1, 10)];
    let mut flash = Flash {
        slots: [fixture(0, 8), fixture(1, 9)],
        writes: 0,
        cut: 0,
    };
    let mut session = Transfer::start(&KEY, &flash.slots).unwrap();
    let mut sender = Sender::default();
    let mut premature_confirm = None;
    let confirm = loop {
        let poll = session.request();
        assert!(session.confirm(&KEY).is_none());
        assert!(session.installed().is_none());
        let SendStep::Write(frame) = sender.respond(&key, &images, &poll).unwrap() else {
            panic!("expected write");
        };
        let step = session.accept(&KEY, &mut flash, &frame);
        if let Step::Installed(confirm) = step {
            break confirm.encode();
        }
        assert_eq!(step, Step::Next);
        if premature_confirm.is_none() {
            let mut fake = [0u8; CONFIRM_LEN];
            fake[2..7].copy_from_slice(&FRAME_PREFIX);
            fake[7] = 0;
            fake[8] = DONE_PAGE_INDEX;
            fake[9..13].copy_from_slice(&10u32.to_le_bytes());
            let tag = sign(
                &KEY,
                &fake[2..13],
                &images[0][APP_BODY_SIZE + 20..APP_BODY_SIZE + 52],
            );
            fake[13..45].copy_from_slice(&tag);
            seal_frame(&mut fake);
            premature_confirm = Some(fake);
        }
    };
    // Unauthenticated 16-byte DONE is ignored even after all pages are served.
    assert!(matches!(
        sender.respond(&key, &images, &session.request()),
        Ok(SendStep::Ignore)
    ));
    // Valid 48-byte CRC-framed CONFIRM passes (tag bytes are zeroed; host image is HMAC-verified).
    assert!(sender.confirm(&key, &images, &confirm));
    // Flipping framing, header, or CRC bytes fails (tag bytes are ignored).
    for i in (0..13).chain(45..CONFIRM_LEN) {
        let mut bad = confirm;
        bad[i] ^= 1;
        if (2..CONFIRM_LEN - 3).contains(&i) {
            seal_frame(&mut bad);
        }
        assert!(!sender.confirm(&key, &images, &bad), "byte {i}");
    }
    // Wrong key fails host image verification.
    assert!(!sender.confirm(&other_key, &images, &confirm));
    // Premature CONFIRM before all pages are served fails.
    let mut partial_sender = Sender::default();
    let initial = Transfer::start(&KEY, &[fixture(0, 8), fixture(1, 9)])
        .unwrap()
        .request();
    assert!(matches!(
        partial_sender.respond(&key, &images, &initial),
        Ok(SendStep::Write(_))
    ));
    assert!(!partial_sender.confirm(&key, &images, &confirm));
    assert!(!partial_sender.confirm(&key, &images, &premature_confirm.unwrap()));
}

#[test]
fn verified_images_and_send_errors_work_end_to_end() {
    let key = provisioned_key();
    let images = [fixture(0, 10), fixture(1, 10)];
    let mut bad_images = images;
    bad_images[1][VECTORS_LEN] ^= 1;
    assert_eq!(
        VerifiedImages::verify(&key, &bad_images).err(),
        Some(SendError::InvalidImage)
    );

    let verified = VerifiedImages::verify(&key, &images).unwrap();
    assert_eq!(verified.version(SlotId::A).get(), 10);
    assert_eq!(verified.version(SlotId::B).get(), 10);

    let mut flash = Flash {
        slots: [fixture(0, 8), fixture(1, 9)],
        writes: 0,
        cut: 0,
    };
    let mut session = Transfer::start(&KEY, &flash.slots).unwrap();
    let mut sender = Sender::default();
    let confirm = loop {
        let poll = session.request();
        let SendStep::Write(frame) = sender.respond_verified(&verified, &poll).unwrap() else {
            panic!("expected write");
        };
        // Re-requesting the previous page is idempotent.
        assert!(matches!(
            sender.respond_verified(&verified, &poll),
            Ok(SendStep::Write(_))
        ));
        let step = session.accept(&KEY, &mut flash, &frame);
        if let Step::Installed(confirm) = step {
            // Re-requesting page 30 after all body pages were sent is idempotent.
            assert!(matches!(
                sender.respond_verified(&verified, &poll),
                Ok(SendStep::Write(_))
            ));
            break confirm.encode();
        }
        assert_eq!(step, Step::Next);
    };
    assert!(sender.confirm_verified(&verified, &confirm));
    assert_eq!(reply_verified(&verified, &session.request()), Ok(None));

    // Verify all SendError variants and Display output.
    let bad_req = raw_sealed_request(2, 0, 0);
    assert_eq!(
        reply(&key, &images, &bad_req),
        Err(SendError::InvalidRequest)
    );
    let bad_page = raw_sealed_request(0, 32, 0);
    assert_eq!(
        reply_verified(&verified, &bad_page),
        Err(SendError::InvalidPage)
    );
    let wrong_done = raw_sealed_request(0, DONE_PAGE_INDEX, 9);
    assert_eq!(
        reply_verified(&verified, &wrong_done),
        Err(SendError::InvalidPage)
    );
    let stale_ver = raw_sealed_request(0, 31, 10);
    assert_eq!(
        reply_verified(&verified, &stale_ver),
        Err(SendError::NonIncreasingVersion)
    );
    assert_eq!(
        reply(&key, &bad_images, &raw_sealed_request(1, 31, 0)),
        Err(SendError::InvalidImage)
    );
    for err in [
        SendError::InvalidRequest,
        SendError::InvalidImage,
        SendError::InvalidPage,
        SendError::NonIncreasingVersion,
    ] {
        assert!(display_non_empty(&err));
    }
}

struct Flash {
    slots: Slots,
    writes: usize,
    cut: usize,
}

impl Storage for Flash {
    fn slots(&self) -> &Slots {
        &self.slots
    }
    fn replace(&mut self, slot: SlotId, page: PageIndex, data: &[u8; PAGE_SIZE]) -> bool {
        let dest = &mut self.slots[slot.index()][page.byte_range()];
        self.writes += 1;
        dest.fill(0xff);
        if self.writes == self.cut {
            dest[..34].copy_from_slice(&data[..34]);
            return false;
        }
        dest.copy_from_slice(data);
        true
    }
}

#[test]
fn torn_page_including_commit_never_loses_active_image() {
    let key = provisioned_key();
    let images = [fixture(0, 10), fixture(1, 10)];
    for cut in 1..=32 {
        let mut flash = Flash {
            slots: [fixture(0, 8), fixture(1, 9)],
            writes: 0,
            cut,
        };
        // Force actual changes, even on the last application page.
        flash.slots[0][APP_BODY_SIZE - 1] = 0;
        for trial in 0..2 {
            let mut session = Transfer::start(&KEY, &flash.slots).unwrap();
            let result = loop {
                let poll = session.request();
                let frame = reply(&key, &images, &poll).unwrap().unwrap();
                let step = session.accept(&KEY, &mut flash, &frame);
                if step != Step::Next {
                    break step;
                }
                assert_eq!(session.accept(&KEY, &mut flash, &frame), Step::Retry);
            };
            if trial == 0 {
                assert_eq!(result, Step::Failed);
                // Terminal Failed state stays Failed and never emits a confirmation or writable page.
                assert!(session.installed().is_none());
                assert!(session.confirm(&KEY).is_none());
                assert_eq!(session.request()[8], DONE_PAGE_INDEX);
                let any_frame = reply(&key, &images, &raw_sealed_request(0, 0, 9))
                    .unwrap()
                    .unwrap();
                assert_eq!(session.accept(&KEY, &mut flash, &any_frame), Step::Failed);
                assert_eq!(selected(&KEY, &flash.slots), Some((1, 9)));
            } else {
                assert_eq!(
                    result,
                    Step::Installed(Confirmation {
                        slot: SlotId::A,
                        version: ImageVersion::try_new(10).unwrap(),
                    })
                );
                assert!(session.installed().is_some());
                assert_eq!(selected(&KEY, &flash.slots), Some((0, 10)));
                assert_eq!(reply(&key, &images, &session.request()), Ok(None));
            }
            assert_eq!(flash.slots[1], fixture(1, 9));
        }
    }
}

#[test]
fn bad_key_replay_corruption_or_old_version_cannot_start_writes() {
    let key = provisioned_key();
    let images = [fixture(0, 10), fixture(1, 10)];
    let mut flash = Flash {
        slots: [fixture(0, 8), fixture(1, 9)],
        writes: 0,
        cut: 0,
    };
    for bad_key in [[0xff; 32], [0; 32], [0xaa; 32]] {
        assert!(Transfer::start(&bad_key, &flash.slots).is_none());
    }
    let mut t = Transfer::start(&KEY, &flash.slots).unwrap();
    let r = t.request();
    assert_eq!(
        reply(&key, &flash.slots, &r),
        Err(SendError::NonIncreasingVersion)
    );
    let good = reply(&key, &images, &r).unwrap().unwrap();
    for i in 0..RESPONSE_LEN {
        let mut bad = good;
        bad[i] ^= 1;
        if (2..RESPONSE_LEN - 3).contains(&i) {
            seal_frame(&mut bad);
        }
        assert_eq!(t.accept(&KEY, &mut flash, &bad), Step::Retry);
    }
    assert_eq!(t.accept(&[9; 32], &mut flash, &good), Step::Retry);
    assert_eq!(t.accept(&KEY, &mut flash, &good), Step::Next);
    let other = [fixture(0, 11), fixture(1, 11)];
    let mixed = reply(&key, &other, &t.request()).unwrap().unwrap();
    assert_eq!(t.accept(&KEY, &mut flash, &mixed), Step::Retry);
    assert_eq!(flash.writes, 0);
}

#[test]
fn package_requires_correct_vectors_and_bounded_body() {
    let key = provisioned_key();
    let sample = fixture(0, 3);
    assert_eq!(
        package_slot(&key, SlotId::A, ver(3), &sample[..194]),
        Some(sample)
    );
    assert!(package_slot(&key, SlotId::B, ver(3), &sample[..194]).is_none());
    assert!(package_slot(&key, SlotId::A, ver(3), &sample).is_none());
    for (offset, value) in [
        (0, INITIAL_MSP + 4),
        (4, SLOTS_BASE),
        (4, SLOTS_BASE + 195),
        (4, SLOTS_BASE + u32::try_from(VECTORS_LEN).unwrap()),
    ] {
        let mut bad = sample;
        bad[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        assert!(package_slot(&key, SlotId::A, ver(3), &bad[..194]).is_none());
    }
}

#[test]
fn fallback_returns_older_valid_slot_only_when_both_are_valid() {
    let erased = [0xff; SLOT_SIZE];
    assert_eq!(fallback(&KEY, &[fixture(0, 4), erased]), None);
    assert_eq!(fallback(&KEY, &[erased, fixture(1, 4)]), None);
    assert_eq!(
        fallback(&KEY, &[fixture(0, 5), fixture(1, 4)]),
        Some((1, 4))
    );
    assert_eq!(
        fallback(&KEY, &[fixture(0, u32::MAX), fixture(1, 1)]),
        Some((0, u32::MAX))
    );
}

#[test]
fn transfer_start_with_protected_preserves_working_fallback_slot() {
    let key = provisioned_key();
    // Slot A holds working v1, Slot B holds hanging v2.
    let slot_a_v1 = fixture(0, 1);
    let slot_b_v2 = fixture(1, 2);
    let mut flash = Flash {
        slots: [slot_a_v1, slot_b_v2],
        writes: 0,
        cut: 2,
    };

    // Protecting Slot A targets Slot B while keeping previous version = 2.
    let mut session = Transfer::start_with_protected(&KEY, &flash.slots, Some(SlotId::A)).unwrap();
    assert_eq!(session.destination(), SlotId::B);
    assert_eq!(session.previous_version().map(ImageVersion::get), Some(2));

    // Rejects v2 (must be strictly newer than newest installed v2).
    let v2_images = [fixture(0, 2), fixture(1, 2)];
    assert_eq!(
        reply(&key, &v2_images, &session.request()),
        Err(SendError::NonIncreasingVersion)
    );

    // Power drop mid-body writing v3 into Slot B leaves Slot A intact and bootable.
    let v3_images = [fixture(0, 3), fixture(1, 3)];
    let result = loop {
        let poll = session.request();
        let frame = reply(&key, &v3_images, &poll).unwrap().unwrap();
        let step = session.accept(&KEY, &mut flash, &frame);
        if step != Step::Next {
            break step;
        }
    };
    assert_eq!(result, Step::Failed);
    assert_eq!(flash.slots[0], slot_a_v1);
    assert_eq!(selected(&KEY, &flash.slots), Some((0, 1)));
    assert_eq!(fallback(&KEY, &flash.slots), None);

    // Retry installs v3 into Slot B with Slot A still untouched as fallback.
    flash.cut = 0;
    let mut retry = Transfer::start_with_protected(&KEY, &flash.slots, Some(SlotId::A)).unwrap();
    assert_eq!(retry.destination(), SlotId::B);
    let retry_result = loop {
        let poll = retry.request();
        let frame = reply(&key, &v3_images, &poll).unwrap().unwrap();
        let step = retry.accept(&KEY, &mut flash, &frame);
        if step != Step::Next {
            break step;
        }
    };
    assert_eq!(
        retry_result,
        Step::Installed(Confirmation {
            slot: SlotId::B,
            version: ImageVersion::try_new(3).unwrap(),
        })
    );
    assert_eq!(flash.slots[0], slot_a_v1);
    assert_eq!(selected(&KEY, &flash.slots), Some((1, 3)));
    assert_eq!(fallback(&KEY, &flash.slots), Some((0, 1)));
}

#[test]
fn transfer_start_with_protected_rejects_half_space_wraparound_in_both_orientations() {
    let key = provisioned_key();
    for protected in [SlotId::A, SlotId::B] {
        let failed = protected.other();
        let protected_image = fixture(protected.as_u8(), 1);
        let failed_image = fixture(failed.as_u8(), 2);
        let mut slots = [[0xffu8; SLOT_SIZE]; 2];
        slots[protected.index()] = protected_image;
        slots[failed.index()] = failed_image;

        let mut flash = Flash {
            slots,
            writes: 0,
            cut: 0,
        };
        let mut session =
            Transfer::start_with_protected(&KEY, &flash.slots, Some(protected)).unwrap();
        assert_eq!(session.destination(), failed);
        assert_eq!(session.previous_version().map(ImageVersion::get), Some(2));

        // 0x8000_0001 is newer than failed v2 (diff 0x7fff_ffff), yet reaches the
        // exact RFC 1982 half-space boundary against protected v1 (diff 0x8000_0000).
        // Accepting it would commit a candidate ranked behind protected v1!
        let ambiguous = 0x8000_0001u32;
        let ambiguous_images = [fixture(0, ambiguous), fixture(1, ambiguous)];
        let ambiguous_poll = session.request();
        let ambiguous_frame = reply(&key, &ambiguous_images, &ambiguous_poll)
            .unwrap()
            .unwrap();
        assert_eq!(
            session.accept(&KEY, &mut flash, &ambiguous_frame),
            Step::Retry
        );
        assert_eq!(flash.writes, 0);
        assert_eq!(flash.slots[protected.index()], protected_image);
        assert_eq!(flash.slots[failed.index()], failed_image);

        // 0x8000_0000 is strictly newer than both v2 and v1, so it installs cleanly
        // and ranks ahead of the untouched protected slot.
        let valid_v = 0x8000_0000u32;
        let valid_images = [fixture(0, valid_v), fixture(1, valid_v)];
        let result = loop {
            let poll = session.request();
            let frame = reply(&key, &valid_images, &poll).unwrap().unwrap();
            let step = session.accept(&KEY, &mut flash, &frame);
            if step != Step::Next {
                break step;
            }
        };
        assert_eq!(
            result,
            Step::Installed(Confirmation {
                slot: failed,
                version: ImageVersion::try_new(valid_v).unwrap(),
            })
        );
        assert_eq!(flash.slots[protected.index()], protected_image);
        assert_eq!(
            selected(&KEY, &flash.slots),
            Some((failed.as_u8(), valid_v))
        );
        assert_eq!(fallback(&KEY, &flash.slots), Some((protected.as_u8(), 1)));
    }
}
