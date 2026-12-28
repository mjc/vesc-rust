use super::*;
use hmac::{Mac, SimpleHmac};
use sha2::Sha256;

const KEY: [u8; 32] = [7; 32];

fn fixture(slot: u8, version: u32) -> [u8; SLOT] {
    let mut image = [0xff; SLOT];
    let base = 0x08002000u32 + 4096 * u32::from(slot);
    image[..4].copy_from_slice(&0x20000800u32.to_le_bytes());
    image[4..8].copy_from_slice(&(base + 193).to_le_bytes());
    image[192..194].copy_from_slice(&[0xfe, 0xe7]);
    let (app, meta) = image.split_at_mut(BODY);
    meta[..8].copy_from_slice(b"PINTV001");
    meta[8..12].copy_from_slice(&base.to_le_bytes());
    meta[12..16].copy_from_slice(&version.to_le_bytes());
    meta[16..20].copy_from_slice(&194u32.to_le_bytes());
    let mut mac = SimpleHmac::<Sha256>::new_from_slice(&KEY).unwrap();
    mac.update(&meta[..20]);
    mac.update(app);
    meta[20..52].copy_from_slice(&mac.finalize().into_bytes());
    image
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
fn newer_wraps_with_strictly_antisymmetric_half_space() {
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
    assert!(!newer(0x8000_0001, 1));
    assert!(newer(0x8000_0002, 1));

    let forward = [fixture(0, u32::MAX), fixture(1, 1)];
    let reversed = [fixture(0, 1), fixture(1, u32::MAX)];
    assert_eq!(selected(&KEY, &forward), Some((1, 1)));
    assert_eq!(selected(&KEY, &reversed), Some((0, 1)));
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
    let result = loop {
        let poll = session.request();
        let frame = reply(&KEY, &images, &poll).unwrap().unwrap();
        let step = session.accept(&KEY, &mut flash, &frame);
        if step != Step::Next {
            break step;
        }
    };
    assert_eq!(result, Step::Installed);
    assert_eq!(selected(&KEY, &flash.slots), Some((0, 1)));
    assert!(session.confirm(&KEY).is_some());

    // Half-space jump (u32::MAX -> 0x7fff_ffff) is rejected.
    let half_space = [fixture(0, 0x7fff_ffff), fixture(1, 0x7fff_ffff)];
    let flash_max = Flash {
        slots: [fixture(0, u32::MAX - 1), fixture(1, u32::MAX)],
        writes: 0,
        cut: 0,
    };
    let session = Transfer::start(&KEY, &flash_max.slots).unwrap();
    assert!(reply(&KEY, &half_space, &session.request()).is_err());

    // Rollback (1 -> u32::MAX) is rejected.
    let rollback = [fixture(0, u32::MAX), fixture(1, u32::MAX)];
    let session = Transfer::start(&KEY, &flash.slots).unwrap();
    assert!(reply(&KEY, &rollback, &session.request()).is_err());
}

#[test]
fn sender_requires_authenticated_confirm_after_all_pages() {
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
        let SendStep::Write(frame) = sender.respond(&KEY, &images, &poll).unwrap() else {
            panic!("expected write");
        };
        let step = session.accept(&KEY, &mut flash, &frame);
        if step == Step::Installed {
            break session.confirm(&KEY).unwrap();
        }
        assert_eq!(step, Step::Next);
        if premature_confirm.is_none() {
            let mut fake = [0u8; CONFIRM];
            fake[2..7].copy_from_slice(&PREFIX);
            fake[7] = 0;
            fake[8] = DONE;
            fake[9..13].copy_from_slice(&10u32.to_le_bytes());
            let tag = sign(&KEY, &fake[2..13], &images[0][BODY + 20..BODY + 52]);
            fake[13..45].copy_from_slice(&tag);
            seal(&mut fake);
            premature_confirm = Some(fake);
        }
    };
    // Unauthenticated 16-byte DONE is ignored even after all pages are served.
    assert!(matches!(
        sender.respond(&KEY, &images, &session.request()),
        Ok(SendStep::Ignore)
    ));
    // Valid authenticated CONFIRM passes.
    assert!(sender.confirm(&KEY, &images, &confirm));
    // Wrong key fails.
    assert!(!sender.confirm(&[9; 32], &images, &confirm));
    // Wrong manifest (same version, different body bytes) fails.
    let mut alt = images;
    alt[0][192] ^= 1;
    let alt_img = image(&KEY, 0, 10, &alt[0][..194]).unwrap();
    alt[0] = alt_img;
    assert!(!sender.confirm(&KEY, &alt, &confirm));
    // Flipping any byte (resealing CRC when inside payload) fails.
    for i in 0..CONFIRM {
        let mut bad = confirm;
        bad[i] ^= 1;
        if (2..CONFIRM - 3).contains(&i) {
            seal(&mut bad);
        }
        assert!(!sender.confirm(&KEY, &images, &bad), "byte {i}");
    }
    // Premature CONFIRM before all pages are served fails.
    let mut partial_sender = Sender::default();
    let initial = Transfer::start(&KEY, &[fixture(0, 8), fixture(1, 9)])
        .unwrap()
        .request();
    assert!(matches!(
        partial_sender.respond(&KEY, &images, &initial),
        Ok(SendStep::Write(_))
    ));
    assert!(!partial_sender.confirm(&KEY, &images, &confirm));
    assert!(!partial_sender.confirm(&KEY, &images, &premature_confirm.unwrap()));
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
    fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE]) -> bool {
        let start = usize::from(page) * PAGE;
        let dest = &mut self.slots[usize::from(slot)][start..start + PAGE];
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
    let images = [fixture(0, 10), fixture(1, 10)];
    for cut in 1..=32 {
        let mut flash = Flash {
            slots: [fixture(0, 8), fixture(1, 9)],
            writes: 0,
            cut,
        };
        // Force actual changes, even on the last application page.
        flash.slots[0][BODY - 1] = 0;
        for trial in 0..2 {
            let mut session = Transfer::start(&KEY, &flash.slots).unwrap();
            let result = loop {
                let poll = session.request();
                let frame = reply(&KEY, &images, &poll).unwrap().unwrap();
                let step = session.accept(&KEY, &mut flash, &frame);
                if step != Step::Next {
                    break step;
                }
                assert_eq!(session.accept(&KEY, &mut flash, &frame), Step::Retry);
            };
            if trial == 0 {
                assert_eq!(result, Step::Failed);
                assert_eq!(selected(&KEY, &flash.slots), Some((1, 9)));
            } else {
                assert_eq!(result, Step::Installed);
                assert_eq!(selected(&KEY, &flash.slots), Some((0, 10)));
                assert_eq!(reply(&KEY, &images, &session.request()), Ok(None));
            }
            assert_eq!(flash.slots[1], fixture(1, 9));
        }
    }
}

#[test]
fn bad_key_replay_corruption_or_old_version_cannot_start_writes() {
    let images = [fixture(0, 10), fixture(1, 10)];
    let mut flash = Flash {
        slots: [fixture(0, 8), fixture(1, 9)],
        writes: 0,
        cut: 0,
    };
    for key in [[0xff; 32], [0; 32], [0xaa; 32]] {
        assert!(Transfer::start(&key, &flash.slots).is_none());
    }
    let mut t = Transfer::start(&KEY, &flash.slots).unwrap();
    let r = t.request();
    assert!(reply(&KEY, &flash.slots, &r).is_err());
    let good = reply(&KEY, &images, &r).unwrap().unwrap();
    for i in 0..RESPONSE {
        let mut bad = good;
        bad[i] ^= 1;
        if (2..RESPONSE - 3).contains(&i) {
            seal(&mut bad)
        }
        assert_eq!(t.accept(&KEY, &mut flash, &bad), Step::Retry);
    }
    assert_eq!(t.accept(&[9; 32], &mut flash, &good), Step::Retry);
    assert_eq!(t.accept(&KEY, &mut flash, &good), Step::Next);
    let other = [fixture(0, 11), fixture(1, 11)];
    let mixed = reply(&KEY, &other, &t.request()).unwrap().unwrap();
    assert_eq!(t.accept(&KEY, &mut flash, &mixed), Step::Retry);
    assert_eq!(flash.writes, 0);
}

#[test]
fn package_requires_correct_vectors_and_bounded_body() {
    let sample = fixture(0, 3);
    assert_eq!(image(&KEY, 0, 3, &sample[..194]), Some(sample));
    assert!(image(&KEY, 1, 3, &sample[..194]).is_none());
    assert!(image(&KEY, 0, 3, &sample).is_none());
    assert!(image(&KEY, 0, 0, &sample[..194]).is_none());
    for (offset, value) in [
        (0, 0x20000804u32),
        (4, BASE),
        (4, BASE + 195),
        (4, BASE + 192),
    ] {
        let mut bad = sample;
        bad[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        assert!(image(&KEY, 0, 3, &bad[..194]).is_none());
    }
}
