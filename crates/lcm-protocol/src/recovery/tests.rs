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
