use super::*;
use lcm_core::{Board, Error, Link};
const RUN: [u8; 20] = [
    2, 15, 36, 101, 24, 177, 0, 91, 251, 46, 255, 249, 2, 88, 90, 15, 50, 100, 15, 3,
];
const BOARD: Board = Board::PintV;

#[test]
fn final_hold_sample_agrees_with_full_telemetry() {
    // A single unsafe reply on the last poll must still cancel shutdown.
    for flags in 0..=u8::MAX {
        for rpm in [i16::MIN, -11, -10, 0, 10, 11, i16::MAX] {
            for amps in [i16::MIN, -2, -1, 0, 1, 2, i16::MAX] {
                let mut frame = RUN;
                frame[5] = flags;
                frame[8..10].copy_from_slice(&rpm.to_be_bytes());
                frame[10..12].copy_from_slice(&amps.to_be_bytes());
                let crc = lcm_core::crc(&frame[2..17]);
                frame[17..19].copy_from_slice(&crc.to_be_bytes());

                let mut full = Link::default();
                let mut compact = Link::default();
                full.request(BOARD);
                compact.request(BOARD);
                let mut guard = power::Shutdown::default();
                guard.sample(false, None);
                for _ in 0..30 {
                    assert!(!guard.sample_parked(true, true));
                }
                let expected = full
                    .receive(&frame)
                    .map(|reply| guard.sample(true, reply.as_ref()));
                assert_eq!(
                    compact.receive_parked(&frame),
                    expected,
                    "flags={flags:#x} rpm={rpm} amps={amps}"
                );
            }
        }
    }
}

#[test]
fn timeout_discards_partial_packet() {
    let mut m = Module::default();
    m.request(BOARD);
    for &byte in &RUN[..12] {
        assert_eq!(m.push(BOARD, byte), Ok(None));
    }
    m.request(BOARD);
    for &byte in &RUN[..19] {
        assert_eq!(m.push(BOARD, byte), Ok(None));
    }
    assert_eq!(
        m.push(BOARD, 3)
            .unwrap()
            .unwrap()
            .headlight
            .signed_percent(),
        -90
    );
}

#[test]
fn bad_lengths_and_crc_do_not_consume_the_slot() {
    let mut m = Module::default();
    m.request(BOARD);
    for len in [0, 80, 255] {
        assert_eq!(m.push(BOARD, 2), Ok(None));
        assert_eq!(m.push(BOARD, len), Err(Error::Frame));
    }
    let mut broken = RUN;
    broken[18] ^= 1;
    for frame in [broken, RUN] {
        for &byte in &frame[..19] {
            assert_eq!(m.push(BOARD, byte), Ok(None));
        }
        if frame == broken {
            assert_eq!(m.push(BOARD, 3), Err(Error::Frame));
        } else {
            assert!(m.push(BOARD, 3).unwrap().unwrap().alarm);
        }
    }
}
