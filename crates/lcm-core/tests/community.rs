//! Wire fixtures use the stock Refloat poll layout and independent CRC-16/XMODEM values.
use lcm_core::{
    Board, Error, FootpadState, LcmBrightness, Link, MAX_FRAME, Motion, Reply, Source, decode,
    encode_charge,
};
use std::num::NonZeroU8;

const RUN: [u8; 20] = [
    2, 15, 36, 101, 24, 177, 0, 91, 251, 46, 255, 249, 2, 88, 90, 15, 50, 100, 15, 3,
];
const DISABLED: [u8; 8] = [2, 3, 36, 101, 24, 61, 224, 3];
const VALUES: [u8; 6] = [2, 1, 4, 64, 132, 3];

fn frame(payload: &[u8]) -> Vec<u8> {
    let mut out = vec![2, payload.len() as u8];
    out.extend(payload);
    out.extend(vescpkg_client::crc16(payload).to_be_bytes());
    out.push(3);
    out
}

#[test]
fn stock_poll_is_big_endian_and_preserves_handtest() {
    let Ok(Reply::Sample(t)) = decode(&RUN) else {
        panic!()
    };
    assert_eq!(
        t.source,
        Source::Refloat {
            state: lcm_core::RefloatState::Running,
            handtest: true,
            brightness: Some(LcmBrightness::parse([90, 15, 50]).unwrap()),
        }
    );
    assert_eq!(
        t.motion,
        Motion::Riding {
            duty: 91,
            inverted: false
        }
    );
    assert_eq!(
        (t.erpm, t.input_centiamps, t.decivolts.get()),
        (-1234, -700, 600)
    );
    assert_eq!(t.pads, FootpadState::Both);
    assert_eq!(
        t.brightness(),
        Some(LcmBrightness::parse([90, 15, 50]).unwrap())
    );
    assert_eq!(decode(&DISABLED), Ok(Reply::Disabled));
}

#[test]
fn full_relay_capacity_has_no_command_side_effects() {
    for relay_len in [0usize, 1, 64] {
        let mut payload = RUN[2..17].to_vec();
        payload.extend(std::iter::repeat_n(0xff, relay_len));
        let full = frame(&payload);
        if relay_len == 64 {
            assert_eq!(full.len(), MAX_FRAME);
        }
        assert_eq!(decode(&full), decode(&RUN));
    }
    let mut over = RUN[2..17].to_vec();
    over.extend([0xff; 65]);
    assert!(decode(&frame(&over)).is_err());
    assert!(decode(&frame(&[36, 101, 26, 1, 2, 3])).is_err());
}

#[test]
fn reject_partial_corrupt_or_extra_bytes() {
    for n in 0..RUN.len() {
        assert!(decode(&RUN[..n]).is_err());
        let mut bad = RUN;
        bad[n] ^= 1;
        assert!(decode(&bad).is_err());
    }
    for n in (4..12).chain(13..15) {
        assert!(decode(&frame(&RUN[2..2 + n])).is_err());
    }
    assert!(decode(&[&RUN[..], &[0]].concat()).is_err());
    let mut bad = RUN[2..17].to_vec();
    bad[12] = 101;
    assert!(decode(&frame(&bad)).is_err());
}

#[test]
fn all_profiles_poll_with_their_exact_identity_without_a_tx_buffer() {
    for (board, name) in [
        (Board::PintV, "PintV"),
        (Board::Xrv, "XRV"),
        (Board::Gtv, "GTV"),
        (Board::AdvP42a, "ADV"),
        (Board::AdvDg40, "ADV"),
        (Board::Adv2, "ADV2"),
    ] {
        let mut link = Link::default();
        let mut payload = vec![36, 101, 24];
        payload.extend(format!("{name}_0_1_0\0").bytes());
        assert_eq!(link.request(board), frame(&payload));
        link.receive(&RUN).unwrap();
        assert_eq!(link.request(board), DISABLED);
    }
    assert!(size_of::<Link>() <= 4);
}

#[test]
fn detect_external_mode_and_reprobe_after_fallback() {
    let mut link = Link::default();
    let id = [
        2, 15, 36, 101, 24, 80, 105, 110, 116, 86, 95, 48, 95, 49, 95, 48, 0, 73, 242, 3,
    ];
    assert_eq!(link.request(Board::PintV), id);
    link.receive(&RUN).unwrap().unwrap();
    assert_eq!(link.request(Board::PintV), DISABLED);
    assert_eq!(link.receive(&DISABLED), Ok(None));
    assert_eq!(link.request(Board::PintV), VALUES);
    assert!(link.receive(&RUN).is_err());
    assert!((0..50).any(|_| link.request(Board::PintV) == id));
    assert!(link.receive(&RUN).unwrap().is_some());
    assert_eq!(link.request(Board::PintV), DISABLED);
}

#[test]
fn no_reply_eventually_polls_vesc_and_rejects_late_replies() {
    let mut link = Link::default();
    assert!(link.receive(&RUN).is_err());
    assert!((0..10).any(|_| link.request(Board::PintV) == VALUES));
    let mut p = [0; 74];
    p[0] = 4;
    p[9..13].copy_from_slice(&(-230i32).to_be_bytes());
    p[21..23].copy_from_slice(&(-875i16).to_be_bytes());
    p[23..27].copy_from_slice(&(-72000i32).to_be_bytes());
    p[27..29].copy_from_slice(&621i16.to_be_bytes());
    p[53] = 8;
    assert!(decode(&frame(&p[..28])).is_err());
    let t = link.receive(&frame(&p)).unwrap().unwrap();
    assert_eq!(t.source, Source::Vesc);
    assert_eq!(
        t.motion,
        Motion::Riding {
            duty: 87,
            inverted: false
        }
    );
    assert_eq!(
        (t.erpm, t.input_centiamps, t.decivolts.get(), t.fault),
        (-72000, -230, 621, NonZeroU8::new(8))
    );
    assert!(link.receive(&frame(&p)).is_err());
}

#[test]
fn charge_notification_uses_magic_and_tenths() {
    assert_eq!(
        encode_charge(true, 820, 24),
        [2, 9, 36, 101, 28, 151, 1, 3, 52, 0, 24, 38, 49, 3]
    );
}

#[test]
fn boards_use_distinct_pack_curves() {
    for (board, empty, full) in [
        (Board::PintV, 450, 630),
        (Board::Xrv, 450, 630),
        (Board::Gtv, 540, 756),
        (Board::AdvP42a, 600, 840),
        (Board::AdvDg40, 600, 840),
        (Board::Adv2, 600, 840),
    ] {
        assert_eq!(board.battery(empty), 0);
        assert_eq!(board.battery(full), 100);
        assert!((0..900).all(|v| board.battery(v) <= board.battery(v + 1)));
    }
    assert_ne!(Board::AdvP42a.battery(700), Board::AdvDg40.battery(700));
}

#[test]
fn battery_curves_match_reference_division_exactly() {
    const VTC6: [u32; 11] = [
        3000, 3292, 3459, 3559, 3655, 3745, 3821, 3895, 4015, 4064, 4200,
    ];
    const P42A: [u32; 11] = [
        3000, 3342, 3460, 3543, 3618, 3695, 3776, 3854, 3938, 4065, 4200,
    ];
    const DG40: [u32; 11] = [
        3000, 3237, 3381, 3498, 3600, 3717, 3799, 3867, 3944, 4047, 4200,
    ];
    const S50S: [u32; 11] = [
        3000, 3160, 3375, 3520, 3640, 3735, 3820, 3900, 4040, 4075, 4200,
    ];
    let reference = |series: u32, curve: &[u32; 11], decivolts: u16| -> u8 {
        let mv = u32::from(decivolts) * 100 / series;
        for i in 0..10 {
            let (low, high) = (curve[i], curve[i + 1]);
            if mv < high {
                return (i as u8) * 10 + (mv.saturating_sub(low) * 10 / (high - low)) as u8;
            }
        }
        100
    };
    for (board, series, curve) in [
        (Board::PintV, 15, &VTC6),
        (Board::Xrv, 15, &VTC6),
        (Board::Gtv, 18, &P42A),
        (Board::AdvP42a, 20, &P42A),
        (Board::AdvDg40, 20, &DG40),
        (Board::Adv2, 20, &S50S),
    ] {
        for dv in 0..=1000 {
            assert_eq!(
                board.battery(dv),
                reference(series, curve, dv),
                "mismatch for {board:?} at {dv} dV"
            );
        }
        assert_eq!(board.battery(u16::MAX), 100);
    }
}

proptest::proptest! {
    #[test]
    fn arbitrary_short_packets_never_panic(data in proptest::collection::vec(proptest::prelude::any::<u8>(),0..100)) {
        let _ = decode(&data);
        let _ = decode(&frame(&data));
    }
}

#[test]
fn reverse_duty_and_alarm_hysteresis() {
    let mut display = lcm_core::Display::default();
    let mut body = RUN[2..17].to_vec();
    for (level, alarm, count) in [
        (69, false, 0),
        (70, false, 7),
        (89, false, 8),
        (90, true, 9),
        (85, true, 8),
        (84, false, 8),
        (100, true, 10),
    ] {
        body[5] = level;
        let Ok(Reply::Sample(t)) = decode(&frame(&body)) else {
            panic!()
        };
        let lights = display.render(Board::PintV, &t);
        assert_eq!(lights.headlight.signed_percent(), -90);
        assert_eq!(lights.alarm, alarm);
        assert_eq!(
            lights.pixels.iter().filter(|&&p| p != [0; 3]).count(),
            count
        );
    }
}

#[test]
fn idle_lift_and_contacts_and_fault() {
    let mut display = lcm_core::Display::default();
    let mut body = RUN[2..17].to_vec();
    body[3] = 0x1b;
    for (pitch, headlight) in [(75, 15), (76, 0), (90, 0), (104, 0), (105, 15)] {
        body[5] = pitch;
        let Ok(Reply::Sample(t)) = decode(&frame(&body)) else {
            panic!()
        };
        let lights = display.render(Board::PintV, &t);
        assert_eq!(lights.headlight.signed_percent(), headlight);
        assert_eq!(lights.pixels[..5], [[0, 127, 127]; 5]);
        assert_eq!(lights.pixels[5..], [[0; 3]; 5]);
    }
    body[4] = 1;
    let Ok(Reply::Sample(t)) = decode(&frame(&body)) else {
        panic!()
    };
    let lights = display.render(Board::PintV, &t);
    assert!(lights.alarm);
    assert_eq!(lights.pixels, [[127, 0, 0]; 10]);
}

#[test]
fn low_pack_remains_visible_on_a_quiet_ride() {
    let mut body = RUN[2..17].to_vec();
    body[5] = 40;
    body[10..12].copy_from_slice(&450u16.to_be_bytes());
    let Ok(Reply::Sample(t)) = decode(&frame(&body)) else {
        panic!()
    };
    let lights = lcm_core::Display::default().render(Board::PintV, &t);
    assert_eq!(lights.pixels[0], [127, 0, 0]);
    assert_eq!(lights.pixels[1..], [[0; 3]; 9]);
}

#[test]
fn receive_parked_matches_full_receive_validation_and_fallback() {
    fn is_parked(t: Option<&lcm_core::Telemetry>) -> bool {
        t.is_some_and(|s| {
            matches!(
                s.source,
                Source::Refloat {
                    state,
                    handtest: false,
                    ..
                } if matches!(state.as_u8(), 6..=13 | 15)
            ) && matches!(s.motion, Motion::Parked { .. })
                && s.pads.is_clear()
                && s.erpm.unsigned_abs() <= 10
                && s.input_centiamps.unsigned_abs() <= 100
        })
    }

    let make_refloat = |flags: u8, level: u8, erpm: i16, amps: i16, mv10: i16, tail: &[u8]| {
        let mut p = vec![36, 101, 24, flags, 0, level];
        p.extend(erpm.to_be_bytes());
        p.extend(amps.to_be_bytes());
        p.extend(mv10.to_be_bytes());
        p.extend(tail);
        frame(&p)
    };
    let make_values = |permille: i16, mv10: i16, len: usize| {
        let mut p = vec![0u8; len];
        p[0] = 4;
        if len >= 29 {
            p[21..23].copy_from_slice(&permille.to_be_bytes());
            p[27..29].copy_from_slice(&mv10.to_be_bytes());
        }
        frame(&p)
    };

    let cases = [
        // Qualifying parked states (6..=13, 15) and boundary erpm/amps
        make_refloat(6, 0, 0, 0, 600, &[]),
        make_refloat(11, 180, -10, -1, 1, &[0, 50, 100]),
        make_refloat(13, 45, 10, 1, 600, &[10, 20, 30, 0xff]),
        make_refloat(15, 0, 0, 0, 600, &[]),
        // Non-parked valid Refloat states / flags / motion
        make_refloat(0, 0, 0, 0, 600, &[]),
        make_refloat(1, 50, 0, 0, 600, &[]),
        make_refloat(4, 100, 0, 0, 600, &[]),
        make_refloat(14, 0, 0, 0, 600, &[]),
        make_refloat(0x1b, 0, 0, 0, 600, &[]),
        make_refloat(0x8b, 0, 0, 0, 600, &[]),
        make_refloat(11, 0, 11, 0, 600, &[]),
        make_refloat(11, 0, -11, 0, 600, &[]),
        make_refloat(11, 0, i16::MIN, 0, 600, &[]),
        make_refloat(11, 0, 0, 2, 600, &[]),
        make_refloat(11, 0, 0, -2, 600, &[]),
        make_refloat(11, 0, 0, i16::MIN, 600, &[]),
        // Invalid Refloat payloads
        make_refloat(0x4b, 0, 0, 0, 600, &[]),
        make_refloat(1, 101, 0, 0, 600, &[]),
        make_refloat(11, 181, 0, 0, 600, &[]),
        make_refloat(11, 0, 0, 0, 0, &[]),
        make_refloat(11, 0, 0, 0, -1, &[]),
        make_refloat(11, 0, 0, 0, 600, &[10]),
        make_refloat(11, 0, 0, 0, 600, &[10, 20]),
        make_refloat(11, 0, 0, 0, 600, &[10, 101, 20]),
        // Disabled, valid/invalid GET_VALUES, and corrupt framing
        DISABLED.to_vec(),
        make_values(1000, 600, 54),
        make_values(-1000, 600, 54),
        make_values(1001, 600, 54),
        make_values(-1001, 600, 54),
        make_values(i16::MIN, 600, 54),
        make_values(0, 0, 54),
        make_values(0, 600, 53),
        vec![2, 0, 0, 1, 3],
        vec![2, 1, 4, 0, 0, 3],
    ];

    // Check parity in both Refloat-pending and Vesc-pending states.
    for case in &cases {
        for enter_fallback in [false, true] {
            let mut full = Link::default();
            let mut fast = Link::default();
            if enter_fallback {
                for _ in 0..4 {
                    assert_eq!(full.request(Board::PintV), fast.request(Board::PintV));
                }
            } else {
                assert_eq!(full.request(Board::PintV), fast.request(Board::PintV));
            }
            let r_full = full.receive(case).map(|t| is_parked(t.as_ref()));
            let r_fast = fast.receive_parked(case);
            assert_eq!(r_full, r_fast, "mismatch on case {case:?}");
            // Verify subsequent request sequence (including fallback & reprobe) matches.
            for _ in 0..55 {
                assert_eq!(full.request(Board::PintV), fast.request(Board::PintV));
            }
        }
    }
}

#[test]
fn fallback_slots_are_counted_by_requests_and_a_good_probe_resets_misses() {
    let mut link = Link::default();
    let identity = link.request(Board::PintV);
    assert_ne!(identity, &VALUES);
    assert_ne!(identity, &DISABLED);
    for _ in 0..2 {
        assert_eq!(link.request(Board::PintV), identity);
    }

    let mut values_payload = [0; 54];
    values_payload[0] = 4;
    values_payload[27..29].copy_from_slice(&600_i16.to_be_bytes());
    let values_reply = frame(&values_payload);
    for slot in 0..49 {
        assert_eq!(link.request(Board::PintV), VALUES, "fallback slot {slot}");
        // A late disabled reply must not consume the VESC request or restart fallback.
        assert_eq!(link.receive(&DISABLED), Err(Error::Unexpected));
        let sample = link.receive(&values_reply).unwrap().unwrap();
        assert_eq!(sample.source, Source::Vesc);
    }

    assert_eq!(link.request(Board::PintV), identity);
    let mut corrupt = RUN;
    corrupt[18] ^= 1;
    assert_eq!(link.receive(&corrupt), Err(Error::Frame));
    assert!(link.receive(&RUN).unwrap().is_some());
    assert_eq!(link.receive(&RUN), Err(Error::Unexpected));

    for _ in 0..3 {
        assert_eq!(link.request(Board::PintV), DISABLED);
    }
    assert_eq!(link.request(Board::PintV), VALUES);
}

#[test]
fn render_into_erases_old_pixels_and_clears_alarm_and_direction_on_park() {
    let Ok(Reply::Sample(mut sample)) = decode(&RUN) else {
        panic!("expected fixture telemetry");
    };
    let mut display = lcm_core::Display::default();
    let mut lights = lcm_core::Lights::default();

    sample.fault = NonZeroU8::new(1);
    display.render_into(Board::PintV, &sample, &mut lights);
    assert_eq!(lights.headlight.signed_percent(), -90);
    assert!(lights.alarm);
    assert_eq!(lights.pixels, [[127, 0, 0]; 10]);

    sample.fault = None;
    sample.motion = Motion::Parked { pitch: 0 };
    sample.pads = FootpadState::Right;
    display.render_into(Board::PintV, &sample, &mut lights);
    assert_eq!(lights.headlight.signed_percent(), 15);
    assert!(!lights.alarm);
    assert_eq!(lights.pixels[..5], [[0; 3]; 5]);
    assert_eq!(lights.pixels[5..], [[0, 127, 127]; 5]);

    sample.motion = Motion::Riding {
        duty: 69,
        inverted: false,
    };
    sample.erpm = -100; // At the deadband edge, preserve the direction set while parked.
    display.render_into(Board::PintV, &sample, &mut lights);
    assert_eq!(lights.headlight.signed_percent(), 90);
    assert!(!lights.alarm);
    // At |erpm| = 100 (inside the 250 ERPM footpad hold), right pad stays teal while direction holds.
    assert_eq!(lights.pixels[..5], [[0; 3]; 5]);
    assert_eq!(lights.pixels[5..], [[0, 127, 127]; 5]);
}
