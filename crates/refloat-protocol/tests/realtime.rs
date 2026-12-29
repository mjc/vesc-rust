//! Golden wire tests for `COMMAND_REALTIME_DATA = 33` (`refloat_protocol::realtime`).

use refloat_protocol::realtime::{REALTIME_REQUEST_FRAME_LEN, RealtimeFields};
use refloat_protocol::{
    BeepReason, DecodeError, EncodeError, FootpadState, Mode, REALTIME_REQUEST_LEN,
    RealtimeRequest, RtControlFlags, RtExtraFlags, RtMask1, RtMask2, RunState,
    SetpointAdjustmentType, StateFlags, StateStatusBits, StopCondition, decode_realtime_app_data,
    decode_realtime_header, decode_realtime_vesc_payload,
};
use vesc_protocol::buffer::{float16_auto_bits, float32_auto_bits};
use vesc_protocol::parse_short_frame;

const ALL_MASK1_VERIFIED: u32 = 0x7fff_ffc3;
const ALL_MASK2_VERIFIED: u32 = 0x0000_7fff;

fn sample_state_flags() -> StateFlags {
    StateFlags {
        mode: Mode::Normal,
        run_state: RunState::Running,
        footpad: FootpadState::Both,
        status: StateStatusBits::DARKRIDE | StateStatusBits::WHEELSLIP,
        sat: SetpointAdjustmentType::PushbackDuty,
        stop_condition: StopCondition::None,
        beep_reason: BeepReason::Duty,
    }
}

fn push_header(
    out: &mut Vec<u8>,
    ctrl: u8,
    mask1: u32,
    mask2: u32,
    timestamp: u32,
    extra: Option<u8>,
    state: Option<u32>,
) {
    out.push(ctrl);
    out.extend_from_slice(&mask1.to_be_bytes());
    out.extend_from_slice(&mask2.to_be_bytes());
    out.extend_from_slice(&timestamp.to_be_bytes());
    if let Some(byte) = extra {
        out.push(byte);
    }
    if let Some(word) = state {
        out.extend_from_slice(&word.to_be_bytes());
    }
}

fn push_scalar(out: &mut Vec<u8>, use_float32: bool, value: f32) {
    if use_float32 {
        out.extend_from_slice(&float32_auto_bits(value).to_be_bytes());
    } else {
        out.extend_from_slice(&float16_auto_bits(value).to_be_bytes());
    }
}

fn build_all_fields_body(use_float32: bool) -> Vec<u8> {
    let ctrl = if use_float32 {
        RtControlFlags::USE_FLOAT32.bits()
    } else {
        0
    };
    let flags = sample_state_flags();
    let mut body = Vec::new();
    push_header(
        &mut body,
        ctrl,
        ALL_MASK1_VERIFIED,
        ALL_MASK2_VERIFIED,
        0x0102_0304,
        Some(RtExtraFlags::RECORDING.bits()),
        Some(flags.encode()),
    );
    // mask1 bits 6..=30 (25 scalars)
    for v in [
        10.5_f32, 3200.0, 5.25, -4.5, 2.75, 0.5, 72.5, 12.25, 0.75, 42.5, 58.0, 2.5, 1.25, -0.5,
        3.25, 3.0, -0.75, 1.5, 0.25, -0.25, 0.5, -0.5, 0.75, 9.5, 250.0,
    ] {
        push_scalar(&mut body, use_float32, v);
    }
    // mask2 bits 0..=14
    body.extend_from_slice(&123_456_u32.to_be_bytes()); // ODOMETER
    for v in [64.0_f32, 84.0, 4.5, 1.25, 0.5, 100.0, 25.0, -2.0] {
        push_scalar(&mut body, use_float32, v);
    }
    body.extend_from_slice(&40.123_456_789_f64.to_be_bytes()); // GNSS_LAT
    body.extend_from_slice(&(-105.987_654_321_f64).to_be_bytes()); // GNSS_LON
    for v in [1609.0_f32, 12.5, 0.875] {
        push_scalar(&mut body, use_float32, v);
    }
    body.extend_from_slice(&0xdead_beef_u32.to_be_bytes()); // GNSS_LAST_UPDATE
    body
}

#[test]
fn request_encodes_exact_app_data_and_short_frame_and_round_trips() {
    assert_eq!(REALTIME_REQUEST_LEN, 11);
    assert_eq!(REALTIME_REQUEST_FRAME_LEN, 17);

    let req = RealtimeRequest {
        control_flags: RtControlFlags::USE_FLOAT32,
        mask1: RtMask1::EXTRA_FLAGS
            | RtMask1::STATE_FLAGS
            | RtMask1::SPEED
            | RtMask1::LOOP_FREQUENCY,
        mask2: RtMask2::ODOMETER | RtMask2::GNSS_LAT | RtMask2::GNSS_LAST_UPDATE,
    };
    let expected_app_data = [
        101, 33, 0x01, 0x40, 0x00, 0x00, 0x43, 0x00, 0x00, 0x42, 0x01,
    ];
    assert_eq!(req.encode_app_data(), expected_app_data);

    // encode_app_data_into rejects undersized buffers without mutating them.
    let mut app_buf = [0xaa_u8; 16];
    for available in 0..REALTIME_REQUEST_LEN {
        assert_eq!(
            req.encode_app_data_into(&mut app_buf[..available]),
            Err(EncodeError::BufferTooSmall {
                required: REALTIME_REQUEST_LEN,
                available,
            })
        );
        assert_eq!(app_buf, [0xaa_u8; 16]);
    }
    assert_eq!(req.encode_app_data_into(&mut app_buf), Ok(11));
    assert_eq!(&app_buf[..11], &expected_app_data);
    assert_eq!(app_buf[11], 0xaa);

    // encode_frame_into rejects undersized buffers without mutating them.
    let mut frame_buf = [0xbb_u8; 20];
    for available in 0..REALTIME_REQUEST_FRAME_LEN {
        assert_eq!(
            req.encode_frame_into(&mut frame_buf[..available]),
            Err(EncodeError::BufferTooSmall {
                required: REALTIME_REQUEST_FRAME_LEN,
                available,
            })
        );
        assert_eq!(frame_buf, [0xbb_u8; 20]);
    }
    assert_eq!(req.encode_frame_into(&mut frame_buf), Ok(17));
    assert_eq!(frame_buf[17], 0xbb);
    let payload = parse_short_frame(&frame_buf[..17]).expect("valid short VESC frame");
    assert_eq!(payload[0], 36);
    assert_eq!(&payload[1..], &expected_app_data);

    // Decode parity across body, app-data, and full VESC payload.
    assert_eq!(
        RealtimeRequest::decode_body(&expected_app_data[2..]),
        Ok(req)
    );
    assert_eq!(
        RealtimeRequest::decode_app_data(&expected_app_data),
        Ok(req)
    );
    assert_eq!(RealtimeRequest::decode_vesc_payload(payload), Ok(req));

    // decode_body strictly requires 9 bytes (rejects 0..=8 and 10..=12).
    let long_body = [0_u8; 12];
    for len in [0_usize, 1, 4, 5, 6, 7, 8, 10, 11, 12] {
        assert_eq!(
            RealtimeRequest::decode_body(&long_body[..len]),
            Err(DecodeError::Length),
            "len {len}"
        );
    }

    // Wrong command / package ID / VESC command rejected.
    for bad_app in [
        &[][..],
        &[101][..],
        &[100, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0][..],
        &[101, 31, 0, 0, 0, 0, 0, 0, 0, 0, 0][..],
        &[101, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0][..],
    ] {
        assert_eq!(
            RealtimeRequest::decode_app_data(bad_app),
            Err(DecodeError::Header)
        );
    }
    for bad_vesc in [
        &[][..],
        &[36][..],
        &[36, 101][..],
        &[4, 101, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0][..],
        &[36, 102, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0][..],
        &[36, 101, 34, 0, 0, 0, 0, 0, 0, 0, 0, 0][..],
    ] {
        assert_eq!(
            RealtimeRequest::decode_vesc_payload(bad_vesc),
            Err(DecodeError::Header)
        );
    }
}

#[test]
fn request_retains_unknown_bits_on_round_trip() {
    let req = RealtimeRequest {
        control_flags: RtControlFlags::from_bits_retain(0b1010_0101),
        mask1: RtMask1::from_bits_retain(0x8000_003c),
        mask2: RtMask2::from_bits_retain(0xffff_8000),
    };
    let encoded = req.encode_app_data();
    assert_eq!(RealtimeRequest::decode_app_data(&encoded), Ok(req));
}

#[test]
fn flag_and_mask_boundaries_match_verified_bit_tables() {
    assert_eq!(RtControlFlags::all().bits(), 0x01);
    assert_eq!(RtExtraFlags::all().bits(), 0x01);
    assert_eq!(RtMask1::all().bits(), ALL_MASK1_VERIFIED);
    assert_eq!(RtMask2::all().bits(), ALL_MASK2_VERIFIED);

    for bit in 1..8_u8 {
        assert_eq!(RtControlFlags::from_bits(1 << bit), None);
        assert_eq!(RtExtraFlags::from_bits(1 << bit), None);
        assert_eq!(RtControlFlags::from_bits_retain(1 << bit).bits(), 1 << bit);
        assert_eq!(RtExtraFlags::from_bits_retain(1 << bit).bits(), 1 << bit);
    }
    for bit in [2_u32, 3, 4, 5, 31] {
        assert_eq!(RtMask1::from_bits(1 << bit), None);
        assert_eq!(RtMask1::from_bits_retain(1 << bit).bits(), 1 << bit);
    }
    for bit in 15..32_u32 {
        assert_eq!(RtMask2::from_bits(1 << bit), None);
        assert_eq!(RtMask2::from_bits_retain(1 << bit).bits(), 1 << bit);
    }
}

#[test]
fn header_decoders_have_parity_and_reject_invalid_prefixes_and_truncations() {
    let flags = sample_state_flags();
    for (mask1_flags, expected_header_len) in [
        (0_u32, 13_usize),
        (RtMask1::EXTRA_FLAGS.bits(), 14),
        (RtMask1::STATE_FLAGS.bits(), 17),
        ((RtMask1::EXTRA_FLAGS | RtMask1::STATE_FLAGS).bits(), 18),
    ] {
        let mut body = Vec::new();
        push_header(
            &mut body,
            0,
            mask1_flags,
            0,
            0x1122_3344,
            (mask1_flags & 1 != 0).then_some(RtExtraFlags::RECORDING.bits()),
            (mask1_flags & 2 != 0).then_some(flags.encode()),
        );
        body.extend_from_slice(&[0xde, 0xad, 0xbe, 0xef]);

        let mut app = vec![101, 33];
        app.extend_from_slice(&body);
        let mut vesc = vec![36];
        vesc.extend_from_slice(&app);

        let h_body = decode_realtime_header(&body).expect("body header");
        let h_app = decode_realtime_app_data(&app).expect("app header");
        let h_vesc = decode_realtime_vesc_payload(&vesc).expect("vesc header");
        assert_eq!(h_body, h_app);
        assert_eq!(h_body, h_vesc);
        assert!(!h_body.has_unknown_bits());
        assert_eq!(h_body.timestamp, 0x1122_3344);
        assert_eq!(h_body.fields, &[0xde, 0xad, 0xbe, 0xef]);
        assert_eq!(body.len() - h_body.fields.len(), expected_header_len);

        for len in 0..expected_header_len {
            assert_eq!(
                decode_realtime_header(&body[..len]),
                Err(DecodeError::Length)
            );
            assert_eq!(
                decode_realtime_app_data(&app[..2 + len]),
                Err(DecodeError::Length)
            );
            assert_eq!(
                decode_realtime_vesc_payload(&vesc[..3 + len]),
                Err(DecodeError::Length)
            );
        }
    }

    // Wrong prefixes rejected.
    for bad_app in [
        &[][..],
        &[101][..],
        &[100, 33][..],
        &[101, 31][..],
        &[101, 32][..],
    ] {
        assert_eq!(decode_realtime_app_data(bad_app), Err(DecodeError::Header));
    }
    for bad_vesc in [
        &[][..],
        &[36][..],
        &[36, 101][..],
        &[4, 101, 33][..],
        &[36, 100, 33][..],
        &[36, 101, 31][..],
    ] {
        assert_eq!(
            decode_realtime_vesc_payload(bad_vesc),
            Err(DecodeError::Header)
        );
    }
}

#[test]
fn header_decoders_reject_reserved_and_invalid_state_flags() {
    for bad_state in [
        1_u32 << 18,
        1_u32 << 19,
        0x3000_0000,
        0x0400_0000,
        0x3000,
        0x0800,
        20,
    ] {
        let mut body = Vec::new();
        push_header(
            &mut body,
            0,
            RtMask1::STATE_FLAGS.bits(),
            0,
            0,
            None,
            Some(bad_state),
        );
        let mut app = vec![101, 33];
        app.extend_from_slice(&body);
        let mut vesc = vec![36];
        vesc.extend_from_slice(&app);
        assert_eq!(
            decode_realtime_header(&body),
            Err(DecodeError::InvalidFlags)
        );
        assert_eq!(
            decode_realtime_app_data(&app),
            Err(DecodeError::InvalidFlags)
        );
        assert_eq!(
            decode_realtime_vesc_payload(&vesc),
            Err(DecodeError::InvalidFlags)
        );
    }
}

#[test]
fn decodes_all_verified_fields_in_float32_and_float16_golden_vectors() {
    for (use_float32, expected_app_len, expected_fields_len) in
        [(true, 188_usize, 168_usize), (false, 116, 96)]
    {
        let body = build_all_fields_body(use_float32);
        let mut app = vec![101, 33];
        app.extend_from_slice(&body);
        assert_eq!(app.len(), expected_app_len);

        let header = decode_realtime_app_data(&app).expect("valid all-fields header");
        assert!(!header.has_unknown_bits());
        assert_eq!(header.timestamp, 0x0102_0304);
        assert_eq!(header.extra_flags, Some(RtExtraFlags::RECORDING));
        assert_eq!(header.state_flags, Some(sample_state_flags()));
        assert_eq!(header.fields.len(), expected_fields_len);
        assert_eq!(header.expected_fields_len(), Some(expected_fields_len));

        let fields = header.decode_fields().expect("valid all-fields scalars");
        let expected = RealtimeFields {
            speed_kmh: Some(10.5),
            erpm: Some(3200.0),
            current_a: Some(5.25),
            dir_current_a: Some(-4.5),
            filt_current_a: Some(2.75),
            duty_cycle: Some(0.5),
            battery_voltage_v: Some(72.5),
            battery_current_a: Some(12.25),
            battery_soc: Some(0.75),
            mosfet_temp_c: Some(42.5),
            motor_temp_c: Some(58.0),
            pitch_deg: Some(2.5),
            balance_pitch_deg: Some(1.25),
            roll_deg: Some(-0.5),
            adc_left_v: Some(3.25),
            adc_right_v: Some(3.0),
            remote_input: Some(-0.75),
            setpoint_deg: Some(1.5),
            atr_setpoint_deg: Some(0.25),
            brake_tilt_setpoint_deg: Some(-0.25),
            torque_tilt_setpoint_deg: Some(0.5),
            turn_tilt_setpoint_deg: Some(-0.5),
            remote_setpoint_deg: Some(0.75),
            balance_current_a: Some(9.5),
            loop_frequency_hz: Some(250.0),
            odometer_m: Some(123_456),
            distance_abs_m: Some(64.0),
            charging_voltage_v: Some(84.0),
            charging_current_a: Some(4.5),
            amp_hours: Some(1.25),
            amp_hours_charged: Some(0.5),
            watt_hours: Some(100.0),
            watt_hours_charged: Some(25.0),
            motor_id_a: Some(-2.0),
            gnss_lat_deg: Some(40.123_456_789),
            gnss_lon_deg: Some(-105.987_654_321),
            gnss_altitude_m: Some(1609.0),
            gnss_speed_kmh: Some(12.5),
            gnss_accuracy_hdop: Some(0.875),
            gnss_last_update_ticks: Some(0xdead_beef),
        };
        assert_eq!(fields, expected, "use_float32={use_float32}");

        // Reject 1-byte truncation and 1-byte trailing payload.
        let truncated = decode_realtime_header(&body[..body.len() - 1]).expect("header");
        assert_eq!(truncated.decode_fields(), Err(DecodeError::Length));

        let mut extended = body;
        extended.push(0);
        let with_tail = decode_realtime_header(&extended).expect("header");
        assert_eq!(with_tail.decode_fields(), Err(DecodeError::Length));
    }
}

#[test]
fn single_bit_fields_enforce_exact_lengths_for_both_precisions() {
    for use_float32 in [false, true] {
        let scalar_len = if use_float32 { 4_usize } else { 2_usize };
        let ctrl = if use_float32 {
            RtControlFlags::USE_FLOAT32.bits()
        } else {
            0
        };

        for bit in 6..=30_u32 {
            let mut body = Vec::new();
            push_header(&mut body, ctrl, 1 << bit, 0, 1, None, None);
            push_scalar(&mut body, use_float32, 3.5);
            let h = decode_realtime_header(&body).expect("header");
            assert_eq!(h.expected_fields_len(), Some(scalar_len));
            assert!(h.decode_fields().is_ok());

            let short = decode_realtime_header(&body[..body.len() - 1]).expect("short header");
            assert_eq!(short.decode_fields(), Err(DecodeError::Length));

            body.push(0xff);
            let extra = decode_realtime_header(&body).expect("extra header");
            assert_eq!(extra.decode_fields(), Err(DecodeError::Length));
        }

        for (bit, expected_len) in [
            (0_u32, 4_usize),
            (1, scalar_len),
            (2, scalar_len),
            (3, scalar_len),
            (4, scalar_len),
            (5, scalar_len),
            (6, scalar_len),
            (7, scalar_len),
            (8, scalar_len),
            (9, 8),
            (10, 8),
            (11, scalar_len),
            (12, scalar_len),
            (13, scalar_len),
            (14, 4),
        ] {
            let mut body = Vec::new();
            push_header(&mut body, ctrl, 0, 1 << bit, 2, None, None);
            body.resize(body.len() + expected_len, 0);
            let h = decode_realtime_header(&body).expect("header");
            assert_eq!(h.expected_fields_len(), Some(expected_len));
            assert!(h.decode_fields().is_ok());

            let short = decode_realtime_header(&body[..body.len() - 1]).expect("short header");
            assert_eq!(short.decode_fields(), Err(DecodeError::Length));

            body.push(0);
            let extra = decode_realtime_header(&body).expect("extra header");
            assert_eq!(extra.decode_fields(), Err(DecodeError::Length));
        }
    }
}

#[test]
fn float16_special_values_decode_accurately() {
    let cases: &[(u16, f32)] = &[
        (0x0000, 0.0),
        (0x8000, -0.0),
        (0x3c00, 1.0),
        (0xbc00, -1.0),
        (0x4333, 3.599_609_4), // float16_auto_bits(3.6)
        (0x7bff, 65_504.0),
        (0x0001, 5.960_464_5e-8), // smallest subnormal: 2^-24
        (0x03ff, 6.097_555e-5),   // largest subnormal: 1023 * 2^-24
        (0x7c00, f32::INFINITY),
        (0xfc00, f32::NEG_INFINITY),
    ];
    for &(bits, expected) in cases {
        let mut body = Vec::new();
        push_header(&mut body, 0, RtMask1::SPEED.bits(), 0, 0, None, None);
        body.extend_from_slice(&bits.to_be_bytes());
        let decoded = decode_realtime_header(&body)
            .unwrap()
            .decode_fields()
            .unwrap()
            .speed_kmh
            .unwrap();
        assert_eq!(decoded.to_bits(), expected.to_bits(), "bits={bits:#06x}");
    }

    // float16_auto_bits saturation sentinel (0x7fff / 0xffff) decodes as NaN.
    for bits in [0x7fff_u16, 0xffff_u16] {
        let mut body = Vec::new();
        push_header(&mut body, 0, RtMask1::SPEED.bits(), 0, 0, None, None);
        body.extend_from_slice(&bits.to_be_bytes());
        let decoded = decode_realtime_header(&body)
            .unwrap()
            .decode_fields()
            .unwrap()
            .speed_kmh
            .unwrap();
        assert!(decoded.is_nan(), "bits={bits:#06x} should decode to NaN");
    }
}

#[test]
fn unknown_bits_block_scalar_decoding_and_length_prediction() {
    for (ctrl, mask1, mask2, extra) in [
        (0x02, 0, 0, None),
        (0x00, 1 << 2, 0, None),
        (0x00, 1 << 5, 0, None),
        (0x00, 1 << 31, 0, None),
        (0x00, 0, 1 << 15, None),
        (0x00, 0, 1 << 31, None),
        (0x00, RtMask1::EXTRA_FLAGS.bits(), 0, Some(0x02)),
    ] {
        let mut body = Vec::new();
        push_header(&mut body, ctrl, mask1, mask2, 0, extra, None);
        let h = decode_realtime_header(&body).expect("header retains unknown bits");
        assert!(h.has_unknown_bits());
        assert_eq!(h.expected_fields_len(), None);
        assert_eq!(h.decode_fields(), Err(DecodeError::InvalidFlags));
    }
}

#[test]
fn missing_gnss_fields_fail_closed_with_length_error() {
    let mut body = Vec::new();
    push_header(
        &mut body,
        0,
        0,
        (RtMask2::GNSS_LAT | RtMask2::GNSS_LON | RtMask2::GNSS_LAST_UPDATE).bits(),
        99,
        None,
        None,
    );
    let h = decode_realtime_header(&body).expect("header");
    assert_eq!(h.expected_fields_len(), Some(20));
    assert_eq!(h.decode_fields(), Err(DecodeError::Length));
}
