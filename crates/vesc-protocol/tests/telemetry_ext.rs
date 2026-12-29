//! Golden framing and streaming tests for `vesc_protocol::telemetry`.

use vesc_protocol::comm::{COMM_GET_IMU_DATA, COMM_GET_VALUES};
use vesc_protocol::telemetry::{
    IMU_MASK_PITCH, IMU_MASK_ROLL, IMU_MASK_ROLL_PITCH, IMU_ROLL_PITCH_REQUEST, ImuRollPitch,
    decode_imu_roll_pitch, decode_imu_roll_pitch_frame, decode_values, decode_values_frame,
    radians_bits_to_degrees,
};
use vesc_protocol::{
    SHORT_FRAME_OVERHEAD, SHORT_FRAME_START, ShortFrameDecoder, ShortFrameError, parse_short_frame,
    push_short_frame_byte, seal_short_frame,
};

const VALUES_PAYLOAD: [u8; 54] = [
    COMM_GET_VALUES,
    0xff,
    0xf6, // fet_decicelsius = -10
    0x01,
    0x2c, // motor_decicelsius = 300
    0x00,
    0x00,
    0x12,
    0x34, // motor_centiamps = 4660
    0xff,
    0xff,
    0xfb,
    0x2e, // input_centiamps = -1234
    0x00,
    0x00,
    0x00,
    0x05, // d_centiamps = 5
    0xff,
    0xff,
    0xff,
    0xfa, // q_centiamps = -6
    0xfd,
    0x11, // duty_permille = -751
    0xff,
    0xff,
    0xfa,
    0x24, // erpm = -1500
    0x03,
    0x20, // decivolts = 800
    0x00,
    0x00,
    0x00,
    0x01, // amp_hours_1e4 = 1
    0x00,
    0x00,
    0x00,
    0x02, // amp_hours_charged_1e4 = 2
    0x00,
    0x00,
    0x00,
    0x03, // watt_hours_1e4 = 3
    0x00,
    0x00,
    0x00,
    0x04, // watt_hours_charged_1e4 = 4
    0xff,
    0xff,
    0xff,
    0xff, // tachometer = -1
    0x00,
    0x00,
    0x00,
    0x09, // tachometer_abs = 9
    0x07, // fault = 7
];

fn seal_payload(payload: &[u8]) -> Vec<u8> {
    let mut frame = vec![0_u8; payload.len() + SHORT_FRAME_OVERHEAD];
    frame[2..2 + payload.len()].copy_from_slice(payload);
    assert!(seal_short_frame(&mut frame));
    frame
}

fn stream_push<const N: usize>(bytes: &[u8], verify_crc: bool) -> Vec<u8> {
    let mut buf = [0_u8; N];
    let mut used = 0;
    for (idx, &byte) in bytes.iter().enumerate() {
        match push_short_frame_byte(&mut buf, &mut used, byte, verify_crc) {
            Ok(None) => {}
            Ok(Some(len)) => {
                assert_eq!(idx + 1, bytes.len(), "frame completed before final byte");
                assert_eq!(used, 0);
                return buf[..len].to_vec();
            }
            Err(err) => panic!("unexpected framing error {err:?} at byte {idx}"),
        }
    }
    panic!("incomplete frame after {} bytes", bytes.len());
}

fn stream_decoder<const N: usize>(bytes: &[u8]) -> Vec<u8> {
    let mut decoder = ShortFrameDecoder::<N>::new();
    for (idx, &byte) in bytes.iter().enumerate() {
        match decoder.push(byte) {
            Ok(None) => {}
            Ok(Some(frame)) => {
                assert_eq!(idx + 1, bytes.len(), "frame completed before final byte");
                return frame.to_vec();
            }
            Err(err) => panic!("unexpected decoder error {err:?} at byte {idx}"),
        }
    }
    panic!("incomplete frame after {} bytes", bytes.len());
}

#[test]
fn request_frames_seal_parse_and_stream_round_trip() {
    assert_eq!(IMU_MASK_ROLL, 0x0001);
    assert_eq!(IMU_MASK_PITCH, 0x0002);
    assert_eq!(IMU_MASK_ROLL_PITCH, 0x0003);
    assert_eq!(IMU_ROLL_PITCH_REQUEST, [COMM_GET_IMU_DATA, 0x00, 0x03]);

    let values_frame = seal_payload(&[COMM_GET_VALUES]);
    assert_eq!(values_frame, [0x02, 0x01, 0x04, 0x40, 0x84, 0x03]);
    assert_eq!(parse_short_frame(&values_frame), Some(&[4_u8][..]));
    assert_eq!(stream_push::<16>(&values_frame, true), values_frame);
    assert_eq!(stream_decoder::<16>(&values_frame), values_frame);

    let imu_frame = seal_payload(&IMU_ROLL_PITCH_REQUEST);
    assert_eq!(imu_frame, [0x02, 0x03, 0x41, 0x00, 0x03, 0x1a, 0xfe, 0x03]);
    assert_eq!(parse_short_frame(&imu_frame), Some(&[65_u8, 0, 3][..]));
    assert_eq!(stream_push::<16>(&imu_frame, true), imu_frame);
    assert_eq!(stream_decoder::<16>(&imu_frame), imu_frame);
}

#[test]
fn values_stream_with_leading_noise_and_optional_extensions() {
    let base_frame = seal_payload(&VALUES_PAYLOAD);
    let mut extended_payload = VALUES_PAYLOAD.to_vec();
    extended_payload.extend_from_slice(&[0xaa, 0xbb, 0xcc, 0xdd]);
    let extended_frame = seal_payload(&extended_payload);

    let noise = [0x00_u8, 0xff, 0x03, 0x7e];
    for frame in [&base_frame, &extended_frame] {
        let mut wire = noise.to_vec();
        wire.extend_from_slice(frame);

        let via_push_checked = stream_push::<128>(&wire, true);
        let via_push_deferred = stream_push::<128>(&wire, false);
        let via_decoder = stream_decoder::<128>(&wire);
        assert_eq!(via_push_checked, *frame);
        assert_eq!(via_push_deferred, *frame);
        assert_eq!(via_decoder, *frame);

        let decoded_from_payload =
            decode_values(parse_short_frame(&via_push_checked).unwrap()).unwrap();
        let decoded_from_frame = decode_values_frame(&via_decoder).unwrap();
        assert_eq!(decoded_from_payload, decoded_from_frame);
        assert_eq!(decoded_from_frame.fet_decicelsius, -10);
        assert_eq!(decoded_from_frame.motor_decicelsius, 300);
        assert_eq!(decoded_from_frame.motor_centiamps, 4660);
        assert_eq!(decoded_from_frame.input_centiamps, -1234);
        assert_eq!(decoded_from_frame.d_centiamps, 5);
        assert_eq!(decoded_from_frame.q_centiamps, -6);
        assert_eq!(decoded_from_frame.duty_permille(), -751);
        assert_eq!(decoded_from_frame.duty_percent(), 75);
        assert_eq!(decoded_from_frame.erpm, -1500);
        assert_eq!(decoded_from_frame.decivolts, 800);
        assert_eq!(decoded_from_frame.amp_hours_1e4, 1);
        assert_eq!(decoded_from_frame.amp_hours_charged_1e4, 2);
        assert_eq!(decoded_from_frame.watt_hours_1e4, 3);
        assert_eq!(decoded_from_frame.watt_hours_charged_1e4, 4);
        assert_eq!(decoded_from_frame.tachometer, -1);
        assert_eq!(decoded_from_frame.tachometer_abs, 9);
        assert_eq!(decoded_from_frame.fault, 7);
        assert!(!decoded_from_frame.is_healthy());
    }
}

#[test]
fn values_is_healthy_reflects_zero_fault_only() {
    let mut payload = VALUES_PAYLOAD;
    for fault in [0_u8, 1, 7, 255] {
        payload[53] = fault;
        let frame = seal_payload(&payload);
        let decoded = decode_values_frame(&frame).unwrap();
        assert_eq!(decoded.fault, fault);
        assert_eq!(decoded.is_healthy(), fault == 0);
    }
}

#[test]
fn values_frame_rejects_bad_crc_delimiter_truncation_and_wrong_command() {
    let frame = seal_payload(&VALUES_PAYLOAD);
    let len = frame.len();

    // Corrupted payload and CRC bytes.
    for index in [2, 20, len - 3, len - 2] {
        let mut corrupt = frame.clone();
        corrupt[index] ^= 0x01;
        assert_eq!(decode_values_frame(&corrupt), None);
        let mut decoder = ShortFrameDecoder::<128>::new();
        for &byte in &corrupt[..len - 1] {
            assert_eq!(decoder.push(byte), Ok(None));
        }
        assert_eq!(
            decoder.push(corrupt[len - 1]),
            Err(ShortFrameError::InvalidFrame)
        );
    }

    // Wrong trailing delimiter.
    for bad_end in [0x00_u8, 0x04, 0xff] {
        let mut bad = frame.clone();
        bad[len - 1] = bad_end;
        assert_eq!(decode_values_frame(&bad), None);
        let mut decoder = ShortFrameDecoder::<128>::new();
        for &byte in &bad[..len - 1] {
            assert_eq!(decoder.push(byte), Ok(None));
        }
        assert_eq!(decoder.push(bad_end), Err(ShortFrameError::InvalidFrame));
    }

    // Truncated frames.
    for cut in 0..len {
        assert_eq!(decode_values_frame(&frame[..cut]), None);
        let mut decoder = ShortFrameDecoder::<128>::new();
        for &byte in &frame[..cut] {
            assert_eq!(decoder.push(byte), Ok(None));
        }
    }

    // Missing end delimiter replaced by next frame's start byte recovers cleanly.
    let mut missing_end = frame.clone();
    missing_end[len - 1] = SHORT_FRAME_START;
    let mut decoder = ShortFrameDecoder::<128>::new();
    for &byte in &missing_end[..len - 1] {
        assert_eq!(decoder.push(byte), Ok(None));
    }
    assert_eq!(
        decoder.push(SHORT_FRAME_START),
        Err(ShortFrameError::InvalidFrame)
    );
    for &byte in &frame[1..len - 1] {
        assert_eq!(decoder.push(byte), Ok(None));
    }
    let recovered = decoder.push(frame[len - 1]).unwrap().unwrap();
    assert!(decode_values_frame(recovered).is_some());

    // Valid CRC frame carrying wrong command byte.
    for bad_cmd in [0_u8, 5, 50, 51, COMM_GET_IMU_DATA] {
        let mut payload = VALUES_PAYLOAD;
        payload[0] = bad_cmd;
        let bad_frame = seal_payload(&payload);
        assert!(parse_short_frame(&bad_frame).is_some());
        assert_eq!(decode_values_frame(&bad_frame), None);
    }
}

#[test]
fn values_rejects_nonpositive_voltage_and_duty_outside_1000() {
    let mut payload = VALUES_PAYLOAD;
    payload[53] = 0;

    for voltage in [i16::MIN, -100, -1, 0] {
        payload[27..29].copy_from_slice(&voltage.to_be_bytes());
        assert_eq!(decode_values(&payload), None);
        assert_eq!(decode_values_frame(&seal_payload(&payload)), None);
    }
    for voltage in [1_i16, 480, i16::MAX] {
        payload[27..29].copy_from_slice(&voltage.to_be_bytes());
        let decoded = decode_values_frame(&seal_payload(&payload)).unwrap();
        assert_eq!(decoded.decivolts, voltage);
        assert!(decoded.is_healthy());
    }

    payload[27..29].copy_from_slice(&504_i16.to_be_bytes());
    for bad_duty in [i16::MIN, -1001, 1001, i16::MAX] {
        payload[21..23].copy_from_slice(&bad_duty.to_be_bytes());
        assert_eq!(decode_values(&payload), None);
        assert_eq!(decode_values_frame(&seal_payload(&payload)), None);
    }
    for (duty, pct) in [
        (-1000_i16, 100_u8),
        (-999, 99),
        (-1, 0),
        (0, 0),
        (1, 0),
        (999, 99),
        (1000, 100),
    ] {
        payload[21..23].copy_from_slice(&duty.to_be_bytes());
        let decoded = decode_values_frame(&seal_payload(&payload)).unwrap();
        assert_eq!(decoded.duty_permille(), duty);
        assert_eq!(decoded.duty_percent(), pct);
    }
}

#[test]
fn imu_streams_with_optional_controller_ids_and_back_to_back_values() {
    let mut base = [0_u8; 11];
    base[..3].copy_from_slice(&IMU_ROLL_PITCH_REQUEST);
    base[3..7].copy_from_slice(&0xbf49_0fdb_u32.to_be_bytes()); // -pi/4 (-45 deg)
    base[7..11].copy_from_slice(&0x3fc9_0fdb_u32.to_be_bytes()); // +pi/2 (+90 deg)

    let mut with_zero = [0_u8; 12];
    with_zero[..11].copy_from_slice(&base);
    with_zero[11] = 0;

    let mut with_max = with_zero;
    with_max[11] = 255;

    let cases: [(&[u8], Option<u8>); 3] =
        [(&base, None), (&with_zero, Some(0)), (&with_max, Some(255))];
    let noise = [0xff_u8, 0x00, 0x03];

    for (payload, expected_id) in cases {
        let frame = seal_payload(payload);
        let mut wire = noise.to_vec();
        wire.extend_from_slice(&frame);

        let via_push = stream_push::<64>(&wire, true);
        let via_decoder = stream_decoder::<64>(&wire);
        assert_eq!(via_push, frame);
        assert_eq!(via_decoder, frame);

        let expected = ImuRollPitch {
            roll_degrees: -45,
            pitch_degrees: 90,
            controller_id: expected_id,
        };
        assert_eq!(
            decode_imu_roll_pitch(parse_short_frame(&via_push).unwrap()),
            Some(expected)
        );
        assert_eq!(decode_imu_roll_pitch_frame(&via_decoder), Some(expected));
    }

    // Back-to-back streaming: values frame immediately followed by IMU frame.
    let values_frame = seal_payload(&VALUES_PAYLOAD);
    let imu_frame = seal_payload(&with_zero);
    let mut decoder = ShortFrameDecoder::<128>::new();
    let mut got_values = None;
    let mut got_imu = None;
    for &byte in values_frame.iter().chain(imu_frame.iter()) {
        if let Some(frame) = decoder.push(byte).unwrap() {
            if got_values.is_none() {
                got_values = decode_values_frame(frame);
            } else {
                got_imu = decode_imu_roll_pitch_frame(frame);
            }
        }
    }
    assert!(got_values.is_some());
    assert_eq!(
        got_imu,
        Some(ImuRollPitch {
            roll_degrees: -45,
            pitch_degrees: 90,
            controller_id: Some(0),
        })
    );
}

#[test]
fn imu_frame_rejects_bad_crc_delimiter_truncation_header_and_extra_tail() {
    let mut payload = [0_u8; 11];
    payload[..3].copy_from_slice(&IMU_ROLL_PITCH_REQUEST);
    let frame = seal_payload(&payload);
    let len = frame.len();

    for index in [2, 6, len - 3, len - 2] {
        let mut corrupt = frame.clone();
        corrupt[index] ^= 0x80;
        assert_eq!(decode_imu_roll_pitch_frame(&corrupt), None);
    }

    let mut bad_end = frame.clone();
    bad_end[len - 1] = 0x04;
    assert_eq!(decode_imu_roll_pitch_frame(&bad_end), None);

    let mut bad_start = frame.clone();
    bad_start[0] = 0x03;
    assert_eq!(decode_imu_roll_pitch_frame(&bad_start), None);

    for cut in 0..len {
        assert_eq!(decode_imu_roll_pitch_frame(&frame[..cut]), None);
    }

    // Wrong command byte.
    for bad_cmd in [COMM_GET_VALUES, 50, 64, 66] {
        let mut bad = payload;
        bad[0] = bad_cmd;
        let sealed = seal_payload(&bad);
        assert!(parse_short_frame(&sealed).is_some());
        assert_eq!(decode_imu_roll_pitch_frame(&sealed), None);
    }

    // Wrong IMU channel mask.
    for bad_mask in [
        0x0000_u16,
        IMU_MASK_ROLL,
        IMU_MASK_PITCH,
        0x0004,
        0x0103,
        0xf1ff,
    ] {
        let mut bad = payload;
        bad[1..3].copy_from_slice(&bad_mask.to_be_bytes());
        let sealed = seal_payload(&bad);
        assert!(parse_short_frame(&sealed).is_some());
        assert_eq!(decode_imu_roll_pitch_frame(&sealed), None);
    }

    // Extra trailing byte beyond the single optional controller ID.
    let mut too_long = [0_u8; 13];
    too_long[..11].copy_from_slice(&payload);
    too_long[11] = 1;
    too_long[12] = 2;
    let sealed = seal_payload(&too_long);
    assert!(parse_short_frame(&sealed).is_some());
    assert_eq!(decode_imu_roll_pitch_frame(&sealed), None);
}

#[test]
fn imu_handles_subnormals_pi_bounds_nan_and_inf_in_both_channels() {
    let valid = [
        (0x0000_0000_u32, 0_i16), // +0.0
        (0x8000_0000, 0),         // -0.0
        (0x0000_0001, 0),         // smallest positive subnormal
        (0x8000_0001, 0),         // smallest negative subnormal
        (0x007f_ffff, 0),         // largest positive subnormal
        (0x807f_ffff, 0),         // largest negative subnormal
        (0x3b80_0000, 0),         // exponent 119 (< 1/128 rad)
        (0xbb80_0000, 0),         // negative exponent 119
        (0x4049_0fdb, 180),       // +pi
        (0xc049_0fdb, -180),      // -pi
        (0x4049_999a, 180),       // +3.15 rad (~180.48 deg, rounds to 180)
        (0xc049_999a, -180),      // -3.15 rad (~-180.48 deg, rounds to -180)
    ];
    for (bits, degrees) in valid {
        assert_eq!(radians_bits_to_degrees(bits), Some(degrees), "{bits:#x}");
        let mut payload = [0_u8; 11];
        payload[..3].copy_from_slice(&IMU_ROLL_PITCH_REQUEST);
        payload[3..7].copy_from_slice(&bits.to_be_bytes());
        payload[7..11].copy_from_slice(&bits.to_be_bytes());
        let decoded = decode_imu_roll_pitch_frame(&seal_payload(&payload)).unwrap();
        assert_eq!(decoded.roll_degrees, degrees);
        assert_eq!(decoded.pitch_degrees, degrees);
        assert_eq!(decoded.controller_id, None);
    }

    let invalid = [
        0x7fc0_0000_u32, // quiet NaN
        0xffc0_0000,     // negative quiet NaN
        0x7f80_0001,     // signaling NaN
        0xff80_0001,     // negative signaling NaN
        0x7f80_0000,     // +Inf
        0xff80_0000,     // -Inf
        0x404a_3d71,     // +3.16 rad (~181.05 deg, rounds above 180)
        0xc04a_3d71,     // -3.16 rad (~-181.05 deg, rounds below -180)
        0x4080_0000,     // +4.0 rad (exponent 129)
        0xc080_0000,     // -4.0 rad
        0x7f7f_ffff,     // +f32::MAX
        0xff7f_ffff,     // -f32::MAX
    ];
    for bits in invalid {
        assert_eq!(radians_bits_to_degrees(bits), None, "{bits:#x}");
        for offset in [3, 7] {
            let mut payload = [0_u8; 11];
            payload[..3].copy_from_slice(&IMU_ROLL_PITCH_REQUEST);
            payload[offset..offset + 4].copy_from_slice(&bits.to_be_bytes());
            assert_eq!(
                decode_imu_roll_pitch_frame(&seal_payload(&payload)),
                None,
                "offset {offset}, bits {bits:#x}"
            );
        }
    }
}
