//! Cross-layer synthetic conformance tests across VESC telemetry, short framing, and Refloat LCM poll codecs.
//!
//! Feeds identical synthetic riding, idle, faulted, inverted, handtest/relay,
//! and disabled scenarios through `vesc_protocol::telemetry`,
//! `vesc_protocol::short_frame`, and `refloat_protocol`'s LCM poll codecs to
//! verify wire framing, cross-layer telemetry agreement, and strict rejection
//! of truncated or malformed inputs.

use refloat_protocol::{
    Command, Decivolts, DecodeError, EncodeError, FootpadState, LcmBrightness, LcmExtension,
    LcmFlags, LcmMotion, LcmPollReply, LcmSample, MAX_LCM_POLL_FRAME, PACKAGE_ID, RefloatState,
    Relay, decode_lcm_poll_app_data, decode_lcm_poll_payload, encode_lcm_poll_app_data,
    encode_lcm_poll_reply, encode_lcm_poll_reply_frame_into,
};
use vesc_protocol::comm::{COMM_CUSTOM_APP_DATA, COMM_GET_IMU_DATA, COMM_GET_VALUES};
use vesc_protocol::short_frame::{
    SHORT_FRAME_END, SHORT_FRAME_OVERHEAD, SHORT_FRAME_START, parse_short_frame, seal_short_frame,
};
use vesc_protocol::telemetry::{IMU_ROLL_PITCH_REQUEST, decode_imu_roll_pitch, decode_values};

struct SyntheticState {
    name: &'static str,
    flags: LcmFlags,
    fault: u8,
    duty_permille: i16,
    pitch_deg: i16,
    roll_deg: i16,
    erpm: i16,
    input_amps: i16,
    decivolts: u16,
    brightness: Option<[u8; 3]>,
    relay: &'static [u8],
}

fn build_values_payload(s: &SyntheticState) -> [u8; 54] {
    let mut payload = [0_u8; 54];
    payload[0] = COMM_GET_VALUES;
    // fet_decicelsius = 32.5 C, motor_decicelsius = 41.0 C
    payload[1..3].copy_from_slice(&325_i16.to_be_bytes());
    payload[3..5].copy_from_slice(&410_i16.to_be_bytes());
    // motor_centiamps = 2x input_amps (synthetic), input_centiamps exact
    let input_ca = i32::from(s.input_amps) * 100;
    payload[5..9].copy_from_slice(&(input_ca * 2).to_be_bytes());
    payload[9..13].copy_from_slice(&input_ca.to_be_bytes());
    // d_centiamps = 0, q_centiamps = motor_centiamps
    payload[13..17].copy_from_slice(&0_i32.to_be_bytes());
    payload[17..21].copy_from_slice(&(input_ca * 2).to_be_bytes());
    payload[21..23].copy_from_slice(&s.duty_permille.to_be_bytes());
    payload[23..27].copy_from_slice(&i32::from(s.erpm).to_be_bytes());
    payload[27..29].copy_from_slice(&s.decivolts.cast_signed().to_be_bytes());
    // amp_hours, amp_hours_charged, watt_hours, watt_hours_charged, tach, tach_abs
    payload[29..33].copy_from_slice(&12_345_i32.to_be_bytes());
    payload[33..37].copy_from_slice(&2_500_i32.to_be_bytes());
    payload[37..41].copy_from_slice(&89_012_i32.to_be_bytes());
    payload[41..45].copy_from_slice(&15_000_i32.to_be_bytes());
    payload[45..49].copy_from_slice(&420_i32.to_be_bytes());
    payload[49..53].copy_from_slice(&420_i32.to_be_bytes());
    payload[53] = s.fault;
    payload
}

fn build_imu_payload(roll_deg: i16, pitch_deg: i16) -> [u8; 11] {
    let mut payload = [0_u8; 11];
    payload[0..3].copy_from_slice(&IMU_ROLL_PITCH_REQUEST);
    let roll_rad = f32::from(roll_deg).to_radians();
    let pitch_rad = f32::from(pitch_deg).to_radians();
    payload[3..7].copy_from_slice(&roll_rad.to_bits().to_be_bytes());
    payload[7..11].copy_from_slice(&pitch_rad.to_bits().to_be_bytes());
    payload
}

fn build_sample(s: &SyntheticState) -> LcmSample<'static> {
    let level = if s.flags.state.is_riding() {
        u8::try_from(s.duty_permille.unsigned_abs() / 10).unwrap()
    } else {
        u8::try_from(s.pitch_deg.unsigned_abs()).unwrap()
    };
    let extension = match s.brightness {
        None => LcmExtension::None,
        Some(rgb) => LcmExtension::Lighting {
            brightness: LcmBrightness::parse(rgb).unwrap(),
            relay: Relay::try_new(s.relay).unwrap(),
        },
    };
    LcmSample::try_new(
        s.flags,
        s.fault,
        level,
        s.erpm,
        s.input_amps,
        Decivolts::try_new(s.decivolts).unwrap(),
        extension,
    )
    .unwrap()
}

const COMMAND_LIKE_RELAY: [u8; 8] = [
    SHORT_FRAME_START,
    3,
    COMM_CUSTOM_APP_DATA,
    PACKAGE_ID,
    Command::LcmPoll.id(),
    0x3d,
    0xe0,
    SHORT_FRAME_END,
];

fn scenarios() -> [SyntheticState; 5] {
    [
        SyntheticState {
            name: "idle",
            flags: LcmFlags {
                state: RefloatState::FaultStartup,
                footpad: FootpadState::None,
                handtest: false,
            },
            fault: 0,
            duty_permille: 0,
            pitch_deg: 12,
            roll_deg: -2,
            erpm: 0,
            input_amps: 0,
            decivolts: 756,
            brightness: None,
            relay: &[],
        },
        SyntheticState {
            name: "riding_forward",
            flags: LcmFlags {
                state: RefloatState::Running,
                footpad: FootpadState::Both,
                handtest: false,
            },
            fault: 0,
            duty_permille: 420,
            pitch_deg: 1,
            roll_deg: 3,
            erpm: 1234,
            input_amps: 15,
            decivolts: 672,
            brightness: None,
            relay: &[],
        },
        SyntheticState {
            name: "riding_inverted",
            flags: LcmFlags {
                state: RefloatState::RunningUpsideDown,
                footpad: FootpadState::Both,
                handtest: false,
            },
            fault: 0,
            duty_permille: -680,
            pitch_deg: -2,
            roll_deg: 179,
            erpm: -1500,
            input_amps: -10,
            decivolts: 800,
            brightness: None,
            relay: &[],
        },
        SyntheticState {
            name: "faulted",
            flags: LcmFlags {
                state: RefloatState::FaultAnglePitch,
                footpad: FootpadState::None,
                handtest: false,
            },
            fault: 3,
            duty_permille: 0,
            pitch_deg: -82,
            roll_deg: 14,
            erpm: 0,
            input_amps: 0,
            decivolts: 504,
            brightness: None,
            relay: &[],
        },
        SyntheticState {
            name: "handtest_brightness_and_command_like_relay",
            flags: LcmFlags {
                state: RefloatState::Running,
                footpad: FootpadState::Left,
                handtest: true,
            },
            fault: 0,
            duty_permille: 180,
            pitch_deg: 0,
            roll_deg: 0,
            erpm: 320,
            input_amps: 2,
            decivolts: 780,
            brightness: Some([85, 20, 60]),
            // Mimics a nested framed COMM_CUSTOM_APP_DATA / COMMAND_LCM_POLL message.
            relay: &COMMAND_LIKE_RELAY,
        },
    ]
}

fn assert_scenario_conformance(scenario: &SyntheticState) {
    let name = scenario.name;

    // 1. Standard VESC telemetry payloads sealed via short_frame.
    let raw_values = build_values_payload(scenario);
    let mut values_frame = [0_u8; 54 + SHORT_FRAME_OVERHEAD];
    values_frame[2..56].copy_from_slice(&raw_values);
    assert!(seal_short_frame(&mut values_frame), "{name}: seal values");
    let parsed_values = parse_short_frame(&values_frame).expect("parse values frame");
    assert_eq!(parsed_values, &raw_values, "{name}: values wire bytes");
    let values = decode_values(parsed_values).expect("decode values");

    let raw_imu = build_imu_payload(scenario.roll_deg, scenario.pitch_deg);
    let mut imu_frame = [0_u8; 11 + SHORT_FRAME_OVERHEAD];
    imu_frame[2..13].copy_from_slice(&raw_imu);
    assert!(seal_short_frame(&mut imu_frame), "{name}: seal imu");
    let parsed_imu = parse_short_frame(&imu_frame).expect("parse imu frame");
    assert_eq!(parsed_imu, &raw_imu, "{name}: imu wire bytes");
    let imu = decode_imu_roll_pitch(parsed_imu).expect("decode imu");

    // Optional trailing controller ID byte on IMU response must decode cleanly.
    let mut imu_with_id = [0_u8; 12];
    imu_with_id[..11].copy_from_slice(&raw_imu);
    imu_with_id[11] = 42;
    let imu_id = decode_imu_roll_pitch(&imu_with_id).expect("decode imu with id");
    assert_eq!(imu_id.controller_id, Some(42), "{name}: controller_id");
    assert_eq!(imu_id.roll_degrees, imu.roll_degrees, "{name}: roll w/ id");
    assert_eq!(
        imu_id.pitch_degrees, imu.pitch_degrees,
        "{name}: pitch w/ id"
    );

    // 2. Refloat LCM poll reply across app_data, full VESC payload, and short frame.
    let sample = build_sample(scenario);
    let reply = LcmPollReply::Active(sample);

    let mut app_data = [0_u8; MAX_LCM_POLL_FRAME];
    let mut vesc_payload = [0_u8; MAX_LCM_POLL_FRAME];
    let mut lcm_frame = [0_u8; MAX_LCM_POLL_FRAME];
    let app_len = encode_lcm_poll_app_data(&reply, &mut app_data).unwrap();
    let vesc_len = encode_lcm_poll_reply(&reply, &mut vesc_payload).unwrap();
    let frame_len = encode_lcm_poll_reply_frame_into(&reply, &mut lcm_frame).unwrap();

    assert_eq!(app_len, reply.encoded_app_data_len(), "{name}: app len");
    assert_eq!(vesc_len, app_len + 1, "{name}: vesc len");
    assert_eq!(
        frame_len,
        vesc_len + SHORT_FRAME_OVERHEAD,
        "{name}: frame len"
    );

    // Byte-exact framing correspondence across layers.
    assert_eq!(lcm_frame[0], SHORT_FRAME_START, "{name}: start byte");
    assert_eq!(
        lcm_frame[1],
        u8::try_from(vesc_len).unwrap(),
        "{name}: length byte"
    );
    assert_eq!(
        lcm_frame[frame_len - 1],
        SHORT_FRAME_END,
        "{name}: end byte"
    );
    assert_eq!(
        parse_short_frame(&lcm_frame[..frame_len]),
        Some(&vesc_payload[..vesc_len]),
        "{name}: short_frame matches encode_lcm_poll_reply"
    );
    assert_eq!(
        vesc_payload[0], COMM_CUSTOM_APP_DATA,
        "{name}: COMM_CUSTOM_APP_DATA"
    );
    assert_eq!(
        &vesc_payload[1..vesc_len],
        &app_data[..app_len],
        "{name}: vesc payload wraps app_data verbatim"
    );

    // Cross-check seal_short_frame directly against encode_lcm_poll_reply_frame_into.
    let mut manual_frame = [0_u8; MAX_LCM_POLL_FRAME];
    manual_frame[2..2 + vesc_len].copy_from_slice(&vesc_payload[..vesc_len]);
    assert!(
        seal_short_frame(&mut manual_frame[..frame_len]),
        "{name}: manual seal"
    );
    assert_eq!(
        &manual_frame[..frame_len],
        &lcm_frame[..frame_len],
        "{name}: frame bytes identical"
    );

    // Decode round-trip through both app_data and full VESC payload entrypoints.
    assert_eq!(
        decode_lcm_poll_app_data(&app_data[..app_len]),
        Ok(reply),
        "{name}: decode app_data"
    );
    let LcmPollReply::Active(decoded) =
        decode_lcm_poll_payload(&vesc_payload[..vesc_len]).expect("decode full vesc payload")
    else {
        panic!("{name}: expected active reply");
    };
    assert_eq!(decoded, sample, "{name}: decoded sample");

    assert_telemetry_agreement(scenario, &values, imu, &decoded);
}

fn assert_telemetry_agreement(
    scenario: &SyntheticState,
    values: &vesc_protocol::telemetry::Values,
    imu: vesc_protocol::telemetry::ImuRollPitch,
    decoded: &LcmSample<'_>,
) {
    let name = scenario.name;
    assert_eq!(decoded.fault(), values.fault, "{name}: fault agreement");
    assert_eq!(
        i32::from(decoded.erpm()),
        values.erpm,
        "{name}: erpm agreement"
    );
    assert_eq!(
        i32::from(decoded.input_amps()) * 100,
        values.input_centiamps,
        "{name}: input amps agreement"
    );
    assert_eq!(
        decoded.decivolts(),
        values.decivolts.cast_unsigned(),
        "{name}: voltage agreement"
    );
    assert_eq!(
        decoded.flags().handtest,
        scenario.flags.handtest,
        "{name}: handtest flag"
    );
    assert_eq!(
        decoded.flags().footpad,
        scenario.flags.footpad,
        "{name}: footpad state"
    );
    assert_eq!(
        decoded.relay().as_bytes(),
        scenario.relay,
        "{name}: opaque relay preserved verbatim"
    );

    match decoded.motion() {
        LcmMotion::Riding { duty, inverted } => {
            assert!(scenario.flags.state.is_riding(), "{name}: expected riding");
            assert_eq!(duty, values.duty_percent(), "{name}: duty agreement");
            assert_eq!(
                inverted,
                scenario.flags.state == RefloatState::RunningUpsideDown,
                "{name}: inverted flag"
            );
        }
        LcmMotion::Parked { pitch } => {
            assert!(!scenario.flags.state.is_riding(), "{name}: expected parked");
            assert_eq!(
                u16::from(pitch),
                imu.pitch_degrees.unsigned_abs(),
                "{name}: parked pitch matches IMU degrees"
            );
        }
    }
    assert_eq!(
        imu.roll_degrees, scenario.roll_deg,
        "{name}: IMU roll degrees"
    );
}

#[test]
fn scenarios_agree_across_telemetry_short_frame_and_refloat_codecs() {
    for scenario in scenarios() {
        assert_scenario_conformance(&scenario);
    }
}

#[test]
fn disabled_poll_reply_matches_wire_fixture_across_layers() {
    let reply = LcmPollReply::Disabled;
    let expected_frame = [2, 3, 36, 101, 24, 0x3d, 0xe0, 3];

    let mut app_data = [0xaa; 8];
    let mut vesc_payload = [0xaa; 8];
    let mut frame = [0xaa; 16];

    assert_eq!(encode_lcm_poll_app_data(&reply, &mut app_data), Ok(2));
    assert_eq!(&app_data[..2], &[PACKAGE_ID, Command::LcmPoll.id()]);
    assert_eq!(encode_lcm_poll_reply(&reply, &mut vesc_payload), Ok(3));
    assert_eq!(
        &vesc_payload[..3],
        &[COMM_CUSTOM_APP_DATA, PACKAGE_ID, Command::LcmPoll.id()]
    );
    assert_eq!(encode_lcm_poll_reply_frame_into(&reply, &mut frame), Ok(8));
    assert_eq!(&frame[..8], &expected_frame);
    assert_eq!(
        parse_short_frame(&frame[..8]),
        Some(&vesc_payload[..3]),
        "disabled short frame payload"
    );
    assert_eq!(
        decode_lcm_poll_app_data(&app_data[..2]),
        Ok(LcmPollReply::Disabled)
    );
    assert_eq!(
        decode_lcm_poll_payload(&vesc_payload[..3]),
        Ok(LcmPollReply::Disabled)
    );
}

#[test]
fn malformed_and_truncated_inputs_are_strictly_rejected() {
    let base_scenario = &scenarios()[1];
    assert_malformed_framing_and_telemetry(base_scenario);
    assert_malformed_poll_app_data(base_scenario);
    assert_encode_capacity_safety();
}

fn assert_malformed_framing_and_telemetry(base_scenario: &SyntheticState) {
    // --- short_frame ---
    let mut tiny = [0_u8; 5];
    assert!(!seal_short_frame(&mut tiny));
    let mut too_big = [0_u8; 261];
    assert!(!seal_short_frame(&mut too_big));

    let valid_disabled = [2, 3, 36, 101, 24, 0x3d, 0xe0, 3];
    assert_eq!(parse_short_frame(&[]), None);
    assert_eq!(parse_short_frame(&valid_disabled[..7]), None);
    let mut bad_start = valid_disabled;
    bad_start[0] = 0x04;
    assert_eq!(parse_short_frame(&bad_start), None);
    let mut bad_end = valid_disabled;
    bad_end[7] = 0x00;
    assert_eq!(parse_short_frame(&bad_end), None);
    let mut bad_len = valid_disabled;
    bad_len[1] = 2;
    assert_eq!(parse_short_frame(&bad_len), None);
    let mut zero_len = [2, 0, 0, 0, 3];
    assert_eq!(parse_short_frame(&zero_len), None);
    zero_len[1] = 1;
    assert_eq!(parse_short_frame(&zero_len), None);
    let mut bad_crc = valid_disabled;
    bad_crc[5] ^= 0x01;
    assert_eq!(parse_short_frame(&bad_crc), None);

    // --- telemetry::decode_values ---
    let values = build_values_payload(base_scenario);
    assert_eq!(decode_values(&values[..53]), None);
    let mut wrong_cmd = values;
    wrong_cmd[0] = COMM_GET_IMU_DATA;
    assert_eq!(decode_values(&wrong_cmd), None);
    let mut duty_hi = values;
    duty_hi[21..23].copy_from_slice(&1001_i16.to_be_bytes());
    assert_eq!(decode_values(&duty_hi), None);
    let mut duty_lo = values;
    duty_lo[21..23].copy_from_slice(&(-1001_i16).to_be_bytes());
    assert_eq!(decode_values(&duty_lo), None);
    let mut zero_v = values;
    zero_v[27..29].copy_from_slice(&0_i16.to_be_bytes());
    assert_eq!(decode_values(&zero_v), None);
    let mut neg_v = values;
    neg_v[27..29].copy_from_slice(&(-10_i16).to_be_bytes());
    assert_eq!(decode_values(&neg_v), None);

    // --- telemetry::decode_imu_roll_pitch ---
    let imu = build_imu_payload(10, -20);
    assert_eq!(decode_imu_roll_pitch(&imu[..10]), None);
    let mut imu_long = [0_u8; 13];
    imu_long[..11].copy_from_slice(&imu);
    assert_eq!(decode_imu_roll_pitch(&imu_long), None);
    let mut imu_bad_mask = imu;
    imu_bad_mask[2] = 0x07;
    assert_eq!(decode_imu_roll_pitch(&imu_bad_mask), None);
    let mut imu_bad_cmd = imu;
    imu_bad_cmd[0] = COMM_GET_VALUES;
    assert_eq!(decode_imu_roll_pitch(&imu_bad_cmd), None);
    let mut imu_nan = imu;
    imu_nan[3..7].copy_from_slice(&f32::NAN.to_bits().to_be_bytes());
    assert_eq!(decode_imu_roll_pitch(&imu_nan), None);
    let mut imu_inf = imu;
    imu_inf[7..11].copy_from_slice(&f32::INFINITY.to_bits().to_be_bytes());
    assert_eq!(decode_imu_roll_pitch(&imu_inf), None);
    let mut imu_oob = imu;
    imu_oob[7..11].copy_from_slice(&3.5_f32.to_bits().to_be_bytes());
    assert_eq!(decode_imu_roll_pitch(&imu_oob), None);
}

fn assert_malformed_poll_app_data(base_scenario: &SyntheticState) {
    // --- refloat_protocol::decode_lcm_poll_app_data ---
    assert_eq!(decode_lcm_poll_app_data(&[]), Err(DecodeError::Header));
    assert_eq!(
        decode_lcm_poll_app_data(&[PACKAGE_ID]),
        Err(DecodeError::Header)
    );
    assert_eq!(
        decode_lcm_poll_app_data(&[PACKAGE_ID + 1, Command::LcmPoll.id()]),
        Err(DecodeError::Header)
    );
    assert_eq!(
        decode_lcm_poll_app_data(&[PACKAGE_ID, Command::ChargingState.id()]),
        Err(DecodeError::Header)
    );

    let mut valid_app = [0_u8; MAX_LCM_POLL_FRAME];
    let valid_len = encode_lcm_poll_app_data(
        &LcmPollReply::Active(build_sample(base_scenario)),
        &mut valid_app,
    )
    .unwrap();
    // Truncated body lengths 1..=8 must fail with Length.
    for body_len in 1..9 {
        assert_eq!(
            decode_lcm_poll_app_data(&valid_app[..2 + body_len]),
            Err(DecodeError::Length),
            "truncated body_len={body_len}"
        );
    }
    // Reserved flag bit 0x40.
    let mut reserved = valid_app;
    reserved[2] |= 0x40;
    assert_eq!(
        decode_lcm_poll_app_data(&reserved[..valid_len]),
        Err(DecodeError::InvalidFlags)
    );
    // Riding duty > 100.
    let mut bad_duty = valid_app;
    bad_duty[4] = 101;
    assert_eq!(
        decode_lcm_poll_app_data(&bad_duty[..valid_len]),
        Err(DecodeError::InvalidMotionLevel)
    );
    // Parked pitch > 180.
    let mut bad_pitch = valid_app;
    bad_pitch[2] = RefloatState::FaultStartup.id();
    bad_pitch[4] = 181;
    assert_eq!(
        decode_lcm_poll_app_data(&bad_pitch[..valid_len]),
        Err(DecodeError::InvalidMotionLevel)
    );
    // Non-positive voltage (0 and negative).
    for raw_v in [0_i16, -5] {
        let mut bad_v = valid_app;
        bad_v[9..11].copy_from_slice(&raw_v.to_be_bytes());
        assert_eq!(
            decode_lcm_poll_app_data(&bad_v[..valid_len]),
            Err(DecodeError::InvalidVoltage)
        );
    }
    // Truncated brightness tail (1 or 2 bytes after 9-byte telemetry).
    let mut with_tail = [0_u8; 2 + 9 + 3 + 65];
    with_tail[..11].copy_from_slice(&valid_app[..11]);
    assert_eq!(
        decode_lcm_poll_app_data(&with_tail[..12]),
        Err(DecodeError::Length)
    );
    assert_eq!(
        decode_lcm_poll_app_data(&with_tail[..13]),
        Err(DecodeError::Length)
    );
    // Brightness byte > 100.
    with_tail[11..14].copy_from_slice(&[50, 101, 50]);
    assert_eq!(
        decode_lcm_poll_app_data(&with_tail[..14]),
        Err(DecodeError::InvalidBrightness)
    );
    // Relay payload > 64 bytes.
    with_tail[11..14].copy_from_slice(&[50, 50, 50]);
    assert_eq!(
        decode_lcm_poll_app_data(&with_tail[..with_tail.len()]),
        Err(DecodeError::Length)
    );

    // --- encode capacity safety ---
}

fn assert_encode_capacity_safety() {
    let handtest_reply = LcmPollReply::Active(build_sample(&scenarios()[4]));
    let req_app = handtest_reply.encoded_app_data_len();
    let req_vesc = handtest_reply.encoded_len();
    let req_frame = handtest_reply.encoded_frame_len();
    let mut sentinel = [0x55_u8; MAX_LCM_POLL_FRAME];
    assert_eq!(
        encode_lcm_poll_app_data(&handtest_reply, &mut sentinel[..req_app - 1]),
        Err(EncodeError::BufferTooSmall {
            required: req_app,
            available: req_app - 1,
        })
    );
    assert!(sentinel.iter().all(|&b| b == 0x55));
    assert_eq!(
        encode_lcm_poll_reply(&handtest_reply, &mut sentinel[..req_vesc - 1]),
        Err(EncodeError::BufferTooSmall {
            required: req_vesc,
            available: req_vesc - 1,
        })
    );
    assert!(sentinel.iter().all(|&b| b == 0x55));
    assert_eq!(
        encode_lcm_poll_reply_frame_into(&handtest_reply, &mut sentinel[..req_frame - 1]),
        Err(EncodeError::BufferTooSmall {
            required: req_frame,
            available: req_frame - 1,
        })
    );
    assert!(sentinel.iter().all(|&b| b == 0x55));
}
