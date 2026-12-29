//! Zero-copy `ValuesView` and integer test-fixture encoder tests.

use vesc_protocol::comm::COMM_GET_VALUES;
use vesc_protocol::seal_short_frame;
use vesc_protocol::telemetry::{
    IMU_ROLL_PITCH_REQUEST_FRAME, VALUES_REQUEST_FRAME, decode_imu_roll_pitch, decode_values,
    decode_values_view, decode_values_view_frame, encode_imu_roll_pitch,
    encode_imu_roll_pitch_with_id,
};

fn seed_values_bytes() -> [u8; 54] {
    let mut bytes = [0u8; 54];
    bytes[0] = COMM_GET_VALUES;
    bytes[27..29].copy_from_slice(&1_i16.to_be_bytes());
    bytes
}

#[test]
fn values_encode_view_and_owned_round_trip() {
    let mut values = decode_values(&seed_values_bytes())
        .unwrap()
        .with_duty_permille(-751)
        .unwrap();
    values.fet_decicelsius = -10;
    values.motor_decicelsius = 305;
    values.motor_centiamps = 4_660;
    values.input_centiamps = -1_234;
    values.d_centiamps = 5;
    values.q_centiamps = -6;
    values.erpm = -1_500;
    values.decivolts = 800;
    values.amp_hours_1e4 = 12_345;
    values.amp_hours_charged_1e4 = 2_345;
    values.watt_hours_1e4 = 54_321;
    values.watt_hours_charged_1e4 = 6_789;
    values.tachometer = -42;
    values.tachometer_abs = 99;
    values.fault = 7;

    let base_bytes = values.encode();
    assert_eq!(base_bytes[0], COMM_GET_VALUES);
    let view = decode_values_view(&base_bytes).unwrap();
    assert_eq!(view.as_bytes(), &base_bytes);
    assert_eq!(view.fet_decicelsius(), -10);
    assert_eq!(view.motor_decicelsius(), 305);
    assert_eq!(view.motor_centiamps(), 4_660);
    assert_eq!(view.input_centiamps(), -1_234);
    assert_eq!(view.d_centiamps(), 5);
    assert_eq!(view.q_centiamps(), -6);
    assert_eq!(view.duty_permille(), -751);
    assert_eq!(view.duty_percent(), 75);
    assert_eq!(view.erpm(), -1_500);
    assert_eq!(view.decivolts(), 800);
    assert_eq!(view.amp_hours_1e4(), 12_345);
    assert_eq!(view.amp_hours_charged_1e4(), 2_345);
    assert_eq!(view.watt_hours_1e4(), 54_321);
    assert_eq!(view.watt_hours_charged_1e4(), 6_789);
    assert_eq!(view.tachometer(), -42);
    assert_eq!(view.tachometer_abs(), 99);
    assert_eq!(view.fault(), 7);
    assert!(!view.is_healthy());
    assert_eq!(Some(view.to_values()), decode_values(&base_bytes));
    assert_eq!(view.to_values().encode(), base_bytes);

    let mut frame = [0u8; 59];
    frame[2..56].copy_from_slice(&base_bytes);
    assert!(seal_short_frame(&mut frame));
    assert_eq!(decode_values_view_frame(&frame), Some(view));

    assert_eq!(VALUES_REQUEST_FRAME, [2, 1, 4, 0x40, 0x84, 3]);
    assert_eq!(
        IMU_ROLL_PITCH_REQUEST_FRAME,
        [2, 3, 65, 0, 3, 0x1a, 0xfe, 3]
    );
}

#[test]
fn values_view_rejects_invalid_and_with_duty_checks_bounds() {
    let mut bytes = seed_values_bytes();
    bytes[27..29].copy_from_slice(&500_i16.to_be_bytes());
    let base = decode_values(&bytes).unwrap();
    assert!(base.with_duty_permille(1000).is_some());
    assert!(base.with_duty_permille(-1000).is_some());
    assert!(base.with_duty_permille(1001).is_none());
    assert!(base.with_duty_permille(-1001).is_none());

    assert!(decode_values_view(&bytes[..53]).is_none());
    bytes[0] = 5;
    assert!(decode_values_view(&bytes).is_none());
    bytes[0] = COMM_GET_VALUES;
    bytes[27..29].copy_from_slice(&0_i16.to_be_bytes());
    assert!(decode_values_view(&bytes).is_none());
    bytes[27..29].copy_from_slice(&1_i16.to_be_bytes());
    bytes[21..23].copy_from_slice(&1001_i16.to_be_bytes());
    assert!(decode_values_view(&bytes).is_none());
}

#[test]
fn imu_fixture_encoders_round_trip_both_lengths() {
    let raw = encode_imu_roll_pitch(0xbf49_0fdb, 0x3fc9_0fdb);
    let parsed = decode_imu_roll_pitch(&raw).unwrap();
    assert_eq!(parsed.roll_degrees, -45);
    assert_eq!(parsed.pitch_degrees, 90);
    assert_eq!(parsed.controller_id, None);

    let with_id = encode_imu_roll_pitch_with_id(0x3f49_0fdb, 0xbfc9_0fdb, 42);
    let parsed_id = decode_imu_roll_pitch(&with_id).unwrap();
    assert_eq!(parsed_id.roll_degrees, 45);
    assert_eq!(parsed_id.pitch_degrees, -90);
    assert_eq!(parsed_id.controller_id, Some(42));
}
