//! Public telemetry fixtures independent of the SDK encoders.

use vesc_protocol::comm::COMM_GET_VALUES;
use vesc_protocol::seal_short_frame;
use vesc_protocol::telemetry::{
    IMU_ROLL_PITCH_REQUEST, IMU_ROLL_PITCH_REQUEST_FRAME, ImuRollPitch, VALUES_REQUEST_FRAME,
    Values, decode_imu_roll_pitch, decode_values, radians_bits_to_degrees,
};

#[test]
fn values_zero_and_default_encode_round_trip() {
    assert_eq!(Values::default(), Values::ZERO);
    let mut values = Values::ZERO.with_duty_permille(-250).unwrap();
    values.decivolts = 504;
    values.fault = 3;
    let encoded = values.encode();
    assert_eq!(decode_values(&encoded), Some(values));
    assert_eq!(values.duty_permille(), -250);
    assert_eq!(values.with_duty_permille(1001), None);
}

#[test]
fn request_payloads_seal_to_known_frames() {
    let mut values = [0, 0, COMM_GET_VALUES, 0, 0, 0];
    assert!(seal_short_frame(&mut values));
    assert_eq!(values, [2, 1, 4, 0x40, 0x84, 3]);
    assert_eq!(VALUES_REQUEST_FRAME, values);
    let [cmd, hi, lo] = IMU_ROLL_PITCH_REQUEST;
    let mut imu = [0, 0, cmd, hi, lo, 0, 0, 0];
    assert!(seal_short_frame(&mut imu));
    assert_eq!(imu, [2, 3, 65, 0, 3, 0x1a, 0xfe, 3]);
    assert_eq!(IMU_ROLL_PITCH_REQUEST_FRAME, imu);
}

const VALUES: [u8; 54] = [
    4, 0xff, 0xf6, 0x01, 0x2c, 0, 0, 0x12, 0x34, 0xff, 0xff, 0xfb, 0x2e, 0, 0, 0, 5, 0xff, 0xff,
    0xff, 0xfa, 0xfd, 0x11, 0xff, 0xff, 0xfa, 0x24, 0x03, 0x20, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3,
    0, 0, 0, 4, 0xff, 0xff, 0xff, 0xff, 0, 0, 0, 9, 7,
];

#[test]
fn values_prefix_keeps_signed_wire_units_and_ignores_extensions() {
    let v = decode_values(&VALUES).unwrap();
    assert_eq!((v.fet_decicelsius, v.motor_decicelsius), (-10, 300));
    assert_eq!((v.motor_centiamps, v.input_centiamps), (4660, -1234));
    assert_eq!((v.d_centiamps, v.q_centiamps), (5, -6));
    assert_eq!((v.duty_permille(), v.duty_percent()), (-751, 75));
    assert_eq!((v.erpm, v.decivolts, v.fault), (-1500, 800, 7));
    assert_eq!((v.amp_hours_1e4, v.amp_hours_charged_1e4), (1, 2));
    assert_eq!((v.watt_hours_1e4, v.watt_hours_charged_1e4), (3, 4));
    assert_eq!((v.tachometer, v.tachometer_abs), (-1, 9));
    let mut extended = VALUES.to_vec();
    extended.extend([0xff, 42]);
    assert_eq!(decode_values(&extended), Some(v));
    for len in 0..54 {
        assert_eq!(decode_values(&VALUES[..len]), None);
    }
    extended[0] = 50;
    assert_eq!(decode_values(&extended), None);
}

#[test]
fn values_checks_signed_limits_and_floors_duty_magnitude() {
    let mut bytes = VALUES;
    for duty in i16::MIN..=i16::MAX {
        bytes[21..23].copy_from_slice(&duty.to_be_bytes());
        let result = decode_values(&bytes);
        if duty.unsigned_abs() <= 1000 {
            let v = result.unwrap();
            assert_eq!(v.duty_permille(), duty);
            assert_eq!(u16::from(v.duty_percent()), duty.unsigned_abs() / 10);
        } else {
            assert!(result.is_none());
        }
    }
    bytes[21..23].fill(0);
    bytes[53] = 0;
    for voltage in [i16::MIN, -1, 0, 1, i16::MAX] {
        bytes[27..29].copy_from_slice(&voltage.to_be_bytes());
        assert_eq!(
            decode_values(&bytes).map(|v| (v.decivolts, v.fault)),
            (voltage > 0).then_some((voltage, 0))
        );
    }
}

#[test]
fn imu_requires_exact_mask_and_at_most_one_controller_byte() {
    let mut bytes = [
        65, 0, 3, 0xbf, 0x49, 0x0f, 0xdb, 0x3f, 0xc9, 0x0f, 0xdb, 255, 0,
    ];
    let sample = ImuRollPitch {
        roll_degrees: -45,
        pitch_degrees: 90,
        controller_id: None,
    };
    assert_eq!(decode_imu_roll_pitch(&bytes[..11]), Some(sample));
    assert_eq!(
        decode_imu_roll_pitch(&bytes[..12]),
        Some(ImuRollPitch {
            controller_id: Some(255),
            ..sample
        })
    );
    for len in (0..11).chain([13]) {
        assert_eq!(decode_imu_roll_pitch(&bytes[..len]), None);
    }
    for index in 0..3 {
        bytes[index] ^= 1;
        assert_eq!(decode_imu_roll_pitch(&bytes[..11]), None);
        bytes[index] ^= 1;
    }
    for offset in [3, 7] {
        for bits in [
            0x7fc0_0000_u32,
            0x7f80_0000,
            0xff80_0000,
            0x40c9_0fdb,
            0x7f7f_ffff,
        ] {
            let mut invalid = bytes;
            invalid[offset..offset + 4].copy_from_slice(&bits.to_be_bytes());
            assert_eq!(decode_imu_roll_pitch(&invalid[..12]), None);
        }
    }
}

#[test]
fn integer_angle_conversion_handles_both_signs_and_tiny_values() {
    for (bits, degrees) in [
        (0, 0),
        (1, 0),
        (0x0080_0000, 0),
        (0x3f49_0fdb, 45),
        (0x3fc9_0fdb, 90),
        (0x4049_0fdb, 180),
    ] {
        assert_eq!(radians_bits_to_degrees(bits), Some(degrees));
        assert_eq!(radians_bits_to_degrees(bits | 0x8000_0000), Some(-degrees));
    }
}
