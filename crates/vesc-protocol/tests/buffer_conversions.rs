//! Conversion and canonical protocol-constant regression coverage.

use vesc_protocol::buffer::{
    decode_float16_bits, decode_float32_auto, float32_auto_bits, saturating_round_f32_to_i8,
    saturating_round_f32_to_i32, saturating_round_f32_to_u8, saturating_round_f32_to_u16,
    saturating_round_f32_to_u32,
};
use vesc_protocol::comm::*;
use vesc_protocol::{PACKET_START_16B, PACKET_START_24B};

#[test]
fn decodes_binary16_special_and_finite_values() {
    assert_eq!(decode_float16_bits(0x0000).to_bits(), 0x0000_0000);
    assert_eq!(decode_float16_bits(0x8000).to_bits(), 0x8000_0000);
    assert_eq!(decode_float16_bits(0x0001).to_bits(), 0x3380_0000);
    assert_eq!(decode_float16_bits(0x03ff).to_bits(), 0x387f_c000);
    assert_eq!(decode_float16_bits(0x3c00), 1.0);
    assert_eq!(decode_float16_bits(0xc000), -2.0);
    assert_eq!(decode_float16_bits(0x7c00), f32::INFINITY);
    assert_eq!(decode_float16_bits(0xfc00), f32::NEG_INFINITY);
    assert!(decode_float16_bits(0x7e00).is_nan());
}

#[test]
fn decodes_float32_auto_big_endian_bits() {
    assert_eq!(decode_float32_auto(1.25_f32.to_bits().to_be_bytes()), 1.25);
    assert_eq!(
        decode_float32_auto((-0.0_f32).to_bits().to_be_bytes()).to_bits(),
        0x8000_0000
    );
}

#[test]
fn encodes_float32_auto_bits_with_integer_edge_cases() {
    const THRESHOLD_BITS: u32 = 0x00a3_55e6;
    const CONST_EVAL_NAN: u32 = float32_auto_bits(f32::NAN);

    assert_eq!(CONST_EVAL_NAN, 0);
    assert_eq!(1.5e-38_f32.to_bits(), THRESHOLD_BITS);

    // Zeroes and subnormals (positive and negative) flush to +0.0 bits.
    for bits in [
        0x0000_0000, // +0.0
        0x8000_0000, // -0.0
        0x0000_0001, // smallest positive subnormal
        0x8000_0001, // smallest negative subnormal
        0x007f_ffff, // largest positive subnormal
        0x807f_ffff, // largest negative subnormal
        0x0080_0000, // +f32::MIN_POSITIVE (< 1.5e-38)
        0x8080_0000, // -f32::MIN_POSITIVE (|x| < 1.5e-38)
        THRESHOLD_BITS - 1,
        0x8000_0000 | (THRESHOLD_BITS - 1),
    ] {
        assert_eq!(
            float32_auto_bits(f32::from_bits(bits)),
            0,
            "expected flush to 0 for bits 0x{bits:08x}"
        );
    }

    // Threshold and normal finite values (positive and negative) round-trip verbatim.
    for bits in [
        THRESHOLD_BITS,
        0x8000_0000 | THRESHOLD_BITS,
        1.0_f32.to_bits(),
        (-1.0_f32).to_bits(),
        1.25_f32.to_bits(),
        (-42.5_f32).to_bits(),
        f32::MAX.to_bits(),
        (-f32::MAX).to_bits(),
    ] {
        assert_eq!(
            float32_auto_bits(f32::from_bits(bits)),
            bits,
            "expected verbatim bits for 0x{bits:08x}"
        );
    }

    // ±Inf clamps to ±f32::MAX.
    assert_eq!(float32_auto_bits(f32::INFINITY), f32::MAX.to_bits());
    assert_eq!(float32_auto_bits(f32::NEG_INFINITY), (-f32::MAX).to_bits());

    // Quiet and signaling NaNs (positive and negative) flush to 0.
    for bits in [
        f32::NAN.to_bits(),
        0x7fc0_0000, // +qNaN
        0xffc0_0000, // -qNaN
        0x7f80_0001, // +sNaN (min payload)
        0xff80_0001, // -sNaN (min payload)
        0x7fff_ffff, // +qNaN (max payload)
        0xffff_ffff, // -qNaN (max payload)
    ] {
        assert_eq!(
            float32_auto_bits(f32::from_bits(bits)),
            0,
            "expected flush to 0 for NaN bits 0x{bits:08x}"
        );
    }
}

#[test]
fn rounds_and_saturates_numeric_values() {
    assert_eq!(saturating_round_f32_to_u16(12.5), 13);
    assert_eq!(saturating_round_f32_to_u16(f32::INFINITY), u16::MAX);
    assert_eq!(saturating_round_f32_to_u16(f32::NAN), 0);
    assert_eq!(saturating_round_f32_to_u8(254.5), u8::MAX);
    assert_eq!(saturating_round_f32_to_u8(-1.0), 0);
    assert_eq!(saturating_round_f32_to_i8(-2.5), -3);
    assert_eq!(saturating_round_f32_to_i8(f32::INFINITY), i8::MAX);
    assert_eq!(saturating_round_f32_to_i32(12.5), 13);
    assert_eq!(saturating_round_f32_to_i32(f32::NEG_INFINITY), i32::MIN);
    assert_eq!(saturating_round_f32_to_u32(12.5), 13);
    assert_eq!(saturating_round_f32_to_u32(f32::INFINITY), u32::MAX);
}

#[test]
fn exports_packet_start_bytes() {
    assert_eq!(PACKET_START_16B, 3);
    assert_eq!(PACKET_START_24B, 4);
}

#[test]
fn exports_canonical_comm_command_ids() {
    let commands = [
        (COMM_FW_VERSION, 0),
        (COMM_GET_VALUES, 4),
        (COMM_SET_APPCONF, 16),
        (COMM_GET_APPCONF, 17),
        (COMM_GET_APPCONF_DEFAULT, 18),
        (COMM_TERMINAL_CMD, 20),
        (COMM_PRINT, 21),
        (COMM_REBOOT, 29),
        (COMM_FORWARD_CAN, 34),
        (COMM_CUSTOM_APP_DATA, 36),
        (COMM_GET_VALUES_SETUP_SELECTIVE, 51),
        (COMM_PING_CAN, 62),
        (COMM_GET_IMU_DATA, 65),
        (COMM_GET_CUSTOM_CONFIG, 93),
        (COMM_GET_QML_UI_APP, 118),
        (COMM_QMLUI_ERASE, 120),
        (COMM_QMLUI_WRITE, 121),
        (COMM_LISP_WRITE_CODE, 131),
        (COMM_LISP_ERASE_CODE, 132),
        (COMM_LISP_SET_RUNNING, 133),
        (COMM_LISP_GET_STATS, 134),
        (COMM_LISP_PRINT, 135),
        (COMM_LISP_REPL_CMD, 138),
        (COMM_SET_APPCONF_NO_STORE, 149),
    ];
    for (command, expected) in commands {
        assert_eq!(command, expected);
    }
}
