//! Integer-only battery `SoC` decoding tests (zero soft-float arithmetic).

use refloat_protocol::{
    DecodeError, LcmGetBattery, PACKAGE_ID, REALTIME_BATTERY_SOC_F16_REQUEST_FRAME,
    REALTIME_BATTERY_SOC_F32_REQUEST_FRAME, RealtimeRequest, RtControlFlags, RtMask1, RtMask2,
    decode_realtime_app_data,
};
use vesc_protocol::buffer::{
    UnitFractionBits, float16_auto_bits, unit_fraction_f16_bits_to_percent,
    unit_fraction_f16_bits_to_permille, unit_fraction_f32_bits_to_percent,
    unit_fraction_f32_bits_to_permille,
};
use vesc_protocol::parse_short_frame;

fn f16_to_f32(bits: u16) -> f32 {
    let sign = u32::from(bits >> 15) << 31;
    let exp = (bits >> 10) & 0x1f;
    let frac = u32::from(bits & 0x03ff);
    if exp == 0 {
        if frac == 0 {
            return f32::from_bits(sign);
        }
        let mut e = 113_u32;
        let mut m = frac;
        while (m & 0x0400) == 0 {
            m <<= 1;
            e -= 1;
        }
        f32::from_bits(sign | (e << 23) | ((m & 0x03ff) << 13))
    } else if exp == 0x1f {
        f32::from_bits(sign | 0x7f80_0000 | (frac << 13))
    } else {
        f32::from_bits(sign | ((u32::from(exp) + 112) << 23) | (frac << 13))
    }
}

#[test]
fn binary16_unit_fraction_matches_all_65536_bit_patterns() {
    for bits in u16::MIN..=u16::MAX {
        let f = f16_to_f32(bits);
        let pm = unit_fraction_f16_bits_to_permille(bits);
        let pc = unit_fraction_f16_bits_to_percent(bits);
        if !f.is_finite() || !(0.0..=1.0).contains(&f) {
            assert_eq!(pm, None, "bits={bits:#06x} f={f}");
            assert_eq!(pc, None, "bits={bits:#06x} f={f}");
        } else {
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "f is verified finite in 0.0..=1.0"
            )]
            let expected_permille = (f * 1000.0 + 0.5) as u16;
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "f is verified finite in 0.0..=1.0"
            )]
            let expected_percent = (f * 100.0 + 0.5) as u8;
            assert_eq!(
                pm,
                Some(expected_permille),
                "permille bits={bits:#06x} f={f}"
            );
            assert_eq!(pc, Some(expected_percent), "percent bits={bits:#06x} f={f}");
            assert_eq!(bits.to_permille(), pm);
            assert_eq!(bits.to_percent(), pc);
        }
    }
}

#[test]
fn binary32_unit_fraction_exact_steps_and_rejections() {
    for k in 0..=1000_u16 {
        let f = f32::from(k) / 1000.0;
        assert_eq!(unit_fraction_f32_bits_to_permille(f.to_bits()), Some(k));
        assert_eq!(f.to_bits().to_permille(), Some(k));
    }
    for k in 0..=100_u8 {
        let f = f32::from(k) / 100.0;
        assert_eq!(unit_fraction_f32_bits_to_percent(f.to_bits()), Some(k));
        assert_eq!(f.to_bits().to_percent(), Some(k));
    }
    // +0.0 and -0.0
    assert_eq!(unit_fraction_f32_bits_to_permille(0x0000_0000), Some(0));
    assert_eq!(unit_fraction_f32_bits_to_permille(0x8000_0000), Some(0));
    assert_eq!(unit_fraction_f32_bits_to_percent(0x8000_0000), Some(0));
    // Below 2^-11 rounds to 0
    assert_eq!(
        unit_fraction_f32_bits_to_permille(0.0001_f32.to_bits()),
        Some(0)
    );
    // Reject negative nonzero, > 1.0, Inf, NaN
    for bad in [
        -0.001_f32,
        -1.0,
        1.0001,
        2.0,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::NAN,
    ] {
        assert_eq!(
            unit_fraction_f32_bits_to_permille(bad.to_bits()),
            None,
            "bad={bad}"
        );
        assert_eq!(
            unit_fraction_f32_bits_to_percent(bad.to_bits()),
            None,
            "bad={bad}"
        );
    }
}

#[test]
fn presealed_soc_request_frames_round_trip() {
    let f16_payload = parse_short_frame(&REALTIME_BATTERY_SOC_F16_REQUEST_FRAME).unwrap();
    assert_eq!(
        RealtimeRequest::decode_vesc_payload(f16_payload),
        Ok(RealtimeRequest {
            control_flags: RtControlFlags::empty(),
            mask1: RtMask1::BATTERY_SOC,
            mask2: RtMask2::empty(),
        })
    );

    let f32_payload = parse_short_frame(&REALTIME_BATTERY_SOC_F32_REQUEST_FRAME).unwrap();
    assert_eq!(
        RealtimeRequest::decode_vesc_payload(f32_payload),
        Ok(RealtimeRequest {
            control_flags: RtControlFlags::USE_FLOAT32,
            mask1: RtMask1::BATTERY_SOC,
            mask2: RtMask2::empty(),
        })
    );
}

#[test]
fn realtime_header_decodes_soc_with_and_without_preceding_fields() {
    let mut app_f16 = [0u8; 17];
    app_f16[0] = PACKAGE_ID;
    app_f16[1] = 33;
    app_f16[2] = 0; // f16
    app_f16[3..7].copy_from_slice(&(RtMask1::SPEED | RtMask1::BATTERY_SOC).bits().to_be_bytes());
    app_f16[7..11].copy_from_slice(&0u32.to_be_bytes());
    app_f16[11..15].copy_from_slice(&123u32.to_be_bytes()); // timestamp
    // SPEED (skipped, 2 bytes)
    app_f16[15..17].copy_from_slice(&float16_auto_bits(20.0).to_be_bytes());
    assert_eq!(
        decode_realtime_app_data(&app_f16)
            .unwrap()
            .decode_battery_soc_percent(),
        Err(DecodeError::Length)
    );

    let mut full_f16 = Vec::from(app_f16);
    full_f16.extend_from_slice(&float16_auto_bits(0.75).to_be_bytes());
    let hdr = decode_realtime_app_data(&full_f16).unwrap();
    assert_eq!(hdr.decode_battery_soc_percent(), Ok(Some(75)));
    assert_eq!(hdr.decode_battery_soc_permille(), Ok(Some(750)));

    // Float32 mode with only BATTERY_SOC
    let mut app_f32 = [0u8; 19];
    app_f32[0] = PACKAGE_ID;
    app_f32[1] = 33;
    app_f32[2] = RtControlFlags::USE_FLOAT32.bits();
    app_f32[3..7].copy_from_slice(&RtMask1::BATTERY_SOC.bits().to_be_bytes());
    app_f32[7..11].copy_from_slice(&0u32.to_be_bytes());
    app_f32[11..15].copy_from_slice(&456u32.to_be_bytes());
    app_f32[15..19].copy_from_slice(&0.625_f32.to_bits().to_be_bytes());
    let hdr32 = decode_realtime_app_data(&app_f32).unwrap();
    assert_eq!(hdr32.decode_battery_soc_percent(), Ok(Some(63)));
    assert_eq!(hdr32.decode_battery_soc_permille(), Ok(Some(625)));

    // Out-of-range SoC fails closed with InvalidFlags
    app_f32[15..19].copy_from_slice(&1.2_f32.to_bits().to_be_bytes());
    assert_eq!(
        decode_realtime_app_data(&app_f32)
            .unwrap()
            .decode_battery_soc_percent(),
        Err(DecodeError::InvalidFlags)
    );

    // Unknown mask bit fails closed with InvalidFlags
    app_f32[3..7].copy_from_slice(&(RtMask1::BATTERY_SOC.bits() | (1 << 31)).to_be_bytes());
    assert_eq!(
        decode_realtime_app_data(&app_f32)
            .unwrap()
            .decode_battery_soc_percent(),
        Err(DecodeError::InvalidFlags)
    );
}

#[test]
fn lcm_get_battery_integer_decoders_handle_disabled_active_and_invalid() {
    assert_eq!(LcmGetBattery::decode_app_data_percent(&[101, 29]), Ok(None));
    assert_eq!(
        LcmGetBattery::decode_app_data_permille(&[101, 29]),
        Ok(None)
    );

    let mut active = [0u8; 6];
    let n = LcmGetBattery::Active(0.5)
        .encode_app_data(&mut active)
        .unwrap();
    assert_eq!(n, 6);
    assert_eq!(
        LcmGetBattery::decode_app_data_percent(&active),
        Ok(Some(50))
    );
    assert_eq!(
        LcmGetBattery::decode_app_data_permille(&active),
        Ok(Some(500))
    );

    let mut bad = [0u8; 6];
    LcmGetBattery::Active(-0.1)
        .encode_app_data(&mut bad)
        .unwrap();
    assert_eq!(
        LcmGetBattery::decode_app_data_percent(&bad),
        Err(DecodeError::InvalidFlags)
    );
    assert_eq!(
        LcmGetBattery::decode_app_data_percent(&[101, 29, 0]),
        Err(DecodeError::Length)
    );
    assert_eq!(
        LcmGetBattery::decode_app_data_percent(&[100, 29]),
        Err(DecodeError::Header)
    );
}
