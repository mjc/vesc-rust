//! Independent golden-byte, truncation, header-error, and edge-case tests for
//! `COMMAND_LCM_LIGHT_INFO` (`25`), `COMMAND_LCM_DEVICE_INFO` (`27`), and
//! `COMMAND_LCM_GET_BATTERY` (`29`) codecs.

use refloat_protocol::{
    DecodeError, EncodeError, LCM_DEVICE_INFO_APP_HEADER, LCM_DEVICE_INFO_HEADER,
    LCM_GET_BATTERY_APP_HEADER, LCM_GET_BATTERY_HEADER, LCM_LIGHT_INFO_APP_HEADER,
    LCM_LIGHT_INFO_HEADER, LcmBrightness, LcmDeviceInfo, LcmGetBattery, LcmLightInfo,
    MAX_LCM_NAME_LENGTH, encode_lcm_device_info_app_data, encode_lcm_get_battery_app_data,
    encode_lcm_light_info_app_data,
};

fn assert_short_buffers_unchanged<const N: usize>(
    required: usize,
    mut encode: impl FnMut(&mut [u8]) -> Result<usize, EncodeError>,
) {
    let mut buf = [0xaa; N];
    for available in 0..required {
        buf.fill(0xaa);
        assert_eq!(
            encode(&mut buf[..available]),
            Err(EncodeError::BufferTooSmall {
                required,
                available,
            })
        );
        assert_eq!(buf, [0xaa; N]);
    }
}

#[test]
fn light_info_callback_payload_and_frame_have_single_header() {
    assert_eq!(LCM_LIGHT_INFO_APP_HEADER, [101, 25]);
    assert_eq!(LCM_LIGHT_INFO_HEADER, [36, 101, 25]);

    let brightness = LcmBrightness::parse([50, 50, 20]).unwrap();
    let cases = [
        (
            LcmLightInfo::Disabled,
            &[101_u8, 25, 0][..],
            &[36_u8, 101, 25, 0][..],
        ),
        (
            LcmLightInfo::External { brightness },
            &[101_u8, 25, 3, 50, 50, 20][..],
            &[36_u8, 101, 25, 3, 50, 50, 20][..],
        ),
    ];

    for (info, expected_app, expected_vesc) in cases {
        assert_eq!(info.encoded_app_data_len(), expected_app.len());
        assert_eq!(info.encoded_len(), expected_vesc.len());
        assert_eq!(info.encoded_frame_len(), expected_vesc.len() + 5);

        assert_short_buffers_unchanged::<16>(expected_app.len(), |out| {
            encode_lcm_light_info_app_data(info, out)
        });
        assert_short_buffers_unchanged::<16>(expected_vesc.len(), |out| {
            info.encode_vesc_payload_into(out)
        });
        assert_short_buffers_unchanged::<16>(info.encoded_frame_len(), |out| {
            info.encode_frame_into(out)
        });

        let mut app = [0xaa; 16];
        assert_eq!(
            encode_lcm_light_info_app_data(info, &mut app),
            Ok(expected_app.len())
        );
        assert_eq!(&app[..expected_app.len()], expected_app);
        assert_eq!(app[expected_app.len()], 0xaa);
        assert_eq!(
            LcmLightInfo::decode_app_data(&app[..expected_app.len()]),
            Ok(info)
        );

        let mut vesc = [0xaa; 16];
        assert_eq!(
            info.encode_vesc_payload_into(&mut vesc),
            Ok(expected_vesc.len())
        );
        assert_eq!(&vesc[..expected_vesc.len()], expected_vesc);
        assert_eq!(vesc[expected_vesc.len()], 0xaa);
        assert_eq!(
            LcmLightInfo::decode_vesc_payload(&vesc[..expected_vesc.len()]),
            Ok(info)
        );

        let mut frame = [0xaa; 16];
        let flen = info.encode_frame_into(&mut frame).unwrap();
        assert_eq!(flen, info.encoded_frame_len());
        let parsed = vesc_protocol::parse_short_frame(&frame[..flen]).unwrap();
        assert_eq!(parsed, expected_vesc);
        assert_eq!(LcmLightInfo::decode_vesc_payload(parsed), Ok(info));
    }
}

#[test]
fn light_info_accepts_padded_body_and_rejects_bad_headers_or_values() {
    let expected = LcmLightInfo::External {
        brightness: LcmBrightness::parse([50, 50, 20]).unwrap(),
    };
    assert_eq!(
        LcmLightInfo::decode_app_data(&[101, 25, 3, 50, 50, 20, 0, 0, 0, 0, 0, 0]),
        Ok(expected)
    );
    assert_eq!(LcmLightInfo::decode_body(&[]), Err(DecodeError::Length));
    for len in 1..4 {
        let raw = [3, 10, 20, 30];
        assert_eq!(
            LcmLightInfo::decode_body(&raw[..len]),
            Err(DecodeError::Length)
        );
    }
    assert_eq!(
        LcmLightInfo::decode_body(&[3, 101, 0, 0]),
        Err(DecodeError::InvalidBrightness)
    );
    assert_eq!(
        LcmLightInfo::decode_body(&[2, 0, 0, 0]),
        Err(DecodeError::UnsupportedVersion)
    );
    for bad in [&[][..], &[101][..], &[100, 25, 0][..], &[101, 24, 0][..]] {
        assert_eq!(LcmLightInfo::decode_app_data(bad), Err(DecodeError::Header));
    }
    for bad in [
        &[][..],
        &[36, 101][..],
        &[35, 101, 25, 0][..],
        &[36, 100, 25, 0][..],
        &[36, 101, 27, 0][..],
    ] {
        assert_eq!(
            LcmLightInfo::decode_vesc_payload(bad),
            Err(DecodeError::Header)
        );
    }
}

#[test]
fn device_info_callback_payload_and_frame_round_trip() {
    assert_eq!(LCM_DEVICE_INFO_APP_HEADER, [101, 27]);
    assert_eq!(LCM_DEVICE_INFO_HEADER, [36, 101, 27]);

    let max_name = [b'A'; MAX_LCM_NAME_LENGTH - 1];
    let mut max_expected_app = [0_u8; 2 + MAX_LCM_NAME_LENGTH];
    max_expected_app[..2].copy_from_slice(&[101, 27]);
    max_expected_app[2..2 + max_name.len()].copy_from_slice(&max_name);
    max_expected_app[2 + max_name.len()] = 0;

    let mut max_expected_vesc = [0_u8; 3 + MAX_LCM_NAME_LENGTH];
    max_expected_vesc[0] = 36;
    max_expected_vesc[1..].copy_from_slice(&max_expected_app);

    let cases = [
        (
            LcmDeviceInfo { name_bytes: b"" },
            b"".as_slice(),
            &[101_u8, 27][..],
            &[36_u8, 101, 27][..],
        ),
        (
            LcmDeviceInfo {
                name_bytes: b"Ref\0ignored",
            },
            b"Ref".as_slice(),
            &[101_u8, 27, b'R', b'e', b'f', 0][..],
            &[36_u8, 101, 27, b'R', b'e', b'f', 0][..],
        ),
        (
            LcmDeviceInfo {
                name_bytes: b"\0ignored",
            },
            b"".as_slice(),
            &[101_u8, 27][..],
            &[36_u8, 101, 27][..],
        ),
        (
            LcmDeviceInfo {
                name_bytes: &max_name,
            },
            max_name.as_slice(),
            &max_expected_app[..],
            &max_expected_vesc[..],
        ),
    ];

    for (info, decoded_name, expected_app, expected_vesc) in cases {
        assert_short_buffers_unchanged::<32>(expected_app.len(), |out| {
            encode_lcm_device_info_app_data(info, out)
        });
        assert_short_buffers_unchanged::<32>(expected_vesc.len(), |out| {
            info.encode_vesc_payload_into(out)
        });
        assert_short_buffers_unchanged::<32>(expected_vesc.len() + 5, |out| {
            info.encode_frame_into(out)
        });

        let mut app = [0xaa; 32];
        assert_eq!(
            encode_lcm_device_info_app_data(info, &mut app),
            Ok(expected_app.len())
        );
        assert_eq!(&app[..expected_app.len()], expected_app);
        assert_eq!(app[expected_app.len()], 0xaa);
        assert_eq!(
            LcmDeviceInfo::decode_app_data(&app[..expected_app.len()])
                .unwrap()
                .name_bytes,
            decoded_name
        );

        let mut vesc = [0xaa; 32];
        assert_eq!(
            info.encode_vesc_payload_into(&mut vesc),
            Ok(expected_vesc.len())
        );
        assert_eq!(&vesc[..expected_vesc.len()], expected_vesc);
        assert_eq!(vesc[expected_vesc.len()], 0xaa);
        assert_eq!(
            LcmDeviceInfo::decode_vesc_payload(&vesc[..expected_vesc.len()])
                .unwrap()
                .name_bytes,
            decoded_name
        );

        let mut frame = [0xaa; 32];
        let flen = info.encode_frame_into(&mut frame).unwrap();
        let parsed = vesc_protocol::parse_short_frame(&frame[..flen]).unwrap();
        assert_eq!(parsed, expected_vesc);
        assert_eq!(
            LcmDeviceInfo::decode_vesc_payload(parsed)
                .unwrap()
                .name_bytes,
            decoded_name
        );
    }
}

#[test]
fn device_info_rejects_unterminatable_name_and_bad_headers() {
    let overlong = LcmDeviceInfo {
        name_bytes: &[b'X'; MAX_LCM_NAME_LENGTH],
    };
    let mut buf = [0xaa; 32];
    assert_eq!(
        overlong.encode_body_into(&mut buf),
        Err(EncodeError::InvalidName)
    );
    assert_eq!(
        encode_lcm_device_info_app_data(overlong, &mut buf),
        Err(EncodeError::InvalidName)
    );
    assert_eq!(
        overlong.encode_vesc_payload_into(&mut buf),
        Err(EncodeError::InvalidName)
    );
    assert_eq!(
        overlong.encode_frame_into(&mut buf),
        Err(EncodeError::InvalidName)
    );
    assert_eq!(buf, [0xaa; 32]);

    // A 20-byte slice with a NUL inside the buffer fits after trimming.
    let mut nul_at_end = [b'Z'; MAX_LCM_NAME_LENGTH];
    nul_at_end[MAX_LCM_NAME_LENGTH - 1] = 0;
    let info = LcmDeviceInfo {
        name_bytes: &nul_at_end,
    };
    assert_eq!(info.encode_body_into(&mut buf), Ok(MAX_LCM_NAME_LENGTH));
    assert_eq!(&buf[..MAX_LCM_NAME_LENGTH], &nul_at_end);

    for bad in [&[][..], &[101][..], &[100, 27][..], &[101, 25][..]] {
        assert_eq!(
            LcmDeviceInfo::decode_app_data(bad),
            Err(DecodeError::Header)
        );
    }
    for bad in [
        &[][..],
        &[36, 101][..],
        &[35, 101, 27][..],
        &[36, 100, 27][..],
        &[36, 101, 29][..],
    ] {
        assert_eq!(
            LcmDeviceInfo::decode_vesc_payload(bad),
            Err(DecodeError::Header)
        );
    }
}

#[test]
fn get_battery_golden_bytes_and_edges() {
    assert_eq!(LCM_GET_BATTERY_APP_HEADER, [101, 29]);
    assert_eq!(LCM_GET_BATTERY_HEADER, [36, 101, 29]);

    let cases = [
        (
            LcmGetBattery::Disabled,
            &[101_u8, 29][..],
            &[36_u8, 101, 29][..],
        ),
        (
            LcmGetBattery::Active(0.0),
            &[101_u8, 29, 0, 0, 0, 0][..],
            &[36_u8, 101, 29, 0, 0, 0, 0][..],
        ),
        (
            LcmGetBattery::Active(0.5),
            &[101_u8, 29, 0x3f, 0, 0, 0][..],
            &[36_u8, 101, 29, 0x3f, 0, 0, 0][..],
        ),
        (
            LcmGetBattery::Active(1.0),
            &[101_u8, 29, 0x3f, 0x80, 0, 0][..],
            &[36_u8, 101, 29, 0x3f, 0x80, 0, 0][..],
        ),
    ];

    for (reply, expected_app, expected_vesc) in cases {
        assert_eq!(reply.encoded_app_data_len(), expected_app.len());
        assert_eq!(reply.encoded_len(), expected_vesc.len());
        assert_eq!(reply.encoded_frame_len(), expected_vesc.len() + 5);

        assert_short_buffers_unchanged::<16>(expected_app.len(), |out| {
            encode_lcm_get_battery_app_data(reply, out)
        });
        assert_short_buffers_unchanged::<16>(expected_vesc.len(), |out| {
            reply.encode_vesc_payload(out)
        });
        assert_short_buffers_unchanged::<16>(reply.encoded_frame_len(), |out| {
            reply.encode_frame_into(out)
        });

        let mut app = [0xaa; 16];
        assert_eq!(
            encode_lcm_get_battery_app_data(reply, &mut app),
            Ok(expected_app.len())
        );
        assert_eq!(&app[..expected_app.len()], expected_app);
        assert_eq!(app[expected_app.len()], 0xaa);
        assert_eq!(
            LcmGetBattery::decode_app_data(&app[..expected_app.len()]),
            Ok(reply)
        );

        let mut vesc = [0xaa; 16];
        assert_eq!(
            reply.encode_vesc_payload(&mut vesc),
            Ok(expected_vesc.len())
        );
        assert_eq!(&vesc[..expected_vesc.len()], expected_vesc);
        assert_eq!(vesc[expected_vesc.len()], 0xaa);
        assert_eq!(
            LcmGetBattery::decode_vesc_payload(&vesc[..expected_vesc.len()]),
            Ok(reply)
        );

        let mut frame = [0xaa; 16];
        let flen = reply.encode_frame_into(&mut frame).unwrap();
        let parsed = vesc_protocol::parse_short_frame(&frame[..flen]).unwrap();
        assert_eq!(parsed, expected_vesc);
        assert_eq!(LcmGetBattery::decode_vesc_payload(parsed), Ok(reply));
    }

    // Negative zero and subnormal values flush to canonical +0.0 bits via float32_auto_bits.
    for tiny in [-0.0_f32, 1.0e-40_f32] {
        let mut app = [0_u8; 6];
        assert_eq!(LcmGetBattery::Active(tiny).encode_app_data(&mut app), Ok(6));
        assert_eq!(app, [101, 29, 0, 0, 0, 0]);
    }

    // Truncated and overlong bodies are rejected.
    for bad in [
        &[0_u8][..],
        &[0, 0][..],
        &[0, 0, 0][..],
        &[0, 0, 0, 0, 0][..],
    ] {
        assert_eq!(LcmGetBattery::decode_body(bad), Err(DecodeError::Length));
    }
    for bad in [&[][..], &[101][..], &[100, 29][..], &[101, 24][..]] {
        assert_eq!(
            LcmGetBattery::decode_app_data(bad),
            Err(DecodeError::Header)
        );
    }
    for bad in [
        &[][..],
        &[36, 101][..],
        &[35, 101, 29][..],
        &[36, 100, 29][..],
        &[36, 101, 27][..],
    ] {
        assert_eq!(
            LcmGetBattery::decode_vesc_payload(bad),
            Err(DecodeError::Header)
        );
    }
}
