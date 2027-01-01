use super::{
    FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN, FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN,
    SYSTEM_TICK_RATE_HZ, encode_float_out_boy_info_response_into, info_request_uses_v2_response,
    write_float_out_boy_realtime_data_ids_response,
};

fn encode_info(
    request_payload: &[u8],
    hardware_led_mode: u8,
    internal_leds_capable: bool,
    data_recorder_capable: bool,
    gnss_capable: bool,
) -> std::vec::Vec<u8> {
    let mut buf = [0_u8; FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN];
    let len = encode_float_out_boy_info_response_into(
        request_payload,
        hardware_led_mode,
        internal_leds_capable,
        data_recorder_capable,
        gnss_capable,
        &mut buf,
    )
    .expect("info response fits");
    buf[..len].to_vec()
}

#[test]
fn info_v2_response_matches_float_out_boy_qml_metadata() {
    let bytes = encode_info(&[2, 0], 0, false, false, false);

    // QML sends COMMAND_INFO version 2 at `ui.qml.in:693-697`; upstream
    // `cmd_info` replies with the v2 metadata layout at `third_party/float-out-boy/src/main.c:2108-2135`.
    assert_eq!(bytes.len(), 60);
    assert_eq!(&bytes[..4], &[101, 0, 2, 0]);
    assert_eq!(&bytes[4..17], b"Float Out Boy");
    assert_eq!(&bytes[24..27], &[0, 1, 0]);
    let description = include_str!(concat!(env!("OUT_DIR"), "/vescpkg/README.md"));
    let hash = u32::from_be_bytes(bytes[47..51].try_into().unwrap());
    assert!(description.contains(&format!("\n- Git Commit: #{hash:08x}\n")));
    assert!(description.contains(&format!("\n- Version: {}\n", env!("CARGO_PKG_VERSION"))));
    assert_eq!(
        u32::from_be_bytes([bytes[51], bytes[52], bytes[53], bytes[54]]),
        SYSTEM_TICK_RATE_HZ
    );
    assert_eq!(
        u32::from_be_bytes([bytes[55], bytes[56], bytes[57], bytes[58]]),
        0
    );
    assert_eq!(bytes[59], 0);
    let external = encode_info(&[2, 0], 2, false, false, false);
    assert_eq!(
        u32::from_be_bytes([external[55], external[56], external[57], external[58]]),
        3
    );
    let internal = encode_info(&[2, 0], 1, false, false, false);
    assert_eq!(
        u32::from_be_bytes([internal[55], internal[56], internal[57], internal[58]]),
        0
    );
    let operational_internal = encode_info(&[2, 0], 1, true, false, false);
    assert_eq!(
        u32::from_be_bytes([
            operational_internal[55],
            operational_internal[56],
            operational_internal[57],
            operational_internal[58],
        ]),
        1
    );
    assert_eq!(
        &encode_info(&[2, 0xa5], 0, false, false, false)[..4],
        &[101, 0, 2, 0xa5]
    );
}

#[test]
fn info_v1_response_matches_float_out_boy_legacy_shape_and_led_mapping() {
    assert_eq!(encode_info(&[], 1, false, false, false), &[101, 0, 1, 0, 1]);
    assert_eq!(
        encode_info(&[1], 2, false, false, false),
        &[101, 0, 1, 0, 3]
    );
    assert_eq!(
        encode_info(&[1], 3, false, false, false),
        &[101, 0, 1, 0, 3]
    );
}

#[test]
fn unknown_info_version_uses_v2_without_echoing_flags() {
    let bytes = encode_info(&[99, 0xff], 0, false, false, false);

    assert_eq!(&bytes[..4], &[101, 0, 2, 0]);
    assert_eq!(bytes.len(), FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN);
}

#[test]
fn info_version_selection_keeps_unknown_versions_on_lazy_v2_path() {
    assert!(!info_request_uses_v2_response(&[]));
    assert!(!info_request_uses_v2_response(&[1]));
    assert!(info_request_uses_v2_response(&[2]));
    assert!(info_request_uses_v2_response(&[99, 0xff]));
}

#[test]
fn info_v2_advertises_only_an_operational_recorder() {
    let bytes = encode_info(&[2, 0], 0, false, true, false);

    assert_eq!(
        u32::from_be_bytes([bytes[55], bytes[56], bytes[57], bytes[58]]),
        1 << 31
    );

    let gnss_bytes = encode_info(&[2, 0], 0, false, false, true);
    assert_eq!(
        u32::from_be_bytes([
            gnss_bytes[55],
            gnss_bytes[56],
            gnss_bytes[57],
            gnss_bytes[58],
        ]),
        1 << 2
    );
}

#[test]
fn metadata_encoders_reject_short_output_buffers() {
    for (version, width) in [(1, 5), (2, FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN)] {
        for available in 0..width {
            let mut buf = [0xaa; FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN];
            let result = encode_float_out_boy_info_response_into(
                &[version, 0],
                0,
                false,
                false,
                false,
                &mut buf[..available],
            );
            assert_eq!(
                result,
                Err(vesc_protocol::CursorError::new(available, width))
            );
            assert_eq!(buf, [0xaa; FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN]);
        }
    }
    let mut short_ids = [0_u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN - 1];
    assert!(write_float_out_boy_realtime_data_ids_response(&mut short_ids).is_err());
}

#[test]
fn realtime_data_ids_response_matches_float_out_boy_qml_metadata() {
    fn take_id_list<'a>(bytes: &'a [u8], index: &mut usize) -> std::vec::Vec<&'a str> {
        let count = bytes
            .get(*index)
            .copied()
            .map(usize::from)
            .expect("ID count byte");
        *index = index.saturating_add(1);

        (0..count)
            .map(|_| {
                let len = bytes
                    .get(*index)
                    .copied()
                    .map(usize::from)
                    .expect("ID length byte");
                *index = index.saturating_add(1);
                let end = index.saturating_add(len);
                let id = bytes.get(*index..end).expect("ID bytes");
                *index = end;
                core::str::from_utf8(id).expect("ID UTF-8")
            })
            .collect()
    }

    let mut bytes = [0_u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN];
    let len = write_float_out_boy_realtime_data_ids_response(&mut bytes).expect("ID list fits");
    assert_eq!(len, bytes.len());

    // QML asks for IDs at `ui.qml.in:704-705`;
    // upstream `cmd_realtime_data_ids` writes the counted string sets at
    // `third_party/float-out-boy/src/main.c:1876-1901`, using IDs from `third_party/float-out-boy/src/rt_data.h:38-66`.
    assert_eq!(bytes.len(), 386);
    assert_eq!(bytes.get(..2), Some(&[101, 32][..]));
    let mut index = 2;
    assert_eq!(
        take_id_list(&bytes, &mut index).as_slice(),
        &[
            "control.dt",
            "control.freq",
            "control.latency",
            "speed",
            "erpm",
            "current",
            "dir_current",
            "filt_current",
            "duty_cycle",
            "batt_voltage",
            "batt_current",
            "mosfet_temp",
            "motor_temp",
            "pitch",
            "balance_pitch",
            "roll",
            "adc_left",
            "adc_right",
            "remote.input",
        ]
    );
    assert_eq!(
        take_id_list(&bytes, &mut index).as_slice(),
        &[
            "setpoint",
            "atr.setpoint",
            "brake_tilt.setpoint",
            "torque_tilt.setpoint",
            "turn_tilt.setpoint",
            "remote.setpoint",
            "balance_current",
            "atr.accel_diff",
            "atr.speed_boost",
            "atr.transition_boost",
            "booster.torque",
        ]
    );
    assert_eq!(index, bytes.len());
}
