use crate::package::RideData;
use crate::package::test_support::ReplyTelemetry;
use crate::package::test_support::sample_all_data_payloads;
use crate::protocol::{
    FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeSelectedRequest,
    FloatOutBoyRealtimeTail, encode_float_out_boy_get_realtime_data_response_into,
    encode_float_out_boy_realtime_data_response_into,
    encode_float_out_boy_realtime_selected_response_into, realtime_value,
};
use vescpkg_rs::{
    Angle, FirmwareFaultWireCode, GnssSnapshot, SampleRate, SignedRatio, Speed, SystemInstant,
    VehicleSpeed, VescSeconds,
};

const REALTIME_DATA_CAPACITY: usize = 85;

fn live_values(
    remote: SignedRatio,
    period: f32,
    frequency: f32,
    transition_boost: f32,
) -> FloatOutBoyRealtimeLiveValues {
    FloatOutBoyRealtimeLiveValues::new(
        VescSeconds::from_seconds(period),
        SampleRate::from_hertz(frequency),
        0.0,
        remote,
        0.0,
        0.0,
        transition_boost,
    )
}

#[inline(never)]
fn sample_gnss_snapshot() -> vescpkg_rs::GnssSnapshot {
    static SNAPSHOT: std::sync::OnceLock<vescpkg_rs::GnssSnapshot> = std::sync::OnceLock::new();
    *SNAPSHOT.get_or_init(|| {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        firmware.gnss().snapshot().expect("GNSS snapshot")
    })
}

fn encode_selected(
    request: FloatOutBoyRealtimeSelectedRequest,
    payloads: &RideData,
    telemetry: ReplyTelemetry,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
    gnss: Option<GnssSnapshot>,
) -> std::vec::Vec<u8> {
    let mut buf = [0_u8; FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY];
    let selected = request
        .with_gnss(|| gnss)
        .expect("selected GNSS fields have a sample");
    let firmware = telemetry.firmware(payloads);
    let len = encode_float_out_boy_realtime_selected_response_into(
        &selected,
        header.timestamp(),
        header.data_recorder(),
        Some((payloads, header)),
        firmware.telemetry(),
        &live,
        &mut buf,
    )
    .expect("selected realtime fits");
    buf[..len].to_vec()
}

fn encode_realtime_data_with_runtime(
    payloads: &RideData,
    header: FloatOutBoyRealtimeDataHeader,
    tail: FloatOutBoyRealtimeTail,
    live: FloatOutBoyRealtimeLiveValues,
) -> std::vec::Vec<u8> {
    let mut buf = [0_u8; REALTIME_DATA_CAPACITY];
    let firmware = ReplyTelemetry::default().firmware(payloads);
    let len = encode_float_out_boy_realtime_data_response_into(
        payloads,
        header,
        tail,
        &live,
        firmware.telemetry(),
        &mut buf,
    )
    .expect("realtime data fits");
    buf[..len].to_vec()
}

fn selected_request(flags: u8, mask1: u32, mask2: u32) -> FloatOutBoyRealtimeSelectedRequest {
    let mut payload = [0; 9];
    payload[0] = flags;
    payload[1..5].copy_from_slice(&mask1.to_be_bytes());
    payload[5..].copy_from_slice(&mask2.to_be_bytes());
    FloatOutBoyRealtimeSelectedRequest::parse(&payload).expect("selected request")
}

fn selected_header(payloads: &RideData) -> FloatOutBoyRealtimeDataHeader {
    FloatOutBoyRealtimeDataHeader::new(
        SystemInstant::from_ticks(0x0102_0304),
        payloads.ride_state(),
        payloads.footpad().state(),
        payloads.beep_reason(),
    )
}

fn selected_live_values() -> FloatOutBoyRealtimeLiveValues {
    live_values(SignedRatio::from_ratio_const(0.5), 0.004, 250.0, 1.0)
}

fn encode_float_out_boy_get_realtime_data_response(payloads: &RideData) -> [u8; 72] {
    let mut buf = [0_u8; 72];
    let len = encode_float_out_boy_get_realtime_data_response_into(
        payloads,
        SignedRatio::from_ratio_const(0.0),
        0.0,
        &mut buf,
    )
    .expect("legacy realtime fits");
    assert_eq!(len, 72);
    buf
}

fn encode_float_out_boy_realtime_data_response(
    payloads: &RideData,
    timestamp: SystemInstant,
) -> std::vec::Vec<u8> {
    encode_realtime_data_with_runtime(
        payloads,
        FloatOutBoyRealtimeDataHeader::new(
            timestamp,
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        ),
        FloatOutBoyRealtimeTail::new(0, FirmwareFaultWireCode::from_wire_code(0)),
        live_values(SignedRatio::from_ratio_const(0.0), 0.002, 500.0, 1.0),
    )
}

fn sample_payloads_with_speed(meters_per_second: f32) -> RideData {
    sample_all_data_payloads().with_vehicle_speed(VehicleSpeed::new(Speed::from_meters_per_second(
        meters_per_second,
    )))
}

#[test]
fn app_data_processes_legacy_get_rtdata_like_float_out_boy() {
    let bytes = encode_float_out_boy_get_realtime_data_response(&sample_all_data_payloads());

    // Upstream dispatches `COMMAND_GET_RTDATA` at `third_party/float-out-boy/src/main.c:2162-2164`;
    // `send_realtime_data` writes this 72-byte response at
    // `third_party/float-out-boy/src/main.c:1267-1310`.
    assert_eq!(bytes.len(), 72);
    assert_eq!(&bytes[..2], &[101, 1]);
    assert_f32_be(&bytes, 2, 9.0);
    assert_f32_be(&bytes, 6, Angle::from_radians(1.2).as_degrees());
    assert_f32_be(&bytes, 10, Angle::from_radians(-0.5).as_degrees());
    assert_eq!(bytes[14], 0x21);
    assert_eq!(bytes[15], 0x12);
    assert_f32_be(&bytes, 16, 0.60);
    assert_f32_be(&bytes, 20, 0.40);
    assert_f32_be(&bytes, 24, 1.0);
    assert_f32_be(&bytes, 32, -1.0);
    assert_f32_be(&bytes, 44, 3.0);
    assert_f32_be(&bytes, 48, Angle::from_radians(2.3).as_degrees());
    assert_f32_be(&bytes, 52, 5.0);
    assert_f32_be(&bytes, 56, 0.0);
    assert_f32_be(&bytes, 60, 4.0);
    assert_f32_be(&bytes, 64, 5.0);
    assert_f32_be(&bytes, 68, 0.0);
}

#[test]
fn booster_telemetry_reports_newton_meters_separately_from_motor_current() {
    let payloads = sample_all_data_payloads();
    let remote = SignedRatio::from_ratio_const(0.0);

    assert_f32_eq!(payloads.booster_torque().as_newton_meters(), 4.0);
    assert_f32_eq!(payloads.motor_current().current().as_amps(), 5.0);
    assert_f32_eq!(
        realtime_value(
            &payloads,
            FloatOutBoyRealtimeDataItem::BoosterTorque,
            &live_values(remote, 0.002, 500.0, 1.0),
            ReplyTelemetry::default().firmware(&payloads).telemetry(),
        ),
        4.0,
    );
    let legacy = encode_float_out_boy_get_realtime_data_response(&payloads);
    assert_f32_be(&legacy, 60, 4.0);
}

#[test]
fn internal_realtime_reserves_each_packet_before_writing() {
    use crate::protocol::{
        FloatOutBoyChargingState::{Charging, NotCharging},
        FloatOutBoyRunState::{Running, Startup},
    };
    let live = selected_live_values();
    let firmware = crate::package::test_support::sample_reply_telemetry()
        .firmware(&sample_all_data_payloads());
    let tail = FloatOutBoyRealtimeTail::new(0x1234_5678, FirmwareFaultWireCode::from_wire_code(3));
    for (run, charge, mask, len) in [
        (Startup, NotCharging, 4, 59),
        (Running, NotCharging, 5, 81),
        (Startup, Charging, 6, 63),
        (Running, Charging, 7, 85),
    ] {
        let ride = sample_all_data_payloads();
        let state = ride.ride_state().with_run_state(run).with_charging(charge);
        let ride = ride.with_ride_state(state);
        let header = selected_header(&ride);
        let mut buf = [0xaa; REALTIME_DATA_CAPACITY];
        for capacity in 0..len {
            let result = encode_float_out_boy_realtime_data_response_into(
                &ride,
                header,
                tail,
                &live,
                firmware.telemetry(),
                &mut buf[..capacity],
            );
            assert_eq!(result, Err(vesc_protocol::CursorError::new(capacity, len)));
            assert_eq!(buf, [0xaa; REALTIME_DATA_CAPACITY]);
        }
        assert_eq!(
            encode_float_out_boy_realtime_data_response_into(
                &ride,
                header,
                tail,
                &live,
                firmware.telemetry(),
                &mut buf[..len]
            ),
            Ok(len)
        );
        assert_eq!(buf[2], mask);
        let mut values = Vec::new();
        for item in super::FLOAT_OUT_BOY_REALTIME_DATA_ITEMS {
            values.push(realtime_value(&ride, item, &live, firmware.telemetry()));
        }
        if run == Running {
            for item in super::FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS {
                values.push(realtime_value(&ride, item, &live, firmware.telemetry()));
            }
        }
        if charge == Charging {
            values.push(ride.charging_current().current().as_amps());
            values.push(ride.charging_voltage().voltage().as_volts());
        }
        let expected: Vec<_> = values
            .into_iter()
            .flat_map(|value| vesc_protocol::buffer::float16_auto_bits(value).to_be_bytes())
            .collect();
        assert_eq!(&buf[12..len - 9], expected);

        assert_eq!(&buf[len - 9..len], &[0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, 3]);
        assert!(buf[len..].iter().all(|&byte| byte == 0xaa));
    }
}

#[test]
fn legacy_realtime_reserves_a_complete_frame_before_writing() {
    let payloads = sample_all_data_payloads();
    let encode = |out: &mut [u8]| {
        encode_float_out_boy_get_realtime_data_response_into(
            &payloads,
            SignedRatio::from_ratio_const(0.0),
            0.0,
            out,
        )
    };
    let mut out = [0xa5; 80];
    for len in 0..72 {
        assert!(encode(&mut out[..len]).is_err());
        assert_eq!(out, [0xa5; 80]);
    }
    assert_eq!(encode(&mut out), Ok(72));
    assert_eq!(&out[72..], &[0xa5; 8]);
}

#[test]
fn realtime_encoders_use_live_remote_input_like_float_out_boy() {
    let payloads = sample_all_data_payloads();
    let input = vescpkg_rs::SignedRatio::from_ratio_const(0.5);
    let mut legacy = [0_u8; 72];
    let len =
        encode_float_out_boy_get_realtime_data_response_into(&payloads, input, 0.25, &mut legacy)
            .expect("legacy realtime fits");
    assert_eq!(len, 72);

    assert_f32_be(&legacy, 56, 0.25);
    assert_f32_be(&legacy, 68, 0.5);
    assert_f32_eq!(
        realtime_value(
            &payloads,
            FloatOutBoyRealtimeDataItem::RemoteInput,
            &live_values(input, 0.002, 500.0, 1.0),
            ReplyTelemetry::default().firmware(&payloads).telemetry(),
        ),
        0.5,
    );
}

#[test]
fn legacy_and_internal_realtime_encode_every_live_modifier_with_source_signs() {
    let payloads = sample_all_data_payloads();
    let legacy = encode_float_out_boy_get_realtime_data_response(&payloads);

    for (offset, expected) in [
        (24, 1.0),
        (28, 0.0),
        (32, -1.0),
        (36, 2.0),
        (40, -2.0),
        (44, 3.0),
    ] {
        assert_f32_be(&legacy, offset, expected);
    }

    let bytes =
        encode_float_out_boy_realtime_data_response(&payloads, SystemInstant::from_ticks(0));
    assert!((decode_normal_float16([bytes[50], bytes[51]]) - 1.0).abs() < 0.001);
    assert_eq!(&bytes[52..54], &[0, 0]);
    assert!((decode_normal_float16([bytes[54], bytes[55]]) + 1.0).abs() < 0.001);
    assert!((decode_normal_float16([bytes[56], bytes[57]]) - 2.0).abs() < 0.001);
    assert!((decode_normal_float16([bytes[58], bytes[59]]) + 2.0).abs() < 0.001);
    assert!((decode_normal_float16([bytes[60], bytes[61]]) - 3.0).abs() < 0.001);
}

#[test]
fn float32_auto_zeros_small_normal_like_float_out_boy() {
    let value = 1.25e-38_f32;
    let mut bytes = [0_u8; 4];
    let mut writer = vesc_protocol::buffer::BeWriter::new(&mut bytes);

    writer
        .write_float32_auto(value)
        .expect("4 bytes fit float32_auto");

    assert_eq!((value.is_normal(), bytes), (true, [0; 4]));
}

#[test]
fn app_data_processes_non_running_realtime_data_like_float_out_boy_qml() {
    let bytes = encode_float_out_boy_realtime_data_response(
        &RideData::default(),
        SystemInstant::from_ticks(0),
    );

    // QML reads `c_REALTIME_DATA` at `ui.qml.in:853-925`; upstream
    // `cmd_realtime_data` writes this non-running packet shape at
    // `third_party/float-out-boy/src/main.c:1904-1960`.
    assert_eq!(bytes.len(), 59);
    assert_eq!(&bytes[..2], &[101, 31]);
    assert_eq!(bytes[2], 0x04);
    assert_eq!(bytes[3], 0);
    assert_eq!(&bytes[4..8], &[0, 0, 0, 0]);
    assert_eq!(&bytes[8..12], &[1, 0, 0, 0]);
    assert!((decode_normal_float16([bytes[12], bytes[13]]) - 2.0).abs() < 0.01);
    assert!((decode_normal_float16([bytes[14], bytes[15]]) - 500.0).abs() < 0.1);
    assert_eq!(&bytes[16..18], &[0, 0]);
    assert!(bytes[18..50].iter().all(|byte| *byte == 0));
    assert_eq!(&bytes[50..58], &[0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(bytes[58], 0);
}

#[test]
fn internal_realtime_encodes_typed_control_timing_and_atr_transition_boost() {
    let payloads = sample_all_data_payloads();
    let bytes = encode_realtime_data_with_runtime(
        &payloads,
        FloatOutBoyRealtimeDataHeader::new(
            SystemInstant::from_ticks(7),
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        ),
        FloatOutBoyRealtimeTail::new(0, FirmwareFaultWireCode::from_wire_code(0)),
        live_values(SignedRatio::from_ratio_const(0.0), 0.004, 250.0, 1.75),
    );

    assert!((decode_normal_float16([bytes[12], bytes[13]]) - 4.0).abs() < 0.01);
    assert!((decode_normal_float16([bytes[14], bytes[15]]) - 250.0).abs() < 0.1);
    assert!((decode_normal_float16([bytes[68], bytes[69]]) - 1.75).abs() < 0.001);
}

#[test]
fn selected_realtime_reserves_the_complete_header() {
    let ride = sample_all_data_payloads();
    let selected = selected_request(0, 0, 0).with_gnss(|| None).unwrap();
    let mut buf = [0xaa; 15];
    let firmware = ReplyTelemetry::default().firmware(&ride);
    for capacity in 0..15 {
        let result = encode_float_out_boy_realtime_selected_response_into(
            &selected,
            selected_header(&ride).timestamp(),
            selected_header(&ride).data_recorder(),
            Some((&ride, selected_header(&ride))),
            firmware.telemetry(),
            &selected_live_values(),
            &mut buf[..capacity],
        );
        assert_eq!(result, Err(vesc_protocol::CursorError::new(capacity, 15)));
        assert_eq!(buf, [0xaa; 15]);
    }
}

#[test]
fn selected_realtime_echoes_unknown_bits_with_an_exact_empty_response() {
    let payloads = sample_all_data_payloads();
    let bytes = encode_selected(
        selected_request(0xfe, 1 << 2, 1 << 31),
        &payloads,
        crate::package::test_support::sample_reply_telemetry(),
        selected_header(&payloads),
        selected_live_values(),
        None,
    );

    assert_eq!(
        bytes.as_slice(),
        &[101, 33, 0xfe, 0, 0, 0, 4, 0x80, 0, 0, 0, 1, 2, 3, 4]
    );
}

#[test]
fn selected_realtime_float16_fields_follow_mask1_wire_order() {
    let payloads = sample_all_data_payloads();
    let header = selected_header(&payloads);
    let bytes = encode_selected(
        selected_request(0, (1 << 0) | (1 << 1) | (1 << 6) | (1 << 14) | (1 << 30), 0),
        &payloads,
        crate::package::test_support::sample_reply_telemetry(),
        header,
        selected_live_values(),
        None,
    );

    assert_eq!(bytes.len(), 26);
    assert_eq!(bytes[15], header.extra_flags_compat());
    assert_eq!(&bytes[16..20], &header.state_flags_compat().to_be_bytes());
    assert!((decode_normal_float16([bytes[20], bytes[21]]) - 10.8).abs() < 0.01);
    assert!((decode_normal_float16([bytes[22], bytes[23]]) - 0.72).abs() < 0.001);
    assert!((decode_normal_float16([bytes[24], bytes[25]]) - 250.0).abs() < 0.1);
}

#[test]
fn selected_realtime_float32_fields_keep_mask1_width_and_order() {
    let payloads = sample_all_data_payloads();
    let bytes = encode_selected(
        selected_request(1, (1 << 6) | (1 << 8) | (1 << 14), 0),
        &payloads,
        crate::package::test_support::sample_reply_telemetry(),
        selected_header(&payloads),
        selected_live_values(),
        None,
    );

    assert_eq!(bytes.len(), 27);
    assert_eq!(&bytes[15..19], &0x412c_cccc_u32.to_be_bytes());
    assert_f32_auto_be(&bytes, 19, 5.0);
    assert_f32_auto_be(&bytes, 23, 0.72);
}

#[test]
fn selected_realtime_mask1_bits_project_the_typed_realtime_inventory() {
    let payloads = sample_all_data_payloads();
    let header = selected_header(&payloads);
    let live = selected_live_values();
    let items = [
        FloatOutBoyRealtimeDataItem::MotorSpeed,
        FloatOutBoyRealtimeDataItem::MotorErpm,
        FloatOutBoyRealtimeDataItem::MotorCurrent,
        FloatOutBoyRealtimeDataItem::MotorDirectionalCurrent,
        FloatOutBoyRealtimeDataItem::MotorFilteredCurrent,
        FloatOutBoyRealtimeDataItem::MotorDutyCycle,
        FloatOutBoyRealtimeDataItem::MotorBatteryVoltage,
        FloatOutBoyRealtimeDataItem::MotorBatteryCurrent,
        FloatOutBoyRealtimeDataItem::MotorMosfetTemperature,
        FloatOutBoyRealtimeDataItem::MotorTemperature,
        FloatOutBoyRealtimeDataItem::ImuPitch,
        FloatOutBoyRealtimeDataItem::ImuBalancePitch,
        FloatOutBoyRealtimeDataItem::ImuRoll,
        FloatOutBoyRealtimeDataItem::FootpadAdc1,
        FloatOutBoyRealtimeDataItem::FootpadAdc2,
        FloatOutBoyRealtimeDataItem::RemoteInput,
        FloatOutBoyRealtimeDataItem::Setpoint,
        FloatOutBoyRealtimeDataItem::AtrSetpoint,
        FloatOutBoyRealtimeDataItem::BrakeTiltSetpoint,
        FloatOutBoyRealtimeDataItem::TorqueTiltSetpoint,
        FloatOutBoyRealtimeDataItem::TurnTiltSetpoint,
        FloatOutBoyRealtimeDataItem::RemoteSetpoint,
        FloatOutBoyRealtimeDataItem::BalanceCurrent,
        FloatOutBoyRealtimeDataItem::ControlFrequency,
    ];

    for (offset, item) in items.into_iter().enumerate() {
        let bit = if offset < 8 { offset + 6 } else { offset + 7 };
        let bytes = encode_selected(
            selected_request(1, 1 << bit, 0),
            &payloads,
            crate::package::test_support::sample_reply_telemetry(),
            header,
            live,
            None,
        );

        assert_eq!(bytes.len(), 19, "mask1 bit {bit}");
        let firmware = crate::package::test_support::sample_reply_telemetry().firmware(&payloads);
        assert_f32_auto_be(
            &bytes,
            15,
            realtime_value(&payloads, item, &live, firmware.telemetry()),
        );
    }
}

#[test]
fn selected_realtime_mask2_keeps_odometer_integer_and_numeric_order() {
    let payloads = sample_all_data_payloads();
    let bytes = encode_selected(
        selected_request(1, 0, 0x01ff),
        &payloads,
        crate::package::test_support::sample_reply_telemetry(),
        selected_header(&payloads),
        selected_live_values(),
        None,
    );

    assert_eq!(bytes.len(), 51);
    assert_eq!(&bytes[15..19], &123_456_u32.to_be_bytes());
    for (offset, expected) in [
        (19, 64.0),
        (23, 82.4),
        (27, 1.2),
        (31, 3.2),
        (35, 0.8),
        (39, 170.0),
        (43, 18.5),
        (47, 2.0),
    ] {
        assert_f32_auto_be(&bytes, offset, expected);
    }
}

#[test]
fn selected_realtime_requires_gnss_only_for_selected_fields() {
    let without = selected_request(0, 0, 0)
        .with_gnss(|| panic!("unused GNSS should not be sampled"))
        .unwrap();
    assert!(without.gnss().is_none());
    assert!(selected_request(0, 0, 1 << 9).with_gnss(|| None).is_none());
}

#[test]
fn selected_realtime_gnss_keeps_float64_coordinates_and_converts_speed() {
    let gnss = sample_gnss_snapshot();
    let payloads = sample_all_data_payloads();
    let mask = 0x0000_7e00;

    for (flags, expected_len, scalar_width) in [(0, 41, 2), (1, 47, 4)] {
        let bytes = encode_selected(
            selected_request(flags, 0, mask),
            &payloads,
            crate::package::test_support::sample_reply_telemetry(),
            selected_header(&payloads),
            selected_live_values(),
            Some(gnss),
        );

        assert_eq!(bytes.len(), expected_len);
        assert_eq!(&bytes[15..23], &40.0_f64.to_be_bytes());
        assert_eq!(&bytes[23..31], &(-105.0_f64).to_be_bytes());
        if scalar_width == 2 {
            assert!((decode_normal_float16([bytes[33], bytes[34]]) - 12.6).abs() < 0.01);
        } else {
            assert_eq!(&bytes[35..39], &0x4149_9999_u32.to_be_bytes());
        }
        assert_eq!(&bytes[expected_len - 4..], &42_u32.to_be_bytes());
    }
}

#[test]
fn selected_realtime_all_current_float32_fields_fit_the_exact_capacity() {
    let payloads = sample_all_data_payloads();
    let bytes = encode_selected(
        selected_request(1, 0x7fff_ffc3, 0x0000_7fff),
        &payloads,
        crate::package::test_support::sample_reply_telemetry(),
        selected_header(&payloads),
        selected_live_values(),
        Some(sample_gnss_snapshot()),
    );

    assert_eq!(
        bytes.len(),
        FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY
    );
}

fn mask1_float_fields(fields: &refloat_protocol::realtime::RealtimeFields) -> [Option<f32>; 25] {
    [
        fields.speed_kmh,
        fields.erpm,
        fields.current_a,
        fields.dir_current_a,
        fields.filt_current_a,
        fields.duty_cycle,
        fields.battery_voltage_v,
        fields.battery_current_a,
        fields.battery_soc,
        fields.mosfet_temp_c,
        fields.motor_temp_c,
        fields.pitch_deg,
        fields.balance_pitch_deg,
        fields.roll_deg,
        fields.adc_left_v,
        fields.adc_right_v,
        fields.remote_input,
        fields.setpoint_deg,
        fields.atr_setpoint_deg,
        fields.brake_tilt_setpoint_deg,
        fields.torque_tilt_setpoint_deg,
        fields.turn_tilt_setpoint_deg,
        fields.remote_setpoint_deg,
        fields.balance_current_a,
        fields.loop_frequency_hz,
    ]
}

fn assert_decoded_mask1_all(
    fields: &refloat_protocol::realtime::RealtimeFields,
    payloads: &RideData,
    live: FloatOutBoyRealtimeLiveValues,
    telemetry: ReplyTelemetry,
    float_tolerance: f32,
) {
    use FloatOutBoyRealtimeDataItem as Item;
    let firmware = telemetry.firmware(payloads);
    let val = |item| realtime_value(payloads, item, &live, firmware.telemetry());
    let expected_m1 = [
        val(Item::MotorSpeed),
        val(Item::MotorErpm),
        val(Item::MotorCurrent),
        val(Item::MotorDirectionalCurrent),
        val(Item::MotorFilteredCurrent),
        val(Item::MotorDutyCycle),
        val(Item::MotorBatteryVoltage),
        val(Item::MotorBatteryCurrent),
        telemetry.battery_level().as_fraction(),
        val(Item::MotorMosfetTemperature),
        val(Item::MotorTemperature),
        val(Item::ImuPitch),
        val(Item::ImuBalancePitch),
        val(Item::ImuRoll),
        val(Item::FootpadAdc1),
        val(Item::FootpadAdc2),
        val(Item::RemoteInput),
        val(Item::Setpoint),
        val(Item::AtrSetpoint),
        val(Item::BrakeTiltSetpoint),
        val(Item::TorqueTiltSetpoint),
        val(Item::TurnTiltSetpoint),
        val(Item::RemoteSetpoint),
        val(Item::BalanceCurrent),
        val(Item::ControlFrequency),
    ];
    for (index, (actual, expected)) in mask1_float_fields(fields)
        .into_iter()
        .zip(expected_m1)
        .enumerate()
    {
        assert_close(
            actual.expect("selected mask1 field"),
            expected,
            float_tolerance,
            &format!("mask1 bit {}", index + 6),
        );
    }
}

fn assert_decoded_mask2_all(
    fields: &refloat_protocol::realtime::RealtimeFields,
    gnss: GnssSnapshot,
    float_tolerance: f32,
) {
    assert_eq!(fields.odometer_m, Some(123_456));
    assert_eq!(fields.gnss_lat_deg, Some(40.0));
    assert_eq!(fields.gnss_lon_deg, Some(-105.0));
    assert_eq!(
        fields.gnss_last_update_ticks,
        Some(gnss.last_update().as_ticks())
    );
    for (actual, expected, name) in [
        (fields.distance_abs_m, 64.0, "distance_abs"),
        (fields.charging_voltage_v, 82.4, "charging_voltage"),
        (fields.charging_current_a, 1.2, "charging_current"),
        (fields.amp_hours, 3.2, "amp_hours"),
        (fields.amp_hours_charged, 0.8, "amp_hours_charged"),
        (fields.watt_hours, 170.0, "watt_hours"),
        (fields.watt_hours_charged, 18.5, "watt_hours_charged"),
        (fields.motor_id_a, 2.0, "motor_id"),
        (
            fields.gnss_altitude_m,
            gnss.altitude().as_meters(),
            "gnss_altitude",
        ),
        (
            fields.gnss_speed_kmh,
            gnss.speed().as_kilometers_per_hour(),
            "gnss_speed",
        ),
        (
            fields.gnss_accuracy_hdop,
            gnss.hdop().as_unitless(),
            "gnss_accuracy",
        ),
    ] {
        assert_close(actual.expect(name), expected, float_tolerance, name);
    }
}

fn assert_exact_mask2<T: Copy + core::fmt::Debug + PartialEq>(
    mask2: u32,
    bit: u32,
    actual: Option<T>,
    expected: Option<T>,
) {
    let selected = mask2 & (1 << bit) != 0;
    assert_eq!(actual.is_some(), selected, "mask2 bit {bit}");
    if selected {
        assert_eq!(actual, expected, "mask2 bit {bit}");
    }
}

fn assert_decoded_subset_matches_reference(
    decoded: &refloat_protocol::realtime::RealtimeFields,
    reference: &refloat_protocol::realtime::RealtimeFields,
    mask1: u32,
    mask2: u32,
    tolerance: f32,
) {
    for (index, (actual, expected)) in mask1_float_fields(decoded)
        .into_iter()
        .zip(mask1_float_fields(reference))
        .enumerate()
    {
        let selected = mask1 & (1 << (index + 6)) != 0;
        assert_eq!(actual.is_some(), selected, "mask1 bit {}", index + 6);
        if selected {
            assert_close(
                actual.expect("selected field"),
                expected.expect("reference field"),
                tolerance,
                "mask1 subset",
            );
        }
    }

    assert_exact_mask2(mask2, 0, decoded.odometer_m, reference.odometer_m);
    assert_exact_mask2(mask2, 9, decoded.gnss_lat_deg, reference.gnss_lat_deg);
    assert_exact_mask2(mask2, 10, decoded.gnss_lon_deg, reference.gnss_lon_deg);
    assert_exact_mask2(
        mask2,
        14,
        decoded.gnss_last_update_ticks,
        reference.gnss_last_update_ticks,
    );

    for (bit, actual, expected) in [
        (1, decoded.distance_abs_m, reference.distance_abs_m),
        (2, decoded.charging_voltage_v, reference.charging_voltage_v),
        (3, decoded.charging_current_a, reference.charging_current_a),
        (4, decoded.amp_hours, reference.amp_hours),
        (5, decoded.amp_hours_charged, reference.amp_hours_charged),
        (6, decoded.watt_hours, reference.watt_hours),
        (7, decoded.watt_hours_charged, reference.watt_hours_charged),
        (8, decoded.motor_id_a, reference.motor_id_a),
        (11, decoded.gnss_altitude_m, reference.gnss_altitude_m),
        (12, decoded.gnss_speed_kmh, reference.gnss_speed_kmh),
        (13, decoded.gnss_accuracy_hdop, reference.gnss_accuracy_hdop),
    ] {
        let selected = mask2 & (1 << bit) != 0;
        assert_eq!(actual.is_some(), selected, "mask2 bit {bit}");
        if selected {
            assert_close(
                actual.expect("selected field"),
                expected.expect("reference field"),
                tolerance,
                "mask2 subset",
            );
        }
    }
}

#[test]
fn command_33_host_decode_round_trips_flags_and_every_verified_field() {
    use refloat_protocol::{
        RtControlFlags, RtExtraFlags, RtMask1, RtMask2, decode_realtime_app_data,
    };

    let gnss = sample_gnss_snapshot();
    let payloads = sample_all_data_payloads();
    let live = selected_live_values();
    let all_mask1 = 0x7fff_ffc3;
    let all_mask2 = 0x0000_7fff;
    let expected_state =
        refloat_protocol::StateFlags::decode(selected_header(&payloads).state_flags_compat())
            .expect("expected state flags");
    let telemetry = crate::package::test_support::sample_reply_telemetry();
    let header = selected_header(&payloads)
        .with_data_recorder(crate::protocol::FloatOutBoyDataRecorderFlags::RECORDING);

    for (control, float32) in [(0, false), (1, true)] {
        let response = encode_selected(
            selected_request(control, all_mask1, all_mask2),
            &payloads,
            telemetry,
            header,
            live,
            Some(gnss),
        );
        let decoded = decode_realtime_app_data(&response).expect("command 33 header");

        assert_eq!(
            decoded.control_flags.contains(RtControlFlags::USE_FLOAT32),
            float32
        );
        assert_eq!(decoded.mask1, RtMask1::from_bits_retain(all_mask1));
        assert_eq!(decoded.mask2, RtMask2::from_bits_retain(all_mask2));
        assert_eq!(decoded.extra_flags, Some(RtExtraFlags::RECORDING));
        assert_eq!(decoded.state_flags, Some(expected_state));

        let fields = decoded.decode_fields().expect("all verified fields decode");
        let float_tolerance = if float32 { 0.0001 } else { 0.1 };
        assert_decoded_mask1_all(&fields, &payloads, live, telemetry, float_tolerance);
        assert_decoded_mask2_all(&fields, gnss, float_tolerance);
    }
}

#[test]
fn command_33_host_decode_succeeds_for_many_valid_mask_subsets() {
    use refloat_protocol::decode_realtime_app_data;

    let gnss = sample_gnss_snapshot();
    let payloads = sample_all_data_payloads();
    let live = selected_live_values();
    let telemetry = crate::package::test_support::sample_reply_telemetry();
    // Deterministic pseudo-random subsets cover sparse, dense, and mixed masks without
    // feeding float16_auto values near the exponent-0x1f saturation boundary.
    let mut seed = 0x33c0_ffee_u32;
    for float32 in [false, true] {
        let reference_response = encode_selected(
            selected_request(u8::from(float32), 0x7fff_ffc3, 0x0000_7fff),
            &payloads,
            telemetry,
            selected_header(&payloads),
            live,
            Some(gnss),
        );
        let reference_header =
            decode_realtime_app_data(&reference_response).expect("reference header");
        let reference = reference_header.decode_fields().expect("reference fields");
        let tolerance = if float32 { 0.0001 } else { 0.1 };
        for _ in 0..96 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let mask1 = seed & 0x7fff_ffc3;
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let mask2 = seed & 0x0000_7fff;
            let flags = u8::from(float32);
            let response = encode_selected(
                selected_request(flags, mask1, mask2),
                &payloads,
                telemetry,
                selected_header(&payloads),
                live,
                Some(gnss),
            );
            let header = decode_realtime_app_data(&response).expect("valid masks decode");
            let decoded = header.decode_fields().expect("selected fields decode");
            assert_decoded_subset_matches_reference(&decoded, &reference, mask1, mask2, tolerance);
        }
    }
}

#[test]
fn command_31_motor_speed_encodes_kilometres_per_hour_like_float_out_boy() {
    let baseline = encode_float_out_boy_realtime_data_response(
        &sample_payloads_with_speed(0.0),
        SystemInstant::from_ticks(0),
    );

    for (meters_per_second, expected) in [
        (0.0, [0x00, 0x00]),
        (1.0, [0x43, 0x33]),
        (-1.0, [0xc3, 0x33]),
        (0.5, [0x3f, 0x33]),
        (65_504.0 / 3.6, [0x7b, 0xff]),
    ] {
        let bytes = encode_float_out_boy_realtime_data_response(
            &sample_payloads_with_speed(meters_per_second),
            SystemInstant::from_ticks(0),
        );

        // C map: Float Out Boy converts m/s to km/h at
        // `third_party/float-out-boy/src/motor_data.c:119`; VESC Tool reads the
        // first command-31 data item at `ui.qml.in:853-925` as speed.
        assert_eq!(bytes.len(), baseline.len());
        assert_eq!(&bytes[..12], &baseline[..12]);
        assert_eq!(&bytes[18..20], &expected);
        assert_eq!(&bytes[20..], &baseline[20..]);
    }
}

#[test]
fn command_31_qml_visible_motor_speed_is_kilometres_per_hour() {
    let bytes = encode_float_out_boy_realtime_data_response(
        &sample_payloads_with_speed(1.0),
        SystemInstant::from_ticks(0),
    );
    let qml_value = decode_normal_float16([bytes[18], bytes[19]]);

    assert!((qml_value - 3.6).abs() < 0.001);
}

fn decode_normal_float16(bytes: [u8; 2]) -> f32 {
    let bits = u16::from_be_bytes(bytes);
    let sign = if bits & 0x8000 == 0 { 1.0 } else { -1.0 };
    let exponent = i32::from((bits >> 10) & 0x1f) - 15;
    let significand = 1.0 + f32::from(bits & 0x03ff) / 1024.0;
    sign * significand * 2.0_f32.powi(exponent)
}

#[track_caller]
fn assert_f32_be(bytes: &[u8], offset: usize, expected: f32) {
    assert_eq!(
        u32::from_be_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]),
        expected.to_bits(),
    );
}

#[track_caller]
fn assert_close(actual: f32, expected: f32, tolerance: f32, field: &str) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{field}: decoded {actual}, expected {expected} within {tolerance}"
    );
}

#[track_caller]
fn assert_f32_auto_be(bytes: &[u8], offset: usize, expected: f32) {
    assert_eq!(
        u32::from_be_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]),
        vesc_protocol::buffer::float32_auto_bits(expected),
    );
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use proptest::prelude::{
        Just, ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, prop_oneof, proptest,
    };
    use vescpkg_rs::{
        AmpHoursCharged, AmpHoursDischarged, Angle, BatteryCurrent, BatteryLevel, BatteryVoltage,
        Charge, Current, DirectionalMotorCurrent, Distance, DutyCycle, ElectricalSpeed, Energy,
        FirmwareFaultWireCode, MosfetTemperature, MotorCurrent, MotorTemperature, OdometerMeters,
        Rpm, SampleRate, SignedRatio, Speed, SystemInstant, Temperature, TripDistance,
        VehicleSpeed, VescSeconds, Voltage, WattHoursCharged, WattHoursDischarged,
    };

    use crate::motor_torque::MotorTorque;
    use crate::package::RideData;
    use crate::protocol::{
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
        FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY,
        FloatOutBoyAppDataCommand, FloatOutBoyBeepReason, FloatOutBoyChargingState,
        FloatOutBoyDarkRideState, FloatOutBoyDataRecorderFlags, FloatOutBoyFootpadSample,
        FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeDataHeader,
        FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorCurrents,
        FloatOutBoyRealtimePrecision, FloatOutBoyRealtimeRuntimeSetpoints,
        FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail, FloatOutBoyRideState,
        FloatOutBoyRunState, FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition,
        FloatOutBoyWheelSlipState, encode_float_out_boy_get_realtime_data_response_into,
        encode_float_out_boy_realtime_data_response_into,
        encode_float_out_boy_realtime_selected_response_into,
    };

    const REALTIME_DATA_CAPACITY: usize = 85;

    fn map_telemetry_f32(raw: u32, kind: u8) -> f32 {
        match kind {
            4 => f32::NAN,
            5 => f32::INFINITY,
            6 => f32::NEG_INFINITY,
            7 => f32::MAX,
            8 => f32::MIN,
            9 => 1.25e-38_f32,
            10 => 0.0_f32,
            11 => -0.0_f32,
            _ => f32::from_bits(raw),
        }
    }

    fn arb_telemetry_f32() -> impl Strategy<Value = f32> {
        (any::<u32>(), 0_u8..12).prop_map(|(raw, kind)| map_telemetry_f32(raw, kind))
    }

    fn arb_telemetry_f32_32() -> impl Strategy<Value = [f32; 32]> {
        (any::<[u32; 32]>(), any::<[u8; 32]>()).prop_map(|(raws, kinds)| {
            core::array::from_fn(|i| map_telemetry_f32(raws[i], kinds[i] % 12))
        })
    }

    fn arb_telemetry_f32_7() -> impl Strategy<Value = [f32; 7]> {
        (any::<[u32; 7]>(), any::<[u8; 7]>()).prop_map(|(raws, kinds)| {
            core::array::from_fn(|i| map_telemetry_f32(raws[i], kinds[i] % 12))
        })
    }

    fn arb_ride_state() -> impl Strategy<Value = FloatOutBoyRideState> {
        let arb_run = (0_u8..=3).prop_map(|id| {
            FloatOutBoyRunState::try_from(id).unwrap_or(FloatOutBoyRunState::Startup)
        });
        let arb_mode = (0_u8..=2)
            .prop_map(|id| FloatOutBoyMode::try_from(id).unwrap_or(FloatOutBoyMode::Normal));
        let arb_adj = prop_oneof![
            Just(FloatOutBoySetpointAdjustment::None),
            Just(FloatOutBoySetpointAdjustment::Centering),
            Just(FloatOutBoySetpointAdjustment::ReverseStop),
            Just(FloatOutBoySetpointAdjustment::PushbackSpeed),
            Just(FloatOutBoySetpointAdjustment::PushbackDuty),
            Just(FloatOutBoySetpointAdjustment::PushbackError),
            Just(FloatOutBoySetpointAdjustment::PushbackHighVoltage),
            Just(FloatOutBoySetpointAdjustment::PushbackLowVoltage),
            Just(FloatOutBoySetpointAdjustment::PushbackTemperature),
        ];
        let arb_stop = (0_u8..=7).prop_map(|id| {
            FloatOutBoyStopCondition::try_from(id).unwrap_or(FloatOutBoyStopCondition::None)
        });
        let arb_charging = prop_oneof![
            Just(FloatOutBoyChargingState::NotCharging),
            Just(FloatOutBoyChargingState::Charging),
        ];
        let arb_wheelslip = prop_oneof![
            Just(FloatOutBoyWheelSlipState::None),
            Just(FloatOutBoyWheelSlipState::Detected),
        ];
        let arb_darkride = prop_oneof![
            Just(FloatOutBoyDarkRideState::Upright),
            Just(FloatOutBoyDarkRideState::Active),
        ];

        (
            arb_run,
            arb_mode,
            arb_adj,
            arb_stop,
            arb_charging,
            arb_wheelslip,
            arb_darkride,
        )
            .prop_map(
                |(run_state, mode, adjustment, stop, charging, wheelslip, darkride)| {
                    FloatOutBoyRideState::new(run_state, mode, adjustment, stop)
                        .with_charging(charging)
                        .with_wheelslip(wheelslip)
                        .with_darkride(darkride)
                },
            )
    }

    fn arb_all_data_payloads()
    -> impl Strategy<Value = (RideData, crate::package::test_support::ReplyTelemetry)> {
        (
            arb_telemetry_f32_32(),
            arb_ride_state(),
            0_u8..=19,
            0_u8..=3,
            any::<bool>(),
            any::<u64>(),
        )
            .prop_map(
                |(f, ride_state, beep_id, footpad_id, has_opt_curr, odometer)| {
                    let footpad = FloatOutBoyFootpadSample::new(
                        Voltage::from_volts(f[0]),
                        Voltage::from_volts(f[1]),
                        FloatOutBoyFootpadState::try_from(footpad_id)
                            .unwrap_or(FloatOutBoyFootpadState::None),
                    );
                    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
                        Angle::from_degrees(f[2]),
                        Angle::from_degrees(f[3]),
                        Angle::from_degrees(f[4]),
                        Angle::from_degrees(f[5]),
                        Angle::from_degrees(f[6]),
                        Angle::from_degrees(f[7]),
                    );
                    let currents = FloatOutBoyRealtimeMotorCurrents::new(
                        MotorCurrent::new(Current::from_amps(f[8])),
                        DirectionalMotorCurrent::new(Current::from_amps(f[9])),
                        DirectionalMotorCurrent::new(Current::from_amps(f[10])),
                        BatteryCurrent::new(Current::from_amps(f[11])),
                    );
                    let beep = FloatOutBoyBeepReason::try_from(beep_id)
                        .unwrap_or(FloatOutBoyBeepReason::None);
                    (
                        RideData::new(
                            MotorCurrent::new(Current::from_amps(f[14])),
                            MotorTorque::from_newton_meters(f[18]),
                            Angle::from_radians(f[15]),
                            Angle::from_radians(f[16]),
                            Angle::from_radians(f[17]),
                            ride_state,
                            beep,
                            footpad,
                            setpoints,
                            BatteryVoltage::new(Voltage::from_volts(f[19])),
                            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(f[20])),
                            VehicleSpeed::new(Speed::from_meters_per_second(f[21])),
                            currents,
                            DutyCycle::new(SignedRatio::clamped(f[22])),
                            BatteryCurrent::new(Current::from_amps(f[31])),
                            BatteryVoltage::new(Voltage::from_volts(f[19])),
                        ),
                        crate::package::test_support::ReplyTelemetry::new(
                            has_opt_curr.then(|| MotorCurrent::new(Current::from_amps(f[23]))),
                            TripDistance::new(Distance::from_meters(f[24])),
                            MosfetTemperature::new(Temperature::from_degrees_celsius(f[12])),
                            MotorTemperature::new(Temperature::from_degrees_celsius(f[13])),
                            OdometerMeters::from_meters(odometer),
                            AmpHoursDischarged::new(Charge::from_amp_hours(f[26])),
                            AmpHoursCharged::new(Charge::from_amp_hours(f[27])),
                            WattHoursDischarged::new(Energy::from_watt_hours(f[28])),
                            WattHoursCharged::new(Energy::from_watt_hours(f[29])),
                            BatteryLevel::from_fraction(f[30]),
                        ),
                    )
                },
            )
    }

    fn arb_live_values() -> impl Strategy<Value = FloatOutBoyRealtimeLiveValues> {
        arb_telemetry_f32_7().prop_map(|f| {
            FloatOutBoyRealtimeLiveValues::new(
                VescSeconds::from_seconds(f[0]),
                SampleRate::from_hertz(f[1]),
                f[2],
                SignedRatio::clamped(f[3]),
                f[4],
                f[5],
                f[6],
            )
        })
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        })]

        #[test]
        fn realtime_and_legacy_encoders_never_panic_and_match_exact_lengths(
            (payloads, sampled) in arb_all_data_payloads(),
            live_values in arb_live_values(),
            ticks in any::<u32>(),
            alert_mask in any::<u32>(),
            fault_code in any::<u8>(),
            fatal_error in any::<bool>(),
            recording in any::<bool>(),
            remote_raw in arb_telemetry_f32(),
            atr_diff in arb_telemetry_f32(),
        ) {
            let mut legacy_buf = [0_u8; 72];
            let legacy_len = encode_float_out_boy_get_realtime_data_response_into(
                &payloads,
                SignedRatio::clamped(remote_raw),
                atr_diff,
                &mut legacy_buf,
            )
            .expect("legacy realtime fits");
            let legacy = &legacy_buf[..legacy_len];
            prop_assert_eq!(
                &legacy[..2],
                &[
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::GetRtData.id(),
                ],
                "legacy realtime packet header prefix mismatch"
            );
            prop_assert!(
                legacy.len() <= REALTIME_DATA_CAPACITY,
                "legacy realtime length {} exceeded {REALTIME_DATA_CAPACITY} B",
                legacy.len()
            );

            let recorder = if recording {
                FloatOutBoyDataRecorderFlags::RECORDING
            } else {
                FloatOutBoyDataRecorderFlags::empty()
            };
            let header = FloatOutBoyRealtimeDataHeader::new(
                SystemInstant::from_ticks(ticks),
                payloads.ride_state(),
                payloads.footpad().state(),
                payloads.beep_reason(),
            )
            .with_fatal_error(fatal_error)
            .with_data_recorder(recorder);
            let tail = FloatOutBoyRealtimeTail::new(
                alert_mask,
                FirmwareFaultWireCode::from_wire_code(fault_code),
            );

            let firmware = sampled.firmware(&payloads);
            let mut response_buf = [0_u8; REALTIME_DATA_CAPACITY];
            let response_len = encode_float_out_boy_realtime_data_response_into(
                &payloads,
                header,
                tail,
                &live_values,
                firmware.telemetry(),
                &mut response_buf,
            )
            .expect("command-31 realtime fits");
            let bytes = &response_buf[..response_len];

            let running = payloads.ride_state().run_state() == FloatOutBoyRunState::Running;
            let charging = payloads.ride_state().charging() == FloatOutBoyChargingState::Charging;
            let runtime_bytes = if running {
                FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS.len() * 2
            } else {
                0
            };
            let charging_bytes = if charging { 4 } else { 0 };
            let expected_len = 12
                + FLOAT_OUT_BOY_REALTIME_DATA_ITEMS.len() * 2
                + runtime_bytes
                + charging_bytes
                + 9;

            prop_assert_eq!(
                &bytes[..2],
                &[
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::RealtimeDataInternal.id(),
                ],
                "command-31 header prefix mismatch"
            );
            prop_assert_eq!(
                bytes.len(),
                expected_len,
                "command-31 length mismatch (running={}, charging={})",
                running,
                charging
            );
            prop_assert!(
                bytes.len() <= REALTIME_DATA_CAPACITY,
                "command-31 length {} exceeded {REALTIME_DATA_CAPACITY} B cap",
                bytes.len()
            );
        }

        #[test]
        fn selected_realtime_encoder_never_panics_and_matches_exact_length_formula(
            flags in any::<u8>(),
            primary_mask in any::<u32>(),
            secondary_mask in any::<u32>(),
            ticks in any::<u32>(),
            include_gnss in any::<bool>(),
            (payloads, sampled) in arb_all_data_payloads(),
            live_values in arb_live_values(),
        ) {
            let mut request_bytes = [0_u8; 9];
            request_bytes[0] = flags;
            request_bytes[1..5].copy_from_slice(&primary_mask.to_be_bytes());
            request_bytes[5..9].copy_from_slice(&secondary_mask.to_be_bytes());
            let request = FloatOutBoyRealtimeSelectedRequest::parse(&request_bytes)
                .expect("9-byte command-33 request must parse");

            let header = FloatOutBoyRealtimeDataHeader::new(
                SystemInstant::from_ticks(ticks),
                payloads.ride_state(),
                payloads.footpad().state(),
                payloads.beep_reason(),
            );
            let gnss = include_gnss.then(super::sample_gnss_snapshot);
            let Some(selected) = request.with_gnss(|| gnss) else {
                prop_assert!(request.selects_gnss() && gnss.is_none());
                return Ok(());
            };
            prop_assert_eq!(request.selects_gnss(), selected.gnss().is_some());

            let mut response_buf = [0_u8; FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY];
            let firmware = sampled.firmware(&payloads);
            let response_len = encode_float_out_boy_realtime_selected_response_into(
                &selected,
                header.timestamp(),
                header.data_recorder(),
                Some((&payloads,header)),
                firmware.telemetry(),
                &live_values,
                &mut response_buf,
            )
            .expect("command-33 realtime fits");
            let bytes = &response_buf[..response_len];

            let scalar_width = match request.precision() {
                FloatOutBoyRealtimePrecision::Float16 => 2_usize,
                FloatOutBoyRealtimePrecision::Float32 => 4_usize,
            };
            let mask_one_bytes = usize::from(primary_mask & 1 != 0)
                + if primary_mask & (1 << 1) != 0 { 4 } else { 0 }
                + usize::try_from((primary_mask & 0x7fff_ffc0).count_ones())
                    .unwrap_or_default()
                    * scalar_width;
            let gnss_bytes = if request.selects_gnss() {
                (if secondary_mask & (1 << 9) != 0 { 8 } else { 0 })
                    + (if secondary_mask & (1 << 10) != 0 { 8 } else { 0 })
                    + usize::try_from((secondary_mask & 0x0000_3800).count_ones())
                        .unwrap_or_default()
                        * scalar_width
                    + (if secondary_mask & (1 << 14) != 0 { 4 } else { 0 })
            } else {
                0
            };
            let mask_two_bytes = (if secondary_mask & 1 != 0 { 4 } else { 0 })
                + usize::try_from((secondary_mask & 0x0000_01fe).count_ones())
                    .unwrap_or_default()
                    * scalar_width
                + gnss_bytes;
            let expected_len = 15 + mask_one_bytes + mask_two_bytes;

            prop_assert_eq!(
                &bytes[..2],
                &[
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::RealtimeData.id(),
                ],
                "command-33 header prefix mismatch"
            );
            prop_assert_eq!(
                bytes.len(),
                expected_len,
                "command-33 length mismatch for masks ({:#010x}, {:#010x})",
                primary_mask,
                secondary_mask
            );
            prop_assert!(
                bytes.len() <= FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY,
                "command-33 length {} exceeded selected-realtime cap {FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY}",
                bytes.len()
            );
        }
    }
}

#[test]
fn selected_realtime_mask_dependencies_match_every_verified_bit() {
    use refloat_protocol::{RtMask1, RtMask2};

    let ride_mask1 = RtMask1::STATE_FLAGS
        | RtMask1::SPEED
        | RtMask1::ERPM
        | RtMask1::CURRENT
        | RtMask1::DIR_CURRENT
        | RtMask1::FILT_CURRENT
        | RtMask1::DUTY_CYCLE
        | RtMask1::BATTERY_CURRENT
        | RtMask1::PITCH
        | RtMask1::BALANCE_PITCH
        | RtMask1::ROLL
        | RtMask1::ADC_LEFT
        | RtMask1::ADC_RIGHT
        | RtMask1::REMOTE_INPUT
        | RtMask1::SETPOINT
        | RtMask1::ATR_SETPOINT
        | RtMask1::BRAKE_TILT_SETPOINT
        | RtMask1::TORQUE_TILT_SETPOINT
        | RtMask1::TURN_TILT_SETPOINT
        | RtMask1::REMOTE_SETPOINT
        | RtMask1::BALANCE_CURRENT;
    let imu_mask1 = RtMask1::PITCH
        | RtMask1::BALANCE_PITCH
        | RtMask1::ROLL
        | RtMask1::BALANCE_CURRENT
        | RtMask1::LOOP_FREQUENCY;
    let ride_mask2 = RtMask2::CHARGING_VOLTAGE | RtMask2::CHARGING_CURRENT;
    for bit in 0..32 {
        let mask = 1_u32 << bit;
        let first = selected_request(0, mask, 0);
        let second = selected_request(0, 0, mask);
        assert_eq!(first.selects_ride(), ride_mask1.bits() & mask != 0);
        assert_eq!(first.selects_imu(), imu_mask1.bits() & mask != 0);
        assert_eq!(second.selects_ride(), ride_mask2.bits() & mask != 0);
        assert!(!second.selects_imu());
    }
}
