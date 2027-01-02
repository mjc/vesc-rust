use super::*;
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::{
    dispatch_with_telemetry as dispatch, sample_all_data_payloads, send, send_app_data_reply,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyRealtimePrecision,
};
use std::vec::Vec;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{FirmwareFault, FirmwareFaultId};

fn selected_packet(flags: u8, mask1: u32, mask2: &[u8]) -> Vec<u8> {
    let mut packet = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeData.id(),
        flags,
    ];
    packet.extend_from_slice(&mask1.to_be_bytes());
    packet.extend_from_slice(mask2);
    packet
}

#[test]
fn rejects_truncated_required_header() {
    for len in 0..5 {
        assert!(FloatOutBoyRealtimeSelectedRequest::parse(&[0; 4][..len]).is_none());
    }
}

#[test]
fn reads_required_fields_and_ignores_partial_second_mask() {
    let request =
        FloatOutBoyRealtimeSelectedRequest::parse(&[0x80, 1, 2, 3, 4, 0xaa]).expect("request");
    assert_eq!(request.control_flags(), 0x80);
    assert_eq!(request.precision(), FloatOutBoyRealtimePrecision::Float16);
    assert_eq!(request.mask1().bits(), 0x0102_0304);
    assert_eq!(request.mask2().bits(), 0);
}

#[test]
fn reads_complete_second_mask_and_ignores_trailing_bytes() {
    let request =
        FloatOutBoyRealtimeSelectedRequest::parse(&[1, 0, 0, 0, 0, 0xaa, 0xbb, 0xcc, 0xdd, 0xee])
            .expect("request");
    assert_eq!(request.precision(), FloatOutBoyRealtimePrecision::Float32);
    assert_eq!(request.mask2().bits(), 0xaabb_ccdd);
}

#[test]
fn detects_gnss_selection() {
    let no_gnss =
        FloatOutBoyRealtimeSelectedRequest::parse(&[0, 0, 0, 0, 0, 0, 0, 1, 0]).expect("request");
    let gnss =
        FloatOutBoyRealtimeSelectedRequest::parse(&[0, 0, 0, 0, 0, 0, 0, 2, 0]).expect("request");
    assert!(!no_gnss.selects_gnss());
    assert!(gnss.selects_gnss());
}

#[test]
fn selected_realtime_handler_rejects_truncated_required_payload() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    for payload_len in 0..5 {
        let mut packet = vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ];
        packet.resize(2 + payload_len, 0);
        assert!(!send(&mut state, &firmware, 0, &packet));
    }
}

#[test]
fn selected_realtime_handler_treats_partial_mask2_as_zero() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    for partial in [&[0xaa][..], &[0xaa, 0xbb][..], &[0xaa, 0xbb, 0xcc][..]] {
        let (handled, response) = send_app_data_reply(
            &mut state,
            firmware.telemetry(),
            SystemInstant::from_ticks(7),
            &selected_packet(0, 0, partial),
        );
        assert!(handled);
        assert_eq!(response, [101, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7]);
    }
}

#[test]
fn fixed_and_selected_replies_share_live_readings_in_their_own_wire_order() {
    use refloat_protocol::RtMask1;
    let voltage = vescpkg_rs::Voltage::from_volts(74.5);
    let mosfet =
        vescpkg_rs::MosfetTemperature::new(vescpkg_rs::Temperature::from_degrees_celsius(43.2));
    let motor =
        vescpkg_rs::MotorTemperature::new(vescpkg_rs::Temperature::from_degrees_celsius(54.1));
    let firmware = FirmwareTest::new().with_input_voltage_and_temperatures(
        vescpkg_rs::InputVoltage::new(voltage),
        mosfet,
        motor,
    );
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut request = |packet: &[u8]| {
        let (handled, bytes) = send_app_data_reply(
            &mut state,
            firmware.telemetry(),
            SystemInstant::from_ticks(30_001),
            packet,
        );
        assert!(handled);
        bytes
    };
    request(&[101, FloatOutBoyAppDataCommand::Remote.id(), 127]);
    let fixed = request(&[101, FloatOutBoyAppDataCommand::RealtimeDataInternal.id()]);
    // Command 31 starts its fixed, half-precision fields after a 12-byte header.
    let field = |index: usize| &fixed[12 + index * 2..14 + index * 2];
    for (index, value) in [(9, 74.5), (11, 43.2), (12, 54.1), (18, 1.0)] {
        assert_eq!(
            field(index),
            vesc_protocol::buffer::float16_auto_bits(value).to_be_bytes()
        );
    }
    let mask = RtMask1::BATTERY_VOLTAGE
        | RtMask1::MOSFET_TEMP
        | RtMask1::MOTOR_TEMP
        | RtMask1::REMOTE_INPUT
        | RtMask1::LOOP_FREQUENCY;
    let selected = request(&selected_packet(0, mask.bits(), &[]));
    assert_eq!(
        &selected[15..],
        [field(9), field(11), field(12), field(18), field(1)].concat()
    );
}

#[test]
fn selected_reply_uses_current_firmware_values_in_wire_order() {
    use refloat_protocol::{RtMask1, RtMask2};
    use vescpkg_rs::{Current, DCurrent, InputVoltage, Voltage};
    let source = crate::package::test_support::sample_reply_telemetry();
    let firmware = source
        .firmware(&sample_all_data_payloads())
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(79.0)))
        .with_d_axis_current(Some(DCurrent::new(Current::from_amps(-4.0))));
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut read = |first: RtMask1, second: RtMask2| {
        let (handled, response) = send_app_data_reply(
            &mut state,
            firmware.telemetry(),
            SystemInstant::from_ticks(9),
            &selected_packet(1, first.bits(), &second.bits().to_be_bytes()),
        );
        assert!(handled);
        response[15..].to_vec()
    };
    let float = |x| vesc_protocol::buffer::float32_auto_bits(x).to_be_bytes();
    let mut mask1 = RtMask1::empty();
    let mut mask2 = RtMask2::ODOMETER;
    let mut expected = Vec::new();
    for (field, value) in [
        (RtMask1::BATTERY_VOLTAGE, 79.0),
        (RtMask1::BATTERY_SOC, 0.72),
        (RtMask1::MOSFET_TEMP, 44.0),
        (RtMask1::MOTOR_TEMP, 51.5),
    ] {
        assert_eq!(read(field, RtMask2::empty()), float(value));
        mask1 |= field;
        expected.extend(float(value));
    }
    expected.extend(123_456_u32.to_be_bytes());
    for (field, value) in [
        (RtMask2::DISTANCE_ABS, 64.0),
        (RtMask2::AMP_HOURS, 3.2),
        (RtMask2::AMP_HOURS_CHARGED, 0.8),
        (RtMask2::WATT_HOURS, 170.0),
        (RtMask2::WATT_HOURS_CHARGED, 18.5),
        (RtMask2::MOTOR_ID, -4.0),
    ] {
        assert_eq!(read(RtMask1::empty(), field), float(value));
        mask2 |= field;
        expected.extend(float(value));
    }
    assert_eq!(read(mask1, mask2), expected);
}

#[test]
fn selected_reply_preserves_odometer_low_bits_and_missing_motor_id() {
    use refloat_protocol::RtMask2;
    let ride = sample_all_data_payloads();
    let firmware = crate::package::test_support::sample_reply_telemetry()
        .with_odometer(vescpkg_rs::OdometerMeters::from_meters(0x1_89ab_cdef))
        .with_foc_id_current(None)
        .firmware(&ride);
    let mut state = FloatOutBoyPackageState::new(ride);
    let mask = (RtMask2::ODOMETER | RtMask2::MOTOR_ID).bits().to_be_bytes();
    for (flags, width) in [(0, 2), (1, 4)] {
        let (handled, response) = send_app_data_reply(
            &mut state,
            firmware.telemetry(),
            SystemInstant::from_ticks(9),
            &selected_packet(flags, 0, &mask),
        );
        assert!(handled);
        assert_eq!(&response[15..19], &0x89ab_cdef_u32.to_be_bytes());
        assert_eq!(&response[19..], &vec![0; width]);
    }
}

#[test]
fn selected_realtime_handler_refreshes_live_telemetry_before_encoding() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (handled, response) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(9),
        &selected_packet(0, 0, &(1_u32 << 0).to_be_bytes()),
    );
    assert!(handled);

    assert_eq!(
        &response[..15],
        &[101, 33, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 9]
    );
    assert_eq!(&response[15..], &[0, 0, 0, 0]);
}

#[test]
fn selected_realtime_handler_fails_closed_without_requested_gnss() {
    let firmware = FirmwareTest::new();
    firmware.set_gnss_available(false);
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let (handled, reply) = dispatch(
        &mut state,
        firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &selected_packet(0, 0, &(1_u32 << 9).to_be_bytes()),
    );
    assert!(!handled);
    assert!(reply.is_none());
}

#[test]
fn realtime_packet_response_uses_system_ticks_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0x0102_0304);
    let telemetry = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        telemetry.telemetry(),
        app_data,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataInternal.id(),
        ],
    );
    assert!(handled);

    // Float Out Boy v1.2.1 writes `d->time.now` into realtime packets at
    // `third_party/float-out-boy/src/main.c:1931`; VESC system ticks are 100 us ticks.
    assert_eq!(&packet[4..8], &[1, 2, 3, 4]);
}

#[test]
fn all_data_response_retains_last_beep_reason_like_upstream_fix() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        0,
    ];
    let (handled_first, first) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &request,
    );
    assert!(handled_first);
    let (handled_second, second) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &request,
    );
    assert!(handled_second);

    assert_ne!(first[10] >> 4, 0);
    assert_eq!(second[10] >> 4, first[10] >> 4);
}

#[test]
fn all_data_fault_response_preserves_pending_beep_reason_like_refloat() {
    let faulted = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        0,
    ];

    assert!(send(&mut state, &faulted, 0, &request));
    drop(faulted);

    let healthy = FirmwareTest::new();
    let (handled, response) = send_app_data_reply(
        &mut state,
        healthy.telemetry(),
        SystemInstant::from_ticks(0),
        &request,
    );
    assert!(handled);
    assert_ne!(response[10] >> 4, 0);
}

#[test]
fn dropping_an_all_data_reply_retains_the_last_beep_reason() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        0,
    ];

    assert!(send(&mut state, &firmware, 0, &request));

    let (handled, response) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &request,
    );
    assert!(handled);
    assert_ne!(response[10] >> 4, 0);
}

#[test]
fn malformed_all_data_request_preserves_pending_beep_reason_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    assert!(!send(
        &mut state,
        &firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
        ]
    ));

    let (handled, response) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            0,
        ],
    );
    assert!(handled);
    assert_ne!(response[10] >> 4, 0);
}

#[test]
fn realtime_packet_reports_live_firmware_fault_alert_like_float_out_boy() {
    let now = SystemInstant::from_ticks(42);
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.refresh_runtime_state(firmware.telemetry(), &firmware.imu(), now);
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        now,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataInternal.id(),
        ],
    );
    assert!(handled);

    assert_ne!(
        u32::from_be_bytes([packet[8], packet[9], packet[10], packet[11]]) & (1 << 20),
        0
    );
    assert_eq!(&packet[packet.len() - 9..packet.len() - 5], &[0, 0, 0, 1]);
    assert_eq!(packet.last(), Some(&5));
}

#[test]
fn alerts_list_command_returns_source_header_when_empty() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    assert_eq!(packet, [101, 35, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn alerts_list_command_returns_firmware_fault_name_and_record() {
    let now = SystemInstant::from_ticks(42);
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.refresh_runtime_state(firmware.telemetry(), &firmware.imu(), now);
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        now,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    let name = b"OVER_TEMP_FET";
    assert_eq!(&packet[..11], &[101, 35, 0, 0, 0, 1, 0, 0, 0, 0, 5]);
    assert_eq!(packet[11], u8::try_from(name.len()).unwrap_or(u8::MAX));
    assert_eq!(&packet[12..25], name);
    assert_eq!(&packet[25..34], &[1, 0, 0, 0, 42, 1, 1, 5, 13]);
    assert_eq!(&packet[34..], name);
}

#[test]
fn alerts_list_uses_each_historical_fault_code_for_its_name() {
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverVoltage));
    state.refresh_runtime_state(
        firmware.telemetry(),
        &firmware.imu(),
        SystemInstant::from_ticks(1),
    );
    let firmware =
        firmware.with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    state.refresh_runtime_state(
        firmware.telemetry(),
        &firmware.imu(),
        SystemInstant::from_ticks(2),
    );
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(2),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    assert!(
        packet
            .windows(b"OVER_VOLTAGE".len())
            .any(|name| name == b"OVER_VOLTAGE")
    );
    assert!(
        packet
            .windows(b"OVER_TEMP_FET".len())
            .any(|name| name == b"OVER_TEMP_FET")
    );
}

#[test]
fn alerts_control_clears_the_persistent_fatal_without_hiding_the_live_fault() {
    let now = SystemInstant::from_ticks(42);
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.refresh_runtime_state(firmware.telemetry(), &firmware.imu(), now);

    assert!(send(
        &mut state,
        &firmware,
        now.as_ticks(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsControl.id(),
            1,
        ]
    ));

    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        now,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataInternal.id(),
        ],
    );
    assert!(handled);

    assert_eq!(packet[3] & 0x08, 0);
    assert_eq!(&packet[packet.len() - 9..packet.len() - 5], &[0, 0, 0, 1]);
    assert_eq!(packet.last(), Some(&5));
}

#[test]
fn metadata_packet_response_defaults_to_legacy_info_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
        ],
    );
    assert!(handled);

    assert_eq!(packet, [101, 0, 1, 0, 0]);
}

#[test]
fn metadata_packet_response_sends_realtime_ids_directly() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataInternalIds.id(),
        ],
    );
    assert!(handled);

    // C map: QML asks for this packet at `ui.qml.in:704-705`; Float Out Boy C replies
    // from `third_party/float-out-boy/src/main.c:1876-1901`.
    assert_eq!(packet.len(), 386);
    assert_eq!(
        &packet[..3],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataInternalIds.id(),
            19,
        ]
    );
}

#[test]
fn alerts_list_command_encodes_imu_timeout_alert_without_fault_name() {
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.record_imu_timeout_for_test(SystemInstant::from_ticks(75));
    let (handled, packet) = send_app_data_reply(
        &mut state,
        FirmwareTest::new().telemetry(),
        SystemInstant::from_ticks(75),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    assert_eq!(
        packet,
        [101, 35, 0, 0, 0, 2, 0, 0, 0, 0, 0, 1, 0, 0, 0, 75, 2, 1, 0]
    );
}

#[test]
fn alerts_list_since_zero_returns_records_past_signed_32bit_tick_halfway() {
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let late_tick = 0x8000_0042_u32;
    state.record_imu_timeout_for_test(SystemInstant::from_ticks(late_tick));
    let (handled, packet) = send_app_data_reply(
        &mut state,
        FirmwareTest::new().telemetry(),
        SystemInstant::from_ticks(late_tick),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
            0,
            0,
            0,
            0,
        ],
    );
    assert!(handled);
    assert_eq!(packet[11], 1);
    assert_eq!(&packet[12..16], &late_tick.to_be_bytes());
}

#[test]
fn realtime_data_internal_encodes_full_active_alert_mask_including_imu_timeout() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.record_imu_timeout_for_test(SystemInstant::from_ticks(10));
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(10),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataInternal.id(),
        ],
    );
    assert!(handled);
    let tail_start = packet.len() - 9;
    let alert_mask = u32::from_be_bytes([
        packet[tail_start],
        packet[tail_start + 1],
        packet[tail_start + 2],
        packet[tail_start + 3],
    ]);
    assert_eq!(alert_mask, 0b10);
}

#[test]
fn all_data_encodes_unfiltered_motor_duty_raw() {
    let firmware = FirmwareTest::new().with_runtime_motor(
        vescpkg_rs::ElectricalSpeed::new(vescpkg_rs::Rpm::ZERO),
        vescpkg_rs::VehicleSpeed::new(vescpkg_rs::Speed::from_meters_per_second(0.0)),
        vescpkg_rs::TotalMotorCurrent::new(vescpkg_rs::Current::ZERO),
        vescpkg_rs::InputCurrent::new(vescpkg_rs::Current::ZERO),
        vescpkg_rs::DutyCycle::new(SignedRatio::from_ratio_const(-0.75)),
    );
    let imu = firmware.imu();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.refresh_runtime_state(firmware.telemetry(), &imu, SystemInstant::from_ticks(10));

    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(10),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            1,
        ],
    );
    assert!(handled);
    // Byte 32 is `d->motor.duty_raw * 100 + 128` = 75 + 128 = 203 (not EMA ~128).
    assert_eq!(packet[32], 203);
}

#[test]
fn info_v2_advertises_gnss_capability_when_gnss_has_updated() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(42),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
            2,
            0,
        ],
    );
    assert!(handled);
    let capabilities = u32::from_be_bytes([packet[55], packet[56], packet[57], packet[58]]);
    assert_ne!(capabilities & (1 << 2), 0);

    firmware.set_gnss_available(false);
    let (handled_off, packet_off) = send_app_data_reply(
        &mut state,
        firmware.telemetry(),
        SystemInstant::from_ticks(42),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
            2,
            0,
        ],
    );
    assert!(handled_off);
    let capabilities_off = u32::from_be_bytes([
        packet_off[55],
        packet_off[56],
        packet_off[57],
        packet_off[58],
    ]);
    assert_eq!(capabilities_off & (1 << 2), 0);
}

#[test]
fn info_reports_configured_leds_before_and_during_the_first_aux_tick() {
    use crate::leds::FloatOutBoyLedMode;
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let has_leds = |state: &mut FloatOutBoyPackageState| {
        let (handled, packet) = send_app_data_reply(
            state,
            firmware.telemetry(),
            SystemInstant::from_ticks(42),
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::Info.id(),
                2,
                0,
            ],
        );
        assert!(handled);
        let refloat_protocol::InfoReply::V2(info) =
            refloat_protocol::info::decode_info_app_data(&packet).unwrap()
        else {
            panic!("expected Info v2");
        };
        info.capabilities
            .contains(refloat_protocol::Capabilities::LEDS)
    };
    let mut config = state.serialized_config();
    config[232] = FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    let mut restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert!(has_leds(&mut restarted));
    assert!(has_leds(&mut state));
    let mut owner = crate::package::state::FloatOutBoyInternalLedOwner::new();
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(42));
    assert!(has_leds(&mut state));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.0);
    state.finish_internal_led_step(outcome);
    assert!(has_leds(&mut state));

    config[232] = FloatOutBoyLedMode::Off.id();
    assert!(state.store_serialized_config(&config));
    assert!(!has_leds(&mut state));
    config[232] = FloatOutBoyLedMode::Internal.id();
    for count in [236, 240, 244] {
        config[count] = 0;
    }
    assert!(state.store_serialized_config(&config));
    assert!(!has_leds(&mut state));
}

#[test]
fn info_reads_published_led_and_recorder_flags_while_state_is_locked() {
    use crate::package::FloatOutBoyShared;
    use vescpkg_rs::{AppDataReply, MAX_APP_DATA_PAYLOAD_LEN};

    let firmware = FirmwareTest::new();
    let shared =
        FloatOutBoyShared::from_state_for_test(FloatOutBoyPackageState::new(RideData::default()));
    let mut response = [0; MAX_APP_DATA_PAYLOAD_LEN];
    let mut reply = AppDataReply::new_for_test(&mut response);

    let handled =
        shared.with_state(|_| super::info(&shared, *firmware.firmware(), &mut reply, &[2, 0]));

    assert!(handled);
    assert_ne!(reply.staged_bytes().unwrap_or_default(), []);
}

fn run_realtime_selected(
    shared: &FloatOutBoyShared,
    fw: Firmware,
    telemetry: FirmwareMotorTelemetry,
    ticks: u32,
    payload: &[u8],
) -> Option<Vec<u8>> {
    use vescpkg_rs::MAX_APP_DATA_PAYLOAD_LEN;
    let mut response = [0_u8; MAX_APP_DATA_PAYLOAD_LEN];
    let mut reply = AppDataReply::new_for_test(&mut response);
    super::realtime_selected(shared, fw, telemetry, &mut reply, payload, &mut || {
        SystemInstant::from_ticks(ticks)
    })?;
    Some(reply.staged_bytes().unwrap_or_default().to_vec())
}

fn float32_auto_bytes(value: f32) -> [u8; 4] {
    vesc_protocol::buffer::float32_auto_bits(value).to_be_bytes()
}

#[test]
fn selected_realtime_ride_imu_preserves_reset_epochs() {
    use refloat_protocol::RtMask1;

    let ride = sample_all_data_payloads();
    let firmware = crate::package::test_support::sample_reply_telemetry().firmware(&ride);
    let state = FloatOutBoyPackageState::new(ride);
    let epoch = state.ride_telemetry_snapshot().1.balance_reset_epoch;
    let (shared, mut imu_perms) = FloatOutBoyShared::from_state_with_imu_perms_for_test(state);

    let mask1 =
        (RtMask1::PITCH | RtMask1::BALANCE_PITCH | RtMask1::ROLL | RtMask1::BALANCE_CURRENT).bits();
    let packet = selected_packet(1, mask1, &[]);
    let read = || {
        run_realtime_selected(
            &shared,
            *firmware.firmware(),
            firmware.telemetry(),
            9,
            &packet[2..],
        )
        .unwrap()
    };
    let mut frame = ImuToMainTelemetry {
        pitch: vescpkg_rs::Angle::from_degrees(11.0),
        balance_pitch: vescpkg_rs::Angle::from_degrees(22.0),
        roll: vescpkg_rs::Angle::from_degrees(33.0),
        balance_current: vescpkg_rs::MotorCurrent::new(vescpkg_rs::Current::from_amps(44.0)),
        applied_balance_reset_epoch: epoch.wrapping_add(1),
        ..Default::default()
    };
    let ride_expected: Vec<u8> = [
        ride.pitch().as_degrees(),
        ride.balance_pitch().as_degrees(),
        ride.roll().as_degrees(),
        ride.balance_current().current().as_amps(),
    ]
    .into_iter()
    .flat_map(float32_auto_bytes)
    .collect();

    assert_eq!(&read()[15..], ride_expected.as_slice());
    shared.imu_to_main.write_ref(&mut imu_perms.imu_tx, &frame);
    assert_eq!(&read()[15..], ride_expected.as_slice());
    frame.applied_balance_reset_epoch = epoch;
    shared.imu_to_main.write_ref(&mut imu_perms.imu_tx, &frame);
    let imu_expected: Vec<u8> = [11.0, 22.0, 33.0, 44.0]
        .into_iter()
        .flat_map(float32_auto_bytes)
        .collect();
    assert_eq!(&read()[15..], imu_expected.as_slice());
}
