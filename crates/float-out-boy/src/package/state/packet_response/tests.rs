use super::super::FloatOutBoyPackageState;
use super::*;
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

impl FloatOutBoyPackageState {
    fn selected_live_values(
        &self,
        request: FloatOutBoyRealtimeSelectedRequest,
    ) -> FloatOutBoyRealtimeLiveValues {
        let mask = RtMask1::from_bits_retain(request.mask1());
        let mut live_values = FloatOutBoyRealtimeLiveValues::default();
        if mask.contains(RtMask1::LOOP_FREQUENCY) {
            live_values = live_values.with_control_frequency(self.imu_frequency);
        }
        if mask.contains(RtMask1::REMOTE_INPUT) {
            live_values = live_values.with_remote_input(self.remote_control.input());
        }
        live_values
    }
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
    assert_eq!(request.mask1(), 0x0102_0304);
    assert_eq!(request.mask2(), 0);
}

#[test]
fn reads_complete_second_mask_and_ignores_trailing_bytes() {
    let request =
        FloatOutBoyRealtimeSelectedRequest::parse(&[1, 0, 0, 0, 0, 0xaa, 0xbb, 0xcc, 0xdd, 0xee])
            .expect("request");
    assert_eq!(request.precision(), FloatOutBoyRealtimePrecision::Float32);
    assert_eq!(request.mask2(), 0xaabb_ccdd);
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
fn selected_telemetry_updates_only_requested_fields() {
    let source = crate::package::test_support::sample_reply_telemetry();
    let firmware = FirmwareTest::new()
        .with_temperatures(
            source.temperatures().mosfet(),
            source.temperatures().motor(),
        )
        .with_ride_totals(
            source.odometer(),
            source.discharged_charge(),
            source.charged_charge(),
            source.discharged_energy(),
            source.charged_energy(),
            source.battery_level(),
        )
        .with_trip_distance(source.distance_abs())
        .with_d_axis_current(Some(vescpkg_rs::DCurrent::new(
            vescpkg_rs::Current::from_amps(-4.0),
        )));
    let telemetry = firmware.telemetry();
    let baseline = sample_all_data_payloads();
    let sample = |mask1, mask2| {
        let mut payloads = baseline;
        let live = sample_telemetry(&mut payloads, telemetry, mask1, mask2);
        (payloads, live)
    };
    assert_eq!(
        sample(RtMask1::PITCH, RtMask2::empty()),
        (baseline, FloatOutBoyAllDataLiveValues::default())
    );
    let blank = FloatOutBoyAllDataLiveValues::default();
    let empty = blank.temperatures();
    for (mask, expected) in [
        (
            RtMask1::BATTERY_SOC,
            blank.with_battery_level(source.battery_level()),
        ),
        (
            RtMask1::MOSFET_TEMP,
            blank.with_temperatures(empty.with_mosfet(source.temperatures().mosfet())),
        ),
        (
            RtMask1::MOTOR_TEMP,
            blank.with_temperatures(empty.with_motor(source.temperatures().motor())),
        ),
    ] {
        assert_eq!(sample(mask, RtMask2::empty()), (baseline, expected));
    }
    for (mask, expected) in [
        (
            RtMask2::DISTANCE_ABS,
            blank.with_distance_abs(source.distance_abs()),
        ),
        (RtMask2::ODOMETER, blank.with_odometer(source.odometer())),
        (
            RtMask2::AMP_HOURS,
            blank.with_discharged_charge(source.discharged_charge()),
        ),
        (
            RtMask2::AMP_HOURS_CHARGED,
            blank.with_charged_charge(source.charged_charge()),
        ),
        (
            RtMask2::WATT_HOURS,
            blank.with_discharged_energy(source.discharged_energy()),
        ),
        (
            RtMask2::WATT_HOURS_CHARGED,
            blank.with_charged_energy(source.charged_energy()),
        ),
        (
            RtMask2::MOTOR_ID,
            blank.with_foc_id_current(Some(vescpkg_rs::MotorCurrent::new(
                vescpkg_rs::Current::from_amps(-4.0),
            ))),
        ),
    ] {
        assert_eq!(sample(RtMask1::empty(), mask), (baseline, expected));
    }
    let voltage = BatteryVoltage::new(telemetry.input_voltage().voltage());
    assert_eq!(
        sample(RtMask1::BATTERY_VOLTAGE, RtMask2::empty()),
        (baseline.with_motor_battery_voltage(voltage), blank)
    );
}

#[test]
fn selected_snapshot_reads_live_state_only_for_selected_live_fields() {
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state
        .remote_control
        .set_input(vescpkg_rs::SignedRatio::from_ratio_const(0.75));

    let selected = |mask: RtMask1| {
        let packet = selected_packet(0, mask.bits(), &[]);
        let request = FloatOutBoyRealtimeSelectedRequest::parse(&packet[2..]).unwrap();
        state.selected_live_values(request)
    };
    assert_eq!(
        selected(RtMask1::empty()),
        FloatOutBoyRealtimeLiveValues::default()
    );
    let remote = selected(RtMask1::REMOTE_INPUT);
    assert_f32_eq!(remote.remote_input().as_ratio(), 0.75);
    assert_f32_eq!(remote.control_frequency().as_hertz(), 0.0);
    let frequency = selected(RtMask1::LOOP_FREQUENCY);
    assert_eq!(frequency.control_frequency(), state.imu_frequency);
    assert_f32_eq!(frequency.remote_input().as_ratio(), 0.0);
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
    state.alert_tracker.record_alert(
        crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID,
        true,
        SystemInstant::from_ticks(75),
    );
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
    state.alert_tracker.record_alert(
        crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID,
        true,
        SystemInstant::from_ticks(late_tick),
    );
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
    state.alert_tracker.record_alert(
        crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID,
        true,
        SystemInstant::from_ticks(10),
    );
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
    assert_eq!(
        alert_mask,
        1 << (crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID - 1)
    );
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
    assert_eq!(has_leds(&mut restarted), cfg!(feature = "alloc"));
    assert_eq!(has_leds(&mut state), cfg!(feature = "alloc"));
    let mut owner = crate::package::state::FloatOutBoyInternalLedOwner::new();
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(42));
    assert_eq!(has_leds(&mut state), cfg!(feature = "alloc"));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.0);
    state.finish_internal_led_step(outcome);
    assert_eq!(has_leds(&mut state), cfg!(feature = "alloc"));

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
