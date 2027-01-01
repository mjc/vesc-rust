use crate::package::RideData;
use crate::protocol::{
    FLOAT_OUT_BOY_REALTIME_DATA_ITEMS, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyBeepReason, FloatOutBoyChargingState,
    FloatOutBoyDarkRideState, FloatOutBoyDataRecorderFlags, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem,
    FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
    encode_float_out_boy_all_data_fault_response, parse_all_data_mode,
};
use vescpkg_rs::test_support::{FirmwareTest, TestPackage};
use vescpkg_rs::*;

fn encode_all_data(
    payloads: &RideData,
    live: crate::package::test_support::ReplyTelemetry,
    mode: u8,
) -> std::vec::Vec<u8> {
    let mut buf = [0_u8; 64];
    let firmware = live.firmware(payloads);
    let len = payloads
        .encode_response_into(firmware.telemetry(), mode, &mut buf)
        .expect("all-data response fits in 64 bytes");
    buf[..len].to_vec()
}

#[test]
fn test_package_lib_init_installs_state_and_runs_startup() {
    let firmware = FirmwareTest::new();
    let package = TestPackage::<crate::FloatOutBoyPackage>::start(&firmware)
        .expect("start Float Out Boy package in host tests");
    // Upstream Float Out Boy v1.2.1 installs `stop`/`Data *` at
    // `third_party/float-out-boy/src/main.c:2431-2432` before the registration tail at
    // `third_party/float-out-boy/src/main.c:2456-2459`; host test builds run
    // the full startup sequence against the `test-support` firmware shims.
    assert!(!package.shared().runtime_flags().startup_configured());
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}

#[test]
fn package_author_builds_source_startup_all_data_payload() {
    let payloads = RideData::default();
    let response = encode_all_data(
        &payloads,
        crate::package::test_support::ReplyTelemetry::default(),
        4,
    );

    assert_eq!(
        (payloads.ride_state(), payloads.beep_reason()),
        (
            FloatOutBoyRideState::new(
                FloatOutBoyRunState::Startup,
                FloatOutBoyMode::Normal,
                FloatOutBoySetpointAdjustment::None,
                FloatOutBoyStopCondition::None,
            ),
            FloatOutBoyBeepReason::None,
        )
    );
    assert_eq!(payloads.footpad().state(), FloatOutBoyFootpadState::None);
    assert_eq!(
        response.as_slice(),
        &[
            101, 10, 4, 0, 0, 0, 0, 0, 0, 32, 0, 0, 0, 128, 128, 128, 128, 128, 128, 0, 0, 128, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 128, 222, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0,
        ],
    );
}

#[test]
fn package_author_reads_float_out_boy_state_as_enums_not_bool_or_integer_flags() {
    let ready_pitch_fault = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::Pitch,
    );
    let running_tiltback = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        FloatOutBoyStopCondition::None,
    );

    assert_eq!(ready_pitch_fault.float_state_compat(), 6);
    assert_eq!(running_tiltback.float_state_compat(), 2);
    assert_eq!(running_tiltback.setpoint_adjustment_compat(), 4);
    assert_eq!(
        running_tiltback
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .float_state_compat(),
        2
    );
    assert_eq!(
        running_tiltback
            .with_charging(FloatOutBoyChargingState::Charging)
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .float_state_compat(),
        14
    );
}

#[test]
fn package_author_reads_every_float_out_boy_state_wire_id() {
    for (value, id) in [
        (FloatOutBoyRunState::Disabled, 0),
        (FloatOutBoyRunState::Startup, 1),
        (FloatOutBoyRunState::Ready, 2),
        (FloatOutBoyRunState::Running, 3),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyRunState::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoyMode::Normal, 0),
        (FloatOutBoyMode::Handtest, 1),
        (FloatOutBoyMode::Flywheel, 2),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyMode::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoyStopCondition::None, 0),
        (FloatOutBoyStopCondition::Pitch, 1),
        (FloatOutBoyStopCondition::Roll, 2),
        (FloatOutBoyStopCondition::SwitchHalf, 3),
        (FloatOutBoyStopCondition::SwitchFull, 4),
        (FloatOutBoyStopCondition::ReverseStop, 5),
        (FloatOutBoyStopCondition::Quickstop, 6),
        (FloatOutBoyStopCondition::ImuTimeout, 7),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyStopCondition::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoySetpointAdjustment::None, 0),
        (FloatOutBoySetpointAdjustment::Centering, 1),
        (FloatOutBoySetpointAdjustment::ReverseStop, 2),
        (FloatOutBoySetpointAdjustment::PushbackSpeed, 5),
        (FloatOutBoySetpointAdjustment::PushbackDuty, 6),
        (FloatOutBoySetpointAdjustment::PushbackError, 7),
        (FloatOutBoySetpointAdjustment::PushbackHighVoltage, 10),
        (FloatOutBoySetpointAdjustment::PushbackLowVoltage, 11),
        (FloatOutBoySetpointAdjustment::PushbackTemperature, 12),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoySetpointAdjustment::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoyBeepReason::None, 0),
        (FloatOutBoyBeepReason::LowVoltage, 1),
        (FloatOutBoyBeepReason::HighVoltage, 2),
        (FloatOutBoyBeepReason::TempFet, 3),
        (FloatOutBoyBeepReason::TempMotor, 4),
        (FloatOutBoyBeepReason::Current, 5),
        (FloatOutBoyBeepReason::Duty, 6),
        (FloatOutBoyBeepReason::Sensors, 7),
        (FloatOutBoyBeepReason::LowBattery, 8),
        (FloatOutBoyBeepReason::Idle, 9),
        (FloatOutBoyBeepReason::Error, 10),
        (FloatOutBoyBeepReason::Speed, 11),
        (FloatOutBoyBeepReason::TempCellUnder, 12),
        (FloatOutBoyBeepReason::TempCellOver, 13),
        (FloatOutBoyBeepReason::CellLowVoltage, 14),
        (FloatOutBoyBeepReason::CellHighVoltage, 15),
        (FloatOutBoyBeepReason::CellBalance, 16),
        (FloatOutBoyBeepReason::BmsConnection, 17),
        (FloatOutBoyBeepReason::BmsTempOver, 18),
        (FloatOutBoyBeepReason::FirmwareFault, 19),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyBeepReason::try_from(id), Ok(value));
    }
}

#[test]
fn package_author_parses_all_data_requests_without_raw_packet_checks() {
    let mode = parse_all_data_mode(&[4]).expect("all-data mode 4 payload should parse");

    assert_eq!(mode, 4);
    assert!(parse_all_data_mode(&[]).is_none());
    assert!(parse_all_data_mode(&[4, 1]).is_none());
    assert_eq!(
        parse_all_data_mode(&[9]).expect("Float Out Boy source accepts high all-data modes"),
        9
    );
}

#[test]
fn package_author_builds_realtime_data_header_without_raw_bit_flags() {
    let ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
        FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        FloatOutBoyStopCondition::Quickstop,
    )
    .with_charging(FloatOutBoyChargingState::Charging)
    .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
    .with_darkride(FloatOutBoyDarkRideState::Active);
    let recorder = FloatOutBoyDataRecorderFlags::RECORDING | FloatOutBoyDataRecorderFlags::AUTOSTOP;
    let header = FloatOutBoyRealtimeDataHeader::new(
        SystemInstant::from_ticks(123_456),
        ride_state,
        FloatOutBoyFootpadState::Both,
        FloatOutBoyBeepReason::FirmwareFault,
    )
    .with_data_recorder(recorder)
    .with_fatal_error(true);

    assert_eq!(header.timestamp().as_ticks(), 123_456);
    assert_eq!(header.data_mask_compat(), 0b0000_0111);
    assert_eq!(header.extra_flags_compat(), 1);
    assert_eq!(header.state_flags_compat(), 0x23f3_b613);
}

#[test]
fn package_author_reads_realtime_data_item_ids_as_typed_contract() {
    assert_eq!(
        FLOAT_OUT_BOY_REALTIME_DATA_ITEMS.map(FloatOutBoyRealtimeDataItem::id),
        [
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
        FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS.map(FloatOutBoyRealtimeDataItem::id),
        [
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
    assert_eq!(
        FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.map(FloatOutBoyRealtimeDataItem::id),
        [
            "control.dt",
            "control.freq",
            "control.latency",
            "erpm",
            "dir_current",
            "duty_cycle",
            "batt_voltage",
            "pitch",
            "balance_pitch",
            "setpoint",
            "atr.setpoint",
            "torque_tilt.setpoint",
            "balance_current",
            "atr.transition_boost",
        ]
    );
}

#[test]
fn package_author_encodes_all_data_base_response_like_float_out_boy_v1_2_1() {
    let payload = crate::package::test_support::sample_all_data_payloads();

    let mut buf = [0; 34];
    let live = crate::package::test_support::sample_reply_telemetry();
    let firmware = live.firmware(&payload);
    assert_eq!(
        payload.encode_response_into(firmware.telemetry(), 1, &mut buf),
        Ok(34)
    );
    assert_eq!(
        buf,
        [
            101, 10, 1, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6,
        ]
    );
}

#[test]
fn all_data_short_buffers_stop_before_the_first_incomplete_block() {
    let ride = crate::package::test_support::sample_all_data_payloads();
    let live = crate::package::test_support::sample_reply_telemetry();
    let full = encode_all_data(
        &ride,
        crate::package::test_support::sample_reply_telemetry(),
        4,
    );
    let firmware = live.firmware(&ride);
    let mut start = 0;
    for width in [34, 7, 13, 4] {
        for remaining in 0..width {
            let mut buf = [0xaa; 58];
            let result =
                ride.encode_response_into(firmware.telemetry(), 4, &mut buf[..start + remaining]);
            assert_eq!(
                result,
                Err(vesc_protocol::CursorError::new(remaining, width))
            );
            assert_eq!(buf[..start], full[..start]);
            assert!(buf[start..].iter().all(|&byte| byte == 0xaa));
        }
        start += width;
    }
    assert_eq!(start, full.len());
}

#[test]
fn package_author_encodes_all_data_fault_response_like_float_out_boy_v1_2_1() {
    assert_eq!(
        encode_float_out_boy_all_data_fault_response(FirmwareFaultWireCode::from_wire_code(5)),
        [101, 10, 69, 5]
    );
}

#[test]
fn package_author_dispatches_all_data_responses_from_typed_request_mode() {
    let payloads = crate::package::test_support::sample_all_data_payloads();

    assert_eq!(
        encode_all_data(
            &payloads,
            crate::package::test_support::sample_reply_telemetry(),
            1,
        )
        .as_slice(),
        &[
            101, 10, 1, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6,
        ]
    );
    assert_eq!(
        encode_all_data(
            &payloads,
            crate::package::test_support::sample_reply_telemetry(),
            2,
        )
        .as_slice(),
        &[
            101, 10, 2, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6, 66, 128, 0, 0, 88, 103, 0,
        ]
    );
    assert_eq!(
        encode_all_data(
            &payloads,
            crate::package::test_support::sample_reply_telemetry(),
            3,
        )
        .as_slice(),
        &[
            101, 10, 3, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6, 66, 128, 0, 0, 88, 103, 0, 0,
            1, 226, 64, 0, 32, 0, 8, 0, 170, 0, 19, 144,
        ]
    );
    assert_eq!(
        encode_all_data(
            &payloads,
            crate::package::test_support::sample_reply_telemetry(),
            9,
        )
        .as_slice(),
        &[
            101, 10, 9, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6, 66, 128, 0, 0, 88, 103, 0, 0,
            1, 226, 64, 0, 32, 0, 8, 0, 170, 0, 19, 144, 0, 12, 3, 56,
        ]
    );
}

#[test]
fn package_code_lisp_sets_coulomb_batt_soc_mode() {
    assert!(include_str!("../../package/code.lisp").contains("(trap (set-batt-soc-mode 2))"));
}
