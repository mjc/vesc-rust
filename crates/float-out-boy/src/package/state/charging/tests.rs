use super::*;
use crate::package::test_support::{
    board, sample_all_data_payloads, sample_all_data_payloads_with_ride_state, send,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    FloatOutBoyRunState,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{AdcVoltage, Angle, SystemInstant};

fn ready_payloads() -> RideData {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal)
}

fn handle_packet(mut payloads: RideData, bytes: &[u8]) -> Option<RideData> {
    let (command, payload) = vesc_protocol::app_data::parse_app_data_command::<
        FloatOutBoyAppDataCommand,
    >(bytes, FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID)?;
    if command != FloatOutBoyAppDataCommand::ChargingState {
        return None;
    }
    let command = ChargingStateCommand::decode(payload)?;
    handle_command(&mut payloads, command).then_some(payloads)
}

#[test]
fn charging_state_command_updates_status_and_mode4_payload_like_float_out_boy() {
    let payloads = handle_packet(
        ready_payloads(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::ChargingState.id(),
            151,
            1,
            1,
            244,
            0,
            123,
        ],
    )
    .expect("charging state packet should decode");

    assert_eq!(
        payloads.ride_state().charging(),
        FloatOutBoyChargingState::Charging
    );
    assert_f32_eq!(payloads.charging_current().current().as_amps(), 12.3);
    assert_f32_eq!(payloads.charging_voltage().voltage().as_volts(), 50.0);
}

#[test]
fn charging_packet_preserves_signed_current_and_zeroes_inactive_measurements() {
    let packet = |charging, current: [u8; 2]| {
        handle_packet(
            ready_payloads(),
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::ChargingState.id(),
                151,
                charging,
                1,
                244,
                current[0],
                current[1],
            ],
        )
        .expect("charging state packet should decode")
    };

    let charging = packet(1, (-123_i16).to_be_bytes());
    assert_f32_eq!(charging.charging_current().current().as_amps(), -12.3);

    let inactive = packet(0, 123_i16.to_be_bytes());
    assert_f32_eq!(inactive.charging_current().current().as_amps(), 0.0);
    assert_f32_eq!(inactive.charging_voltage().voltage().as_volts(), 0.0);
}

#[test]
fn charging_packet_rejects_short_inactive_measurements_like_float_out_boy() {
    assert!(
        handle_packet(
            ready_payloads(),
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::ChargingState.id(),
                151,
                0,
            ],
        )
        .is_none()
    );
}

#[test]
fn charging_times_out_after_five_seconds_and_allows_ready_to_engage() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.set_balance_filter_for_test(crate::balance::BalanceFilter::default());
    let packet = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ChargingState.id(),
        151,
        1,
        1,
        244,
        0,
        123,
    ];
    assert!(send(&mut state, &telemetry, 10_000, &packet));

    state.refresh_main_loop_runtime_state(
        telemetry.telemetry(),
        &telemetry.imu(),
        telemetry.motor(),
        AdcVoltage::new(Voltage::from_volts(2.5)),
        AdcVoltage::new(Voltage::from_volts(2.5)),
        SystemInstant::from_ticks(60_000),
    );
    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.charging(), FloatOutBoyChargingState::Charging);
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);

    state.refresh_main_loop_runtime_state(
        telemetry.telemetry(),
        &telemetry.imu(),
        telemetry.motor(),
        AdcVoltage::new(Voltage::from_volts(2.5)),
        AdcVoltage::new(Voltage::from_volts(2.5)),
        SystemInstant::from_ticks(60_001),
    );
    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.charging(), FloatOutBoyChargingState::NotCharging);
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
}

#[test]
fn charging_packet_is_ignored_while_running() {
    let mut payloads = sample_all_data_payloads();
    payloads.set_ride_state(
        payloads
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Running)
            .with_charging(FloatOutBoyChargingState::NotCharging),
    );
    let packet = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ChargingState.id(),
        151,
        1,
        1,
        244,
        0,
        123,
    ];
    let (command, payload) = vesc_protocol::app_data::parse_app_data_command::<
        FloatOutBoyAppDataCommand,
    >(&packet, FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID)
    .expect("charging packet should parse");
    assert_eq!(command, FloatOutBoyAppDataCommand::ChargingState);

    let before_voltage = payloads.charging_voltage();
    let before_current = payloads.charging_current();
    let command = ChargingStateCommand::decode(payload).expect("valid charging command");
    assert!(!handle_command(&mut payloads, command));
    assert_eq!(
        payloads.ride_state().charging(),
        FloatOutBoyChargingState::NotCharging
    );
    assert_eq!(payloads.charging_voltage(), before_voltage);
    assert_eq!(payloads.charging_current(), before_current);
}

#[test]
fn charging_timeout_clears_voltage_and_current() {
    let mut payloads = handle_packet(
        ready_payloads(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::ChargingState.id(),
            151,
            1,
            1,
            244,
            0,
            123,
        ],
    )
    .expect("charging packet should decode");

    timeout(
        &mut payloads,
        SystemInstant::from_ticks(60_001),
        SystemInstant::from_ticks(10_000),
    );

    assert_eq!(
        payloads.ride_state().charging(),
        FloatOutBoyChargingState::NotCharging
    );
    assert_f32_eq!(payloads.charging_voltage().voltage().as_volts(), 0.0);
    assert_f32_eq!(payloads.charging_current().current().as_amps(), 0.0);
}
