use super::*;
use crate::protocol::FloatOutBoyChargingState;

fn running_normal() -> FloatOutBoyRideState {
    FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    )
}

#[test]
fn state_transition_stop_action_sets_ready_and_clears_wheelslip() {
    let previous = running_normal().with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let output = previous.stopped(StopCause::Fault(FloatOutBoyStopCondition::Quickstop));

    // Upstream `state_stop` writes READY and clears wheelslip at
    // `third_party/float-out-boy/src/state.c:29-33`; this takes precedence over
    // engage in the caller's ordered loop.
    assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(output.stop_condition(), FloatOutBoyStopCondition::Quickstop);
    assert_eq!(
        output.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(output.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn state_transition_flywheel_footpad_stop_preserves_stop_reason() {
    let previous = running_normal()
        .with_stop_condition(FloatOutBoyStopCondition::Pitch)
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let output = previous.stopped(StopCause::FlywheelFootpad);

    assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(output.stop_condition(), FloatOutBoyStopCondition::Pitch);
    assert_eq!(output.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn state_transition_engage_sets_running_centering_and_clears_stop_like_float_out_boy() {
    let previous = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::Pitch,
    )
    .with_charging(FloatOutBoyChargingState::NotCharging);
    let output = previous.engaged();

    // Upstream `state_engage` writes RUNNING, SAT_CENTERING, and STOP_NONE
    // at `third_party/float-out-boy/src/state.c:36-39`.
    assert_eq!(output.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(
        output.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::Centering
    );
    assert_eq!(output.stop_condition(), FloatOutBoyStopCondition::None);
}

#[test]
fn state_transition_preserves_pushback_without_stop_or_engage() {
    let mut state = FloatOutBoyPackageState::default();
    state.all_data_payloads.ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoyStopCondition::None,
    );
    let telemetry = snapshot_with_temps(25.0, 25.0);
    let imu = ImuRuntimeSnapshot {
        is_ready: false,
        pitch: Angle::ZERO,
        roll: Angle::ZERO,
        yaw: Angle::ZERO,
    };

    let (restore, trigger) = refresh(
        &mut state,
        &telemetry,
        &imu,
        SystemInstant::from_ticks(0),
        VescSeconds::from_seconds(0.001),
    );

    assert_eq!(restore, None);
    assert_eq!(trigger, None);
    let output = state.all_data_payloads.ride_state();
    assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        output.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty,
    );
    assert_eq!(output.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn flywheel_abort_skips_engagement_and_resets_control_only_on_startup() {
    use FloatOutBoyRunState::{Ready, Startup};
    use vescpkg_rs::{DutyCycle, SeqlockVersion};

    let telemetry = snapshot_with_temps(25.0, 25.0);
    let initial = Angle::from_degrees(9.0);
    let duty = DutyCycle::new(SignedRatio::clamped(0.4));
    for run in [Startup, Ready] {
        let mut state = crate::package::test_support::board(run, FloatOutBoyMode::Flywheel);
        state.all_data_payloads.duty_cycle = duty;
        state.runtime_board_setpoint = initial;
        state
            .flywheel
            .activate((Angle::from_degrees(80.0), Angle::from_degrees(30.0)));
        state.imu_cfg_ver = SeqlockVersion::INITIAL;
        state.beeper.set_enabled(true);
        let imu = ImuRuntimeSnapshot {
            is_ready: run == Startup,
            pitch: Angle::from_degrees(2.5),
            roll: Angle::ZERO,
            yaw: Angle::ZERO,
        };
        let (exit, trigger) = refresh(
            &mut state,
            &telemetry,
            &imu,
            SystemInstant::from_ticks(0),
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        );

        let exit = exit.expect("flywheel abort returns exit token");
        assert_eq!(trigger, None);
        let output = state.all_data_payloads.ride_state();
        assert_eq!(output.run_state(), Ready);
        assert_eq!(output.mode(), FloatOutBoyMode::Flywheel);
        assert_eq!(state.imu_cfg_ver, SeqlockVersion::UNINITIALIZED);
        assert_eq!(state.all_data_payloads.pitch, imu.pitch);
        assert_eq!(state.all_data_payloads.balance_pitch, imu.pitch);
        assert_eq!(state.all_data_payloads.roll, imu.roll);
        let (expected_duty, target) = if run == Startup {
            (DutyCycle::default(), imu.pitch)
        } else {
            (duty, initial)
        };
        assert_eq!(state.all_data_payloads.duty_cycle, expected_duty);
        assert_eq!(state.runtime_board_setpoint, target);

        vescpkg_rs::test_support::with_firmware_effects(|io| {
            state.complete_flywheel_exit(exit, io, SystemInstant::from_ticks(0));
        });
        assert_eq!(
            state.all_data_payloads.ride_state().mode(),
            FloatOutBoyMode::Normal
        );
    }
}

#[test]
fn state_transition_records_requested_stop_conditions_as_ready() {
    for condition in [
        FloatOutBoyStopCondition::SwitchFull,
        FloatOutBoyStopCondition::SwitchHalf,
        FloatOutBoyStopCondition::Quickstop,
        FloatOutBoyStopCondition::Pitch,
        FloatOutBoyStopCondition::Roll,
        FloatOutBoyStopCondition::ReverseStop,
    ] {
        let output = running_normal().stopped(StopCause::Fault(condition));

        assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
        assert_eq!(output.stop_condition(), condition);
    }
}

use FloatOutBoyBeepReason as Reason;
use FloatOutBoyBeeperAlert as Alert;
use FloatOutBoySetpointAdjustment as Adjustment;

fn protective_state(mode: FloatOutBoyMode, duty: f32) -> FloatOutBoyPackageState {
    use crate::config::FloatOutBoyConfigImage as Field;

    let mut state = FloatOutBoyPackageState::default();
    state.config.edit_via_wire(|editor| {
        assert!(editor.set(Field::DUTY_PUSHBACK_ANGLE_FIELD, Angle::from_degrees(6.0)));
        assert!(editor.set(
            Field::DUTY_PUSHBACK_THRESHOLD_FIELD,
            Ratio::from_ratio_const(0.8),
        ));
        assert!(editor.set(
            Field::HIGH_VOLTAGE_PUSHBACK_ANGLE_FIELD,
            Angle::from_degrees(7.0),
        ));
        assert!(editor.set(
            Field::LOW_VOLTAGE_PUSHBACK_ANGLE_FIELD,
            Angle::from_degrees(9.0),
        ));
        assert!(editor.set(
            Field::LOW_VOLTAGE_THRESHOLD_FIELD,
            Voltage::from_volts(60.0),
        ));
        assert!(editor.set(
            Field::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(20),
        ));
    });
    state.motor_config.mosfet_temperature_limit_start =
        vescpkg_rs::TemperatureLimitStart::new(Temperature::from_degrees_celsius(85.0));
    state.motor_config.motor_temperature_limit_start =
        vescpkg_rs::TemperatureLimitStart::new(Temperature::from_degrees_celsius(95.0));
    state.all_data_payloads.ride_state = running_normal().with_mode(mode);
    state.all_data_payloads.duty_cycle = vescpkg_rs::DutyCycle::new(SignedRatio::clamped(duty));
    state
}

fn protective_tick(mode: FloatOutBoyMode, adjustment: Adjustment, motor_erpm: f32) -> ControlTick {
    ControlTick {
        ride_state: running_normal()
            .with_mode(mode)
            .with_setpoint_adjustment(adjustment),
        beep_reason: FloatOutBoyBeepReason::Sensors,
        beeper_alert: Some(FloatOutBoyBeeperAlert::Short(1)),
        balance_pitch: Angle::ZERO,
        imu_pitch: Angle::ZERO,
        imu_roll: Angle::ZERO,
        motor_erpm: Rpm::from_revolutions_per_minute(motor_erpm),
        footpad: FloatOutBoyFootpadState::Both,
    }
}

fn snapshot_with_temps(mosfet_c: f32, motor_c: f32) -> MotorRuntimeSnapshot {
    let telemetry = vescpkg_rs::test_support::FirmwareTest::new().with_temperatures(
        vescpkg_rs::MosfetTemperature::new(Temperature::from_degrees_celsius(mosfet_c)),
        vescpkg_rs::MotorTemperature::new(Temperature::from_degrees_celsius(motor_c)),
    );
    super::super::motor_runtime::snapshot_motor_runtime(telemetry.telemetry())
}

fn voltage_status(volts: f32, bms_faults: BmsFaults) -> VoltageStatus {
    VoltageStatus {
        high_voltage_threshold: Voltage::from_volts(75.0),
        battery_voltage: Voltage::from_volts(volts),
        bms_faults,
    }
}

#[test]
fn protective_warning_outcomes_distinguish_hold_from_zero_target() {
    let held = Angle::from_degrees(4.5);
    let telemetry = snapshot_with_temps(25.0, 25.0);
    let mut state = protective_state(FloatOutBoyMode::Normal, 0.2);
    state.runtime_board_setpoint = held;
    state.high_voltage_ticks = SystemInstant::from_ticks(1_000);
    state.all_data_payloads.currents = super::super::FloatOutBoyRealtimeMotorCurrents::new(
        vescpkg_rs::MotorCurrent::default(),
        vescpkg_rs::DirectionalMotorCurrent::new(Current::from_amps(40.0)),
        vescpkg_rs::DirectionalMotorCurrent::default(),
        vescpkg_rs::BatteryCurrent::default(),
    );
    for (volts, reason, expected) in [
        (75.5, Reason::HighVoltage, held),
        (59.0, Reason::LowVoltage, Angle::ZERO),
    ] {
        let mut phase = protective_tick(FloatOutBoyMode::Normal, Adjustment::PushbackDuty, 500.0);
        let voltage = voltage_status(volts, BmsFaults::empty());
        let target = protective_setpoint(
            &state,
            &telemetry,
            &phase,
            SystemInstant::from_ticks(6_000),
            voltage,
        )
        .apply(&mut phase);
        assert_eq!(target, expected);
        assert_eq!(phase.ride_state.setpoint_adjustment(), Adjustment::None);
        assert_eq!(phase.beep_reason, reason);
        assert_eq!(phase.beeper_alert, Some(Alert::Short(3)));
    }
}

#[test]
fn protective_duty_preserves_alert_and_flywheel_adjustment() {
    let telemetry = snapshot_with_temps(25.0, 25.0);
    let voltage = voltage_status(76.5, BmsFaults::CONNECTION | BmsFaults::CELL_OVER_VOLTAGE);
    for (mode, rpm, angle, expected) in [
        (
            FloatOutBoyMode::Flywheel,
            -500.0,
            -6.0,
            Adjustment::PushbackSpeed,
        ),
        (
            FloatOutBoyMode::Normal,
            500.0,
            6.0,
            Adjustment::PushbackDuty,
        ),
    ] {
        let state = protective_state(mode, 0.9);
        let mut phase = protective_tick(mode, Adjustment::PushbackSpeed, rpm);
        let target = protective_setpoint(
            &state,
            &telemetry,
            &phase,
            SystemInstant::from_ticks(1_000),
            voltage,
        )
        .apply(&mut phase);
        assert_eq!(target, Angle::from_degrees(angle));
        assert_eq!(phase.ride_state.setpoint_adjustment(), expected);
        assert_eq!(phase.beep_reason, Reason::Sensors);
        assert_eq!(phase.beeper_alert, Some(Alert::Short(1)));
    }
}

#[test]
fn temperature_warning_precedes_motor_and_cell_faults_at_the_tiltback_boundary() {
    let mut state = protective_state(FloatOutBoyMode::Normal, 0.0);
    state.runtime_board_setpoint = Angle::from_degrees(-3.5);
    let voltage = voltage_status(65.0, BmsFaults::CELL_OVER_TEMPERATURE);
    for (fet, expected, angle) in [
        (83.0, Adjustment::None, -3.5),
        (83.1, Adjustment::PushbackTemperature, -9.0),
    ] {
        let telemetry = snapshot_with_temps(fet, 99.0);
        let mut phase = protective_tick(FloatOutBoyMode::Normal, Adjustment::PushbackSpeed, -500.0);
        let target = protective_setpoint(
            &state,
            &telemetry,
            &phase,
            SystemInstant::from_ticks(0),
            voltage,
        )
        .apply(&mut phase);
        assert_eq!(target, Angle::from_degrees(angle));
        assert_eq!(phase.ride_state.setpoint_adjustment(), expected);
        assert_eq!(phase.beep_reason, Reason::TempFet);
        assert_eq!(phase.beeper_alert, Some(Alert::Long(3)));
    }
}

#[test]
fn speed_and_clear_preserve_existing_alert() {
    let mut state = protective_state(FloatOutBoyMode::Normal, 0.2);
    let telemetry = snapshot_with_temps(25.0, 25.0);
    let voltage = voltage_status(65.0, BmsFaults::empty());
    for (speed, adjustment, reason, angle) in [
        (-25.0, Adjustment::PushbackSpeed, Reason::Speed, -6.0),
        (0.0, Adjustment::None, Reason::Sensors, 0.0),
    ] {
        state.all_data_payloads.vehicle_speed =
            vescpkg_rs::VehicleSpeed::new(vescpkg_rs::Speed::from_kilometers_per_hour(speed));
        let mut phase = protective_tick(FloatOutBoyMode::Normal, Adjustment::PushbackDuty, 500.0);
        let target = protective_setpoint(
            &state,
            &telemetry,
            &phase,
            SystemInstant::from_ticks(0),
            voltage,
        )
        .apply(&mut phase);
        assert_eq!(target, Angle::from_degrees(angle));
        assert_eq!(phase.ride_state.setpoint_adjustment(), adjustment);
        assert_eq!(phase.beep_reason, reason);
        assert_eq!(phase.beeper_alert, Some(Alert::Short(1)));
    }
}
