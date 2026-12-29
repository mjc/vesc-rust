use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::{balance_filter_with_pitch, board, edit_config};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::test_support::{FirmwareTest, TestCallbackContext};
use vescpkg_rs::*;

fn pitch_rate_imu_sample() -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(1.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        VescSeconds::from_seconds(0.1),
    )
}

#[test]
fn imu_read_handler_updates_float_out_boy_balance_filter() {
    let telemetry = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    telemetry.set_imu_ready(true);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_degrees(5.0)));
    state.refresh_motor_config_runtime_state(&telemetry.telemetry(), telemetry.settings());

    assert_eq!(
        TestCallbackContext::new(&mut state)
            .imu_read::<super::FloatOutBoyImuRead>(pitch_rate_imu_sample()),
        1
    );
    assert_eq!(telemetry.current_command_count(), 1);
    assert!(!telemetry.commanded_current().current().is_zero());

    // C map: `imu_ref_callback` applies each sample to the balance filter,
    // runs PID, and applies motor control before returning.
    assert!(state.all_data_payloads().balance_pitch().as_radians() > 0.0);
}

#[test]
fn imu_callback_state_update_feeds_normal_balance_pitch_like_float_out_boy_loop() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    let mut local = crate::package::state::MainLoopLocalState::for_state(&state);
    TestCallbackContext::new(&mut state)
        .imu_read::<super::FloatOutBoyImuRead>(pitch_rate_imu_sample());
    state.refresh_runtime_state(
        &mut local,
        &telemetry.telemetry(),
        &imu,
        SystemInstant::from_ticks(0),
    );

    // Upstream `imu_ref_callback` updates the balance filter at
    // `third_party/float-out-boy/src/main.c:760-765`; the main loop copies that
    // filter into `imu.balance_pitch` at `third_party/float-out-boy/src/imu.c:35-41`
    // before RUNNING PID reads it at `third_party/float-out-boy/src/pid.c:40`.
    assert!(state.all_data_payloads().balance_pitch().as_radians() > 0.0);
}

fn delayed_callback(start: u32, end: u32, ticks: u32) -> (FirmwareTest, FloatOutBoyPackageState) {
    let firmware = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    firmware.set_imu_ready(true);
    firmware.set_timer_ticks(start);
    firmware.set_clock_ticks(0);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_degrees(5.0)));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.initialize_imu_timeout(SystemInstant::from_ticks(0));

    let clock = firmware.clock();
    let imu = firmware.imu();
    let sampled_at = clock.high_res_now();
    let ready = imu.is_ready();
    let attitude = (imu.pitch(), imu.roll());
    firmware.set_timer_ticks(end);
    firmware.set_clock_ticks(ticks);
    state.handle_imu_callback_sample(
        pitch_rate_imu_sample(),
        ready,
        attitude,
        sampled_at,
        clock,
        &firmware.motor(),
    );
    (firmware, state)
}

#[test]
fn imu_callback_rejects_expired_prelock_sample_without_refreshing_watchdog_or_running_pid() {
    // A 100 ms lock wait at 1 MHz reaches the timeout exactly.
    let (firmware, mut state) = delayed_callback(0, 100_000, 1_000);
    assert_eq!(firmware.current_command_count(), 0);

    let timed_out_at = SystemInstant::from_ticks(1_001);
    let mut local = crate::package::state::MainLoopLocalState::for_state(&state);
    firmware.set_clock_ticks(timed_out_at.as_ticks());
    state.refresh_main_loop_runtime_state(
        &mut local,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        AdcVoltage::new(Voltage::ZERO),
        AdcVoltage::new(Voltage::ZERO),
        timed_out_at,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    assert_eq!(
        state.all_data_payloads().ride_state().stop_condition(),
        crate::protocol::FloatOutBoyStopCondition::ImuTimeout
    );
}

#[test]
fn imu_callback_sample_age_boundary_accepts_sub_100ms_and_handles_timer_wrap() {
    for (age, expected) in [
        (0.0, true),
        (0.099_999, true),
        (0.1, false),
        (-0.001, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
    ] {
        assert_eq!(
            FloatOutBoyPackageState::accept_imu_callback_sample(VescSeconds::from_seconds(age)),
            expected,
            "age={age}"
        );
    }
    // Across timer wrap, 99,999 ticks at 1 MHz still passes.
    let (firmware, state) = delayed_callback(u32::MAX - 49_999, 49_999, 999);
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}
