use super::*;
use crate::config::FloatOutBoyConfigImage;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    Current, DutyCycle, FirmwareFault, FirmwareFaultId, MotorCurrentLimit, SignedRatio, Speed,
};
use vescpkg_rs::{HapticStrengthCurve, haptic_strength_scale};

fn duty_state() -> FloatOutBoyPackageState {
    let mut state = FloatOutBoyPackageState::default();
    let ride = state
        .all_data_payloads
        .ride_state()
        .with_run_state(FloatOutBoyRunState::Running)
        .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty);
    state.all_data_payloads.set_ride_state(ride);
    state
        .all_data_payloads
        .set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.81)));
    state
}

fn tick(state: &mut FloatOutBoyPackageState, firmware: &FirmwareTest, ticks: u32) {
    if let Some(command) = state.refresh_haptic_runtime_state(SystemInstant::from_ticks(ticks)) {
        command.apply(firmware.audio());
    }
}

#[test]
fn duty_pushback_starts_the_scaled_warning_tone_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    tick(&mut duty_state(), &firmware, 0);

    assert_eq!(firmware.foc_tone_command_count(), 1);
    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 495.0);
    assert_f32_eq!(firmware.commanded_foc_tone_voltage().as_volts(), 0.6);
}

#[test]
fn generated_haptic_defaults_decode_at_the_float_out_boy_offsets() {
    let defaults = FloatOutBoyConfigImage::defaults();
    let config = defaults.haptic();

    assert_f32_eq!(config.duty_frequency().as_hertz(), 495.0);
    assert_f32_eq!(config.duty_strength().as_volts(), 3.0);
    assert_f32_eq!(config.error_frequency().as_hertz(), 550.0);
    assert_f32_eq!(config.error_strength().as_volts(), 3.0);
    assert_f32_eq!(config.vibrate_frequency().as_hertz(), 70.0);
    assert_f32_eq!(config.vibrate_strength().current().as_amps(), 0.0);
    assert_f32_eq!(config.duty_solid_offset().as_ratio(), 0.05);
    assert_f32_eq!(config.current_threshold().as_ratio(), 0.0);
    assert_f32_eq!(config.min_strength().as_ratio(), 0.2);
    assert!((config.max_strength_speed().as_kilometers_per_hour() - 30.0).abs() < 0.0001);
    assert_f32_eq!(config.strength_curvature().as_ratio(), 0.6);
}

#[test]
fn haptic_strength_scaling_uses_speed_magnitude_in_reverse() {
    let image = FloatOutBoyConfigImage::defaults();
    let config = image.haptic();
    let curve = HapticStrengthCurve::try_new(
        config.min_strength(),
        config.max_strength_speed(),
        config.strength_curvature(),
    )
    .unwrap_or(HapticStrengthCurve::DEFAULT);
    let forward = haptic_strength_scale(Speed::from_meters_per_second(5.0), curve);
    let reverse = haptic_strength_scale(Speed::from_meters_per_second(-5.0), curve);

    assert_eq!(reverse, forward);
}

#[test]
fn warning_pattern_stops_on_the_odd_beat_and_restarts_on_the_next_even_beat() {
    let firmware = FirmwareTest::new();
    let mut state = duty_state();
    for time in [0, TONE_LENGTH_TICKS, TONE_LENGTH_TICKS * 2] {
        tick(&mut state, &firmware, time);
    }

    assert_eq!(firmware.foc_tone_command_count(), 3);
    assert_f32_eq!(firmware.commanded_foc_tone_voltage().as_volts(), 0.6);
}

#[test]
fn patterned_haptic_periods_match_refloat() {
    for (feedback_type, beats, cycle_ticks) in [
        (HapticFeedbackType::DutySpeed, 2, 2_000),
        (HapticFeedbackType::ErrorTemperature, 6, 6_000),
        (HapticFeedbackType::ErrorVoltage, 8, 8_000),
        (HapticFeedbackType::ErrorFatal, 10, 10_000),
    ] {
        assert_eq!(
            feedback_type.pattern(),
            HapticPulsePattern::repeating(TONE_LENGTH, core::num::NonZeroU32::new(beats).unwrap())
        );
        assert_eq!(TONE_LENGTH_TICKS.checked_mul(beats), Some(cycle_ticks));
    }
    assert_eq!(
        HapticFeedbackType::DutyContinuous.pattern(),
        HapticPulsePattern::Continuous
    );
}

#[test]
fn haptic_player_keeps_the_original_fixed_state_size() {
    assert_eq!(core::mem::size_of::<HapticFeedbackState>(), 8);
}

#[test]
fn fatal_alert_uses_the_error_tone_before_pushback_selection() {
    let firmware = FirmwareTest::new();
    let mut state = duty_state();
    state.alert_tracker.update(
        FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet),
        SystemInstant::default(),
        true,
    );
    tick(&mut state, &firmware, 0);
    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 550.0);
}

#[test]
fn leaving_running_or_entering_handtest_stops_an_active_tone_once() {
    for (run, mode) in [
        (FloatOutBoyRunState::Running, FloatOutBoyMode::Handtest),
        (FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal),
    ] {
        let firmware = FirmwareTest::new();
        let mut state = duty_state();
        tick(&mut state, &firmware, 0);
        state.all_data_payloads.set_ride_state(
            state
                .all_data_payloads
                .ride_state()
                .with_run_state(run)
                .with_mode(mode),
        );
        tick(&mut state, &firmware, 1);
        tick(&mut state, &firmware, 2);
        assert_eq!(firmware.foc_tone_command_count(), 2);
        assert_f32_eq!(firmware.commanded_foc_tone_voltage().as_volts(), 0.0);
    }
}

#[test]
fn current_warning_uses_unclamped_saturation_only_when_enabled() {
    for (threshold, amps, warning) in [
        (0.0, 110.0, false),
        (0.8, 80.0, false),
        (0.8, 81.0, true),
        (1.0, 110.0, true),
    ] {
        let mut state = duty_state();
        assert!(state.config.edit_via_wire(|editor| editor.set(
            crate::config::FloatOutBoyHapticConfig::CURRENT_THRESHOLD_FIELD,
            Ratio::from_ratio(threshold).unwrap(),
        )));
        let ride = state
            .all_data_payloads
            .ride_state()
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::None);
        state.all_data_payloads = state.all_data_payloads.with_ride_state(ride).with_currents(
            crate::protocol::FloatOutBoyRealtimeMotorCurrents::new(
                vescpkg_rs::MotorCurrent::default(),
                vescpkg_rs::DirectionalMotorCurrent::default(),
                vescpkg_rs::DirectionalMotorCurrent::new(Current::from_amps(amps)),
                vescpkg_rs::BatteryCurrent::default(),
            ),
        );
        let limit = MotorCurrentLimit::new(Current::from_amps(100.0));
        state.motor_config.motor_current_limits =
            vescpkg_rs::DirectionalCurrentLimits::new(limit, limit);
        assert_eq!(
            state.feedback_type(),
            warning.then_some(HapticFeedbackType::DutyContinuous)
        );
        assert_eq!(
            state
                .refresh_haptic_runtime_state(SystemInstant::default())
                .is_some(),
            warning
        );
    }
}

#[test]
fn negative_regen_limit_produces_refloat_battery_saturation() {
    let saturation = vescpkg_rs::current_limit_saturation(
        vescpkg_rs::Current::from_amps(-10.0),
        vescpkg_rs::Current::from_amps(-20.0),
    );

    assert_eq!(saturation, Ratio::from_ratio_const(0.5));
}

#[test]
fn steady_vibration_skips_redundant_event_publication_until_change_stop_or_click() {
    let mut state = duty_state();
    state
        .all_data_payloads
        .set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.90)));
    assert_eq!(
        state.feedback_type(),
        Some(HapticFeedbackType::DutyContinuous)
    );
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyHapticConfig::VIBRATE_STRENGTH_FIELD,
        vescpkg_rs::MotorCurrent::new(Current::from_amps(2.0)),
    )));
    let (events_lock, _events_tx) = vescpkg_rs::Seqlock::<
        _,
        crate::package::imu_callback::ImuEventsTag,
    >::new_pair(state.imu_events);
    let commit = |state: &mut FloatOutBoyPackageState| {
        state.imu_events_ver = events_lock.version();
        assert!(state.imu_events_ver.is_committed());
    };
    commit(&mut state);

    let _ = state.refresh_haptic_runtime_state(SystemInstant::from_ticks(0));
    assert!(!state.imu_events_ver.is_committed());
    commit(&mut state);

    // Same steady vibration parameters must not invalidate imu_events_ver.
    let _ = state.refresh_haptic_runtime_state(SystemInstant::from_ticks(1));
    assert!(state.imu_events_ver.is_committed());

    // Speed change alters scaled vibration intensity and republishes.
    state.all_data_payloads = state
        .all_data_payloads
        .with_vehicle_speed(vescpkg_rs::VehicleSpeed::from_meters_per_second(5.0));
    let _ = state.refresh_haptic_runtime_state(SystemInstant::from_ticks(2));
    assert!(!state.imu_events_ver.is_committed());
    commit(&mut state);

    // Stop publishes, and restarting at the same speed republishes.
    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready),
    );
    let _ = state.refresh_haptic_runtime_state(SystemInstant::from_ticks(3));
    assert!(!state.imu_events_ver.is_committed());
    commit(&mut state);

    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Running),
    );
    let _ = state.refresh_haptic_runtime_state(SystemInstant::from_ticks(4));
    assert!(!state.imu_events_ver.is_committed());
    commit(&mut state);

    // Repeated clicks always invalidate imu_events_ver.
    state.play_motor_click();
    assert!(!state.imu_events_ver.is_committed());
    commit(&mut state);
    state.play_motor_click();
    assert!(!state.imu_events_ver.is_committed());
}
