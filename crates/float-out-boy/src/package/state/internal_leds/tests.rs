use super::FloatOutBoyInternalLedOwner;
use crate::{
    config::FloatOutBoyConfigImage,
    leds::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode, FloatOutBoyLedPin,
        FloatOutBoyLedStripOrder, FloatOutBoyLedsConfig,
    },
    package::{
        state::FloatOutBoyPackageState,
        test_support::{
            default_float_out_boy_config_bytes, sample_all_data_payloads_with_ride_state, strip_of,
        },
    },
    protocol::{FloatOutBoyAllDataPayloads, FloatOutBoyMode, FloatOutBoyRunState},
};
use vescpkg_rs::SystemInstant;
use vescpkg_rs::test_support::FirmwareTest;

fn internal_led_config_bytes(
    mode: FloatOutBoyLedMode,
    pin: FloatOutBoyLedPin,
) -> [u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN] {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = mode.id();
    bytes[233] = pin.id();
    bytes
}

fn step_owner(
    state: &mut FloatOutBoyPackageState,
    owner: &mut FloatOutBoyInternalLedOwner,
    firmware: &FirmwareTest,
    ticks: u32,
    current_time: f32,
) {
    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(ticks));
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), current_time, |_| {});
    state.finish_internal_led_step(outcome);
}

#[test]
fn unlocked_led_step_preserves_live_status_and_applies_late_config_and_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    let initial_bytes =
        internal_led_config_bytes(FloatOutBoyLedMode::Internal, FloatOutBoyLedPin::C9);
    let mut serialized = FloatOutBoyConfigImage::defaults();
    serialized.copy_from_bytes(&initial_bytes);
    state.replace_serialized_config_for_test(&serialized);
    let (_, initial_config) = state.effective_led_config().expect("led config");
    let mut updated_config = initial_config;
    updated_config.on = !initial_config.on;
    updated_config.headlights_on = !initial_config.headlights_on;

    owner.configure(hardware, initial_config);
    step_owner(&mut state, &mut owner, &firmware, 3_000, 0.3);
    assert!(state.internal_leds_operational());

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(3_000));
    assert!(state.internal_leds_operational());
    state.set_led_runtime_overrides(Some(updated_config.on), Some(updated_config.headlights_on));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.3, |_| {});
    state.finish_internal_led_step(outcome);
    assert!(state.internal_leds_operational());

    step_owner(&mut state, &mut owner, &firmware, 3_333, 0.333_3);
    assert!(state.internal_leds_operational());
    assert_eq!(owner.config_for_test(), Some(updated_config));
    assert_eq!(owner.confirmation_start_for_test(), Some(0.3));
}

#[test]
fn queued_confirmation_is_applied_before_the_first_frame_after_led_refresh() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(
        hardware,
        FloatOutBoyLedsConfig {
            on: true,
            headlights: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            taillights: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            front: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            rear: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            status: crate::leds::FloatOutBoyStatusBarConfig {
                brightness_headlights_off: vescpkg_rs::Ratio::FULL,
                ..Default::default()
            },
            status_idle: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            ..Default::default()
        },
    );
    let mut serialized_config = FloatOutBoyConfigImage::defaults();
    let mut serialized_bytes = *serialized_config.as_bytes();
    serialized_bytes[232] = FloatOutBoyLedMode::Internal.id();
    serialized_config.copy_from_bytes(&serialized_bytes);
    state.replace_serialized_config_for_test(&serialized_config);
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(3_000));
    let mut painted_confirmation_start = None;
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.3, |renderer| {
        painted_confirmation_start = Some(renderer.confirmation_start_for_test());
    });
    state.finish_internal_led_step(outcome);

    assert_eq!(painted_confirmation_start, Some(0.3));
}

#[test]
fn later_confirmation_during_unlocked_step_replaces_an_expired_queued_request() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_400));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.96, |_| {});
    state.finish_internal_led_step(outcome);

    step_owner(&mut state, &mut owner, &firmware, 9_600, 0.96);
    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn refresh_step_uses_queued_confirmation_as_its_cooldown_reference() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    let mut serialized_config = FloatOutBoyConfigImage::defaults();
    let mut serialized_bytes = *serialized_config.as_bytes();
    serialized_bytes[232] = FloatOutBoyLedMode::Internal.id();
    serialized_config.copy_from_bytes(&serialized_bytes);
    state.replace_serialized_config_for_test(&serialized_config);
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_400));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome =
        owner.run_step_with_teardown(&snapshot, &firmware.telemetry(), 0.96, |_| true, |_| {});
    state.finish_internal_led_step(outcome);

    step_owner(&mut state, &mut owner, &firmware, 9_600, 0.96);
    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn refresh_requested_during_unlocked_step_keeps_its_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    let mut serialized_config = FloatOutBoyConfigImage::defaults();
    let mut serialized_bytes = *serialized_config.as_bytes();
    serialized_bytes[232] = FloatOutBoyLedMode::Internal.id();
    serialized_config.copy_from_bytes(&serialized_bytes);
    state.replace_serialized_config_for_test(&serialized_config);
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(1_500));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.96, |_| {});
    state.finish_internal_led_step(outcome);

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(9_600));
    let outcome =
        owner.run_step_with_teardown(&snapshot, &firmware.telemetry(), 0.96, |_| true, |_| {});
    state.finish_internal_led_step(outcome);

    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn failed_refresh_teardown_retains_confirmation_for_retry() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(3_000));
    let outcome =
        owner.run_step_with_teardown(&snapshot, &firmware.telemetry(), 0.3, |_| false, |_| {});
    state.finish_internal_led_step(outcome);

    assert!(state.internal_led_refresh_pending_for_test());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(11_100));
    assert_eq!(
        state
            .pending_internal_led_confirmation_for_test()
            .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds()),
        Some(1.11)
    );
}

#[test]
fn failed_refresh_keeps_the_newer_confirmation_queued_during_teardown() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    state.request_internal_led_refresh();
    let original = SystemInstant::from_ticks(3_000);
    state.start_internal_led_confirmation(original);
    let snapshot = state.take_internal_led_step(original);
    let newer = SystemInstant::from_ticks(11_001);
    state.start_internal_led_confirmation(newer);
    state.request_internal_led_refresh();
    let outcome =
        owner.run_step_with_teardown(&snapshot, &firmware.telemetry(), 1.100_1, |_| false, |_| {});
    state.finish_internal_led_step(outcome);

    assert!(owner.has_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());
    assert_eq!(
        state.pending_internal_led_confirmation_for_test(),
        Some(newer)
    );
}

#[test]
fn failed_refresh_keeps_b6_reserved_until_teardown_succeeds() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let b6_bytes = internal_led_config_bytes(FloatOutBoyLedMode::Internal, FloatOutBoyLedPin::B6);
    let mut serialized = FloatOutBoyConfigImage::defaults();
    serialized.copy_from_bytes(&b6_bytes);
    state.replace_serialized_config_for_test(&serialized);
    state.request_internal_led_refresh();

    step_owner(&mut state, &mut owner, &firmware, 0, 0.0);
    assert!(owner.is_operational());
    assert!(owner.uses_b6());
    assert!(state.leds_reserve_ppm());

    let off_bytes = internal_led_config_bytes(FloatOutBoyLedMode::Off, FloatOutBoyLedPin::B6);
    serialized.copy_from_bytes(&off_bytes);
    state.replace_serialized_config_for_test(&serialized);
    state.request_internal_led_refresh();

    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(100));
    let outcome = owner.run_step_with_teardown(
        &snapshot,
        &firmware.telemetry(),
        0.01,
        |runtime| runtime.driver.destroy(|_| false),
        |_| {},
    );
    state.finish_internal_led_step(outcome);

    assert!(owner.has_runtime_for_test());
    assert!(!owner.is_operational());
    assert!(!state.internal_leds_operational());
    assert!(state.leds_reserve_ppm());
    assert!(state.internal_led_refresh_pending_for_test());

    step_owner(&mut state, &mut owner, &firmware, 200, 0.02);

    assert!(!owner.has_runtime_for_test());
    assert!(!state.internal_leds_operational());
    assert!(!state.leds_reserve_ppm());
    assert!(!state.internal_led_refresh_pending_for_test());
}

#[test]
fn in_flight_b6_refresh_keeps_ppm_reserved_if_config_switches_away_before_finish() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let b6_bytes = internal_led_config_bytes(FloatOutBoyLedMode::Internal, FloatOutBoyLedPin::B6);
    let mut serialized = FloatOutBoyConfigImage::defaults();
    serialized.copy_from_bytes(&b6_bytes);
    state.replace_serialized_config_for_test(&serialized);
    state.request_internal_led_refresh();
    assert!(state.leds_reserve_ppm());

    let b6_snapshot = state.take_internal_led_step(SystemInstant::from_ticks(0));

    // Config switches from B6 to C9 while the B6 refresh snapshot is unlocked.
    let c9_bytes = internal_led_config_bytes(FloatOutBoyLedMode::Internal, FloatOutBoyLedPin::C9);
    serialized.copy_from_bytes(&c9_bytes);
    state.replace_serialized_config_for_test(&serialized);
    state.request_internal_led_refresh();
    assert!(state.leds_reserve_ppm());

    // Publishing the completed B6 open keeps B6 reserved while C9 refresh is pending.
    let outcome = owner.run_step(&b6_snapshot, &firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_step(outcome);
    assert!(owner.uses_b6());
    assert!(state.leds_reserve_ppm());
    assert!(state.internal_led_refresh_pending_for_test());

    // Closing B6 and opening C9 releases the PPM reservation.
    let c9_snapshot = state.take_internal_led_step(SystemInstant::from_ticks(100));
    assert!(state.leds_reserve_ppm());
    let outcome = owner.run_step(&c9_snapshot, &firmware.telemetry(), 0.01, |_| {});
    state.finish_internal_led_step(outcome);
    assert!(!owner.uses_b6());
    assert!(!state.leds_reserve_ppm());
}

#[test]
fn owner_close_with_retains_runtime_when_teardown_fails_and_retries() {
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        pin: FloatOutBoyLedPin::B6,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    assert!(owner.is_operational());
    assert!(owner.uses_b6());

    assert!(!owner.close_with(|_| false));
    assert!(owner.has_runtime_for_test());
    assert!(!owner.is_operational());
    assert!(owner.uses_b6());

    assert!(owner.close_with(|_| true));
    assert!(!owner.has_runtime_for_test());
    assert!(!owner.is_operational());
    assert!(!owner.uses_b6());
}

#[test]
fn confirmation_cooldown_uses_single_wrapping_tick_gate_across_boundaries_and_rollover() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());

    // Exact 0.8 s boundary (8_000 ticks) stays blocked; 8_001 ticks triggers.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(4_000));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(12_000));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.4));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(12_001));
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(1.200_1)
    );

    // Stale timestamps behind the active epoch are rejected without rewinding confirmation start.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(11_999));
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(1.200_1)
    );

    // High uptime where f32 subtraction rounds <= 0.8 s still triggers via unified gate.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(100_000_000));
    let expected_high_uptime = SystemInstant::from_ticks(100_008_001)
        .since_wrap()
        .as_vesc_seconds()
        .as_seconds();
    let snapshot = state.take_internal_led_step(SystemInstant::from_ticks(100_000_000));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(100_008_001));
    let outcome = owner.run_step(
        &snapshot,
        &firmware.telemetry(),
        expected_high_uptime,
        |_| {},
    );
    state.finish_internal_led_step(outcome);
    step_owner(
        &mut state,
        &mut owner,
        &firmware,
        100_008_001,
        expected_high_uptime,
    );
    assert_eq!(
        owner.confirmation_start_for_test(),
        Some(expected_high_uptime)
    );

    // Rollover across u32::MAX honors the 8_000-tick cooldown cleanly and rejects pre-wrap stale ticks.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(2_150_000_000));
    let pre_wrap = SystemInstant::from_ticks(u32::MAX - 2_000);
    state.start_internal_led_confirmation(pre_wrap);
    let snapshot = state.take_internal_led_step(pre_wrap);
    state.start_internal_led_confirmation(SystemInstant::from_ticks(5_999));
    assert!(state.pending_internal_led_confirmation_for_test().is_none());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(6_000));
    assert_eq!(
        state.pending_internal_led_confirmation_for_test(),
        Some(SystemInstant::from_ticks(6_000))
    );
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.6, |_| {});
    state.finish_internal_led_step(outcome);
    step_owner(&mut state, &mut owner, &firmware, 6_000, 0.6);
    assert_eq!(owner.confirmation_start_for_test(), Some(0.6));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(u32::MAX - 10));
    assert!(state.pending_internal_led_confirmation_for_test().is_none());

    // Periodic ticks expire the active cooldown so a 60 h gap without confirmations still triggers.
    step_owner(&mut state, &mut owner, &firmware, 14_001, 1.400_1);
    let sixty_hours = SystemInstant::from_ticks(2_160_006_000);
    state.start_internal_led_confirmation(sixty_hours);
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(sixty_hours.since_wrap().as_vesc_seconds().as_seconds())
    );
}

#[test]
fn failed_refresh_retry_expires_stale_confirmation_cooldown_across_long_gaps() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let initial_retry = state.take_internal_led_step(SystemInstant::from_ticks(3_000));
    let outcome = owner.run_step_with_teardown(
        &initial_retry,
        &firmware.telemetry(),
        0.3,
        |_| false,
        |_| {},
    );
    state.finish_internal_led_step(outcome);

    let expired_retry = state.take_internal_led_step(SystemInstant::from_ticks(11_001));
    let outcome = owner.run_step_with_teardown(
        &expired_retry,
        &firmware.telemetry(),
        1.100_1,
        |_| false,
        |_| {},
    );
    state.finish_internal_led_step(outcome);
    assert!(state.pending_internal_led_confirmation_for_test().is_none());

    let late_retry = state.take_internal_led_step(SystemInstant::from_ticks(2_160_002_800));
    let outcome = owner.run_step_with_teardown(
        &late_retry,
        &firmware.telemetry(),
        216_000.28,
        |_| false,
        |_| {},
    );
    state.finish_internal_led_step(outcome);

    let sixty_hours = SystemInstant::from_ticks(2_160_003_000);
    state.start_internal_led_confirmation(sixty_hours);
    assert_eq!(
        state.pending_internal_led_confirmation_for_test(),
        Some(sixty_hours)
    );
}
