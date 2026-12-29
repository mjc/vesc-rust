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

fn internal_config(pin: FloatOutBoyLedPin) -> FloatOutBoyConfigImage {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = FloatOutBoyLedMode::Internal.id();
    bytes[233] = pin.id();
    FloatOutBoyConfigImage::from_serialized(&bytes).unwrap()
}

fn external_config() -> FloatOutBoyConfigImage {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = FloatOutBoyLedMode::External.id();
    FloatOutBoyConfigImage::from_serialized(&bytes).unwrap()
}

fn active_owner() -> FloatOutBoyInternalLedOwner {
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    owner
}

#[test]
fn led_snapshot_skips_current_saturations_without_an_active_strip_or_during_startup() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let limit = vescpkg_rs::MotorCurrentLimit::new(vescpkg_rs::Current::from_amps(10.0));
    state.motor_config.motor_current_limits =
        vescpkg_rs::DirectionalCurrentLimits::new(limit, limit);
    state.replace_serialized_config_for_test(&external_config());
    let owner = FloatOutBoyInternalLedOwner::new();
    let no_strip = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert!(no_strip.frame.is_none());

    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.set_led_runtime_overrides(Some(true), None);
    let owner = active_owner();
    let active_strip = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert_f32_eq!(active_strip.frame.unwrap().motor_saturation, 0.5);

    let ride = state
        .all_data_payloads
        .ride_state()
        .with_run_state(FloatOutBoyRunState::Startup);
    state.all_data_payloads.set_ride_state(ride);
    let startup = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert_eq!(startup.run_state, FloatOutBoyRunState::Startup);
    assert!(startup.frame.is_none());
}

#[test]
fn led_snapshot_does_not_collect_frame_inputs_without_a_renderer() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.replace_serialized_config_for_test(&external_config());
    let owner = FloatOutBoyInternalLedOwner::new();
    let idle = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert!(idle.frame.is_none());

    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    let refresh = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert!(refresh.frame.is_some());
}

#[test]
fn fully_faded_led_snapshot_skips_frame_and_clock_then_restarts_on_enable() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.set_led_runtime_overrides(Some(false), None);
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    let mut owner = FloatOutBoyInternalLedOwner::new();
    owner.configure(hardware, FloatOutBoyLedsConfig::default());

    let faded = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert!(faded.frame.is_none());
    assert!(!faded.needs_clock());

    state.set_led_runtime_overrides(Some(true), None);
    let enabled = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1));
    assert!(enabled.frame.is_some());
    assert!(enabled.needs_clock());
}

#[test]
fn startup_led_step_preserves_operational_status_without_painting() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::default();
    let mut owner = FloatOutBoyInternalLedOwner::new();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    let mut painted = false;
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.0, |_| painted = true);
    state.finish_internal_led_step(outcome);

    assert!(!painted);
    assert!(owner.is_operational());
}

fn step_owner(
    state: &mut FloatOutBoyPackageState,
    owner: &mut FloatOutBoyInternalLedOwner,
    firmware: &FirmwareTest,
    ticks: u32,
    current_time: f32,
) -> bool {
    let snapshot = state.take_internal_led_step(owner, SystemInstant::from_ticks(ticks));
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), current_time, |_| {});
    if !snapshot.needs_publication(&outcome) {
        return false;
    }
    state.finish_internal_led_step(outcome);
    true
}

#[test]
fn only_led_setup_and_driver_changes_need_a_second_lock() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::default();
    let mut owner = FloatOutBoyInternalLedOwner::new();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    assert!(step_owner(&mut state, &mut owner, &firmware, 0, 0.0));
    assert!(state.internal_leds_capable());
    assert!(!step_owner(&mut state, &mut owner, &firmware, 340, 0.034));
    state.mark_internal_led_effects_dirty();
    assert!(!step_owner(&mut state, &mut owner, &firmware, 680, 0.068));

    // A failed driver must still be reported without a hardware request.
    owner = FloatOutBoyInternalLedOwner::new();
    assert!(step_owner(&mut state, &mut owner, &firmware, 1_020, 0.102));
    assert!(!state.internal_leds_capable());
    assert!(!step_owner(&mut state, &mut owner, &firmware, 1_360, 0.136));
    state.request_internal_led_refresh();
    assert!(step_owner(&mut state, &mut owner, &firmware, 1_700, 0.170));
    assert!(state.internal_leds_capable());
}

#[test]
fn unlocked_led_step_preserves_live_status_and_applies_late_config_and_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    let (_, initial_config) = state.effective_led_config().expect("led config");
    let mut updated_config = initial_config;
    updated_config.on = !initial_config.on;
    updated_config.headlights_on = !initial_config.headlights_on;

    step_owner(&mut state, &mut owner, &firmware, 3_000, 0.3);
    assert!(state.internal_leds_operational());

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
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
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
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
    let mut owner = active_owner();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1_500));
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
    let mut owner = active_owner();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1_500));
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
    let mut owner = active_owner();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1_500));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, &firmware.telemetry(), 0.96, |_| {});
    state.finish_internal_led_step(outcome);

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(9_600));
    let outcome =
        owner.run_step_with_teardown(&snapshot, &firmware.telemetry(), 0.96, |_| true, |_| {});
    state.finish_internal_led_step(outcome);

    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn failed_refresh_teardown_retains_confirmation_for_retry() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = active_owner();
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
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
    let mut owner = active_owner();
    state.request_internal_led_refresh();
    let original = SystemInstant::from_ticks(3_000);
    state.start_internal_led_confirmation(original);
    let snapshot = state.take_internal_led_step(&owner, original);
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
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::B6));
    state.request_internal_led_refresh();

    step_owner(&mut state, &mut owner, &firmware, 0, 0.0);
    assert!(owner.is_operational());
    assert!(owner.uses_b6());
    assert!(state.leds_reserve_ppm());

    let mut off = default_float_out_boy_config_bytes();
    off[232] = FloatOutBoyLedMode::Off.id();
    state.replace_serialized_config_for_test(
        &FloatOutBoyConfigImage::from_serialized(&off).unwrap(),
    );
    state.request_internal_led_refresh();

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(100));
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
    assert!(owner.uses_b6());
    assert!(!state.internal_leds_operational());
    assert!(state.leds_reserve_ppm());
    assert!(state.internal_led_refresh_pending_for_test());

    step_owner(&mut state, &mut owner, &firmware, 200, 0.02);

    assert!(!owner.has_runtime_for_test());
    assert!(!owner.uses_b6());
    assert!(!state.internal_leds_operational());
    assert!(!state.leds_reserve_ppm());
    assert!(!state.internal_led_refresh_pending_for_test());
}

#[test]
fn in_flight_b6_refresh_keeps_ppm_reserved_if_config_switches_away_before_finish() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::B6));
    state.request_internal_led_refresh();
    assert!(state.leds_reserve_ppm());

    let b6_snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));

    // Config switches from B6 to C9 while the B6 refresh snapshot is unlocked.
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    assert!(state.leds_reserve_ppm());

    // Publishing the completed B6 open keeps B6 reserved while C9 refresh is pending.
    let outcome = owner.run_step(&b6_snapshot, &firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_step(outcome);
    assert!(owner.uses_b6());
    assert!(state.leds_reserve_ppm());
    assert!(state.internal_led_refresh_pending_for_test());

    // Closing B6 and opening C9 releases the PPM reservation.
    let c9_snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(100));
    assert!(state.leds_reserve_ppm());
    let outcome = owner.run_step(&c9_snapshot, &firmware.telemetry(), 0.01, |_| {});
    state.finish_internal_led_step(outcome);
    assert!(!owner.uses_b6());
    assert!(!state.leds_reserve_ppm());
}

#[test]
fn switching_from_internal_b6_to_external_tears_down_driver_before_releasing_ppm() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::B6));
    state.request_internal_led_refresh();
    step_owner(&mut state, &mut owner, &firmware, 0, 0.0);
    assert!(owner.uses_b6());
    assert!(state.leds_reserve_ppm());

    state.replace_serialized_config_for_test(&external_config());
    state.request_internal_led_refresh();
    assert!(state.leds_reserve_ppm());
    step_owner(&mut state, &mut owner, &firmware, 100, 0.01);

    assert!(!owner.has_runtime_for_test());
    assert!(!owner.uses_b6());
    assert!(!state.leds_reserve_ppm());
}

#[test]
fn confirmation_cooldown_uses_single_wrapping_tick_gate_across_boundaries_and_rollover() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut owner = active_owner();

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
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(100_000_000));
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
    let snapshot = state.take_internal_led_step(&owner, pre_wrap);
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
    let mut owner = active_owner();
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let initial_retry = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
    let outcome = owner.run_step_with_teardown(
        &initial_retry,
        &firmware.telemetry(),
        0.3,
        |_| false,
        |_| {},
    );
    state.finish_internal_led_step(outcome);

    let expired_retry = state.take_internal_led_step(&owner, SystemInstant::from_ticks(11_001));
    let outcome = owner.run_step_with_teardown(
        &expired_retry,
        &firmware.telemetry(),
        1.100_1,
        |_| false,
        |_| {},
    );
    state.finish_internal_led_step(outcome);
    assert!(state.pending_internal_led_confirmation_for_test().is_none());

    let late_retry = state.take_internal_led_step(&owner, SystemInstant::from_ticks(2_160_002_800));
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
