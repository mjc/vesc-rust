use super::{FloatOutBoyInternalLedOwner, InternalLedStepSnapshot, LedCommand, PendingLedUpdate};
use crate::package::RideData;
use crate::{
    config::FloatOutBoyConfigImage,
    leds::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode, FloatOutBoyLedPin,
        FloatOutBoyLedRenderer, FloatOutBoyLedStripOrder, FloatOutBoyLedTravelDirection,
        FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
    },
    package::{
        state::{FloatOutBoyPackageState, LedRuntimeOverrides},
        test_support::{
            default_float_out_boy_config_bytes, sample_all_data_payloads_with_ride_state, strip_of,
        },
    },
    protocol::{FloatOutBoyMode, FloatOutBoyRunState},
};
use vescpkg_rs::SystemInstant;
use vescpkg_rs::stm32::ws2812::{reset_host_state, set_host_fail_teardown};
use vescpkg_rs::test_support::FirmwareTest;

struct Ws2812ResetGuard;

impl Ws2812ResetGuard {
    fn new() -> Self {
        reset_host_state();
        Self
    }
}

impl Drop for Ws2812ResetGuard {
    fn drop(&mut self) {
        reset_host_state();
    }
}

impl FloatOutBoyInternalLedOwner {
    pub(in crate::package) fn new() -> Self {
        Self::default()
    }

    pub(crate) fn configure(
        &mut self,
        hardware: FloatOutBoyHardwareLedsConfig,
        config: FloatOutBoyLedsConfig,
    ) {
        let dma_buffer = self.dma_buffer;
        if self.close_driver() {
            self.configure_in_place(&hardware, &config, Some(dma_buffer));
        }
    }

    pub(crate) fn has_runtime_for_test(&self) -> bool {
        self.driver.has_strip()
    }

    pub(crate) fn config_for_test(&self) -> Option<FloatOutBoyLedsConfig> {
        self.driver.has_strip().then_some(self.config)
    }

    pub(crate) fn confirmation_start_for_test(&self) -> Option<f32> {
        self.driver
            .has_strip()
            .then(|| self.renderer.confirmation_start_for_test())
    }

    pub(in crate::package) fn renderer_for_test(&self) -> &FloatOutBoyLedRenderer {
        &self.renderer
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn take_internal_led_step(
        &mut self,
        owner: &FloatOutBoyInternalLedOwner,
        system_time_ticks: SystemInstant,
    ) -> InternalLedStepSnapshot {
        let prev_replace = self.main_to_aux_replace_seq;
        let prev_effects = self.main_to_aux_effects_seq;
        let prev_confirm = self.main_to_aux_confirm_seq;
        let mail = self.prepare_aux_led_state(system_time_ticks);
        let confirmation = (mail.confirmation_seq != prev_confirm)
            .then(|| SystemInstant::from_ticks(mail.confirmation_ticks));
        let command = if mail.replace_seq != prev_replace {
            let configuration = mail
                .replace_open
                .then(|| {
                    Some((
                        self.config
                            .led_hardware()
                            .filter(|hw| hw.mode.uses_internal_leds())?,
                        self.effective_led_effects()?,
                    ))
                })
                .flatten();
            LedCommand::Replace { configuration }
        } else if mail.effects_seq != prev_effects {
            self.effective_led_effects()
                .map_or(LedCommand::None, LedCommand::UpdateConfig)
        } else {
            LedCommand::None
        };
        let ride_state = self.all_data_payloads.ride_state();
        let drawing = owner.needs_frame_for(&command);
        let frame =
            (drawing && ride_state.run_state() != FloatOutBoyRunState::Startup).then(|| {
                let (motor_current_saturation, battery_current_saturation) = self
                    .all_data_payloads
                    .current_saturations(mail.motor_limits, mail.battery_limits);
                FloatOutBoyLedUpdate {
                    run_state: ride_state.run_state(),
                    mode: ride_state.mode(),
                    travel_direction: if ride_state.darkride().is_active() {
                        FloatOutBoyLedTravelDirection::Reversed
                    } else {
                        FloatOutBoyLedTravelDirection::Normal
                    },
                    footpad: self.all_data_payloads.footpad().state(),
                    pitch_degrees: self.all_data_payloads.pitch().as_degrees(),
                    distance: 0.0,
                    battery_level: 0.0,
                    duty_cycle: self.all_data_payloads.duty_cycle().ratio().as_ratio(),
                    motor_current_saturation,
                    battery_current_saturation,
                    moving: false,
                }
            });
        InternalLedStepSnapshot {
            command,
            operational: self.internal_leds.operational,
            confirmation,
            frame,
        }
    }

    pub(crate) fn internal_leds_operational(&self) -> bool {
        self.internal_leds.operational == Some(true)
    }

    pub(in crate::package::state) fn internal_led_refresh_pending_for_test(&self) -> bool {
        self.internal_leds.pending_update == PendingLedUpdate::Refresh
    }

    pub(crate) fn internal_led_confirmation_start_for_test(&self) -> Option<f32> {
        self.internal_leds
            .pending_confirmation
            .or_else(|| {
                (self.main_to_aux_confirm_seq != 0)
                    .then(|| SystemInstant::from_ticks(self.main_to_aux_confirm_ticks))
            })
            .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds())
    }
}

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
    let _firmware = FirmwareTest::new();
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
    state.set_led_runtime_overrides(LedRuntimeOverrides::new(
        LedRuntimeOverrides::ENABLED,
        LedRuntimeOverrides::ENABLED,
    ));
    let owner = active_owner();
    let active_strip = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert_f32_eq!(active_strip.frame.unwrap().motor_current_saturation, 0.5);

    let ride = state
        .all_data_payloads
        .ride_state()
        .with_run_state(FloatOutBoyRunState::Startup);
    state.all_data_payloads.set_ride_state(ride);
    let startup = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    assert_eq!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Startup
    );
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
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.set_led_runtime_overrides(LedRuntimeOverrides::new(LedRuntimeOverrides::ENABLED, 0));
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

    state.set_led_runtime_overrides(LedRuntimeOverrides::new(
        LedRuntimeOverrides::ENABLED,
        LedRuntimeOverrides::ENABLED,
    ));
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
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.0);
    let painted = owner.last_step_painted;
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
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), current_time);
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
#[cfg(not(feature = "alloc"))]
fn fixed_dma_storage_covers_maximum_frame_and_releases_after_clean_close() {
    let _firmware = FirmwareTest::new();
    let _reset = Ws2812ResetGuard::new();
    let mut owner = FloatOutBoyInternalLedOwner::new();
    let dma_buffer = owner.dma_buffer;
    assert_eq!(
        dma_buffer.capacity(),
        crate::leds::MAX_INTERNAL_LED_DMA_PULSES
    );
    let rgbw_strip = |order| crate::leds::FloatOutBoyLedStripConfig {
        order,
        count: u8::try_from(crate::leds::MAX_LED_STRIP_PIXELS).unwrap(),
        color_order: crate::leds::FloatOutBoyLedColorOrder::Grbw,
        reverse: false,
    };
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: rgbw_strip(FloatOutBoyLedStripOrder::First),
        status: rgbw_strip(FloatOutBoyLedStripOrder::Second),
        rear: rgbw_strip(FloatOutBoyLedStripOrder::Third),
        ..Default::default()
    };
    owner.configure(hardware, FloatOutBoyLedsConfig::default());
    assert!(owner.is_operational());
    assert!(dma_buffer.is_claimed());

    // Calling open_with_hardware while teardown fails must retain the active
    // driver and buffer claim instead of overwriting them.
    set_host_fail_teardown(true);
    assert!(!owner.close_driver());
    assert!(dma_buffer.is_claimed());
    let attempts = vescpkg_rs::stm32::ws2812::host_teardown_count();
    assert!(!owner.open_with_hardware(&hardware, Some(dma_buffer)));
    assert_eq!(vescpkg_rs::stm32::ws2812::host_teardown_count(), attempts);
    assert!(dma_buffer.is_claimed());

    set_host_fail_teardown(false);
    assert!(owner.close_driver());
    assert!(!dma_buffer.is_claimed());
}

#[test]
fn unlocked_led_step_preserves_live_status_and_applies_late_config_and_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = FloatOutBoyInternalLedOwner::new();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    let initial_config = state.effective_led_effects().expect("led config");
    let mut updated_config = initial_config;
    updated_config.on = !initial_config.on;
    updated_config.headlights_on = !initial_config.headlights_on;

    step_owner(&mut state, &mut owner, &firmware, 3_000, 0.3);
    assert!(state.internal_leds_operational());

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
    assert!(state.internal_leds_operational());
    state.set_led_runtime_overrides(LedRuntimeOverrides::new(
        LedRuntimeOverrides::BOTH,
        refloat_protocol::LightsStatus {
            enabled: updated_config.on,
            headlights_enabled: updated_config.headlights_on,
        }
        .encode(),
    ));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.3);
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
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.3);
    assert!(!owner.last_step_painted);
    state.finish_internal_led_step(outcome);

    step_owner(&mut state, &mut owner, &firmware, 3_333, 0.333_3);
    let painted_confirmation_start = owner
        .last_step_painted
        .then(|| owner.renderer_for_test().confirmation_start_for_test());

    assert_eq!(painted_confirmation_start, Some(0.3));
}

#[test]
fn later_confirmation_during_unlocked_step_replaces_an_expired_queued_request() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = active_owner();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_400));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.96);
    state.finish_internal_led_step(outcome);

    step_owner(&mut state, &mut owner, &firmware, 9_600, 0.96);
    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn refresh_step_uses_queued_confirmation_as_its_cooldown_reference() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = active_owner();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_400));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.96);
    state.finish_internal_led_step(outcome);

    step_owner(&mut state, &mut owner, &firmware, 9_600, 0.96);
    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn refresh_requested_during_unlocked_step_keeps_its_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = active_owner();
    state.replace_serialized_config_for_test(&internal_config(FloatOutBoyLedPin::C9));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1_500));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.96);
    state.finish_internal_led_step(outcome);

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(9_600));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.96);
    state.finish_internal_led_step(outcome);

    assert_eq!(owner.confirmation_start_for_test(), Some(0.96));
}

#[test]
fn failed_refresh_teardown_retains_confirmation_for_retry() {
    let firmware = FirmwareTest::new();
    let _ws2812 = Ws2812ResetGuard::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = active_owner();
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
    set_host_fail_teardown(true);
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.3);
    set_host_fail_teardown(false);
    state.finish_internal_led_step(outcome);

    assert!(state.internal_led_refresh_pending_for_test());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(11_100));
    assert_eq!(
        state
            .internal_leds
            .pending_confirmation
            .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds()),
        Some(1.11)
    );
}

#[test]
fn failed_refresh_keeps_the_newer_confirmation_queued_during_teardown() {
    let firmware = FirmwareTest::new();
    let _ws2812 = Ws2812ResetGuard::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = active_owner();
    state.request_internal_led_refresh();
    let original = SystemInstant::from_ticks(3_000);
    state.start_internal_led_confirmation(original);
    let snapshot = state.take_internal_led_step(&owner, original);
    let newer = SystemInstant::from_ticks(11_001);
    state.start_internal_led_confirmation(newer);
    state.request_internal_led_refresh();
    set_host_fail_teardown(true);
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 1.100_1);
    set_host_fail_teardown(false);
    state.finish_internal_led_step(outcome);

    assert!(owner.has_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());
    assert_eq!(state.internal_leds.pending_confirmation, Some(newer));
}

#[test]
fn failed_refresh_keeps_b6_reserved_until_teardown_succeeds() {
    let firmware = FirmwareTest::new();
    let _ws2812 = Ws2812ResetGuard::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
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
    set_host_fail_teardown(true);
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.01);
    set_host_fail_teardown(false);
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
    let mut state = FloatOutBoyPackageState::new(RideData::default());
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
    let outcome = owner.run_step(&b6_snapshot, firmware.telemetry(), 0.0);
    state.finish_internal_led_step(outcome);
    assert!(owner.uses_b6());
    assert!(state.leds_reserve_ppm());
    assert!(state.internal_led_refresh_pending_for_test());

    // Closing B6 and opening C9 releases the PPM reservation.
    let c9_snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(100));
    assert!(state.leds_reserve_ppm());
    let outcome = owner.run_step(&c9_snapshot, firmware.telemetry(), 0.01);
    state.finish_internal_led_step(outcome);
    assert!(!owner.uses_b6());
    assert!(!state.leds_reserve_ppm());
}

#[test]
fn switching_from_internal_b6_to_external_tears_down_driver_before_releasing_ppm() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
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
    let mut state = FloatOutBoyPackageState::new(RideData::default());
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
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), expected_high_uptime);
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
    assert!(state.internal_leds.pending_confirmation.is_none());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(6_000));
    assert_eq!(
        state.internal_leds.pending_confirmation,
        Some(SystemInstant::from_ticks(6_000))
    );
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.6);
    state.finish_internal_led_step(outcome);
    step_owner(&mut state, &mut owner, &firmware, 6_000, 0.6);
    assert_eq!(owner.confirmation_start_for_test(), Some(0.6));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(u32::MAX - 10));
    assert!(state.internal_leds.pending_confirmation.is_none());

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
    let _ws2812 = Ws2812ResetGuard::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = active_owner();
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let initial_retry = state.take_internal_led_step(&owner, SystemInstant::from_ticks(3_000));
    set_host_fail_teardown(true);
    let outcome = owner.run_step(&initial_retry, firmware.telemetry(), 0.3);
    set_host_fail_teardown(false);
    state.finish_internal_led_step(outcome);

    let expired_retry = state.take_internal_led_step(&owner, SystemInstant::from_ticks(11_001));
    set_host_fail_teardown(true);
    let outcome = owner.run_step(&expired_retry, firmware.telemetry(), 1.100_1);
    set_host_fail_teardown(false);
    state.finish_internal_led_step(outcome);
    assert!(state.internal_leds.pending_confirmation.is_none());

    let late_retry = state.take_internal_led_step(&owner, SystemInstant::from_ticks(2_160_002_800));
    set_host_fail_teardown(true);
    let outcome = owner.run_step(&late_retry, firmware.telemetry(), 216_000.28);
    set_host_fail_teardown(false);
    state.finish_internal_led_step(outcome);

    let sixty_hours = SystemInstant::from_ticks(2_160_003_000);
    state.start_internal_led_confirmation(sixty_hours);
    assert_eq!(state.internal_leds.pending_confirmation, Some(sixty_hours));
}
