use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfig, FloatOutBoyConfigImage};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::TickDuration;
use vescpkg_rs::{FirmwareEffects, SystemInstant};

pub(super) const FLOAT_OUT_BOY_EEPROM_LEN: usize = 320;
const DEFERRED_CONFIG_PERSISTENCE_DELAY: TickDuration = TickDuration::saturating_from_secs(1);
const PARKED_BRAKE_COOLDOWN: TickDuration = TickDuration::saturating_from_millis(1_100);
const PARKED_MAX_ABS_ERPM: f32 = 100.0;

/// Zero-sized compile-time proof that Float Out Boy satisfied the Refloat
/// parked-idle safety gate before writing STM32 flash/EEPROM or backup data.
pub(in crate::package) struct ParkedFlashProof(());

#[cfg(test)]
impl ParkedFlashProof {
    pub(in crate::package) const fn for_test() -> Self {
        Self(())
    }
}

/// Deferred EEPROM restore request drained exclusively by `FloatOutBoyMainWorker`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum RestoreKind {
    Settings,
    Handtest,
    Flywheel,
    Lock(bool),
}

/// Outcome of validating and staging a `Handtest` or `Flywheel` command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum ModeCommandOutcome {
    InvalidPayload,
    Applied,
    Restore(RestoreKind),
}

/// Single-owner parked EEPROM persistence state owned exclusively by `Main`.
///
/// Because only `Main` reads or writes EEPROM (and only when parked for
/// deferred writes), no `ReadToken`/`WriteToken` or 3-phase lock dance is needed.
#[derive(Debug, Default)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub(super) struct ParkedConfigPersistence {
    save: FloatOutBoyConfigImage,
    has_save: bool,
    retry_after: Option<SystemInstant>,
    restore: Option<RestoreKind>,
    lock: Option<bool>,
}

impl ParkedConfigPersistence {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(ParkedConfigPersistence {
            zeroed {},
            save: FloatOutBoyConfigImage::defaults(),
            has_save: false,
            retry_after: None,
            restore: None,
            lock: None,
        })
    }

    pub(super) fn retry_failed(&mut self) {
        self.retry_after = None;
    }

    pub(super) fn request_save(&mut self, image: &FloatOutBoyConfigImage) {
        self.save = *image;
        self.has_save = true;
        self.retry_after = None;
    }

    pub(super) fn supersede(&mut self) {
        self.save = FloatOutBoyConfigImage::defaults();
        self.has_save = false;
        self.retry_after = None;
    }

    pub(super) fn queue_restore(&mut self, kind: RestoreKind) {
        match kind {
            RestoreKind::Lock(disabled) => self.lock = Some(disabled),
            other => self.restore = Some(other),
        }
    }

    // Lock takes precedence over other queued restores and saves, matching
    // Refloat parity (`main.c:1529-1536`, `config_tests.rs:1150-1195`).
    pub(super) fn take_restore(&mut self) -> Option<RestoreKind> {
        self.lock
            .take()
            .map(RestoreKind::Lock)
            .or_else(|| self.restore.take())
    }

    pub(super) const fn can_flush(&self, parked: bool) -> bool {
        parked && self.has_save && self.retry_after.is_none()
    }

    pub(super) fn take_ready_save(&mut self, parked: bool) -> Option<FloatOutBoyConfigImage> {
        if self.can_flush(parked) {
            self.has_save = false;
            let image = self.save;
            self.save = FloatOutBoyConfigImage::defaults();
            Some(image)
        } else {
            None
        }
    }

    pub(super) fn record_write_failed(
        &mut self,
        image: &FloatOutBoyConfigImage,
        now: SystemInstant,
    ) {
        if !self.has_save {
            self.save = *image;
            self.has_save = true;
        }
        self.retry_after = Some(now);
    }
}
pub(in crate::package) use vescpkg_rs::PersistedLoadOutcome as FloatOutBoyConfigLoadOutcome;

// Startup fallback logging is reachable from `package_lib_init`; an extra call
// frame would exceed the firmware's 2 KiB Lisp evaluator stack.
#[expect(
    clippy::inline_always,
    reason = "the package builder directly proves this firmware stack constraint"
)]
#[inline(always)]
fn log_config_message(effects: &FirmwareEffects, message: &[u8]) {
    let mut log = vescpkg_rs::FirmwareLog::<16>::new();
    log.write_bytes(message);
    let _ = log.flush(effects);
}

fn log_config_load_fallback(effects: &FirmwareEffects, outcome: FloatOutBoyConfigLoadOutcome) {
    let message = match outcome {
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure => b"read fail".as_slice(),
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage => b"invalid".as_slice(),
        FloatOutBoyConfigLoadOutcome::NotAttempted | FloatOutBoyConfigLoadOutcome::Persisted => {
            return;
        }
    };
    log_config_message(effects, message);
}

fn log_config_store_result(effects: &FirmwareEffects, stored: bool) {
    let message = if stored {
        b"saved".as_slice()
    } else {
        b"save fail".as_slice()
    };
    log_config_message(effects, message);
}

pub(in crate::package) fn migrate_legacy_firmware_imu_settings(effects: &FirmwareEffects) {
    let settings = effects.settings();
    let Ok(gain) = settings.imu_mahony_proportional_gain() else {
        return;
    };
    if gain.value() <= 1.0 {
        return;
    }
    let Some(proportional_gain) = vescpkg_rs::ImuMahonyProportionalGain::try_new(0.2) else {
        return;
    };
    let Some(integral_gain) = vescpkg_rs::ImuMahonyIntegralGain::try_new(0.0) else {
        return;
    };
    let _ = settings.set_imu_mahony_proportional_gain(proportional_gain);
    let _ = settings.set_imu_mahony_integral_gain(integral_gain);
    let _ =
        settings.set_imu_acceleration_confidence_decay(vescpkg_rs::Ratio::from_ratio_const(0.1));
}

#[cfg(test)]
pub(super) fn float_out_boy_eeprom_image(
    config: &FloatOutBoyConfigImage,
) -> [u8; FLOAT_OUT_BOY_EEPROM_LEN] {
    let mut bytes = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    for (dst, src) in bytes.iter_mut().zip(config.as_bytes()) {
        *dst = *src;
    }
    bytes
}

#[cfg(test)]
pub(super) fn float_out_boy_config_from_eeprom(
    image: &[u8; FLOAT_OUT_BOY_EEPROM_LEN],
) -> Option<FloatOutBoyConfigImage> {
    FloatOutBoyConfigImage::from_serialized(&image[..FLOAT_OUT_BOY_CONFIG_LEN])
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn load_persisted_config_into(
    effects: &FirmwareEffects,
    slot: &mut FloatOutBoyConfig,
) -> FloatOutBoyConfigLoadOutcome {
    let mut image = [0_u8; FLOAT_OUT_BOY_EEPROM_LEN];
    let outcome = if effects
        .eeprom()
        .read_bytes_at(vescpkg_rs::EepromWordOffset::from_index(0), &mut image)
        .is_ok()
    {
        if slot
            .parse_into_staging(&image[..FLOAT_OUT_BOY_CONFIG_LEN])
            .is_some()
        {
            FloatOutBoyConfigLoadOutcome::Persisted
        } else {
            slot.reset_to_defaults_in_place();
            FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage
        }
    } else {
        slot.reset_to_defaults_in_place();
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure
    };
    log_config_load_fallback(effects, outcome);
    outcome
}

#[cfg(test)]
pub(in crate::package) fn load_persisted_config(
    effects: &FirmwareEffects,
) -> (FloatOutBoyConfig, FloatOutBoyConfigLoadOutcome) {
    let mut slot = FloatOutBoyConfig::ZEROED;
    let outcome = load_persisted_config_into(effects, &mut slot);
    (slot, outcome)
}

pub(in crate::package) fn store_persisted_config(
    effects: &FirmwareEffects,
    config: &FloatOutBoyConfigImage,
    _proof: ParkedFlashProof,
) -> bool {
    let stored = effects
        .eeprom()
        .write_signature_committed_prefix::<FLOAT_OUT_BOY_EEPROM_LEN>(config.as_bytes())
        .is_ok();
    log_config_store_result(effects, stored);
    stored
}

pub(in crate::package) fn store_backup_when_parked(
    effects: &FirmwareEffects,
    _proof: ParkedFlashProof,
) -> Result<(), vescpkg_rs::InputError> {
    effects.inputs().store_backup()
}

pub(in crate::package) fn validate_custom_config_candidate(
    bytes: &[u8],
    mode: FloatOutBoyMode,
) -> Option<(FloatOutBoyConfig, crate::config::BmsConfig)> {
    if mode != FloatOutBoyMode::Normal {
        return None;
    }
    FloatOutBoyConfig::parse_serialized(bytes)
}

pub(in crate::package) fn sanitize_custom_config_candidate(
    candidate: &mut FloatOutBoyConfig,
    run_state: FloatOutBoyRunState,
) {
    if run_state == FloatOutBoyRunState::Running {
        candidate.keep_enabled_while_running();
    }
    candidate.clear_meta_is_default();
}

pub(super) fn apply_beeper_and_disabled(state: &mut FloatOutBoyPackageState) {
    state.beeper.set_enabled(state.config.beeper_enabled());
    refresh_disabled_state(state);
}

pub(super) fn refresh_disabled_state(state: &mut FloatOutBoyPackageState) {
    let ride_state = state.all_data_payloads.ride_state();
    let disabled = state.config.metadata().disabled();
    let run_state = match (ride_state.run_state(), disabled) {
        // C map: Float Out Boy applies `float_conf.disabled` from `configure(d)` at
        // `third_party/float-out-boy/src/main.c:184-190`; `state_set_disabled`
        // keeps RUNNING alive and toggles DISABLED/STARTUP at
        // `third_party/float-out-boy/src/state.c:41-47`.
        (FloatOutBoyRunState::Running, true) => FloatOutBoyRunState::Running,
        (FloatOutBoyRunState::Disabled, false) => FloatOutBoyRunState::Startup,
        (_, true) => FloatOutBoyRunState::Disabled,
        (run_state, false) => run_state,
    };
    if run_state == ride_state.run_state() {
        return;
    }

    state
        .all_data_payloads
        .set_ride_state(ride_state.with_run_state(run_state));
}

fn refresh_led_runtime_status(state: &mut FloatOutBoyPackageState) {
    if state.config.hardware_led_mode().uses_external_leds() {
        state.lcm_external_brightness =
            super::lcm::configured_brightness(&state.config, state.led_runtime_status());
        state.lcm_config_gen =
            super::lcm::LcmSyncSnapshot::next_config_generation(state.lcm_config_gen);
    }
}

pub(super) fn refresh_leds(state: &mut FloatOutBoyPackageState) {
    refresh_led_runtime_status(state);
    state.request_internal_led_refresh();
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn refresh_led_effects(state: &mut FloatOutBoyPackageState) {
    let mode = state.config.hardware_led_mode();
    refresh_led_runtime_status(state);
    if mode.uses_internal_leds() {
        state.mark_internal_led_effects_dirty();
    }
}

impl FloatOutBoyPackageState {
    fn is_parked_for_flash(
        &self,
        allow_startup: bool,
        now: SystemInstant,
        should_terminate: bool,
    ) -> bool {
        let ride_state = self.all_data_payloads.ride_state();
        if should_terminate || ride_state.mode() != FloatOutBoyMode::Normal {
            return false;
        }
        let abs_erpm = self
            .all_data_payloads
            .electrical_speed()
            .rpm()
            .abs()
            .as_revolutions_per_minute();
        let abs_erpm_smooth = self.smoothed_motor_erpm.abs().as_revolutions_per_minute();
        if !(abs_erpm <= PARKED_MAX_ABS_ERPM && abs_erpm_smooth <= PARKED_MAX_ABS_ERPM) {
            return false;
        }
        match ride_state.run_state() {
            FloatOutBoyRunState::Running => false,
            FloatOutBoyRunState::Startup => allow_startup,
            FloatOutBoyRunState::Disabled => {
                now.wrapping_duration_since(self.disengage_ticks)
                    > DEFERRED_CONFIG_PERSISTENCE_DELAY
            }
            FloatOutBoyRunState::Ready => {
                let faults = self.config.faults();
                let has_footpad_sensor = faults.adc1_voltage().as_volts() > 0.0
                    || faults.adc2_voltage().as_volts() > 0.0;
                let footpad_clear = !has_footpad_sensor
                    || self.all_data_payloads.footpad().state()
                        == crate::protocol::FloatOutBoyFootpadState::None;
                !ride_state.darkride().is_active()
                    && footpad_clear
                    && self.remote_control.move_target().is_none()
                    && now.wrapping_duration_since(self.disengage_ticks)
                        > DEFERRED_CONFIG_PERSISTENCE_DELAY
                    && now.wrapping_duration_since(self.idle_brake.brake_timer_ticks())
                        > PARKED_BRAKE_COOLDOWN
            }
        }
    }

    pub(in crate::package) fn acknowledge_command_config_write(&mut self, now: SystemInstant) {
        self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        self.start_internal_led_confirmation(now);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn active_config_image(&self) -> FloatOutBoyConfigImage {
        let mut image = FloatOutBoyConfigImage::defaults();
        self.config.encode_to_image(&mut image);
        image
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn request_active_config_persistence(&mut self) {
        let image = self.active_config_image();
        self.parked_persistence.request_save(&image);
    }

    pub(in crate::package) fn queue_config_restore(&mut self, kind: RestoreKind) {
        self.parked_persistence.queue_restore(kind);
    }

    pub(in crate::package) fn take_queued_config_restore(&mut self) -> Option<RestoreKind> {
        self.parked_persistence.take_restore()
    }

    pub(in crate::package) fn prove_parked_for_config(
        &self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> Option<ParkedFlashProof> {
        self.is_parked_for_flash(true, now, should_terminate)
            .then_some(ParkedFlashProof(()))
    }

    pub(in crate::package) fn prove_parked_for_backup(
        &self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> Option<ParkedFlashProof> {
        self.is_parked_for_flash(false, now, should_terminate)
            .then_some(ParkedFlashProof(()))
    }

    #[cfg(test)]
    pub(in crate::package) fn config_can_persist_now(
        &self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> bool {
        self.prove_parked_for_config(now, should_terminate)
            .is_some()
    }

    #[cfg(test)]
    pub(in crate::package) fn can_store_backup_now(
        &self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> bool {
        self.prove_parked_for_backup(now, should_terminate)
            .is_some()
    }

    #[cfg(test)]
    pub(in crate::package) fn make_parked_for_test(&mut self, now: SystemInstant) {
        self.all_data_payloads = self
            .all_data_payloads
            .with_electrical_speed(vescpkg_rs::ElectricalSpeed::new(vescpkg_rs::Rpm::ZERO));
        self.all_data_payloads
            .set_footpad(crate::protocol::FloatOutBoyFootpadSample::new(
                vescpkg_rs::Voltage::ZERO,
                vescpkg_rs::Voltage::ZERO,
                crate::protocol::FloatOutBoyFootpadState::None,
            ));
        self.smoothed_motor_erpm = vescpkg_rs::Rpm::ZERO;
        self.remote_control.set_move_target_for_test(None);
        self.initialize_shared_time_epochs(now);
    }

    #[cfg(test)]
    pub(in crate::package) fn set_disengage_and_brake_ticks_for_test(
        &mut self,
        disengage: SystemInstant,
        brake: SystemInstant,
    ) {
        self.disengage_ticks = disengage;
        self.idle_brake.set_brake_timer_ticks(brake);
    }

    #[cfg(test)]
    pub(in crate::package) fn take_ready_config_persistence(
        &mut self,
        now: SystemInstant,
    ) -> Option<FloatOutBoyConfigImage> {
        let parked = self.config_can_persist_now(now, false);
        self.parked_persistence.take_ready_save(parked)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn finish_parked_config_persistence(
        &mut self,
        image: &FloatOutBoyConfigImage,
        stored: bool,
        now: SystemInstant,
    ) {
        if stored {
            self.acknowledge_command_config_write(now);
        } else {
            self.parked_persistence.record_write_failed(image, now);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn flush_parked_config_persistence(
        &mut self,
        io: &FirmwareEffects,
        now: SystemInstant,
        migrate_imu: bool,
        should_terminate: bool,
    ) -> bool {
        let Some(proof) = self.prove_parked_for_config(now, should_terminate) else {
            return false;
        };
        let Some(image) = self.parked_persistence.take_ready_save(true) else {
            return false;
        };
        let stored = store_persisted_config(io, &image, proof);
        if migrate_imu {
            migrate_legacy_firmware_imu_settings(io);
        }
        self.finish_parked_config_persistence(&image, stored, now);
        true
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn load_and_apply_config_restore(
        &mut self,
        io: &FirmwareEffects,
        kind: RestoreKind,
        now: SystemInstant,
    ) -> bool {
        let mut config = FloatOutBoyConfig::ZEROED;
        let outcome = load_persisted_config_into(io, &mut config);
        // `Settings` and `Lock` must never clobber live config or EEPROM with
        // defaults on read failure or blank/invalid EEPROM. `Handtest` and
        // `Flywheel` exit must still restore defaults on a virgin/unwritten
        // board so temporary safety/flywheel overrides never remain stuck in
        // `Normal` mode.
        if matches!(
            outcome,
            FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure
                | FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage
        ) && matches!(kind, RestoreKind::Settings | RestoreKind::Lock(_))
        {
            return false;
        }
        match kind {
            RestoreKind::Settings | RestoreKind::Flywheel => {
                self.begin_restore_persisted_config(&config, outcome, now);
                migrate_legacy_firmware_imu_settings(io);
                self.alert_after_configure();
                true
            }
            RestoreKind::Handtest => {
                if self.commit_handtest_restore(&config, outcome, now) {
                    migrate_legacy_firmware_imu_settings(io);
                    self.alert_after_configure();
                }
                true
            }
            RestoreKind::Lock(disabled) => {
                config.set_disabled(disabled);
                self.begin_restore_persisted_config(&config, outcome, now);
                true
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn persist_active_config_for_lock(
        &mut self,
        io: &FirmwareEffects,
        proof: ParkedFlashProof,
        now: SystemInstant,
    ) {
        let image = self.active_config_image();
        let stored = store_persisted_config(io, &image, proof);
        migrate_legacy_firmware_imu_settings(io);
        self.finish_parked_config_persistence(&image, stored, now);
        self.alert_after_configure();
    }

    pub(in crate::package) fn execute_queued_config_restore(
        &mut self,
        io: &FirmwareEffects,
        kind: RestoreKind,
        now: SystemInstant,
        should_terminate: bool,
    ) -> bool {
        let lock_proof = match kind {
            RestoreKind::Settings | RestoreKind::Flywheel if self.is_running() => {
                self.parked_persistence.queue_restore(kind);
                return false;
            }
            RestoreKind::Lock(_) => {
                let Some(proof) = self.prove_parked_for_config(now, should_terminate) else {
                    self.parked_persistence.queue_restore(kind);
                    return false;
                };
                Some(proof)
            }
            RestoreKind::Settings | RestoreKind::Flywheel | RestoreKind::Handtest => None,
        };
        if !self.load_and_apply_config_restore(io, kind, now) {
            return false;
        }
        if let Some(proof) = lock_proof {
            self.persist_active_config_for_lock(io, proof, now);
            true
        } else {
            false
        }
    }

    /// Validate and stage a pending custom config for persistence by `execute_pending_persistence`.
    ///
    /// Keeping EEPROM flushing out of this frame prevents `drain_pending_config_mailbox`'s
    /// decode buffers from overlapping with `store_persisted_config` on `Main`'s stack.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_pending_custom_config(
        &mut self,
        candidate: &mut FloatOutBoyConfig,
        bms: crate::config::BmsConfig,
        now: SystemInstant,
    ) -> bool {
        let ride = self.all_data_payloads.ride_state();
        if ride.mode() != FloatOutBoyMode::Normal {
            return false;
        }
        sanitize_custom_config_candidate(candidate, ride.run_state());
        self.apply_settings(candidate, bms);
        self.refresh_idle_epoch(now);
        self.request_active_config_persistence();
        self.alert_after_configure();
        true
    }

    #[cfg(test)]
    pub(super) fn replace_active_config(&mut self, config: &FloatOutBoyConfig) {
        self.apply_settings(config, config.bms().monitoring_config());
    }

    pub(in crate::package) fn apply_settings(
        &mut self,
        config: &FloatOutBoyConfig,
        bms: crate::config::BmsConfig,
    ) {
        let previous = &self.config;
        let hardware_changed =
            previous.hardware_led_config_bytes() != config.hardware_led_config_bytes();
        let effects_changed = previous.led_effects_bytes() != config.led_effects_bytes();
        let control_changed = !self.startup_configured() || !previous.control_section_eq(config);
        self.config = *config;
        self.active_config_dirty = true;
        if control_changed {
            self.reconfigure_active_config();
        }
        if hardware_changed {
            self.refresh_led_config_runtime_state();
        } else if effects_changed {
            refresh_led_effects(self);
        }
        self.bms.configure(bms);
        apply_beeper_and_disabled(self);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn reconfigure_active_config(&mut self) {
        self.refresh_runtime_balance_loop_config();
        self.active_config_dirty = true;
        #[cfg(test)]
        {
            let filter = self.config.filter();
            self.test_imu
                .balance_filter
                .configure(filter.mahony_kp(), filter.mahony_kp_roll());
        }
        self.reconfigure_main_loop_filters(self.main_frequency_tracker.filter_frequency());
    }

    fn record_persisted_config(&mut self, outcome: FloatOutBoyConfigLoadOutcome) {
        #[cfg(test)]
        {
            self.config_load_outcome = outcome;
        }
        #[cfg(not(test))]
        let _ = outcome;
        self.parked_persistence.supersede();
    }

    pub(in crate::package) fn begin_restore_persisted_config(
        &mut self,
        config: &FloatOutBoyConfig,
        outcome: FloatOutBoyConfigLoadOutcome,
        now: SystemInstant,
    ) {
        self.apply_settings(config, config.bms().monitoring_config());
        self.record_persisted_config(outcome);
        self.refresh_idle_epoch(now);
    }

    #[cfg(test)]
    pub(in crate::package) fn commit_custom_config(
        &mut self,
        config: &FloatOutBoyConfig,
        now: SystemInstant,
    ) {
        self.replace_active_config(config);
        let image = config.to_image();
        self.parked_persistence.request_save(&image);
        self.refresh_idle_epoch(now);
    }

    pub(in crate::package) fn begin_startup_configure(
        &mut self,
        fallback: Option<(&FloatOutBoyConfig, FloatOutBoyConfigLoadOutcome)>,
        now: SystemInstant,
    ) {
        if let Some((config, outcome)) = fallback {
            self.config = *config;
            self.active_config_dirty = true;
            self.bms.configure(self.config.bms().monitoring_config());
            self.record_persisted_config(outcome);
        } else {
            #[cfg(test)]
            {
                self.config_load_outcome = FloatOutBoyConfigLoadOutcome::Persisted;
            }
            self.parked_persistence.supersede();
        }
        self.initialize_shared_time_epochs(now);
        self.reconfigure_active_config();
        apply_beeper_and_disabled(self);
    }

    pub(in crate::package) fn finish_startup_configure(&mut self) {
        self.alert_after_configure();
        self.startup = super::StartupConfig::Configured;
    }

    #[cfg(test)]
    pub(in crate::package) fn load_persisted_config_on_main_thread(&mut self, now: SystemInstant) {
        let (config, outcome) =
            vescpkg_rs::test_support::with_firmware_effects(load_persisted_config);
        self.config = config;
        self.record_persisted_config(outcome);
        self.initialize_time_epochs(now);
    }

    #[cfg(test)]
    pub(in crate::package) fn configure_loaded_config_on_main_thread(&mut self) {
        self.reconfigure_active_config();
        self.apply_config_runtime_state();
        vescpkg_rs::test_support::with_firmware_effects(migrate_legacy_firmware_imu_settings);
        self.finish_startup_configure();
    }

    pub(in crate::package) fn startup_configured(&self) -> bool {
        self.startup == super::StartupConfig::Configured
    }

    #[cfg(test)]
    pub(in crate::package) fn setup_loaded_led_hardware_after_threads(
        &mut self,
        adc1: vescpkg_rs::AdcVoltage,
        adc2: vescpkg_rs::AdcVoltage,
    ) {
        self.refresh_footpad_runtime_state(adc1, adc2);
        self.refresh_led_config_runtime_state();
    }

    pub(in crate::package) fn alert_after_configure(&mut self) {
        let run_state = self.all_data_payloads.ride_state().run_state();
        let alert = match run_state {
            FloatOutBoyRunState::Disabled => FloatOutBoyBeeperAlert::Short(3),
            // Intentional Refloat 1.2.1 bug fix from upstream 37cf343:
            // leave the beeper free for the READY battery-status alert.
            FloatOutBoyRunState::Startup => return,
            FloatOutBoyRunState::Ready | FloatOutBoyRunState::Running => {
                FloatOutBoyBeeperAlert::Short(1)
            }
        };
        self.alert_beeper(alert);
    }

    #[cfg(test)]
    pub(in crate::package) fn serialized_config(
        &self,
    ) -> [u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN] {
        // C map: `get_cfg(..., is_default=false)` serializes the current
        // `d->float_conf` image at `third_party/float-out-boy/src/main.c:2335-2356`.
        let mut raw = [0_u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN];
        self.config.encode_into_bytes(&mut raw);
        raw
    }

    #[cfg(test)]
    pub(in crate::package) fn replace_serialized_config_for_test(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
    ) {
        self.config.decode_from_bytes(config.as_bytes());
        self.active_config_dirty = true;
        self.refresh_runtime_balance_loop_config();
        self.active_config_dirty = true;
    }

    #[cfg(test)]
    pub(in crate::package) fn balance_config_for_test(
        &self,
    ) -> crate::config::FloatOutBoyBalanceView<'_> {
        self.config.balance()
    }

    #[cfg(test)]
    pub(in crate::package) fn store_serialized_config(&mut self, config: &[u8]) -> bool {
        let ride = self.all_data_payloads.ride_state();
        let Some((mut candidate, bms)) = validate_custom_config_candidate(config, ride.mode())
        else {
            return false;
        };
        sanitize_custom_config_candidate(&mut candidate, ride.run_state());
        let image = candidate.to_image();
        let stored = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            store_persisted_config(effects, &image, ParkedFlashProof::for_test())
        });
        if stored {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        }
        self.apply_settings(&candidate, bms);
        vescpkg_rs::test_support::with_firmware_effects(migrate_legacy_firmware_imu_settings);
        self.alert_after_configure();
        true
    }

    #[cfg(test)]
    pub(crate) const fn configured_loop_time_us() -> u32 {
        // Refloat 7c72c6d3 hardcodes the main thread to 500 Hz; legacy `hertz`
        // bytes are retained only as storage-layout padding.
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_LOOP_TIME_US
    }

    #[cfg(test)]
    pub(super) const fn config_load_outcome_for_test(&self) -> FloatOutBoyConfigLoadOutcome {
        self.config_load_outcome
    }
}
