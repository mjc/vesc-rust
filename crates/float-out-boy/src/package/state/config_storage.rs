use super::{ConfigPublication, FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfig};
use crate::package::custom_config::{PendingConfigAck, ValidatedConfigSnapshot};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::TickDuration;
use vescpkg_rs::{FirmwareEffects, SystemInstant};

pub(super) const FLOAT_OUT_BOY_EEPROM_LEN: usize = 320;
const DEFERRED_CONFIG_PERSISTENCE_DELAY: TickDuration = TickDuration::saturating_from_secs(1);
const PARKED_BRAKE_COOLDOWN: TickDuration = TickDuration::saturating_from_millis(1_100);
const PARKED_MAX_ABS_ERPM: f32 = 100.0;

/// Zero-sized proof that a config write passed the config persistence gate.
pub(in crate::package) struct ParkedConfigProof(());

/// Zero-sized proof that an odometer backup write passed its stricter gate.
pub(in crate::package) struct ParkedBackupProof(());

#[cfg(test)]
impl ParkedConfigProof {
    pub(in crate::package) const fn for_test() -> Self {
        Self(())
    }
}

/// Deferred ordinary EEPROM restore is stored as a boolean flag; special-mode
/// exits (`Handtest` / `Flywheel`) restore synchronously before exposing `Normal`.
enum EligibleRestore {
    Settings,
    Lock {
        disabled: bool,
        proof: ParkedConfigProof,
    },
}

/// Whether a persistence operation consumed a flash-write opportunity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum ConfigPersistenceOutcome {
    Idle,
    Attempted,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SaveOrigin {
    /// Restores take priority over pending settings updates and retries.
    /// These writes also migrate legacy firmware IMU settings.
    Deferred,
    /// A parked `CfgSave` writes before a same-tick settings restore and skips
    /// IMU migration. A same-tick lock instead folds this snapshot into its
    /// own deferred write.
    Command,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SaveState {
    Empty,
    Ready(SaveOrigin),
    RetryAfterRide,
}

/// A queued image, policy, and permission to write it, consumed together.
struct ParkedSave<'a> {
    image: &'a [u8; FLOAT_OUT_BOY_CONFIG_LEN],
    proof: ParkedConfigProof,
    origin: SaveOrigin,
}

impl ParkedSave<'_> {
    fn write(self, io: &FirmwareEffects) -> bool {
        let stored = store_persisted_config(io, self.image, self.proof);
        if self.origin == SaveOrigin::Deferred {
            migrate_legacy_firmware_imu_settings(io);
        }
        stored
    }
}

/// Main owns this buffer through each synchronous EEPROM write. Only a new
/// save request replaces the bytes, so volatile edits cannot change a retry.
#[derive(Debug)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub(super) struct ParkedConfigPersistence {
    save: [u8; FLOAT_OUT_BOY_CONFIG_LEN],
    state: SaveState,
    restore_settings: bool,
    lock: Option<bool>,
}

impl ParkedConfigPersistence {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(ParkedConfigPersistence {
            zeroed {
                save: vescpkg_rs::pin_init::zeroed(),
            },
            state: SaveState::Empty,
            restore_settings: false,
            lock: None,
        })
    }

    pub(super) fn retry_failed(&mut self) {
        if self.state == SaveState::RetryAfterRide {
            self.state = SaveState::Ready(SaveOrigin::Deferred);
        }
    }

    pub(super) fn saved_image(&self) -> &[u8; FLOAT_OUT_BOY_CONFIG_LEN] {
        &self.save
    }

    /// Borrow this image for one synchronous write, consuming the parking proof.
    fn claim_save(&mut self, proof: ParkedConfigProof, origin: SaveOrigin) -> ParkedSave<'_> {
        self.state = SaveState::Empty;
        ParkedSave {
            image: &self.save,
            proof,
            origin,
        }
    }

    pub(super) fn supersede(&mut self) {
        self.state = SaveState::Empty;
    }

    #[cfg(test)]
    pub(super) fn save_ready(&self) -> bool {
        matches!(self.state, SaveState::Ready(_))
    }
}

pub(in crate::package) use vescpkg_rs::PersistedLoadOutcome as FloatOutBoyConfigLoadOutcome;

pub(in crate::package) fn migrate_legacy_firmware_imu_settings(effects: &FirmwareEffects) {
    const KP: vescpkg_rs::ImuMahonyProportionalGain =
        vescpkg_rs::ImuMahonyProportionalGain::try_new(0.2).expect("valid migration Kp");
    const KI: vescpkg_rs::ImuMahonyIntegralGain =
        vescpkg_rs::ImuMahonyIntegralGain::try_new(0.0).expect("valid migration Ki");

    let settings = effects.settings();
    let Ok(gain) = settings.imu_mahony_proportional_gain() else {
        return;
    };
    if gain.value() <= 1.0 {
        return;
    }
    let _ = settings.set_imu_mahony_proportional_gain(KP);
    let _ = settings.set_imu_mahony_integral_gain(KI);
    let _ =
        settings.set_imu_acceleration_confidence_decay(vescpkg_rs::Ratio::from_ratio_const(0.1));
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn load_persisted_config_into(
    effects: &FirmwareEffects,
    slot: &mut FloatOutBoyConfig,
) -> FloatOutBoyConfigLoadOutcome {
    let mut image = [0_u8; FLOAT_OUT_BOY_EEPROM_LEN];
    let (outcome, message) = if effects
        .eeprom()
        .read_bytes_at(vescpkg_rs::EepromWordOffset::from_index(0), &mut image)
        .is_ok()
    {
        if image
            .first_chunk()
            .and_then(|raw| slot.parse_into_staging(raw))
            .is_some()
        {
            (FloatOutBoyConfigLoadOutcome::Persisted, None)
        } else {
            slot.reset_to_defaults_in_place();
            (
                FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage,
                Some(c"invalid"),
            )
        }
    } else {
        slot.reset_to_defaults_in_place();
        (
            FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure,
            Some(c"read fail"),
        )
    };
    if let Some(message) = message {
        let _ = effects.log_cstr(message);
    }
    outcome
}

#[cfg(test)]
pub(in crate::package) use super::config_tests::load_persisted_config;

pub(in crate::package) fn store_persisted_config(
    effects: &FirmwareEffects,
    config: &[u8; FLOAT_OUT_BOY_CONFIG_LEN],
    _proof: ParkedConfigProof,
) -> bool {
    let stored = effects
        .eeprom()
        .write_signature_committed_prefix::<FLOAT_OUT_BOY_EEPROM_LEN>(config)
        .is_ok();
    let _ = effects.log_cstr(if stored { c"saved" } else { c"save fail" });
    stored
}

pub(in crate::package) fn store_backup_when_parked(
    effects: &FirmwareEffects,
    _proof: ParkedBackupProof,
) -> Result<(), vescpkg_rs::InputError> {
    effects.inputs().store_backup()
}

/// The mode may have changed since the callback. Holding Main exclusively
/// keeps the live decision valid until this generation has been applied.
pub(super) struct NormalConfigTarget<'a>(&'a mut FloatOutBoyPackageState);

impl FloatOutBoyPackageState {
    pub(super) fn with_normal_config<T>(
        &mut self,
        edit: impl FnOnce(NormalConfigTarget<'_>) -> T,
    ) -> Option<T> {
        (self.all_data_payloads.ride_state().mode() == FloatOutBoyMode::Normal)
            .then(|| edit(NormalConfigTarget(self)))
    }

    pub(in crate::package) fn accept_pending_config(
        &mut self,
        ack: PendingConfigAck,
        image: &ValidatedConfigSnapshot<'_>,
        now: SystemInstant,
    ) {
        // Retire rejected generations as well. Publication acknowledges them
        // only after the active image is visible to readers.
        if self.pending_config_ack.as_ref() != Some(&ack) {
            self.pending_config_ack = Some(ack);
            self.with_normal_config(|target| target.apply(image, now));
        }
    }
}

impl<'s> NormalConfigTarget<'s> {
    pub(super) fn into_state(self) -> &'s mut FloatOutBoyPackageState {
        self.0
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply(self, image: &ValidatedConfigSnapshot<'_>, now: SystemInstant) {
        let mut candidate = FloatOutBoyConfig::ZEROED;
        let bms = image.decode_into(&mut candidate);
        self.commit(&mut candidate, bms, now);
    }

    // Keep the decoder and EEPROM writer in separate stack frames.
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn commit(
        self,
        candidate: &mut FloatOutBoyConfig,
        bms: crate::config::BmsConfig,
        now: SystemInstant,
    ) {
        let state = self.0;
        let ride = state.all_data_payloads.ride_state();
        sanitize_custom_config_candidate(candidate, ride.run_state());
        state.apply_settings(candidate, bms);
        state.idle_reminder.reset(now);
        state.request_active_config_persistence();
        state.alert_after_configure();
    }
}

pub(in crate::package) fn validate_custom_config_candidate(
    bytes: &[u8; FLOAT_OUT_BOY_CONFIG_LEN],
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

pub(super) fn refresh_leds(state: &mut FloatOutBoyPackageState) {
    state.pending_lcm = state.lcm_update();
    state.request_internal_led_refresh();
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn refresh_led_effects(state: &mut FloatOutBoyPackageState) {
    let mode = state.config.hardware_led_mode();
    state.pending_lcm = state.lcm_update();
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
        let abs_erpm_smooth = self
            .motor_kinematics
            .motion
            .smoothed_abs_erpm()
            .abs()
            .as_revolutions_per_minute();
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

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn store_active_config_snapshot(&mut self, origin: SaveOrigin) {
        if self.active_config_publish != ConfigPublication::FromSave {
            self.config
                .encode_into_bytes(&mut self.parked_persistence.save);
        }
        if self.active_config_publish == ConfigPublication::Encode {
            self.active_config_publish = ConfigPublication::FromSave;
        }
        self.parked_persistence.state = SaveState::Ready(origin);
    }

    pub(in crate::package) fn request_active_config_persistence(&mut self) {
        self.store_active_config_snapshot(SaveOrigin::Deferred);
    }

    pub(in crate::package) fn request_cfg_save(&mut self) {
        self.store_active_config_snapshot(SaveOrigin::Command);
    }

    pub(in crate::package) fn queue_config_restore(&mut self) {
        self.parked_persistence.restore_settings = true;
    }

    pub(in crate::package) fn queue_config_lock(&mut self, disabled: bool) {
        self.parked_persistence.lock = Some(disabled);
    }

    #[cfg(test)]
    pub(in crate::package) fn pending_restores(&self) -> (Option<bool>, bool) {
        (
            self.parked_persistence.lock,
            self.parked_persistence.restore_settings,
        )
    }

    pub(in crate::package) fn prove_parked_for_config(
        &self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> Option<ParkedConfigProof> {
        self.is_parked_for_flash(true, now, should_terminate)
            .then_some(ParkedConfigProof(()))
    }

    pub(in crate::package) fn prove_parked_for_backup(
        &self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> Option<ParkedBackupProof> {
        self.is_parked_for_flash(false, now, should_terminate)
            .then_some(ParkedBackupProof(()))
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

    fn take_parked_save(
        &mut self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> Option<ParkedSave<'_>> {
        match self.parked_persistence.state {
            SaveState::Empty | SaveState::RetryAfterRide => None,
            SaveState::Ready(origin) => {
                // Only a command committed on this tick skips IMU migration.
                self.parked_persistence.state = SaveState::Ready(SaveOrigin::Deferred);
                let proof = self.prove_parked_for_config(now, should_terminate)?;
                Some(self.parked_persistence.claim_save(proof, origin))
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn finish_parked_config_persistence(
        &mut self,
        stored: bool,
        now: SystemInstant,
    ) {
        if stored {
            self.beeper.alert(FloatOutBoyBeeperAlert::Short(1));
            self.start_internal_led_confirmation(now);
        } else {
            self.parked_persistence.state = SaveState::RetryAfterRide;
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn take_ready_config_persistence(
        &mut self,
        now: SystemInstant,
    ) -> Option<crate::config::FloatOutBoyConfigImage> {
        let save = self.take_parked_save(now, false)?;
        Some(crate::config::FloatOutBoyConfigImage::from_raw_bytes(
            *save.image,
        ))
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn flush_parked_config_persistence(
        &mut self,
        io: &FirmwareEffects,
        now: SystemInstant,
        should_terminate: bool,
    ) -> ConfigPersistenceOutcome {
        let Some(save) = self.take_parked_save(now, should_terminate) else {
            return ConfigPersistenceOutcome::Idle;
        };
        let stored = save.write(io);
        self.finish_parked_config_persistence(stored, now);
        ConfigPersistenceOutcome::Attempted
    }

    fn take_eligible_config_restore(
        &mut self,
        now: SystemInstant,
        should_terminate: bool,
    ) -> Option<EligibleRestore> {
        // A blocked lock retains priority over any pending settings restore.
        if let Some(disabled) = self.parked_persistence.lock {
            let proof = self.prove_parked_for_config(now, should_terminate)?;
            self.parked_persistence.lock = None;
            Some(EligibleRestore::Lock { disabled, proof })
        } else if self.parked_persistence.restore_settings
            && !self.is_running()
            && self.all_data_payloads.ride_state().mode() == FloatOutBoyMode::Normal
        {
            self.parked_persistence.restore_settings = false;
            Some(EligibleRestore::Settings)
        } else {
            None
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn load_and_apply_config_restore(
        &mut self,
        io: &FirmwareEffects,
        kind: EligibleRestore,
        now: SystemInstant,
    ) -> Option<ParkedConfigProof> {
        let mut config = FloatOutBoyConfig::ZEROED;
        // A same-tick lock must use the snapshot from CfgSave. Reading EEPROM
        // here would resurrect the settings that preceded the save.
        if let EligibleRestore::Lock { .. } = kind
            && self.parked_persistence.state == SaveState::Ready(SaveOrigin::Command)
        {
            config.parse_into_staging(self.parked_persistence.saved_image())?;
        } else if load_persisted_config_into(io, &mut config)
            != FloatOutBoyConfigLoadOutcome::Persisted
        {
            // A failed read must never replace live settings with defaults.
            return None;
        }
        if let EligibleRestore::Lock { disabled, .. } = kind {
            config.set_disabled(disabled);
        }
        self.begin_restore_persisted_config(&config, FloatOutBoyConfigLoadOutcome::Persisted, now);
        match kind {
            EligibleRestore::Lock { proof, .. } => Some(proof),
            EligibleRestore::Settings => {
                migrate_legacy_firmware_imu_settings(io);
                self.alert_after_configure();
                None
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn restore_special_mode_exit(&mut self, io: &FirmwareEffects, now: SystemInstant) {
        let mut config = FloatOutBoyConfig::ZEROED;
        let outcome = load_persisted_config_into(io, &mut config);
        // Special-mode exits (`Handtest` and `Flywheel`) must still restore
        // defaults on a virgin/unwritten or unreadable board so temporary
        // overrides never remain active in `Normal` mode.
        self.begin_restore_persisted_config(&config, outcome, now);
        // Startup handles legacy firmware migration. Exiting a temporary
        // mode only reads EEPROM, even when stopping a running flywheel.
        self.set_ride_mode(FloatOutBoyMode::Normal);
        self.alert_after_configure();
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn execute_pending_persistence(
        &mut self,
        io: &FirmwareEffects,
        now: SystemInstant,
        should_terminate: bool,
    ) -> ConfigPersistenceOutcome {
        let restore = self.take_eligible_config_restore(now, should_terminate);
        // Restore reads the image just saved. Older deferred saves instead
        // yield to the requested restore, unless that read fails.
        if let Some(EligibleRestore::Settings) = restore
            && self.parked_persistence.state == SaveState::Ready(SaveOrigin::Command)
        {
            let outcome = self.flush_parked_config_persistence(io, now, should_terminate);
            let _ = self.load_and_apply_config_restore(io, EligibleRestore::Settings, now);
            return outcome;
        }
        match restore.and_then(|kind| self.load_and_apply_config_restore(io, kind, now)) {
            Some(proof) => {
                // Lock uses the parking decision made before disabling the board.
                self.request_active_config_persistence();
                let save = self
                    .parked_persistence
                    .claim_save(proof, SaveOrigin::Deferred);
                let stored = save.write(io);
                self.finish_parked_config_persistence(stored, now);
                self.alert_after_configure();
                ConfigPersistenceOutcome::Attempted
            }
            None => self.flush_parked_config_persistence(io, now, should_terminate),
        }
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
        if control_changed || *previous != *config {
            *self.active_config_mut() = *config;
        }
        if control_changed {
            self.reconfigure_active_config();
        }
        if hardware_changed {
            refresh_leds(self);
        } else if effects_changed {
            refresh_led_effects(self);
        }
        self.bms.configure(bms);
        apply_beeper_and_disabled(self);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn reconfigure_active_config(&mut self) {
        self.invalidate_config_and_imu();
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
        self.idle_reminder.reset(now);
    }

    pub(in crate::package) fn begin_startup_configure(
        &mut self,
        io: &FirmwareEffects,
        now: SystemInstant,
    ) {
        let outcome = if self.startup == super::StartupConfig::Seeded {
            FloatOutBoyConfigLoadOutcome::Persisted
        } else {
            // Main owns this slot. A failed startup read always installs defaults.
            let outcome = load_persisted_config_into(io, &mut self.config);
            self.bms.configure(self.config.bms().monitoring_config());
            outcome
        };
        self.record_persisted_config(outcome);
        self.initialize_shared_time_epochs(now);
        self.reconfigure_active_config();
        apply_beeper_and_disabled(self);
        self.pending_lcm = self.lcm_update();
    }

    pub(in crate::package) fn finish_startup_configure(&mut self) {
        self.alert_after_configure();
        self.startup = super::StartupConfig::Configured;
    }

    pub(in crate::package) fn startup_configured(&self) -> bool {
        self.startup == super::StartupConfig::Configured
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
        self.beeper.alert(alert);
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
}
