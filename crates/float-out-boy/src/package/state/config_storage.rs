use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::FloatOutBoyMetadataConfig as Metadata;
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfigImage};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::TickDuration;
use vescpkg_rs::{
    BeginRead, BeginWrite, FirmwareEffects, ReadToken, SystemInstant, WriteOutcome, WriteToken,
};

pub(super) const FLOAT_OUT_BOY_EEPROM_LEN: usize = 320;
const DEFERRED_CONFIG_PERSISTENCE_DELAY: TickDuration = TickDuration::saturating_from_secs(1);

#[derive(Debug, Default)]
pub(super) struct DeferredConfigPersistence {
    // Volatile tuning may change the live image before a save or retry.
    // A newer request replaces this snapshot while the writer owns its copy.
    requested: FloatOutBoyConfigImage,
    persistence: vescpkg_rs::DeferredPersistence<()>,
}

impl DeferredConfigPersistence {
    pub(super) fn retry_failed(&mut self) {
        self.persistence.retry_failed();
    }

    fn supersede(&mut self, image: &FloatOutBoyConfigImage) {
        if self.persistence.is_writing() {
            self.requested = *image;
        }
        self.persistence.supersede(());
    }

    fn begin_pending_into(&mut self, dst: &mut FloatOutBoyConfigImage) -> Option<WriteToken> {
        match self.persistence.begin_pending() {
            BeginWrite::Started { token, .. } => {
                *dst = self.requested;
                Some(token)
            }
            BeginWrite::Blocked(_) => None,
        }
    }

    fn begin_pending(&mut self) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        match self.persistence.begin_pending() {
            BeginWrite::Started { token, .. } => Some((self.requested, token)),
            BeginWrite::Blocked(_) => None,
        }
    }
}

#[cfg(test)]
impl Clone for DeferredConfigPersistence {
    fn clone(&self) -> Self {
        assert!(
            !self.persistence.has_pending() && !self.persistence.is_busy(),
            "cannot clone DeferredConfigPersistence while a write is pending or active"
        );
        Self::default()
    }
}

#[cfg(test)]
impl PartialEq for DeferredConfigPersistence {
    fn eq(&self, other: &Self) -> bool {
        self.persistence.status() == other.persistence.status()
            && self.persistence.has_pending() == other.persistence.has_pending()
            && !self.persistence.is_busy()
            && !other.persistence.is_busy()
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

pub(in crate::package) enum PreparedConfigRestore {
    AcceptedWithoutRead,
    Read(ReadToken),
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn load_persisted_config_into(
    effects: &FirmwareEffects,
    slot: &mut FloatOutBoyConfigImage,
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
) -> (FloatOutBoyConfigImage, FloatOutBoyConfigLoadOutcome) {
    let mut slot = FloatOutBoyConfigImage::default();
    let outcome = load_persisted_config_into(effects, &mut slot);
    (slot, outcome)
}

pub(in crate::package) fn store_persisted_config(
    effects: &FirmwareEffects,
    config: &FloatOutBoyConfigImage,
) -> bool {
    let stored = effects
        .eeprom()
        .write_signature_committed_prefix::<FLOAT_OUT_BOY_EEPROM_LEN>(config.as_bytes())
        .is_ok();
    log_config_store_result(effects, stored);
    stored
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn acknowledge_command_config_write(&mut self, now: SystemInstant) {
        self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        self.start_internal_led_confirmation(now);
    }

    pub(in crate::package) const fn active_config_image(&self) -> FloatOutBoyConfigImage {
        self.serialized_config
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn request_active_config_persistence(&mut self) {
        self.deferred_config_persistence.requested = self.active_config_image();
        self.deferred_config_persistence.persistence.request(());
    }

    fn config_can_persist_now(&self, now: SystemInstant) -> bool {
        match self.all_data_payloads.ride_state().run_state() {
            FloatOutBoyRunState::Running => false,
            FloatOutBoyRunState::Ready => {
                now.wrapping_duration_since(self.disengage_ticks)
                    > DEFERRED_CONFIG_PERSISTENCE_DELAY
            }
            FloatOutBoyRunState::Disabled | FloatOutBoyRunState::Startup => true,
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn begin_active_config_persistence(
        &mut self,
        now: SystemInstant,
    ) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        self.request_active_config_persistence();
        self.begin_deferred_config_persistence(now)
    }

    pub(in crate::package) fn begin_pending_config_write(
        &mut self,
    ) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        self.request_active_config_persistence();
        self.deferred_config_persistence.begin_pending()
    }

    pub(in crate::package) fn can_begin_deferred_config_persistence(
        &self,
        now: SystemInstant,
    ) -> bool {
        self.deferred_config_persistence.persistence.has_pending()
            && !self.deferred_config_persistence.persistence.is_busy()
            && self.config_can_persist_now(now)
    }

    pub(in crate::package) fn begin_deferred_config_persistence_into(
        &mut self,
        now: SystemInstant,
        dst: &mut FloatOutBoyConfigImage,
    ) -> Option<WriteToken> {
        if self.can_begin_deferred_config_persistence(now) {
            self.deferred_config_persistence.begin_pending_into(dst)
        } else {
            None
        }
    }

    pub(in crate::package) fn begin_deferred_config_persistence(
        &mut self,
        now: SystemInstant,
    ) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        if self.can_begin_deferred_config_persistence(now) {
            self.deferred_config_persistence.begin_pending()
        } else {
            None
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn finish_config_persistence(
        &mut self,
        token: WriteToken,
        stored: bool,
        now: SystemInstant,
    ) {
        let outcome = if stored {
            WriteOutcome::Stored
        } else {
            WriteOutcome::Failed
        };
        if self
            .deferred_config_persistence
            .persistence
            .finish(token, outcome)
            .is_ok()
            && stored
        {
            self.acknowledge_command_config_write(now);
        }
    }

    pub(super) const fn config_persistence_blocks_engagement(&self) -> bool {
        self.deferred_config_persistence.persistence.is_writing()
    }

    pub(super) const fn config_eeprom_operation_in_progress(&self) -> bool {
        self.deferred_config_persistence.persistence.is_busy()
    }

    pub(in crate::package) fn begin_config_eeprom_read(&mut self) -> Option<ReadToken> {
        match self.deferred_config_persistence.persistence.begin_read() {
            BeginRead::Started(token) => Some(token),
            BeginRead::Blocked(_) => None,
        }
    }

    pub(in crate::package) fn finish_config_eeprom_read(&mut self, token: ReadToken) {
        let _ = self
            .deferred_config_persistence
            .persistence
            .finish_read(token);
    }

    #[cfg(test)]
    pub(super) fn replace_active_config(&mut self, config: &FloatOutBoyConfigImage) {
        self.apply_settings(config, config.bms().monitoring_config());
    }

    pub(in crate::package) fn apply_settings(
        &mut self,
        config: &FloatOutBoyConfigImage,
        bms: crate::config::BmsConfig,
    ) {
        let previous = &self.serialized_config;
        let hardware_changed =
            previous.hardware_led_config_bytes() != config.hardware_led_config_bytes();
        let effects_changed = previous.led_effects_bytes() != config.led_effects_bytes();
        let control_changed = !self.startup_configured()
            || previous.as_bytes().get(4..180) != config.as_bytes().get(4..180);
        self.serialized_config = *config;
        if control_changed {
            self.reconfigure_active_config();
        }
        if hardware_changed {
            self.refresh_led_config_runtime_state();
        } else if effects_changed {
            super::config_runtime::refresh_led_effects(self);
        }
        self.bms.configure(bms);
        super::config_runtime::apply_beeper_and_disabled(self);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn reconfigure_active_config(&mut self) {
        self.refresh_runtime_balance_loop_config();
        self.refresh_balance_filter_config();
        self.reconfigure_main_loop_filters(self.frequency_trackers.main.filter_frequency());
    }

    fn record_persisted_config(
        &mut self,
        config: &FloatOutBoyConfigImage,
        outcome: FloatOutBoyConfigLoadOutcome,
    ) {
        #[cfg(test)]
        {
            self.diagnostics.config_load_outcome = outcome;
        }
        #[cfg(not(test))]
        let _ = outcome;
        self.deferred_config_persistence.supersede(config);
    }

    pub(in crate::package) fn begin_restore_persisted_config(
        &mut self,
        config: &FloatOutBoyConfigImage,
        outcome: FloatOutBoyConfigLoadOutcome,
        now: SystemInstant,
    ) {
        self.apply_settings(config, config.bms().monitoring_config());
        self.record_persisted_config(config, outcome);
        self.refresh_idle_epoch(now);
    }

    #[cfg(test)]
    pub(in crate::package) fn commit_custom_config(
        &mut self,
        config: &FloatOutBoyConfigImage,
        now: SystemInstant,
    ) {
        self.replace_active_config(config);
        self.refresh_idle_epoch(now);
    }

    pub(in crate::package) fn prepare_custom_config(
        &self,
        candidate: &mut FloatOutBoyConfigImage,
    ) -> Result<(), ()> {
        let ride = self.all_data_payloads.ride_state();
        if ride.mode() != FloatOutBoyMode::Normal {
            return Err(());
        }
        let mut editor = candidate.editor();
        if ride.run_state() == FloatOutBoyRunState::Running {
            editor.keep_enabled_while_running();
        }
        editor.clear_meta_is_default();
        Ok(())
    }

    pub(in crate::package) fn apply_lock_from_persisted(
        &mut self,
        config: &mut FloatOutBoyConfigImage,
        outcome: FloatOutBoyConfigLoadOutcome,
        disabled: bool,
        now: SystemInstant,
    ) -> bool {
        if self.is_running() {
            return false;
        }
        config.editor().set(Metadata::DISABLED_FIELD, disabled);
        self.begin_restore_persisted_config(config, outcome, now);
        true
    }

    pub(in crate::package) fn begin_startup_configure(
        &mut self,
        fallback: Option<(&FloatOutBoyConfigImage, FloatOutBoyConfigLoadOutcome)>,
        now: SystemInstant,
    ) {
        if let Some((config, outcome)) = fallback {
            self.serialized_config = *config;
            self.bms
                .configure(self.serialized_config.bms().monitoring_config());
            self.record_persisted_config(config, outcome);
        } else {
            #[cfg(test)]
            {
                self.diagnostics.config_load_outcome = FloatOutBoyConfigLoadOutcome::Persisted;
            }
            self.deferred_config_persistence
                .supersede(&self.serialized_config);
        }
        self.initialize_shared_time_epochs(now);
        self.reconfigure_active_config();
        super::config_runtime::apply_beeper_and_disabled(self);
    }

    pub(in crate::package) fn finish_startup_configure(&mut self) {
        self.alert_after_configure();
        self.startup = super::StartupConfig::Configured;
    }

    #[cfg(test)]
    pub(in crate::package) fn load_persisted_config_on_main_thread(
        &mut self,
        local: &mut super::MainLoopLocalState,
        now: SystemInstant,
    ) {
        let (config, outcome) =
            vescpkg_rs::test_support::with_firmware_effects(load_persisted_config);
        self.serialized_config = config;
        self.record_persisted_config(&config, outcome);
        self.initialize_time_epochs(local, now);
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

    pub(in crate::package) fn serialized_config(
        &self,
    ) -> &[u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN] {
        // C map: `get_cfg(..., is_default=false)` serializes the current
        // `d->float_conf` image at `third_party/float-out-boy/src/main.c:2335-2356`.
        self.serialized_config.as_bytes()
    }

    #[cfg(test)]
    pub(in crate::package) fn replace_serialized_config_for_test(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
    ) {
        self.serialized_config = *config;
        self.refresh_runtime_balance_loop_config();
    }

    #[cfg(test)]
    pub(in crate::package) fn balance_config_for_test(
        &self,
    ) -> crate::config::FloatOutBoyBalanceConfig<'_> {
        self.serialized_config.balance()
    }

    #[cfg(test)]
    pub(in crate::package) fn store_serialized_config(&mut self, config: &[u8]) -> bool {
        let Some(mut candidate) = FloatOutBoyConfigImage::from_serialized(config) else {
            return false;
        };
        if self.prepare_custom_config(&mut candidate).is_err() {
            return false;
        }
        let stored = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            store_persisted_config(effects, &candidate)
        });
        if stored {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        }
        self.replace_active_config(&candidate);
        vescpkg_rs::test_support::with_firmware_effects(migrate_legacy_firmware_imu_settings);
        self.alert_after_configure();
        true
    }

    pub(super) fn refresh_balance_filter_config(&mut self) {
        // C map: `reconfigure(d)` refreshes Mahony filter gains through
        // `balance_filter_configure` at `third_party/float-out-boy/src/main.c:154-160`.
        let filter = self.serialized_config.filter();
        self.balance_filter
            .configure(filter.mahony_kp(), filter.mahony_kp_roll());
    }

    #[cfg(test)]
    pub(crate) const fn configured_loop_time_us() -> u32 {
        // Refloat 7c72c6d3 hardcodes the main thread to 500 Hz; legacy `hertz`
        // bytes are retained only as storage-layout padding.
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_LOOP_TIME_US
    }

    #[cfg(test)]
    pub(super) const fn config_load_outcome_for_test(&self) -> FloatOutBoyConfigLoadOutcome {
        self.diagnostics.config_load_outcome
    }
}
