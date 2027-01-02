use super::{
    FloatOutBoyPackageState,
    config_storage::{
        FLOAT_OUT_BOY_EEPROM_LEN, FloatOutBoyConfigLoadOutcome, sanitize_custom_config_candidate,
        validate_custom_config_candidate,
    },
};
use crate::beeper::{FloatOutBoyBeeperAlert, FloatOutBoyBeeperLevel};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfig, FloatOutBoyConfigImage};
use crate::package::RideData;
use crate::package::test_support::{
    FloatOutBoyConfigTestBytes, board, collect_beeper_ticks, default_float_out_boy_config_bytes,
    editable_config_from_bytes, editable_config_from_state,
    sample_all_data_payloads_with_ride_state, send,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    FloatOutBoyRunState,
};
use std::{vec, vec::Vec};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    Angle, Current, FirmwareFloatSetting, ImuMahonyIntegralGain, ImuMahonyProportionalGain,
    MahonyPitchGain, MahonyRollGain, MotorCurrent, Ratio, SYSTEM_TICK_RATE_HZ, SystemInstant,
};

fn float_out_boy_eeprom_image(config: &FloatOutBoyConfigImage) -> [u8; FLOAT_OUT_BOY_EEPROM_LEN] {
    let mut bytes = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    for (dst, src) in bytes.iter_mut().zip(config.as_bytes()) {
        *dst = *src;
    }
    bytes
}

fn float_out_boy_config_from_eeprom(
    image: &[u8; FLOAT_OUT_BOY_EEPROM_LEN],
) -> Option<FloatOutBoyConfigImage> {
    FloatOutBoyConfigImage::from_serialized(&image[..FLOAT_OUT_BOY_CONFIG_LEN])
}

pub(in crate::package) fn load_persisted_config(
    effects: &vescpkg_rs::FirmwareEffects,
) -> (FloatOutBoyConfig, FloatOutBoyConfigLoadOutcome) {
    let mut slot = FloatOutBoyConfig::ZEROED;
    let outcome = super::config_storage::load_persisted_config_into(effects, &mut slot);
    (slot, outcome)
}

impl FloatOutBoyPackageState {
    fn seed_smoothed_erpm(&mut self, erpm: f32) {
        let motion = &mut self.motor_kinematics.motion;
        motion.configure(Ratio::from_ratio_const(1.0), 1);
        motion.record(
            vescpkg_rs::Rpm::from_revolutions_per_minute(erpm),
            vescpkg_rs::VescSeconds::ZERO,
        );
    }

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
        self.seed_smoothed_erpm(0.0);
        self.remote_control.reset_runtime_vars();
        self.initialize_shared_time_epochs(now);
    }

    pub(in crate::package) fn set_disengage_and_brake_ticks_for_test(
        &mut self,
        disengage: SystemInstant,
        brake: SystemInstant,
    ) {
        self.disengage_ticks = disengage;
        self.idle_brake.set_brake_timer_ticks(brake);
    }

    pub(in crate::package) fn active_config_image(&self) -> FloatOutBoyConfigImage {
        self.config.to_image()
    }

    pub(in crate::package) fn commit_custom_config(
        &mut self,
        config: &FloatOutBoyConfig,
        now: SystemInstant,
    ) {
        self.replace_active_config(config);
        self.request_active_config_persistence();
        self.idle_reminder.reset(now);
    }

    pub(in crate::package) fn load_persisted_config_on_main_thread(&mut self, now: SystemInstant) {
        let (config, outcome) =
            vescpkg_rs::test_support::with_firmware_effects(load_persisted_config);
        self.config = config;
        self.config_load_outcome = outcome;
        self.parked_persistence.supersede();
        self.initialize_time_epochs(now);
    }

    pub(in crate::package) fn configure_loaded_config_on_main_thread(&mut self) {
        self.reconfigure_active_config();
        self.apply_config_runtime_state();
        vescpkg_rs::test_support::with_firmware_effects(
            super::config_storage::migrate_legacy_firmware_imu_settings,
        );
        self.finish_startup_configure();
    }

    pub(in crate::package) fn replace_serialized_config_for_test(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
    ) {
        self.config.decode_from_bytes(config.as_bytes());
        self.active_config_publish = super::ConfigPublication::Encode;
        self.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
    }

    pub(in crate::package) fn balance_config_for_test(
        &self,
    ) -> crate::config::FloatOutBoyBalanceView<'_> {
        self.config.balance()
    }

    pub(in crate::package) fn store_serialized_config(&mut self, config: &[u8]) -> bool {
        let ride = self.all_data_payloads.ride_state();
        let Some((mut candidate, bms)) = config
            .try_into()
            .ok()
            .and_then(|image| validate_custom_config_candidate(image, ride.mode()))
        else {
            return false;
        };
        sanitize_custom_config_candidate(&mut candidate, ride.run_state());
        let image = candidate.to_image();
        let stored = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            super::config_storage::store_persisted_config(
                effects,
                image.as_bytes(),
                super::ParkedConfigProof::for_test(),
            )
        });
        if stored {
            self.beeper.alert(FloatOutBoyBeeperAlert::Short(1));
        }
        self.apply_settings(&candidate, bms);
        vescpkg_rs::test_support::with_firmware_effects(
            super::config_storage::migrate_legacy_firmware_imu_settings,
        );
        self.alert_after_configure();
        true
    }

    pub(crate) const fn configured_loop_time_us() -> u32 {
        // Refloat 7c72c6d3 hardcodes the main thread to 500 Hz; legacy `hertz`
        // bytes are retained only as storage-layout padding.
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_LOOP_TIME_US
    }
}
fn persist_deferred_config_for_test(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    now: SystemInstant,
) -> bool {
    firmware.with_effects(|effects| state.flush_parked_config_persistence(effects, now, false))
        == super::ConfigPersistenceOutcome::Attempted
}

fn set_adc_thresholds_mv(state: &mut FloatOutBoyPackageState, adc1_mv: u16, adc2_mv: u16) {
    let mut raw = state.serialized_config();
    raw[44..46].copy_from_slice(&adc1_mv.to_be_bytes());
    raw[46..48].copy_from_slice(&adc2_mv.to_be_bytes());
    state.config.decode_from_bytes(&raw);
}

fn parked_state_for_test(
    run_state: FloatOutBoyRunState,
    disengage_ticks: SystemInstant,
    brake_timer_ticks: SystemInstant,
) -> FloatOutBoyPackageState {
    let mut state = board(run_state, FloatOutBoyMode::Normal);
    set_adc_thresholds_mv(&mut state, 1_500, 1_500);
    state.all_data_payloads = state
        .all_data_payloads
        .with_electrical_speed(vescpkg_rs::ElectricalSpeed::new(vescpkg_rs::Rpm::ZERO))
        .with_footpad(crate::protocol::FloatOutBoyFootpadSample::new(
            vescpkg_rs::Voltage::ZERO,
            vescpkg_rs::Voltage::ZERO,
            crate::protocol::FloatOutBoyFootpadState::None,
        ));
    state.remote_control.reset_runtime_vars();
    state.set_disengage_and_brake_ticks_for_test(disengage_ticks, brake_timer_ticks);
    state
}

#[test]
fn validate_custom_config_candidate_checks_mode_and_image_validity() {
    let valid = default_float_out_boy_config_bytes();
    let expected = FloatOutBoyConfigImage::from_serialized(&valid).expect("valid default config");
    let (candidate, bms) = validate_custom_config_candidate(&valid, FloatOutBoyMode::Normal)
        .expect("normal mode accepts valid config");
    assert_eq!(candidate, FloatOutBoyConfig::from_image(&expected));
    assert_eq!(bms, expected.bms().monitoring_config());

    assert!(validate_custom_config_candidate(&valid, FloatOutBoyMode::Handtest).is_none());
    assert!(validate_custom_config_candidate(&valid, FloatOutBoyMode::Flywheel).is_none());

    let mut bad_signature = valid;
    bad_signature[0] ^= 0xff;
    assert!(validate_custom_config_candidate(&bad_signature, FloatOutBoyMode::Normal).is_none());
}

#[test]
fn pending_config_rejection_does_not_dirty_the_active_image() {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let original = state.active_config_image();
    state.active_config_publish = super::ConfigPublication::Published;

    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads
            .ride_state()
            .with_mode(FloatOutBoyMode::Flywheel),
    );
    let valid = default_float_out_boy_config_bytes();
    let mailbox = crate::package::custom_config::PendingConfigMailbox::new_for_test();
    let seq = mailbox.stage_for_test(&valid);
    mailbox
        .with_unapplied(|ack, image| {
            state.accept_pending_config(ack, image, SystemInstant::from_ticks(2));
            assert_eq!(state.pending_config_ack, Some(seq));
        })
        .expect("pending image");
    assert_eq!(state.active_config_image(), original);
    assert_eq!(
        state.active_config_publish,
        super::ConfigPublication::Published
    );
}

#[test]
fn a_noop_save_reuses_pending_bytes_without_republishing_clean_settings() {
    use super::ConfigPublication::{Encode, FromSave, Published};
    for (before, after) in [(Published, Published), (Encode, FromSave)] {
        let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
        state.config.clear_meta_is_default();
        state.finish_startup_configure();
        state.imu_cfg_ver = vescpkg_rs::SeqlockVersion::INITIAL;
        state.active_config_publish = before;
        let mailbox = crate::package::custom_config::PendingConfigMailbox::new_for_test();
        let _ = mailbox.stage_for_test(&default_float_out_boy_config_bytes());
        mailbox
            .with_unapplied(|ack, image| {
                state.accept_pending_config(ack, image, SystemInstant::from_ticks(2));
            })
            .unwrap();
        assert_eq!(state.active_config_publish, after);
        assert_eq!(state.imu_cfg_ver, vescpkg_rs::SeqlockVersion::INITIAL);
        assert_eq!(
            state.parked_persistence.saved_image(),
            &state.serialized_config()
        );
    }
}

#[test]
fn tail_only_commit_marks_active_config_pending_without_invalidating_imu() {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.config.clear_meta_is_default();
    state.finish_startup_configure();
    state.imu_cfg_ver = vescpkg_rs::SeqlockVersion::INITIAL;
    state.active_config_publish = super::ConfigPublication::Published;

    let mut updated = state.active_config_image();
    assert!(updated.editor().set(
        FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        !state.config.beeper_enabled(),
    ));
    let mailbox = crate::package::custom_config::PendingConfigMailbox::new_for_test();
    let _ = mailbox.stage_for_test(updated.as_bytes());
    mailbox
        .with_unapplied(|ack, image| {
            state.accept_pending_config(ack, image, SystemInstant::from_ticks(4));
        })
        .expect("pending image");

    assert_eq!(
        state.active_config_publish,
        super::ConfigPublication::FromSave
    );
    assert_eq!(state.imu_cfg_ver, vescpkg_rs::SeqlockVersion::INITIAL);
    assert_eq!(state.parked_persistence.saved_image(), updated.as_bytes());
}

#[test]
fn sanitize_custom_config_candidate_clears_default_and_guards_running_disable() {
    for (run_state, expected_disabled) in [
        (FloatOutBoyRunState::Running, false),
        (FloatOutBoyRunState::Ready, true),
        (FloatOutBoyRunState::Disabled, true),
        (FloatOutBoyRunState::Startup, true),
    ] {
        let mut candidate = FloatOutBoyConfig::defaults();
        candidate.edit_via_wire(|editor| {
            assert!(editor.set(
                crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
                true
            ));
            assert!(editor.set(
                crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
                true
            ));
        });

        sanitize_custom_config_candidate(&mut candidate, run_state);

        assert_eq!(candidate.metadata().disabled(), expected_disabled);
        assert!(!candidate.metadata().is_default());
    }
}

#[test]
fn can_persist_when_parked_enforces_state_and_wrapping_disengage_delay() {
    let disengaged = SystemInstant::from_ticks(u32::MAX - SYSTEM_TICK_RATE_HZ / 2);
    let at_disengage_delay =
        SystemInstant::from_ticks(disengaged.as_ticks().wrapping_add(SYSTEM_TICK_RATE_HZ));
    let past_disengage_delay =
        SystemInstant::from_ticks(at_disengage_delay.as_ticks().wrapping_add(1));
    let brake_delay_ticks = SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10;
    let at_brake_delay =
        SystemInstant::from_ticks(disengaged.as_ticks().wrapping_add(brake_delay_ticks));
    let past_brake_delay = SystemInstant::from_ticks(at_brake_delay.as_ticks().wrapping_add(1));

    // Running is always blocked for both config and backup.
    let running = parked_state_for_test(FloatOutBoyRunState::Running, disengaged, disengaged);
    assert!(!running.config_can_persist_now(past_brake_delay, false));
    assert!(!running.can_store_backup_now(past_brake_delay, false));

    // Disabled requires disengage cooldown > 1.0 s for both, independent of brake timer.
    let disabled = parked_state_for_test(FloatOutBoyRunState::Disabled, disengaged, disengaged);
    assert!(!disabled.config_can_persist_now(disengaged, false));
    assert!(!disabled.can_store_backup_now(disengaged, false));
    assert!(!disabled.config_can_persist_now(at_disengage_delay, false));
    assert!(!disabled.can_store_backup_now(at_disengage_delay, false));
    assert!(disabled.config_can_persist_now(past_disengage_delay, false));
    assert!(disabled.can_store_backup_now(past_disengage_delay, false));
    let disabled_fresh_brake = parked_state_for_test(
        FloatOutBoyRunState::Disabled,
        disengaged,
        past_disengage_delay,
    );
    assert!(disabled_fresh_brake.config_can_persist_now(past_disengage_delay, false));
    assert!(disabled_fresh_brake.can_store_backup_now(past_disengage_delay, false));

    // Startup is allowed only for explicit config saves, never for odometer backup.
    let startup = parked_state_for_test(FloatOutBoyRunState::Startup, disengaged, disengaged);
    assert!(startup.config_can_persist_now(disengaged, false));
    assert!(!startup.can_store_backup_now(past_brake_delay, false));

    // Ready requires disengage > 1.0 s and brake cooldown > 1.1 s.
    let ready = parked_state_for_test(FloatOutBoyRunState::Ready, disengaged, disengaged);
    assert!(!ready.config_can_persist_now(disengaged, false));
    assert!(!ready.can_store_backup_now(disengaged, false));
    assert!(!ready.config_can_persist_now(at_disengage_delay, false));
    assert!(!ready.can_store_backup_now(at_disengage_delay, false));
    assert!(!ready.config_can_persist_now(past_disengage_delay, false));
    assert!(!ready.can_store_backup_now(past_disengage_delay, false));
    assert!(!ready.config_can_persist_now(at_brake_delay, false));
    assert!(!ready.can_store_backup_now(at_brake_delay, false));
    assert!(ready.config_can_persist_now(past_brake_delay, false));
    assert!(ready.can_store_backup_now(past_brake_delay, false));
}

#[test]
fn parked_flash_predicate_matches_refloat_safety_gates() {
    let past = SystemInstant::from_ticks(0);
    let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let base = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
    assert!(base.config_can_persist_now(now, false));
    assert!(base.can_store_backup_now(now, false));

    // Non-normal modes block both.
    for mode in [FloatOutBoyMode::Handtest, FloatOutBoyMode::Flywheel] {
        let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
        state
            .all_data_payloads
            .set_ride_state(state.all_data_payloads.ride_state().with_mode(mode));
        assert!(!state.config_can_persist_now(now, false));
        assert!(!state.can_store_backup_now(now, false));
    }

    // Termination blocks both.
    assert!(!base.config_can_persist_now(now, true));
    assert!(!base.can_store_backup_now(now, true));

    // Spinning wheel (raw or smoothed > 100 ERPM, or NaN) blocks both.
    for (abs_erpm, abs_erpm_smooth) in
        [(100.1, 0.0), (0.0, 100.1), (f32::NAN, 0.0), (0.0, f32::NAN)]
    {
        let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
        state.all_data_payloads =
            state
                .all_data_payloads
                .with_electrical_speed(vescpkg_rs::ElectricalSpeed::new(
                    vescpkg_rs::Rpm::from_revolutions_per_minute(abs_erpm),
                ));
        state.seed_smoothed_erpm(abs_erpm_smooth);
        assert!(!state.config_can_persist_now(now, false));
        assert!(!state.can_store_backup_now(now, false));
    }

    // Boundary 100.0 ERPM is allowed.
    let mut at_limit = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
    at_limit.all_data_payloads =
        at_limit
            .all_data_payloads
            .with_electrical_speed(vescpkg_rs::ElectricalSpeed::new(
                vescpkg_rs::Rpm::from_revolutions_per_minute(100.0),
            ));
    at_limit.seed_smoothed_erpm(100.0);
    assert!(at_limit.config_can_persist_now(now, false));
    assert!(at_limit.can_store_backup_now(now, false));

    // Darkride blocks both in Ready.
    let mut darkride = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
    darkride.all_data_payloads.set_ride_state(
        darkride
            .all_data_payloads
            .ride_state()
            .with_darkride(crate::protocol::FloatOutBoyDarkRideState::Active),
    );
    assert!(!darkride.config_can_persist_now(now, false));
    assert!(!darkride.can_store_backup_now(now, false));

    // Active remote move blocks both in Ready.
    let mut remote_move = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
    remote_move
        .remote_control
        .start_physical_move(vescpkg_rs::Speed::from_kilometers_per_hour(1.0));
    assert!(!remote_move.config_can_persist_now(now, false));
    assert!(!remote_move.can_store_backup_now(now, false));

    // Active footpad sensor blocks when configured, ignored when unconfigured.
    let mut footpad_on = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
    footpad_on
        .all_data_payloads
        .set_footpad(crate::protocol::FloatOutBoyFootpadSample::new(
            vescpkg_rs::Voltage::ZERO,
            vescpkg_rs::Voltage::ZERO,
            crate::protocol::FloatOutBoyFootpadState::Left,
        ));
    assert!(!footpad_on.config_can_persist_now(now, false));
    assert!(!footpad_on.can_store_backup_now(now, false));
    set_adc_thresholds_mv(&mut footpad_on, 0, 0);
    assert!(footpad_on.config_can_persist_now(now, false));
    assert!(footpad_on.can_store_backup_now(now, false));
}

#[test]
fn parked_flash_proof_is_zero_sized_and_requires_parked_idle() {
    assert_eq!(core::mem::size_of::<super::ParkedConfigProof>(), 0);

    let past = SystemInstant::from_ticks(0);
    let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);

    let running = parked_state_for_test(FloatOutBoyRunState::Running, past, past);
    assert!(running.prove_parked_for_config(now, false).is_none());
    assert!(running.prove_parked_for_backup(now, false).is_none());

    let startup = parked_state_for_test(FloatOutBoyRunState::Startup, past, past);
    assert!(startup.prove_parked_for_config(past, false).is_some());
    assert!(startup.prove_parked_for_backup(now, false).is_none());

    let ready = parked_state_for_test(FloatOutBoyRunState::Ready, past, past);
    let firmware = FirmwareTest::new();
    firmware.set_backup_available(true);
    let saved = ready.active_config_image();
    let cfg_proof = ready
        .prove_parked_for_config(now, false)
        .expect("parked ready proves config write");
    assert!(firmware.with_effects(|effects| {
        super::config_storage::store_persisted_config(effects, saved.as_bytes(), cfg_proof)
    }));
    let backup_proof = ready
        .prove_parked_for_backup(now, false)
        .expect("parked ready proves backup write");
    assert!(
        firmware
            .with_effects(|effects| super::config_storage::store_backup_when_parked(
                effects,
                backup_proof
            ))
            .is_ok()
    );
}

#[test]
fn deferred_config_waits_until_stopped_and_persists_the_latest_appui_snapshot() {
    let firmware = FirmwareTest::new();
    let started = SystemInstant::from_ticks(0);
    let one_second = SYSTEM_TICK_RATE_HZ;
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut first = FloatOutBoyConfigImage::defaults();
    assert!(first.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(6.0)
    ));
    let mut second = first;
    assert!(second.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    let mut volatile = second;
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(8.0)
    ));

    for config in [first, second] {
        state.commit_custom_config(&FloatOutBoyConfig::from_image(&config), started);
        assert!(!persist_deferred_config_for_test(
            &mut state, &firmware, started
        ));
        state.alert_after_configure();
    }
    state.replace_active_config(&FloatOutBoyConfig::from_image(&volatile));
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    state.make_parked_for_test(started);
    state.set_disengage_and_brake_ticks_for_test(started, started);
    let brake_delay = SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10;

    assert!(!persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second)
    ));
    assert!(!persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second + 1)
    ));
    assert!(!persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(brake_delay)
    ));
    assert!(persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(brake_delay + 1)
    ));

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<FLOAT_OUT_BOY_EEPROM_LEN>())
        .expect("the safely stopped flush must persist the pending image");
    assert_eq!(&persisted[..second.as_bytes().len()], second.as_bytes());
    assert_eq!(state.active_config_image(), volatile);
    assert!(!state.park_persistence_for_test(SystemInstant::from_ticks(brake_delay + 2)));
}

#[test]
fn running_config_save_defers_without_eeprom_writes() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    state.replace_active_config(&FloatOutBoyConfig::from_image(&config));

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::CfgSave,
        &[],
    ));

    assert_eq!(firmware.eeprom_write_count(), 0);
    assert!(!state.park_persistence_for_test(SystemInstant::from_ticks(u32::MAX)));
}

#[test]
fn single_owner_queued_restore_runs_synchronously_on_main() {
    let firmware = FirmwareTest::new();
    let now = SystemInstant::from_ticks(0);
    let mut state = board(FloatOutBoyRunState::Disabled, FloatOutBoyMode::Normal);
    let mut saved = state.active_config_image();
    assert!(saved.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(6.0)
    ));
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &saved)));
    state.queue_config_restore();
    firmware.with_effects(|effects| {
        assert_eq!(
            state.execute_pending_persistence(effects, now, false),
            super::ConfigPersistenceOutcome::Idle
        );
    });
    assert_eq!(state.active_config_image(), saved);
    assert_eq!(state.pending_restores(), (None, false));
}

#[test]
fn queued_save_survives_a_failed_write_and_a_later_volatile_edit() {
    let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let mut state = board(FloatOutBoyRunState::Disabled, FloatOutBoyMode::Normal);
    state.make_parked_for_test(now);
    let first = state.active_config_image();
    let mut latest = first;
    assert!(latest.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(9.0)
    ));

    state.request_active_config_persistence();
    let active = state
        .take_ready_config_persistence(now)
        .expect("the initial config should begin writing");
    assert_eq!(active, first);

    state.finish_parked_config_persistence(false, now);
    state.commit_custom_config(&FloatOutBoyConfig::from_image(&latest), now);
    state.replace_active_config(&FloatOutBoyConfig::from_image(&first));

    let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 4);
    let queued = state
        .take_ready_config_persistence(now)
        .expect("a distinct config changed after the failed write");
    assert_eq!(queued, latest);
    state.finish_parked_config_persistence(true, now);
    assert!(state.take_ready_config_persistence(now).is_none());
    assert_eq!(state.active_config_image(), first);
}

#[test]
fn duplicate_stop_commands_in_normal_preserve_volatile_settings() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let now = SystemInstant::from_ticks(0);
    state.config.set_disabled(true);
    let expected = state.serialized_config();
    firmware.with_effects(|io| {
        state.handle_handtest_command(false, io, now);
        state.handle_flywheel_request(super::FloatOutBoyFlywheelRequest::Stop, io, now);
    });
    assert_eq!(state.serialized_config(), expected);
}

#[test]
fn config_restore_supersedes_pending_deferred_save() {
    let firmware = FirmwareTest::new();
    let now = SystemInstant::from_ticks(0);
    let mut state = board(FloatOutBoyRunState::Disabled, FloatOutBoyMode::Normal);
    let saved = state.active_config_image();
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &saved)));
    let mut dirty = saved;
    assert!(dirty.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(9.0)
    ));
    state.commit_custom_config(&FloatOutBoyConfig::from_image(&dirty), now);

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::CfgRestore,
        &[],
    ));
    assert_eq!(state.active_config_image(), saved);
    assert!(state.take_ready_config_persistence(now).is_none());
}

#[test]
fn failed_deferred_config_waits_for_another_ride_before_retrying() {
    let firmware = FirmwareTest::new();
    let one_second = SYSTEM_TICK_RATE_HZ;
    let started = SystemInstant::from_ticks(0);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut pending = FloatOutBoyConfigImage::defaults();
    assert!(pending.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    state.commit_custom_config(&FloatOutBoyConfig::from_image(&pending), started);
    assert!(!persist_deferred_config_for_test(
        &mut state, &firmware, started
    ));
    let brake_delay = SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10;
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    state.make_parked_for_test(started);
    state.set_disengage_and_brake_ticks_for_test(started, started);
    firmware.fail_eeprom_write_after(0);

    assert!(persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(brake_delay + 1)
    ));
    let writes_after_failure = firmware.eeprom_write_count();
    // A volatile edit after the failure must not change the bytes retried next ride.
    state.replace_active_config(&FloatOutBoyConfig::defaults());
    assert_ne!(state.active_config_image(), pending);
    assert!(!persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second * 10)
    ));
    assert_eq!(firmware.eeprom_write_count(), writes_after_failure);

    let rode_at = SystemInstant::from_ticks(one_second * 11);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    state.refresh_running_epochs(rode_at);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    state.make_parked_for_test(rode_at);
    state.set_disengage_and_brake_ticks_for_test(rode_at, rode_at);
    assert!(persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(rode_at.as_ticks() + brake_delay + 1)
    ));

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<FLOAT_OUT_BOY_EEPROM_LEN>())
        .expect("the next safe stop must retry the failed deferred snapshot");
    assert_eq!(&persisted[..pending.as_bytes().len()], pending.as_bytes());
}

#[test]
fn restart_before_the_safe_flush_restores_the_previous_persisted_config() {
    let firmware = FirmwareTest::new();
    let previous = FloatOutBoyConfigImage::defaults();
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &previous)));
    let started = SystemInstant::from_ticks(0);
    let mut running = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut pending = previous;
    assert!(pending.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    running.commit_custom_config(&FloatOutBoyConfig::from_image(&pending), started);
    assert!(!persist_deferred_config_for_test(
        &mut running,
        &firmware,
        started
    ));

    let (loaded, outcome) = firmware.with_effects(super::load_persisted_config);
    let mut restarted = FloatOutBoyPackageState::new(RideData::default());
    restarted.begin_restore_persisted_config(&loaded, outcome, started);

    assert_eq!(restarted.active_config_image(), previous);
    assert_ne!(restarted.active_config_image(), pending);
}

#[test]
fn cutoff_axis_fault_angles_use_one_byte_integer_degrees() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let original = *config.as_bytes();

    assert_eq!(config.faults().pitch_angle(), Angle::from_degrees(60.0));
    assert_eq!(config.faults().roll_angle(), Angle::from_degrees(60.0));
    assert_eq!(&config.as_bytes()[42..44], &[60, 60]);

    assert!(config.editor().set_fault_angle(
        crate::config::FloatOutBoyFaultConfig::PITCH_FIELD,
        Angle::from_degrees(45.0)
    ));
    assert!(config.editor().set_fault_angle(
        crate::config::FloatOutBoyFaultConfig::ROLL_FIELD,
        Angle::from_degrees(90.0)
    ));

    assert_eq!(config.faults().pitch_angle(), Angle::from_degrees(45.0));
    assert_eq!(config.faults().roll_angle(), Angle::from_degrees(90.0));
    assert_eq!(&config.as_bytes()[42..44], &[45, 90]);
    assert_eq!(&config.as_bytes()[..42], &original[..42]);
    assert_eq!(&config.as_bytes()[44..], &original[44..]);
}

fn handle_config_command(
    firmware: &FirmwareTest,
    state: &mut FloatOutBoyPackageState,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
) -> bool {
    let mut packet = vec![FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
    packet.extend_from_slice(payload);
    send(state, firmware, 0, &packet)
}

fn config_with_mahony_and_hardware_mode(
    state: &FloatOutBoyPackageState,
    mahony_kp: MahonyPitchGain,
    hardware_mode: u8,
) -> FloatOutBoyConfigImage {
    let mut bytes = state.serialized_config();
    bytes[232] = hardware_mode;
    let mut config = FloatOutBoyConfigImage::from_serialized(&bytes).expect("valid test config");
    assert!(config.editor().set(
        crate::config::FloatOutBoyFilterConfig::MAHONY_KP_FIELD,
        mahony_kp
    ));
    config
}

fn drain_one_short_beep(
    state: &mut FloatOutBoyPackageState,
) -> Vec<(usize, FloatOutBoyBeeperLevel)> {
    collect_beeper_ticks(state, 1..=240)
}

fn set_firmware_imu_settings(
    firmware: &FirmwareTest,
    proportional_gain: f32,
    integral_gain: f32,
    acceleration_confidence_decay: f32,
) {
    firmware.with_effects(|effects| {
        let settings = effects.settings();
        settings
            .set_imu_mahony_proportional_gain(
                ImuMahonyProportionalGain::try_new(proportional_gain).unwrap(),
            )
            .unwrap();
        settings
            .set_imu_mahony_integral_gain(ImuMahonyIntegralGain::try_new(integral_gain).unwrap())
            .unwrap();
        settings
            .set_imu_acceleration_confidence_decay(
                Ratio::from_ratio(acceleration_confidence_decay).unwrap(),
            )
            .unwrap();
    });
}

fn assert_firmware_imu_settings(
    firmware: &FirmwareTest,
    proportional_gain: f32,
    integral_gain: f32,
    acceleration_confidence_decay: f32,
) {
    let settings = firmware.settings();
    assert_f32_eq!(
        settings.imu_mahony_proportional_gain().unwrap().value(),
        proportional_gain
    );
    assert_f32_eq!(
        settings.imu_mahony_integral_gain().unwrap().value(),
        integral_gain
    );
    assert_f32_eq!(
        settings.imu_acceleration_confidence_decay().as_ratio(),
        acceleration_confidence_decay
    );
}

fn assert_live_setting_write_counts(firmware: &FirmwareTest, float_writes: usize) {
    assert_eq!(firmware.float_setting_write_count(), float_writes);
    assert_eq!(firmware.settings_store_count(), 0);
}

#[test]
fn package_default_is_the_complete_source_startup_state() {
    let source = FloatOutBoyPackageState::new(RideData::default());

    assert_eq!(FloatOutBoyPackageState::default(), source);
}

#[test]
fn startup_publishes_external_led_mode_for_seeded_and_loaded_config() {
    let firmware = FirmwareTest::new();
    let mut seeded = FloatOutBoyPackageState::new(RideData::default());
    let image = config_with_mahony_and_hardware_mode(
        &seeded,
        MahonyPitchGain::new(2.5),
        crate::leds::FloatOutBoyLedMode::External.id(),
    );
    seeded.config = FloatOutBoyConfig::from_image(&image);
    seeded.finalize_startup_config();
    firmware.with_effects(|io| seeded.begin_startup_configure(io, SystemInstant::from_ticks(0)));
    assert!(matches!(
        seeded.pending_lcm,
        super::lcm::LcmUpdate::Enabled(_)
    ));
    let bytes = seeded.serialized_config();
    let mut persisted = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    persisted[..bytes.len()].copy_from_slice(&bytes);
    firmware
        .with_effects(|io| io.eeprom().write_bytes(&persisted))
        .unwrap();
    let mut loaded = FloatOutBoyPackageState::new(RideData::default());
    firmware.with_effects(|io| loaded.begin_startup_configure(io, SystemInstant::from_ticks(0)));
    assert!(matches!(
        loaded.pending_lcm,
        super::lcm::LcmUpdate::Enabled(_)
    ));
}

#[test]
fn refloat_1_2_1_config_signature_resets_to_cutoff_defaults() {
    let firmware = FirmwareTest::new();
    let mut legacy = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    legacy[..4].copy_from_slice(&[0x90, 0xb7, 0xa9, 0xba]);
    firmware
        .with_effects(|effects| effects.eeprom().write_bytes(&legacy))
        .unwrap();

    let state = FloatOutBoyPackageState::from_persisted_config(RideData::default());

    assert_eq!(
        state.config_load_outcome,
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage
    );
    assert_eq!(state.config, FloatOutBoyConfig::defaults());
    assert_eq!(FloatOutBoyPackageState::configured_loop_time_us(), 2_000);
    assert_eq!(&state.serialized_config()[..4], &[0x19, 0x1a, 0x6c, 0x1b]);
}

#[test]
fn main_thread_config_load_defers_configure_side_effects_like_refloat() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(!state.startup_configured());
    state.load_persisted_config_on_main_thread(SystemInstant::from_ticks(0));

    assert_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    assert!(!state.startup_configured());

    state.configure_loaded_config_on_main_thread();

    assert!(state.startup_configured());
}

#[test]
fn main_thread_configure_alerts_the_persisted_disabled_state_like_refloat() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut persisted = state.config.to_image();
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        true
    ));
    assert!(state.store_serialized_config(persisted.as_bytes()));
    for _ in 0..560 {
        let _ = state.tick_beeper();
    }

    let mut restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());

    let changes = collect_beeper_ticks(&mut restarted, 1..=560);
    assert_eq!(changes.len(), 7);
    assert_eq!(changes.last(), Some(&(42, FloatOutBoyBeeperLevel::Low)),);
}

#[test]
fn main_thread_configure_leaves_normal_startup_beeper_free_for_ready_alert() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut persisted = state.config.to_image();
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        false
    ));
    assert!(state.store_serialized_config(persisted.as_bytes()));
    for _ in 0..240 {
        let _ = state.tick_beeper();
    }

    let mut restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());

    // Refloat 1.2.1 queues a configure beep in STARTUP, preventing the later
    // READY battery-status alert. Upstream fixed this in 37cf343.
    let changes = collect_beeper_ticks(&mut restarted, 1..=240);
    assert_eq!(changes, []);
}

#[test]
fn accepted_config_replacement_uses_cutoff_firmware_mahony_defaults() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
}

#[test]
fn accepted_config_replacement_keeps_current_firmware_imu_settings() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    for proportional_gain in [0.5, 1.0] {
        set_firmware_imu_settings(&firmware, proportional_gain, 0.25, 0.8);

        assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

        assert_firmware_imu_settings(&firmware, proportional_gain, 0.25, 0.8);
    }
}

#[test]
fn repeated_configure_is_idempotent_after_legacy_firmware_imu_migration() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    assert_live_setting_write_counts(&firmware, 3);

    firmware.clear_settings_write_observations();
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_live_setting_write_counts(&firmware, 0);
}

#[test]
fn package_reload_keeps_migrated_firmware_imu_settings_live_only() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    {
        let mut first = FloatOutBoyPackageState::new(RideData::default());
        assert!(first.store_serialized_config(&default_float_out_boy_config_bytes()));
    }

    firmware.clear_settings_write_observations();
    let mut reloaded = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    reloaded.configure_loaded_config_on_main_thread();

    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_live_setting_write_counts(&firmware, 0);
}

#[test]
fn firmware_imu_migration_does_not_change_package_mahony_gains() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_eq!(state.config.filter().mahony_kp(), MahonyPitchGain::new(2.0));
    assert_eq!(
        state.config.filter().mahony_kp_roll(),
        MahonyRollGain::new(1.4)
    );
    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_live_setting_write_counts(&firmware, 3);
}

#[test]
fn rejected_legacy_firmware_imu_writes_leave_live_settings_unchanged() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    firmware.fail_settings_writes();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    assert_live_setting_write_counts(&firmware, 3);
}

#[test]
fn each_rejected_legacy_firmware_imu_write_has_an_explicit_partial_outcome() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    for (write_results, expected_settings) in [
        ([false, true, true], [2.0, 0.0, 0.1]),
        ([true, false, true], [0.2, 0.25, 0.1]),
        ([true, true, false], [0.2, 0.0, 0.8]),
    ] {
        set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
        firmware.clear_settings_write_observations();
        firmware.set_float_setting_write_results(&write_results);

        assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

        assert_firmware_imu_settings(
            &firmware,
            expected_settings[0],
            expected_settings[1],
            expected_settings[2],
        );
        assert_live_setting_write_counts(&firmware, 3);
    }
}

#[test]
fn invalid_legacy_firmware_imu_read_leaves_settings_unchanged() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.set_raw_float_setting(FirmwareFloatSetting::ImuMahonyKp, f32::NAN);
    firmware.clear_settings_write_observations();
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert!(
        firmware
            .settings()
            .get_float(FirmwareFloatSetting::ImuMahonyKp)
            .is_nan()
    );
    assert_f32_eq!(
        firmware
            .settings()
            .imu_mahony_integral_gain()
            .unwrap()
            .value(),
        0.25
    );
    assert_f32_eq!(
        firmware
            .settings()
            .imu_acceleration_confidence_decay()
            .as_ratio(),
        0.8
    );
    assert_live_setting_write_counts(&firmware, 0);
}

#[test]
fn eeprom_image_conversion_keeps_the_fixed_tail_deterministic() {
    let config = FloatOutBoyConfigImage::defaults();
    let bytes = float_out_boy_eeprom_image(&config);

    assert_eq!(&bytes[..config.as_bytes().len()], config.as_bytes());
    assert!(
        bytes[config.as_bytes().len()..]
            .iter()
            .all(|byte| *byte == 0)
    );
    assert_eq!(float_out_boy_config_from_eeprom(&bytes), Some(config));
}

#[test]
fn eeprom_image_conversion_rejects_a_bad_signature() {
    let config = FloatOutBoyConfigImage::defaults();
    let mut bytes = float_out_boy_eeprom_image(&config);
    bytes[0] ^= 0xff;

    assert_eq!(float_out_boy_config_from_eeprom(&bytes), None);
}

fn assert_restored_runtime_state(
    firmware: &FirmwareTest,
    state: &FloatOutBoyPackageState,
    saved: &FloatOutBoyConfigImage,
) {
    assert_eq!(state.config.to_image(), *saved);
    assert_eq!(
        state.idle_reminder,
        crate::package::state::IdleReminder::new(SystemInstant::from_ticks(0))
    );
    assert_eq!(
        state.configured_mahony_gains_for_test().0,
        MahonyPitchGain::new(2.5)
    );
    assert_eq!(
        state.lcm_hardware_mode_for_test(),
        crate::leds::FloatOutBoyLedMode::External
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
    assert_live_setting_write_counts(firmware, 3);
}

#[test]
fn config_save_restore_and_startup_round_trip_custom_eeprom() {
    let firmware = FirmwareTest::new();
    firmware.set_clock_ticks(42);
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.make_parked_for_test(SystemInstant::from_ticks(42));
    state.idle_reminder.reset(SystemInstant::from_ticks(7));
    state.config.edit_via_wire(|editor| {
        assert!(editor.set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            true
        ));
        assert!(editor.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
        assert!(editor.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });
    let saved = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(2.5),
        crate::leds::FloatOutBoyLedMode::External.id(),
    );
    state.replace_active_config(&FloatOutBoyConfig::from_image(&saved));

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::CfgSave,
        &[],
    ));
    let mut log = [0; 32];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"saved");
    assert_eq!(
        drain_one_short_beep(&mut state),
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );

    let mut volatile = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(3.0),
        crate::leds::FloatOutBoyLedMode::Off.id(),
    );
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(5.0)
    ));
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        false
    ));
    state.replace_active_config(&FloatOutBoyConfig::from_image(&volatile));
    assert_eq!(
        state.configured_mahony_gains_for_test().0,
        MahonyPitchGain::new(3.0)
    );
    assert_eq!(
        state.lcm_hardware_mode_for_test(),
        crate::leds::FloatOutBoyLedMode::Off
    );
    firmware.clear_settings_write_observations();
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Startup,
    );
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::CfgRestore,
        &[],
    ));
    assert_restored_runtime_state(&firmware, &state, &saved);

    let restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert_eq!(
        restarted.idle_reminder,
        crate::package::state::IdleReminder::new(SystemInstant::from_ticks(42))
    );
    assert_eq!(restarted.config.to_image(), saved);
    assert_eq!(
        restarted.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
}

#[test]
fn startup_distinguishes_eeprom_read_failure_from_an_invalid_image() {
    let firmware = FirmwareTest::new();
    let failed_address = vescpkg_rs::EepromWordOffset::from_index(2);
    firmware.fail_eeprom_read(failed_address);

    let read_failed = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert_eq!(
        read_failed.config_load_outcome,
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure,
    );
    assert_eq!(read_failed.config, FloatOutBoyConfig::defaults(),);
    let mut log = [0; 64];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"read fail");
    drop(firmware);

    let firmware = FirmwareTest::new();
    assert!(
        firmware
            .with_effects(|effects| effects.eeprom().write_bytes(&[0; FLOAT_OUT_BOY_EEPROM_LEN]))
            .is_ok()
    );
    let invalid = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert_eq!(
        invalid.config_load_outcome,
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage,
    );
    assert_eq!(invalid.config, FloatOutBoyConfig::defaults(),);
    let mut log = [0; 64];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"invalid");
}

#[test]
fn config_save_failure_has_no_write_acknowledgement() {
    let firmware = FirmwareTest::new();
    let address = vescpkg_rs::EepromWordOffset::from_index(0);
    firmware.fail_eeprom_write(address);
    let mut state = FloatOutBoyPackageState::new(RideData::default());

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::CfgSave,
        &[],
    ));
    assert_eq!(state.tick_beeper(), None);
    assert_eq!(
        firmware.with_effects(|effects| effects.eeprom().read(address)),
        None
    );
    let mut log = [0; 32];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"save fail");
}

#[test]
fn successful_config_save_starts_led_confirmation_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    let packet = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::CfgSave.id(),
    ];

    assert!(send(&mut state, &firmware, 1_500, &packet));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));

    assert!(send(&mut state, &firmware, 2_000, &packet));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));
}

#[test]
fn tune_defaults_resets_only_the_fields_named_by_float_out_boy() {
    let firmware = FirmwareTest::new();
    let defaults = default_float_out_boy_config_bytes();
    let mut changed = defaults;
    for range in [4..18, 24..28, 87..95, 97..99, 108..118, 119..135, 143..180] {
        changed[range].fill(0xAA);
    }
    // Keep ATR accel/decel ratios strictly positive (valid runtime config) while distinct from defaults.
    changed[172..176].copy_from_slice(&[0x05, 0xAA, 0x05, 0xAA]);
    changed[248] = 1;
    changed[48] = 0x55;
    changed[95] = 0x66;
    changed[105] = 0x77;
    changed[135] = 0x88;
    let flipped_leds_on = 1 - defaults[180];
    changed[180] = flipped_leds_on;
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.replace_serialized_config_for_test(
        &FloatOutBoyConfigImage::from_serialized(&changed).expect("valid test image"),
    );

    let mut expected = state.serialized_config();
    for range in [4..18, 24..28, 87..95, 97..99, 108..118, 119..135, 143..180] {
        expected[range.clone()].copy_from_slice(&defaults[range]);
    }
    expected[248] = defaults[248];
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::TuneDefaults,
        &[],
    ));
    assert_eq!(state.serialized_config(), expected);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn lock_restores_persisted_config_then_disables_and_saves() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.initialize_shared_time_epochs(SystemInstant::from_ticks(0));
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    )));
    state.apply_config_runtime_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(15.0)
    )));
    let saved = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(2.5),
        crate::leds::FloatOutBoyLedMode::External.id(),
    );
    state.replace_active_config(&FloatOutBoyConfig::from_image(&saved));
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::CfgSave,
        &[],
    ));
    let _ = drain_one_short_beep(&mut state);
    let mut volatile = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(3.0),
        crate::leds::FloatOutBoyLedMode::Off.id(),
    );
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(5.0)
    ));
    state.replace_active_config(&FloatOutBoyConfig::from_image(&volatile));
    firmware.clear_settings_write_observations();

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[1],
    ));
    assert_f32_eq!(
        state
            .balance_config_for_test()
            .kp()
            .effective_amps_per_degree(),
        15.0
    );
    assert_eq!(
        state.configured_mahony_gains_for_test().0,
        MahonyPitchGain::new(2.5)
    );
    assert_eq!(
        state.lcm_hardware_mode_for_test(),
        crate::leds::FloatOutBoyLedMode::External
    );
    assert_eq!(state.pending_restores(), (None, false));
    assert_live_setting_write_counts(&firmware, 3);
    assert!(state.config.metadata().disabled());
    assert!(matches!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Disabled
    ));
    assert_eq!(
        drain_one_short_beep(&mut state),
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );

    let restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert!(restarted.config.metadata().disabled());

    let writes_after_lock = firmware.eeprom_write_count();
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[0],
    ));
    assert!(firmware.eeprom_write_count() > writes_after_lock);
    assert!(!state.config.metadata().disabled());
    assert_eq!(state.pending_restores(), (None, false));
    let reloaded = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert!(!reloaded.config.metadata().disabled());
}

#[test]
fn successful_lock_starts_led_confirmation_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    let packet = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Lock.id(),
        1,
    ];

    assert!(send(&mut state, &firmware, 1_500, &packet));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));
}

#[test]
fn lock_stays_queued_until_parked_then_executes_once_safe() {
    let firmware = FirmwareTest::new();
    let saved = FloatOutBoyConfigImage::defaults();
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &saved)));
    let writes_before = firmware.eeprom_write_count();

    let started = SystemInstant::from_ticks(0);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.make_parked_for_test(started);
    state.set_disengage_and_brake_ticks_for_test(started, started);

    state.queue_config_lock(true);

    // Immediate post-disengage keeps Lock queued without writing flash.
    let too_soon = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ);
    let wrote = firmware
        .with_effects(|effects| state.execute_pending_persistence(effects, too_soon, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Idle);
    assert_eq!(firmware.eeprom_write_count(), writes_before);
    assert_eq!(state.pending_restores(), (Some(true), false));

    // Active brake cooldown (1.05 s <= 1.1 s) keeps Lock queued.
    let in_brake_cooldown =
        SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 20);
    let wrote = firmware.with_effects(|effects| {
        state.execute_pending_persistence(effects, in_brake_cooldown, false)
    });
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Idle);
    assert_eq!(firmware.eeprom_write_count(), writes_before);
    assert_eq!(state.pending_restores(), (Some(true), false));

    // Once parked (> 1.1 s after disengage and brake timer), Lock runs and writes flash.
    let parked_now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10 + 1);
    let wrote = firmware
        .with_effects(|effects| state.execute_pending_persistence(effects, parked_now, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Attempted);
    assert!(firmware.eeprom_write_count() > writes_before);
    assert_eq!(state.pending_restores(), (None, false));
    assert!(state.config.metadata().disabled());
}

#[test]
fn cfg_restore_while_running_is_deferred_until_disengaged() {
    let firmware = FirmwareTest::new();
    let now = SystemInstant::from_ticks(0);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut saved = state.active_config_image();
    assert!(saved.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(6.0)
    ));
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &saved)));

    let mut active = saved;
    assert!(active.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(9.0)
    ));
    state.replace_active_config(&FloatOutBoyConfig::from_image(&active));

    state.queue_config_restore();
    let wrote =
        firmware.with_effects(|effects| state.execute_pending_persistence(effects, now, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Idle);
    assert_eq!(state.active_config_image(), active);
    assert_eq!(state.pending_restores(), (None, true));

    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let wrote =
        firmware.with_effects(|effects| state.execute_pending_persistence(effects, now, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Idle);
    assert_eq!(state.active_config_image(), saved);
    assert_eq!(state.pending_restores(), (None, false));
}

fn config_with_pitch_tolerance(
    base: &FloatOutBoyConfigImage,
    degrees: f32,
) -> FloatOutBoyConfigImage {
    let mut image = *base;
    assert!(image.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(degrees)
    ));
    image
}

fn execute_persistence(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    now: SystemInstant,
    should_terminate: bool,
) -> super::ConfigPersistenceOutcome {
    firmware
        .with_effects(|effects| state.execute_pending_persistence(effects, now, should_terminate))
}

#[test]
fn terminated_cfg_save_defers_and_migrates_when_flushed_later() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    let started = SystemInstant::from_ticks(0);
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, started, started);
    let saved = config_with_pitch_tolerance(&state.active_config_image(), 7.5);
    state.replace_active_config(&FloatOutBoyConfig::from_image(&saved));

    let writes_before = firmware.eeprom_write_count();
    state.request_cfg_save();
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, true),
        super::ConfigPersistenceOutcome::Idle
    );
    assert_eq!(firmware.eeprom_write_count(), writes_before);
    assert_live_setting_write_counts(&firmware, 0);

    // Once termination clears, the demoted save writes and migrates IMU settings.
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, false),
        super::ConfigPersistenceOutcome::Attempted
    );
    assert_eq!(firmware.eeprom_write_count() - writes_before, 81);
    assert_live_setting_write_counts(&firmware, 3);
    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
}

#[test]
fn deferred_cfg_save_yields_to_later_restore() {
    let firmware = FirmwareTest::new();
    let started = SystemInstant::from_ticks(0);
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let old = FloatOutBoyConfigImage::defaults();
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &old)));
    let writes_before = firmware.eeprom_write_count();

    let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, started, started);
    let dirty = config_with_pitch_tolerance(&old, 9.0);
    state.replace_active_config(&FloatOutBoyConfig::from_image(&dirty));

    state.request_cfg_save();
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, true),
        super::ConfigPersistenceOutcome::Idle
    );
    state.queue_config_restore();
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, false),
        super::ConfigPersistenceOutcome::Idle
    );
    assert_eq!(firmware.eeprom_write_count(), writes_before);
    assert_eq!(state.active_config_image(), old);
    assert!(state.take_ready_config_persistence(parked).is_none());
}

#[test]
fn failed_immediate_cfg_save_skips_migration_until_next_ride_retry() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    firmware.fail_eeprom_write_after(0);
    let started = SystemInstant::from_ticks(0);
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, started, started);
    let pending = config_with_pitch_tolerance(&FloatOutBoyConfigImage::defaults(), 7.0);
    state.replace_active_config(&FloatOutBoyConfig::from_image(&pending));

    state.request_cfg_save();
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, false),
        super::ConfigPersistenceOutcome::Attempted
    );
    assert_live_setting_write_counts(&firmware, 0);
    let writes_after_failure = firmware.eeprom_write_count();

    // Volatile edit after failure does not alter the retried snapshot.
    state.replace_active_config(&FloatOutBoyConfig::defaults());
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, false),
        super::ConfigPersistenceOutcome::Idle
    );
    assert_eq!(firmware.eeprom_write_count(), writes_after_failure);
    assert_live_setting_write_counts(&firmware, 0);

    let rode_at = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 10);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    state.refresh_running_epochs(rode_at);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    state.make_parked_for_test(rode_at);
    state.set_disengage_and_brake_ticks_for_test(rode_at, rode_at);
    let retry_at = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 12);
    assert_eq!(
        execute_persistence(&mut state, &firmware, retry_at, false),
        super::ConfigPersistenceOutcome::Attempted
    );
    assert_live_setting_write_counts(&firmware, 3);
    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<FLOAT_OUT_BOY_EEPROM_LEN>())
        .unwrap();
    assert_eq!(&persisted[..pending.as_bytes().len()], pending.as_bytes());
}

#[test]
fn save_and_lock_keep_the_locked_snapshot_for_retry_on_write_failure() {
    let firmware = FirmwareTest::new();
    let started = SystemInstant::from_ticks(0);
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, started, started);
    let mut expected = config_with_pitch_tolerance(&state.active_config_image(), 7.5);
    state.replace_active_config(&FloatOutBoyConfig::from_image(&expected));
    state.request_cfg_save();
    state.replace_active_config(&FloatOutBoyConfig::defaults());
    state.queue_config_lock(true);
    firmware.fail_eeprom_write_after(0);
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, false),
        super::ConfigPersistenceOutcome::Attempted
    );
    assert!(expected.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        true
    ));
    assert_eq!(state.active_config_image(), expected);
    assert_eq!(state.parked_persistence.saved_image(), expected.as_bytes());
    assert!(state.take_ready_config_persistence(parked).is_none());
    state.parked_persistence.retry_failed();
    assert_eq!(state.take_ready_config_persistence(parked), Some(expected));
}

#[test]
fn failed_command_save_before_restore_is_superseded_by_old_eeprom() {
    let firmware = FirmwareTest::new();
    let started = SystemInstant::from_ticks(0);
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let old = FloatOutBoyConfigImage::defaults();
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &old)));
    let dirty = config_with_pitch_tolerance(&old, 9.0);
    let mut state = parked_state_for_test(FloatOutBoyRunState::Ready, started, started);
    state.replace_active_config(&FloatOutBoyConfig::from_image(&dirty));

    firmware.fail_eeprom_write_after(0);
    state.request_cfg_save();
    state.queue_config_restore();
    assert_eq!(
        execute_persistence(&mut state, &firmware, parked, false),
        super::ConfigPersistenceOutcome::Attempted
    );
    assert_eq!(state.active_config_image(), old);
    assert_eq!(state.pending_restores(), (None, false));
    assert!(state.take_ready_config_persistence(parked).is_none());
}

#[test]
fn runtime_restore_and_lock_abort_on_read_failure_or_invalid_image() {
    for failure in [
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure,
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage,
    ] {
        let firmware = FirmwareTest::new();
        match failure {
            FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure => {
                firmware.fail_eeprom_read(vescpkg_rs::EepromWordOffset::from_index(2));
            }
            FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage => {
                assert!(
                    firmware
                        .with_effects(|effects| {
                            effects.eeprom().write_bytes(&[0; FLOAT_OUT_BOY_EEPROM_LEN])
                        })
                        .is_ok()
                );
            }
            FloatOutBoyConfigLoadOutcome::NotAttempted
            | FloatOutBoyConfigLoadOutcome::Persisted => unreachable!(),
        }
        let writes_before = firmware.eeprom_write_count();
        let started = SystemInstant::from_ticks(0);
        let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
        let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
        state.make_parked_for_test(started);
        state.set_disengage_and_brake_ticks_for_test(started, started);
        let mut active = state.active_config_image();
        assert!(active.editor().set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            Angle::from_degrees(8.5)
        ));
        state.replace_active_config(&FloatOutBoyConfig::from_image(&active));

        for lock in [false, true] {
            if lock {
                state.queue_config_lock(true);
            } else {
                state.queue_config_restore();
            }
            let wrote = firmware
                .with_effects(|effects| state.execute_pending_persistence(effects, parked, false));
            assert_eq!(
                wrote,
                super::ConfigPersistenceOutcome::Idle,
                "failure={failure:?} lock={lock}"
            );
            assert!(
                state.pending_restores() == (None, false),
                "failure={failure:?} lock={lock}"
            );
            assert_eq!(
                state.active_config_image(),
                active,
                "failure={failure:?} lock={lock}"
            );
            assert_eq!(
                firmware.eeprom_write_count(),
                writes_before,
                "failure={failure:?} lock={lock}"
            );
        }
    }
}

#[test]
fn queued_lock_is_not_overwritten_by_other_restores() {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.queue_config_lock(true);
    state.queue_config_restore();
    assert_eq!(state.pending_restores(), (Some(true), true));
    state.queue_config_lock(false);
    assert_eq!(state.pending_restores(), (Some(false), true));
}

#[test]
fn queued_lock_blocks_other_restore_until_parked_without_requeueing() {
    let firmware = FirmwareTest::new();
    let mut saved = FloatOutBoyConfigImage::defaults();
    assert!(saved.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(6.0)
    ));
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &saved)));
    let writes_before = firmware.eeprom_write_count();

    let started = SystemInstant::from_ticks(0);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.make_parked_for_test(started);
    state.set_disengage_and_brake_ticks_for_test(started, started);
    let mut active = saved;
    assert!(active.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(9.0)
    ));
    state.replace_active_config(&FloatOutBoyConfig::from_image(&active));

    state.queue_config_restore();
    state.queue_config_lock(true);

    // In Ready before the parked cooldown expires, Lock keeps precedence and
    // leaves both entries queued without executing Settings.
    let unparked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ);
    let wrote = firmware
        .with_effects(|effects| state.execute_pending_persistence(effects, unparked, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Idle);
    assert_eq!(firmware.eeprom_write_count(), writes_before);
    assert_eq!(state.active_config_image(), active);
    assert_eq!(state.pending_restores(), (Some(true), true));

    // Once parked, Lock executes first and leaves Settings queued.
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let wrote =
        firmware.with_effects(|effects| state.execute_pending_persistence(effects, parked, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Attempted);
    assert!(firmware.eeprom_write_count() > writes_before);
    assert!(state.config.metadata().disabled());
    assert_eq!(state.pending_restores(), (None, true));

    let mut locked = saved;
    assert!(locked.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        true
    ));
    state.replace_active_config(&FloatOutBoyConfig::from_image(&active));
    let wrote =
        firmware.with_effects(|effects| state.execute_pending_persistence(effects, parked, false));
    assert_eq!(wrote, super::ConfigPersistenceOutcome::Idle);
    assert_eq!(state.active_config_image(), locked);
    assert_eq!(state.pending_restores(), (None, false));
}

#[test]
fn ordinary_restore_cannot_replace_temporary_mode_settings() {
    let firmware = FirmwareTest::new();
    let saved = FloatOutBoyConfigImage::defaults();
    assert!(firmware.with_effects(|io| super::store_persisted_config(io, &saved)));
    let now = SystemInstant::from_ticks(0);
    for mode in [FloatOutBoyMode::Handtest, FloatOutBoyMode::Flywheel] {
        let mut state = board(FloatOutBoyRunState::Ready, mode);
        state.config.apply_handtest_safety_overrides();
        let temporary = state.serialized_config();
        assert_ne!(&temporary, saved.as_bytes());
        state.queue_config_restore();
        firmware.with_effects(|io| state.execute_pending_persistence(io, now, false));
        assert_eq!(state.serialized_config(), temporary);
        assert_eq!(state.pending_restores(), (None, true));
    }
}

#[test]
fn special_mode_exits_restore_defaults_on_invalid_eeprom_and_preserve_queued_lock() {
    let firmware = FirmwareTest::new();
    assert!(
        firmware
            .with_effects(|effects| {
                effects.eeprom().write_bytes(&[0; FLOAT_OUT_BOY_EEPROM_LEN])
            })
            .is_ok()
    );
    let now = SystemInstant::from_ticks(0);
    let mut dirty = FloatOutBoyConfigImage::defaults();
    assert!(dirty.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(8.5)
    ));

    // Outside Ready or while in Flywheel, Handtest exit is rejected untouched.
    for (run, mode) in [
        (FloatOutBoyRunState::Running, FloatOutBoyMode::Normal),
        (FloatOutBoyRunState::Ready, FloatOutBoyMode::Flywheel),
    ] {
        let mut rejected = board(run, mode);
        rejected.replace_active_config(&FloatOutBoyConfig::from_image(&dirty));
        firmware.with_effects(|effects| rejected.handle_handtest_command(false, effects, now));
        assert_eq!(rejected.all_data_payloads().ride_state().mode(), mode);
        assert_eq!(rejected.active_config_image(), dirty);
    }

    // Handtest and Flywheel exits restore defaults on blank/invalid EEPROM
    // synchronously without being blocked by or dropping a queued Lock.
    let mut handtest = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Handtest);
    handtest.replace_active_config(&FloatOutBoyConfig::from_image(&dirty));
    handtest.queue_config_lock(true);
    handtest.request_active_config_persistence();
    firmware.with_effects(|effects| handtest.handle_handtest_command(false, effects, now));
    assert_eq!(
        handtest.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
    assert_eq!(handtest.pending_restores(), (Some(true), false));
    assert!(handtest.take_ready_config_persistence(now).is_none());
    assert_eq!(
        handtest.active_config_image(),
        FloatOutBoyConfigImage::defaults()
    );

    let mut flywheel = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Flywheel);
    flywheel.replace_active_config(&FloatOutBoyConfig::from_image(&dirty));
    flywheel.queue_config_lock(true);
    flywheel.request_active_config_persistence();
    firmware.with_effects(|effects| {
        flywheel.handle_flywheel_request(super::FloatOutBoyFlywheelRequest::Stop, effects, now);
    });
    assert_eq!(
        flywheel.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
    assert_eq!(flywheel.pending_restores(), (Some(true), false));
    assert!(flywheel.take_ready_config_persistence(now).is_none());
    assert_eq!(
        flywheel.active_config_image(),
        FloatOutBoyConfigImage::defaults()
    );
}

#[test]
fn same_drain_save_after_special_mode_exit_persists_restored_settings() {
    use crate::package::test_support::FloatOutBoyPackageTestExt;
    use crate::package::threads::main_worker::FloatOutBoyMainWorker;

    for flywheel in [false, true] {
        let fw = FirmwareTest::new();
        fw.set_imu_ready(true);
        fw.set_analog_voltages(0.0, 0.0);
        let pitch = if flywheel {
            Angle::from_degrees(80.0)
        } else {
            Angle::ZERO
        };
        fw.set_imu_attitude(Angle::ZERO, pitch, Angle::ZERO);
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        for _ in 0..120 {
            fw.advance_us(2_000);
            assert!(
                pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(pitch))
            );
            assert!(main.step().is_some());
        }
        let original = pkg.with_state(FloatOutBoyPackageState::serialized_config);
        fw.with_effects(|effects| {
            effects
                .eeprom()
                .write_signature_committed_prefix::<FLOAT_OUT_BOY_EEPROM_LEN>(&original)
                .unwrap();
        });
        let writes_before = fw.eeprom_write_count();

        if flywheel {
            pkg.dispatch_app_data(&[
                101,
                FloatOutBoyAppDataCommand::Flywheel.id(),
                0x81,
                90,
                50,
                30,
                20,
                1,
            ])
            .unwrap();
        } else {
            pkg.dispatch_app_data(&[101, FloatOutBoyAppDataCommand::Handtest.id(), 1])
                .unwrap();
        }
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(pitch)));
        assert!(main.step().is_some());
        let temporary = pkg.with_state(FloatOutBoyPackageState::serialized_config);
        assert_ne!(temporary, original);

        // Queue Exit followed immediately by CfgSave in the same drain while parked.
        let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
        fw.set_clock_ticks(now.as_ticks());
        pkg.with_state_mut(|state| {
            state.make_parked_for_test(now);
            state.set_disengage_and_brake_ticks_for_test(
                SystemInstant::from_ticks(0),
                SystemInstant::from_ticks(0),
            );
        });
        if flywheel {
            pkg.dispatch_app_data(&[
                101,
                FloatOutBoyAppDataCommand::Flywheel.id(),
                0x80,
                0,
                0,
                0,
                0,
                0,
            ])
            .unwrap();
        } else {
            pkg.dispatch_app_data(&[101, FloatOutBoyAppDataCommand::Handtest.id(), 0])
                .unwrap();
        }
        pkg.dispatch_app_data(&[101, FloatOutBoyAppDataCommand::CfgSave.id()])
            .unwrap();
        assert!(main.step().is_some());
        assert_eq!(
            pkg.with_state(FloatOutBoyPackageState::serialized_config),
            original
        );
        assert!(fw.eeprom_write_count() > writes_before);
        let persisted = fw
            .with_effects(|effects| effects.eeprom().read_image::<FLOAT_OUT_BOY_EEPROM_LEN>())
            .unwrap();
        assert_eq!(&persisted[..original.len()], &original[..]);
        assert_ne!(&persisted[..temporary.len()], &temporary[..]);
        assert_eq!(pkg.stop(), vescpkg_rs::PackageStopDisposition::Drop);
    }
}

#[test]
fn lock_is_ignored_while_running_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(15.0)
    )));
    let before = state.config;

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[1],
    ));

    assert_eq!(state.config, before);
    assert_eq!(state.tick_beeper(), None);
    assert_eq!(
        FloatOutBoyPackageState::new(RideData::default()).config,
        FloatOutBoyConfig::defaults(),
    );
}

#[test]
fn disabled_config_keeps_running_until_the_ride_stops() {
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        true
    )));

    state.apply_config_runtime_state();
    assert_eq!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Running,
    );

    let ride_state = state
        .all_data_payloads
        .ride_state()
        .with_run_state(FloatOutBoyRunState::Ready);
    state.all_data_payloads.set_ride_state(ride_state);
    state.apply_config_runtime_state();
    assert_eq!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
}

#[test]
fn lock_rejects_a_missing_disabled_flag() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let before = state.config;

    assert!(!handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[],
    ));

    assert_eq!(state.config, before);
}

#[test]
fn default_config_decodes_pid_scales_like_float_out_boy_settings() {
    let state = FloatOutBoyPackageState::new(RideData::default());

    // Float Out Boy generated settings serialize `kp` with scale 10 at
    // `third_party/float-out-boy/src/conf/settings.xml:28-54`, `kp2` with scale
    // 100 at `third_party/float-out-boy/src/conf/settings.xml:55-84`, and
    // `kp2_brake` with scale 100 at
    // `third_party/float-out-boy/src/conf/settings.xml:199-222`.
    let balance = state.balance_config_for_test();
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 20.0);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 0.6);
    assert_f32_eq!(balance.kp2_brake().value(), 1.0);
}

#[test]
fn ki_limit_encodes_zero_sentinel_through_generated_field() {
    let mut bytes = default_float_out_boy_config_bytes();
    // Float Out Boy's VESC Tool metadata defines zero as the disabled-limit sentinel
    // at `third_party/float-out-boy/src/conf/settings.xml:1679-1707`.
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_LIMIT_FIELD,
            MotorCurrent::new(Current::ZERO),
        ));
    });

    assert_eq!(
        editable_config_from_bytes(&bytes)
            .balance()
            .ki_limit()
            .current(),
        Current::ZERO
    );
}

#[test]
fn default_scaled_config_fields_decode_to_semantic_values() {
    let config = editable_config_from_bytes(&default_float_out_boy_config_bytes());
    let balance = config.balance();
    let startup = config.startup();

    // C map: generated float16 fields use the offsets and scales in
    // `third_party/float-out-boy/src/conf/settings.xml:28-222,3916-3984` and are
    // decoded by `third_party/float-out-boy/src/conf/buffer.c:208-210`.
    assert_eq!(config.filter().mahony_kp(), MahonyPitchGain::new(2.0));
    assert_eq!(config.filter().mahony_kp_roll(), MahonyRollGain::new(1.4));
    assert_f32_eq!(
        config.motor_control().brake_current().current().as_amps(),
        6.0
    );
    assert_f32_eq!(startup.pitch_tolerance().as_degrees(), 4.0);
    assert_f32_eq!(startup.roll_tolerance().as_degrees(), 45.0);
    assert_f32_eq!(startup.startup_speed().as_degrees_per_second(), 30.0);
    assert_f32_eq!(config.low_voltage_pushback_angle().as_degrees(), 10.0);
    assert_f32_eq!(config.low_voltage_threshold().as_volts(), 3.0);
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 20.0);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 0.6);
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.005);
    assert_f32_eq!(balance.kp_brake().value(), 1.0);
    assert_f32_eq!(balance.kp2_brake().value(), 1.0);
    assert_f32_eq!(balance.ki_limit().current().as_amps(), 30.0);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 8.0);
    assert_f32_eq!(balance.booster_ramp().as_degrees(), 4.0);
    assert_f32_eq!(balance.booster_current().current().as_amps(), 0.0);
    assert_f32_eq!(balance.brake_booster_angle().as_degrees(), 8.0);
    assert_f32_eq!(balance.brake_booster_ramp().as_degrees(), 4.0);
    assert_f32_eq!(balance.brake_booster_current().current().as_amps(), 0.0);
    assert_eq!(config.remote().max_move_speed(), vescpkg_rs::Speed::ZERO);
    assert_f32_eq!(config.remote().grace_period().as_seconds(), 10.0);
}

#[test]
fn default_led_runtime_flags_follow_generated_config_image() {
    let config = FloatOutBoyConfigImage::defaults();

    assert!(config.leds_enabled());
    assert!(config.headlights_enabled());
    assert!(config.lights_off_when_lifted());
    assert_eq!(config.as_bytes()[180], 1);
    assert_eq!(config.as_bytes()[181], 1);
    assert_eq!(config.as_bytes()[184], 1);
}

#[test]
fn semantic_config_writes_round_trip_through_generated_storage() {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            vescpkg_rs::Angle::from_degrees(3.5)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::ROLL_TOLERANCE_FIELD,
            vescpkg_rs::Angle::from_degrees(42.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::SPEED_FIELD,
            vescpkg_rs::AngularVelocity::from_degrees_per_second(25.0,)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyRemoteConfig::GRACE_PERIOD_FIELD,
            vescpkg_rs::VescSeconds::from_seconds(1.5,)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            vescpkg_rs::RateCurrentGain::new(0.75)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            vescpkg_rs::IntegralCurrentGain::new(0.004)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_BRAKE_FIELD,
            vescpkg_rs::PidScale::new(0.8)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_ANGLE_FIELD,
            vescpkg_rs::Angle::from_degrees(7.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_RAMP_FIELD,
            vescpkg_rs::Angle::from_degrees(2.5)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            vescpkg_rs::MotorCurrent::new(vescpkg_rs::Current::from_amps(4.0),)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BRAKE_BOOSTER_ANGLE_FIELD,
            vescpkg_rs::Angle::from_degrees(6.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BRAKE_BOOSTER_RAMP_FIELD,
            vescpkg_rs::Angle::from_degrees(2.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BRAKE_BOOSTER_CURRENT_FIELD,
            vescpkg_rs::MotorCurrent::new(vescpkg_rs::Current::from_amps(3.0),)
        ));
    });

    let config = editable_config_from_bytes(&bytes);
    let balance = config.balance();
    assert_f32_eq!(config.startup().pitch_tolerance().as_degrees(), 3.5);
    assert_f32_eq!(config.startup().roll_tolerance().as_degrees(), 42.0);
    assert_f32_eq!(
        config.startup().startup_speed().as_degrees_per_second(),
        25.0
    );
    assert_eq!(config.remote().max_move_speed(), vescpkg_rs::Speed::ZERO);
    assert_f32_eq!(config.remote().grace_period().as_seconds(), 1.5);
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 15.0);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 0.75);
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.004);
    assert_f32_eq!(balance.kp_brake().value(), 0.8);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 7.0);
    assert_f32_eq!(balance.booster_ramp().as_degrees(), 2.5);
    assert_f32_eq!(balance.booster_current().current().as_amps(), 4.0);
    assert_f32_eq!(balance.brake_booster_angle().as_degrees(), 6.0);
    assert_f32_eq!(balance.brake_booster_ramp().as_degrees(), 2.0);
    assert_f32_eq!(balance.brake_booster_current().current().as_amps(), 3.0);
}

#[test]
fn parking_brake_mode_field_decodes_known_and_rejects_unknown_values() {
    let mut bytes = default_float_out_boy_config_bytes();
    assert_eq!(
        editable_config_from_bytes(&bytes)
            .motor_control()
            .parking_brake_mode(),
        crate::config::FloatOutBoyParkingBrakeMode::IDLE
    );

    bytes[118] = 0xff;
    assert_eq!(
        u8::from(crate::config::FloatOutBoyParkingBrakeMode::from(0xff)),
        0xff
    );
    assert!(FloatOutBoyConfigImage::from_serialized(&bytes).is_none());
}

#[test]
fn handtest_safety_overrides_encode_named_semantic_values() {
    let mut config = FloatOutBoyConfigImage::defaults();
    config.editor().apply_handtest_safety_overrides();

    let balance = config.balance();
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.0);
    assert_f32_eq!(balance.kp_brake().value(), 1.0);
    assert_f32_eq!(balance.kp2_brake().value(), 1.0);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 100.0);
    assert_f32_eq!(balance.brake_booster_angle().as_degrees(), 100.0);
    assert_f32_eq!(config.faults().pitch_delay().as_seconds(), 0.05);
    assert_f32_eq!(config.faults().roll_delay().as_seconds(), 0.05);

    // These currently unwired tune categories have no domain readers yet;
    // verify their generated float16 storage at the serializer boundary.
    for offset in [87, 91, 139, 141, 143, 156, 158] {
        assert_eq!(&config.as_bytes()[offset..offset + 2], &[0, 0]);
    }
}

#[test]
fn float_out_boy_config_image_rejects_short_payload_like_confparser() {
    let bytes = default_float_out_boy_config_bytes();

    // C map: `third_party/float-out-boy/src/conf/confparser.h:11-12` fixes the serialized config length,
    // so shorter payloads must fail before any typed parsing or state mutation.
    assert!(FloatOutBoyConfigImage::from_serialized(&bytes[..275]).is_none());
}

#[test]
fn float_out_boy_config_image_rejects_bad_signature_like_confparser() {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[0] ^= 0xff;

    // C map: `third_party/float-out-boy/src/conf/confparser.c:187-190` rejects the signature before field reads.
    assert!(FloatOutBoyConfigImage::from_serialized(&bytes).is_none());
}

#[test]
fn store_serialized_config_rejects_short_payload_like_float_out_boy() {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let bytes = default_float_out_boy_config_bytes();

    assert!(!state.store_serialized_config(&bytes[..275]));

    // C map: upstream rejects truncated custom-config writes before storing them at
    // `third_party/float-out-boy/src/main.c:2360-2368`.
    assert_eq!(
        state.serialized_config(),
        default_float_out_boy_config_bytes()
    );
}

#[test]
fn store_serialized_config_rejects_bad_signature_like_float_out_boy() {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[0] ^= 0xff;

    assert!(!state.store_serialized_config(&bytes));

    // C map: upstream rejects bad config signatures before deserializing any fields at
    // `third_party/float-out-boy/src/conf/confparser.c:187-190`.
    assert_eq!(
        state.serialized_config(),
        default_float_out_boy_config_bytes()
    );
}

#[test]
fn store_serialized_config_rejects_special_modes_like_float_out_boy() {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Handtest);
    let bytes = default_float_out_boy_config_bytes();

    assert!(!state.store_serialized_config(&bytes));

    // C map: upstream rejects config writes outside `MODE_NORMAL` at
    // `third_party/float-out-boy/src/main.c:2362-2365`.
    assert_eq!(
        state.serialized_config(),
        default_float_out_boy_config_bytes()
    );
}

#[test]
fn store_serialized_config_clears_default_and_keeps_enabled_while_running_like_float_out_boy() {
    let _firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
            true
        ));
    });

    assert!(state.store_serialized_config(&bytes));

    // C map: running writes clear `disabled` at `third_party/float-out-boy/src/main.c:2369-2372`
    // and always clear `meta.is_default` at `third_party/float-out-boy/src/main.c:2375-2377`.
    let current = editable_config_from_state(&state);
    assert!(!current.metadata().disabled());
    assert!(!current.metadata().is_default());
}

#[test]
fn config_write_acknowledgement_wins_over_the_following_configure_alert_like_refloat() {
    let _firmware = FirmwareTest::new();
    for (old_beeper_enabled, disabled, expected_run_state, expected_changes, expected_last) in [
        (
            false,
            false,
            FloatOutBoyRunState::Ready,
            3,
            (18, FloatOutBoyBeeperLevel::Low),
        ),
        (
            false,
            true,
            FloatOutBoyRunState::Disabled,
            7,
            (42, FloatOutBoyBeeperLevel::Low),
        ),
        (
            true,
            true,
            FloatOutBoyRunState::Disabled,
            3,
            (18, FloatOutBoyBeeperLevel::Low),
        ),
    ] {
        let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
        let mut active_config = state.config;
        assert!(active_config.edit_via_wire(|editor| editor.set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            old_beeper_enabled
        )));
        state.replace_active_config(&active_config);
        let mut bytes = default_float_out_boy_config_bytes();
        bytes.edit_float_out_boy_config(|config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
                true
            ));
            assert!(config.set(
                crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
                disabled
            ));
        });

        assert!(state.store_serialized_config(&bytes));

        assert_eq!(
            state.all_data_payloads().ride_state().run_state(),
            expected_run_state,
        );
        let changes = collect_beeper_ticks(&mut state, 1..=560);
        assert_eq!(changes.len(), expected_changes);
        assert_eq!(changes.last(), Some(&expected_last));
    }
}

#[test]
fn failed_config_write_still_applies_valid_custom_config_like_refloat() {
    let firmware = FirmwareTest::new();
    let address = vescpkg_rs::EepromWordOffset::from_index(0);
    firmware.fail_eeprom_write(address);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let original = state.config;
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            true
        ));
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
    });

    assert!(state.store_serialized_config(&bytes));

    assert_ne!(state.config, original);
    assert!(state.config.metadata().disabled());
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
    let changes = collect_beeper_ticks(&mut state, 1..=560);
    assert_eq!(changes.len(), 7);
    assert_eq!(changes.last(), Some(&(42, FloatOutBoyBeeperLevel::Low)));
}

#[test]
fn interrupted_config_write_cannot_boot_a_mixed_image() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut old = default_float_out_boy_config_bytes();
    old.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });
    assert!(state.store_serialized_config(&old));

    let interrupted_address = vescpkg_rs::EepromWordOffset::from_index(2);
    firmware.fail_eeprom_write(interrupted_address);
    let mut new = default_float_out_boy_config_bytes();
    new.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(5.0)
        ));
    });

    assert!(state.store_serialized_config(&new));

    let restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert_eq!(restarted.config, FloatOutBoyConfig::defaults(),);
}

fn assert_interrupted_config_write_fails_safe(successful_writes: usize) {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut old = default_float_out_boy_config_bytes();
    old.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });
    assert!(state.store_serialized_config(&old));
    let old = state.config;

    firmware.fail_eeprom_write_after(successful_writes);
    let mut new = default_float_out_boy_config_bytes();
    new.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(5.0)
        ));
    });
    assert!(state.store_serialized_config(&new));

    let restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    let expected = if successful_writes == 0 {
        old
    } else {
        FloatOutBoyConfig::defaults()
    };
    assert_eq!(restarted.config, expected);
    assert_f32_eq!(state.config.balance().kp().effective_amps_per_degree(), 5.0);
}

#[test]
fn interrupted_config_write_fails_safe_at_every_commit_phase() {
    for successful_writes in [0, 1, 80] {
        assert_interrupted_config_write_fails_safe(successful_writes);
    }
}

#[test]
fn store_serialized_config_persists_for_restart_like_float_out_boy_set_cfg() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });

    assert!(state.store_serialized_config(&bytes));
    let mut persisted = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    assert!(
        firmware
            .with_effects(|effects| effects.eeprom().read_bytes(&mut persisted))
            .is_ok()
    );
    let active_bytes = state.serialized_config();
    assert_eq!(&persisted[..active_bytes.len()], &active_bytes,);
    assert!(
        persisted[active_bytes.len()..]
            .iter()
            .all(|byte| *byte == 0)
    );

    let restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert_f32_eq!(
        restarted.config.balance().kp().effective_amps_per_degree(),
        15.0,
    );
}

#[test]
fn storing_led_config_defers_internal_renderer_replacement_to_the_aux_thread() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = super::FloatOutBoyInternalLedOwner::new();
    let mut bytes = default_float_out_boy_config_bytes();

    assert!(!owner.has_runtime_for_test());
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    assert!(!owner.has_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.0);
    state.finish_internal_led_step(outcome);
    assert!(owner.has_runtime_for_test());

    bytes[232] = crate::leds::FloatOutBoyLedMode::Off.id();
    assert!(state.store_serialized_config(&bytes));
    assert!(owner.has_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(1));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.001);
    state.finish_internal_led_step(outcome);
    assert!(!owner.has_runtime_for_test());
}

#[test]
fn storing_internal_led_config_while_both_footpads_are_pressed_still_sets_up() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let mut owner = super::FloatOutBoyInternalLedOwner::new();
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();

    assert!(state.store_serialized_config(&bytes));
    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.0);
    state.finish_internal_led_step(outcome);
    assert!(owner.has_runtime_for_test());
    assert!(state.internal_leds_operational());
}

#[test]
fn startup_sets_up_internal_leds_after_the_physical_footpad_sample_even_when_both_are_pressed() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut owner = super::FloatOutBoyInternalLedOwner::new();
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    state.config = FloatOutBoyConfig::from_image(&editable_config_from_bytes(&bytes));

    state.configure_loaded_config_on_main_thread();

    assert!(!owner.has_runtime_for_test());

    state.refresh_footpad_runtime_state(
        vescpkg_rs::AdcVoltage::new(vescpkg_rs::Voltage::from_volts(3.0)),
        vescpkg_rs::AdcVoltage::new(vescpkg_rs::Voltage::from_volts(3.0)),
    );
    state.refresh_led_config_runtime_state();

    assert_eq!(
        state.all_data_payloads().footpad().state(),
        crate::FloatOutBoyFootpadState::Both,
    );
    assert!(!owner.has_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());

    let snapshot = state.take_internal_led_step(&owner, vescpkg_rs::SystemInstant::from_ticks(0));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 0.0);
    state.finish_internal_led_step(outcome);

    assert!(owner.has_runtime_for_test());
    assert!(state.internal_leds_operational());
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use super::*;
    use proptest::prelude::*;
    use vescpkg_rs::EepromWord;

    fn proptest_config() -> ProptestConfig {
        ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        }
    }

    proptest! {
        #![proptest_config(proptest_config())]

        #[test]
        fn valid_config_images_round_trip_through_eighty_eeprom_words(
            beeper_enabled in any::<bool>(),
            leds_on in any::<bool>(),
        ) {
            let mut config = FloatOutBoyConfigImage::defaults();
            prop_assert!(config.editor().set(FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD, beeper_enabled));
            prop_assert!(config.editor().set(FloatOutBoyConfigImage::LEDS_ON_FIELD, leds_on));
            let eeprom_bytes = float_out_boy_eeprom_image(&config);
            prop_assert_eq!(eeprom_bytes.len(), 80 * EepromWord::BYTE_LEN);

            let words: [EepromWord; 80] = core::array::from_fn(|index| {
                let offset = index * EepromWord::BYTE_LEN;
                EepromWord::from_le_bytes([
                    eeprom_bytes[offset],
                    eeprom_bytes[offset + 1],
                    eeprom_bytes[offset + 2],
                    eeprom_bytes[offset + 3],
                ])
            });
            let mut decoded_eeprom = [0_u8; FLOAT_OUT_BOY_EEPROM_LEN];
            for (index, word) in words.into_iter().enumerate() {
                let offset = index * EepromWord::BYTE_LEN;
                decoded_eeprom[offset..offset + EepromWord::BYTE_LEN]
                    .copy_from_slice(&word.to_le_bytes());
            }

            prop_assert_eq!(float_out_boy_config_from_eeprom(&decoded_eeprom), Some(config));
            prop_assert_eq!(&decoded_eeprom[..FLOAT_OUT_BOY_CONFIG_LEN], config.as_bytes());
            prop_assert!(decoded_eeprom[FLOAT_OUT_BOY_CONFIG_LEN..].iter().all(|byte| *byte == 0));
        }
    }
}
