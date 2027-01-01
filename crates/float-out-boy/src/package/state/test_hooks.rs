use super::*;
use crate::package::{custom_config, imu_callback, test_support, threads};

impl StartupSignal {
    pub(crate) const fn is_present(&self) -> bool {
        self.0.is_some()
    }
}

impl PartialEq for StartupSignal {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl FloatOutBoyShared {
    /// Construct shared package state around an existing `FloatOutBoyPackageState`.
    #[must_use]
    pub(crate) fn from_state_for_test(state: FloatOutBoyPackageState) -> Self {
        Self::from_state_with_perms_for_test(state).0
    }

    /// Construct shared package state and return paired IMU channel permissions.
    #[must_use]
    pub(in crate::package) fn from_state_with_imu_perms_for_test(
        state: FloatOutBoyPackageState,
    ) -> (Self, imu_callback::ImuChannelPerms) {
        let (shared, imu_perms, _app_perms, _tokens) = Self::from_state_with_perms_for_test(state);
        (shared, imu_perms)
    }

    /// Construct shared package state and return all paired permissions and tokens.
    #[must_use]
    pub(in crate::package) fn from_state_with_perms_for_test(
        mut state: FloatOutBoyPackageState,
    ) -> (
        Self,
        imu_callback::ImuChannelPerms,
        AppDataChannelPerms,
        FloatOutBoyStartTokens,
    ) {
        let cfg_payload = state.main_to_imu_cfg_payload();
        let (main_to_imu_cfg, cfg_tx) = vescpkg_rs::Seqlock::new_pair(cfg_payload);
        state.imu_cfg_ver = main_to_imu_cfg.version();
        let (main_to_imu_events, events_tx) = vescpkg_rs::Seqlock::new_pair(state.imu_events);
        state.imu_events_ver = main_to_imu_events.version();
        let fast = state.main_to_imu_fast();
        let ride = state.ride_telemetry_snapshot();
        let mut raw = [0_u8; FLOAT_OUT_BOY_CONFIG_LEN];
        state.config.encode_into_bytes(&mut raw);
        let mut cfg_words =
            vescpkg_rs::PackedWords::<{ custom_config::CONFIG_SEQLOCK_WORDS }>::ZERO;
        cfg_words.pack_from(&raw);

        let (main_to_imu, mut main_tx) = vescpkg_rs::Seqlock::new_pair(fast);
        let (imu_to_main, imu_tx) =
            vescpkg_rs::Seqlock::new_pair(imu_callback::ImuToMainTelemetry::default());
        let (ride_telemetry, _) = vescpkg_rs::Seqlock::new_pair(ride);
        let (active_config, _) = vescpkg_rs::Seqlock::new_pair(cfg_words);
        let (alerts_history, _) = vescpkg_rs::Seqlock::new_pair(state.alert_tracker);
        let (main_to_aux, _) = vescpkg_rs::Seqlock::new_pair(threads::AuxLedState::default());

        main_to_imu.write_ref(&mut main_tx, &fast);
        ride_telemetry.write_ref(&mut main_tx, &ride);
        active_config.write_ref(&mut main_tx, &cfg_words);

        let (aux_events, aux_event_tx, _aux_event_rx) = vescpkg_rs::SpscQueue::new_parts();
        let (main_cmd_queue, main_cmd_tx, main_cmd_rx) = vescpkg_rs::SpscQueue::new_parts();
        let (recorder_queue, recorder_tx, recorder_rx) = vescpkg_rs::SpscQueue::new_parts();
        let runtime_flags = vescpkg_rs::AtomicPacked::new(state.runtime_flags_snapshot());
        let lcm_sync = vescpkg_rs::AtomicPacked::new(
            state
                .pending_lcm
                .take()
                .unwrap_or_else(|| state.lcm_sync_snapshot()),
        );
        let (main_state, main_state_perm) = vescpkg_rs::OwnerCell::new_pair(state);
        let (aux_leds, leds_perm) =
            vescpkg_rs::OwnerCell::new_pair(FloatOutBoyInternalLedOwner::default());
        let shared = Self {
            main_state,
            aux_leds,
            led_dma: new_internal_led_dma_storage(),
            startup_signal: StartupSignal::try_new(),
            data_recorder: vescpkg_rs::PackageMutex::new(
                data_recorder::default_data_recorder_domain(recorder_rx),
            ),
            main_to_imu,
            main_to_imu_cfg,
            main_to_imu_events,
            imu_to_main,
            ride_telemetry,
            active_config,
            pending_config: super::super::custom_config::PendingConfigMailbox::new_for_test(),
            alerts_history,
            bms_sample: vescpkg_rs::ConfigMailbox::new(BmsSample::default()),
            aux_motor_config: vescpkg_rs::sync::LatestValue::default(),
            aux_events,
            main_to_aux,
            pending_tune: vescpkg_rs::ConfigMailbox::new(vescpkg_rs::PackedWords::ZERO),
            main_cmd_queue,
            recorder_queue,
            runtime_flags,
            lcm_sync,
            recorder_status: vescpkg_rs::AtomicPacked::new(
                super::data_recorder::RecorderStatus::IDLE,
            ),
            recorder_capture_active: core::sync::atomic::AtomicBool::new(false),
            recorder_reset_phase: core::sync::atomic::AtomicBool::new(false),
        };
        let tokens = FloatOutBoyStartTokens {
            main_seed: MainWorkerSeed {
                test_tune_order: 0,
                main_state: main_state_perm,
                tx: MainPublishPerms {
                    tx: main_tx,
                    cfg_tx,
                    events_tx,
                    rx: main_cmd_rx,
                },
            },
            aux_seed: AuxWorkerSeed {
                aux_event_tx,
                leds_perm,
            },
        };
        (
            shared,
            imu_callback::ImuChannelPerms {
                imu_tx,
                recorder_tx,
            },
            AppDataChannelPerms { main_cmd_tx },
            tokens,
        )
    }

    /// Borrow `main_state` immutably in host tests without a production state mutex.
    pub(crate) fn with_state<R>(&self, f: impl FnOnce(&FloatOutBoyPackageState) -> R) -> R {
        let mut seed = test_support::dummy_start_tokens().main_seed;
        self.main_state
            .with_mut(&mut seed.main_state, |state| f(state))
            .expect("test main_state borrow must not reenter")
    }

    /// Borrow `main_state` mutably in host tests and publish all lock-free snapshots.
    pub(crate) fn with_state_mut<R>(&self, f: impl FnOnce(&mut FloatOutBoyPackageState) -> R) -> R {
        let mut seed = test_support::dummy_start_tokens().main_seed;
        self.main_state
            .with_mut(&mut seed.main_state, |state| {
                let out = f(state);
                let prev_dirty = state.active_config_dirty;
                let prev_alerts_dirty = state.alerts_dirty;
                let prev_published = state.main_to_aux_publish;
                state.active_config_dirty = true;
                state.alerts_dirty = true;
                self.publish_initial(state, &mut seed.tx);
                self.publish_main_to_aux(state, &mut seed.tx.tx);
                state.active_config_dirty = prev_dirty;
                state.alerts_dirty = prev_alerts_dirty;
                state.main_to_aux_publish = prev_published;
                out
            })
            .expect("test main_state borrow must not reenter")
    }

    pub(crate) fn sync_imu_into_state(&self) {
        self.with_imu_sample(|sample| {
            self.with_state_mut(|state| state.ingest_imu_telemetry(sample));
        });
    }
}

impl Default for FloatOutBoyPackageState {
    fn default() -> Self {
        Self::default_test_value()
    }
}

impl FloatOutBoyPackageState {
    pub(super) fn default_test_value() -> Self {
        use vescpkg_rs::pin_init::PtrPinWith;
        *core::pin::Pin::into_inner(
            Box::pin_with(Self::init_in_place(Angle::ZERO)).expect("infallible initializer"),
        )
    }

    /// Build app-data state from the current all-data payload snapshot.
    #[must_use]
    pub(crate) fn new(all_data_payloads: RideData) -> Self {
        Self {
            runtime_board_setpoint: all_data_payloads.setpoints().board(),
            all_data_payloads,
            last_idle_ticks: SystemInstant::default(),
            ..Self::default()
        }
    }

    /// Build startup state and apply the config persisted by firmware.
    ///
    /// Upstream `data_init` reads EEPROM and falls back to generated defaults
    /// at `third_party/float-out-boy/src/main.c:1160-1185`.
    pub(in crate::package) fn from_persisted_config(all_data_payloads: RideData) -> Self {
        let mut state = Self::new(all_data_payloads);
        let now = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            effects.firmware().clock().now()
        });
        state.load_persisted_config_on_main_thread(now);
        state.configure_loaded_config_on_main_thread();
        state
    }

    pub(in crate::package) fn seed_startup_config(&mut self, bytes: &[u8]) {
        if self.config.parse_into_staging(bytes).is_some() {
            self.finalize_startup_config();
        } else {
            self.startup = StartupConfig::Unloaded;
            self.config.reset_to_defaults_in_place();
            self.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
            self.active_config_dirty = true;
        }
    }

    pub(in crate::package) fn main_to_imu_control(&self) -> imu_callback::MainToImuControl {
        imu_callback::MainToImuControl {
            fast: self.main_to_imu_fast(),
            cfg: self.main_to_imu_cfg_payload(),
            events: self.imu_events,
        }
    }

    pub(in crate::package) fn set_run_state_for_test(&mut self, run: FloatOutBoyRunState) {
        self.all_data_payloads
            .set_ride_state(self.all_data_payloads.ride_state().with_run_state(run));
    }

    pub(in crate::package) fn park_persistence_for_test(&mut self, now: SystemInstant) -> bool {
        self.parked_persistence.save_ready() && self.config_can_persist_now(now, false)
    }

    pub(in crate::package) fn recorder_sample_frame_for_test(
        &self,
        timestamp: SystemInstant,
    ) -> RecorderSampleFrame {
        RecorderSampleFrame::for_test(
            timestamp,
            &imu_callback::ImuToMainTelemetry {
                balance_current: self.all_data_payloads.balance_current(),
                balance_pitch: self.all_data_payloads.balance_pitch(),
                pitch: self.all_data_payloads.pitch(),
                imu_elapsed: self.test_imu.imu_frequency.elapsed(),
                imu_frequency: self.test_imu.imu_frequency.frequency(),
                latency_excess_ms: self.test_imu.latency_tracker.excess_ms(),
                ..Default::default()
            },
        )
    }

    pub(crate) fn bms_sample_for_test(&self) -> BmsSample {
        self.bms.sample()
    }

    pub(crate) fn bms_faults_for_test(&self) -> vescpkg_rs::BmsFaults {
        self.bms.faults()
    }

    #[must_use]
    pub(crate) const fn all_data_payloads(&self) -> RideData {
        self.all_data_payloads
    }

    pub(in crate::package) const fn remote_input_for_test(&self) -> SignedRatio {
        self.remote_control.input()
    }

    pub(in crate::package) fn remote_move_target_for_test(&self) -> Option<vescpkg_rs::Speed> {
        self.remote_control.move_target_for_test()
    }

    /// Apply motor control for the current run state.
    pub fn apply_motor_control(
        &mut self,
        motor: FirmwareMotorOutput,
        run_state: FloatOutBoyRunState,
        system_time_ticks: SystemInstant,
        requested_current: Option<MotorCurrent>,
    ) -> bool {
        let config = self.config.motor_control();
        let applied = self.test_imu.motor_control.apply(
            motor,
            run_state,
            self.motor_kinematics.motion.smoothed_abs_erpm(),
            system_time_ticks,
            (config.parking_brake_mode(), config.brake_current()),
            requested_current,
        );
        self.idle_brake
            .set_brake_timer_ticks(self.test_imu.motor_control.brake_timer_ticks());
        applied
    }

    pub(in crate::package) fn handle_imu_callback_sample(
        &mut self,
        sample: ImuReadSample,
        imu_ready: bool,
        attitude: (Angle, Angle),
        sampled_at: vescpkg_rs::HighResInstant,
        clock: vescpkg_rs::FirmwareClock,
        motor: FirmwareMotorOutput,
    ) {
        let control = self.main_to_imu_control();
        self.test_imu.apply_control(&control);
        if let Some(accepted) = self.test_imu.handle_callback_sample(
            sample,
            imu_ready,
            attitude,
            sampled_at,
            (clock, motor),
        ) {
            self.ingest_imu_telemetry(accepted.published_for_test());
        }
    }

    pub(crate) fn handle_imu_control_sample(
        &mut self,
        sample: ImuReadSample,
        imu: &impl Imu,
        motor: FirmwareMotorOutput,
        now: SystemInstant,
    ) {
        self.handle_imu_control_sample_with_inputs(sample, imu.pitch(), imu.roll(), motor, now);
    }

    pub(in crate::package) fn handle_imu_control_sample_with_inputs(
        &mut self,
        sample: ImuReadSample,
        imu_pitch: Angle,
        imu_roll: Angle,
        motor: FirmwareMotorOutput,
        now: SystemInstant,
    ) {
        let control = self.main_to_imu_control();
        self.test_imu.apply_control(&control);
        let frame = self
            .test_imu
            .run_control_sample_cached(sample, imu_pitch, imu_roll, motor, now);
        if let Some(sample) = frame.published() {
            self.ingest_imu_telemetry(sample);
        }
    }

    pub(in crate::package) fn test_imu_core_for_test(&self) -> imu_callback::ImuCore {
        self.test_imu.clone()
    }

    pub(in crate::package) fn set_test_imu_core_for_test(&mut self, core: imu_callback::ImuCore) {
        self.test_imu = core;
    }

    pub(crate) fn set_balance_filter_for_test(
        &mut self,
        balance_filter: crate::balance::BalanceFilter,
    ) {
        self.all_data_payloads.balance_pitch = balance_filter.pitch();
        self.test_imu.balance_filter = balance_filter;
    }

    pub(crate) const fn configured_mahony_gains_for_test(
        &self,
    ) -> (vescpkg_rs::MahonyPitchGain, vescpkg_rs::MahonyRollGain) {
        self.test_imu.balance_filter.configured_gains()
    }

    pub(crate) fn lcm_hardware_mode_for_test(&self) -> crate::leds::FloatOutBoyLedMode {
        self.config.hardware_led_mode()
    }

    pub(in crate::package) fn initialize_time_epochs(&mut self, now: SystemInstant) {
        self.engage_ticks = now;
        self.idle_voltage = BatteryVoltage::default();
        self.last_idle_ticks = now;
        self.initialize_shared_time_epochs(now);
    }

    pub(super) fn apply_config_runtime_state(&mut self) {
        self.bms.configure(self.config.bms().monitoring_config());
        config_storage::apply_beeper_and_disabled(self);
    }

    // Keep the large configuration copy out of the per-frame ARM path.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn effective_led_effects(&self) -> Option<crate::leds::FloatOutBoyLedsConfig> {
        let mut config = self.config.led_effects()?;
        let status = self.led_runtime_status();
        config.on = status.enabled;
        config.headlights_on = status.headlights_enabled;
        Some(config)
    }

    pub(in crate::package) fn refresh_runtime_state(
        &mut self,
        telemetry: FirmwareMotorTelemetry,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) {
        self.apply_config_runtime_state();
        self.refresh_motor_runtime_state(telemetry);
        self.update_alert_tracker(telemetry.firmware_fault(), system_time_ticks);
        let _ = self.refresh_imu_runtime_state(telemetry, imu, system_time_ticks);
    }

    pub(in crate::package) fn refresh_main_loop_runtime_state(
        &mut self,
        telemetry: FirmwareMotorTelemetry,
        imu: &impl Imu,
        motor: FirmwareMotorOutput,
        footpad_adc1: AdcVoltage,
        footpad_adc2: AdcVoltage,
        system_time_ticks: SystemInstant,
    ) -> Option<RestoreKind> {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let effects = self.refresh_main_loop_runtime_state_elapsed(
            &MainSample {
                telemetry: motor_runtime::snapshot_motor_runtime(telemetry),
                footpads: (footpad_adc1, footpad_adc2),
                elapsed: crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
            },
            imu,
            motor,
            system_time_ticks,
        );
        if let Some(command) = effects.audio {
            vescpkg_rs::test_support::with_firmware_effects(|effects| {
                command.apply(effects.firmware().audio());
            });
        }
        effects.restore
    }

    pub(in crate::package) fn refresh_motor_runtime_state(
        &mut self,
        telemetry: FirmwareMotorTelemetry,
    ) {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        self.refresh_motor_runtime_state_elapsed(
            &snapshot,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        );
    }

    pub(in crate::package) fn refresh_motor_runtime_state_elapsed(
        &mut self,
        telemetry: &MotorRuntimeSnapshot,
        elapsed: VescSeconds,
    ) {
        self.configure_main_filters_if_needed();
        motor_runtime::refresh(self, telemetry, elapsed);
    }

    pub(super) fn refresh_imu_runtime_state(
        &mut self,
        telemetry: FirmwareMotorTelemetry,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) -> bool {
        let snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        ride_transition::refresh(
            self,
            &snapshot,
            &ImuRuntimeSnapshot::sample(imu, self.all_data_payloads.ride_state().run_state()),
            system_time_ticks,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
        .0
        .is_some()
    }

    // Test-only 1-line forwarders retained for unowned test files.
    pub(crate) fn tick_beeper(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick()
    }

    pub(crate) fn take_beeper_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.take_level()
    }

    pub(crate) fn alert_beeper(&mut self, alert: FloatOutBoyBeeperAlert) {
        self.beeper.alert(alert);
    }

    pub(crate) const fn bms_enabled(&self) -> bool {
        self.bms.enabled()
    }

    pub(crate) fn refresh_bms_runtime_state(&mut self, system_time_ticks: SystemInstant) {
        self.bms.refresh(system_time_ticks);
    }

    pub(in crate::package) fn record_imu_timeout_for_test(&mut self, now: SystemInstant) {
        self.alert_tracker
            .record_alert(alerts::IMU_TIMEOUT_ALERT_ID, true, now);
    }

    pub(crate) fn initialize_imu_timeout(&mut self, now: SystemInstant) {
        self.imu_timeout.init(now);
    }

    pub(in crate::package) fn refresh_idle_epoch(&mut self, now: SystemInstant) {
        self.idle_ticks = now;
    }

    pub(super) fn refresh_led_config_runtime_state(&mut self) {
        config_storage::refresh_leds(self);
    }

    pub(in crate::package) fn refresh_aux_motor_config(&mut self, config: MotorConfigSnapshot) {
        self.motor_config = config;
    }

    pub(crate) fn refresh_motor_config_runtime_state(
        &mut self,
        telemetry: FirmwareMotorTelemetry,
        settings: vescpkg_rs::FirmwareSettings,
    ) {
        motor_runtime::refresh_config(self, telemetry, settings);
    }

    pub(crate) fn refresh_footpad_runtime_state(&mut self, adc1: AdcVoltage, adc2: AdcVoltage) {
        footpad_runtime::refresh(self, adc1, adc2);
    }
}

#[test]
fn imu_recovery_requires_a_fresh_check_and_grace_after_the_last_timeout() {
    let mut tracker = ImuTimeoutTracker::default();
    let at = SystemInstant::from_ticks;
    assert!(tracker.data_settled(at(0)));
    tracker.init(at(100));
    assert!(!tracker.check(at(1_100)));
    assert!(tracker.check(at(1_101)));
    assert!(tracker.check(at(2_000)));
    tracker.record_sample(at(4_000));
    assert!(!tracker.check(at(4_000)));
    assert!(!tracker.data_settled(at(4_000)));
    assert!(tracker.data_settled(at(4_001)));

    assert!(tracker.check(at(5_001)));
    tracker.record_sample(at(7_002));
    assert!(!tracker.data_settled(at(7_002)));
    assert!(!tracker.check(at(7_002)));
    assert!(matches!(tracker, ImuTimeoutTracker::Settled { .. }));
    assert!(tracker.data_settled(at(7_002)));
    // Once settled, wrapping the 32-bit tick counter cannot reopen grace.
    assert!(tracker.data_settled(at(7_002_u32.wrapping_add(u32::MAX / 2 + 1))));

    let mut from_disabled = ImuTimeoutTracker::default();
    from_disabled.record_sample(at(5_000));
    assert!(matches!(
        from_disabled,
        ImuTimeoutTracker::Grace {
            last_sample,
            grace_start,
        } if last_sample == at(5_000) && grace_start == at(5_000)
    ));
    assert!(!from_disabled.data_settled(at(5_000)));
}

mod fault_timer_tests {
    use super::{FaultTimers, FloatOutBoyStopCondition, SystemInstant};

    #[test]
    fn fault_timers_reset_all_on_engage_and_gate_dirty_landing_window() {
        let mut timers = FaultTimers::default();
        let engage_at = SystemInstant::from_ticks(20_000);
        timers.reset_on_engage(engage_at);
        assert_eq!(timers.switch, engage_at);
        assert_eq!(timers.switch_half, engage_at);
        assert_eq!(timers.angle_pitch, engage_at);
        assert_eq!(timers.angle_roll, engage_at);

        let darkride_stop = SystemInstant::from_ticks(30_000);
        timers.record_stop(
            darkride_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            true,
        );
        assert_eq!(timers.angle_pitch, engage_at);

        let upright_stop = SystemInstant::from_ticks(40_000);
        timers.record_stop(
            upright_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            false,
        );
        assert_eq!(timers.angle_pitch, upright_stop);
        assert!(timers.dirty_landing_window_open(
            SystemInstant::from_ticks(50_000),
            FloatOutBoyStopCondition::SwitchFull,
        ));
        assert!(!timers.dirty_landing_window_open(
            SystemInstant::from_ticks(50_001),
            FloatOutBoyStopCondition::SwitchFull,
        ));
    }
}
