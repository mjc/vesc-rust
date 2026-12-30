//! Float Out Boy runtime-thread startup helpers.
//!
//! Source oracle: Float Out Boy v1.2.1 `third_party/float-out-boy/src/main.c:2439-2449`
//! spawns the main and aux threads after loader metadata setup and before the registration tail.

use super::FloatOutBoyShared;
use super::callbacks::{
    MainCmdConsTag, MainCommand, RT_TUNE_FULL_MAX_LEN, TuneCommand, unpack_rt_tune_full,
};
use super::custom_config::{config_words_generation, is_newer_generation, unpack_config_words};
use super::state::{
    AuxWorkerSeed, ControllerInputSnapshot, ControllerInputSource, FloatOutBoyHapticAudioCommand,
    FloatOutBoyPackageState, FloatOutBoyStartTokens, InternalLedFrameSnapshot,
    InternalLedStepSnapshot, LedCommand, MainLoopLocalState, MainWorkerSeed, MotorConfigSnapshot,
    snapshot_motor_config, snapshot_motor_runtime,
};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfigImage};
use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedTravelDirection, FloatOutBoyLedsConfig,
};
use crate::protocol::FloatOutBoyRunState;
use core::time::Duration;
use vescpkg_rs::{
    AdcVoltage, AnalogPin, ConsumerPerm, DigitalPin, Firmware, FirmwareEffects, FirmwareThreads,
    FixedRateLoopTiming, MotorTelemetry, OdometerMeters, SampleRate, SystemInstant, ThreadPriority,
    VescSeconds,
};

/// Zero-sized capability tag for the `Aux` -> `Main` event queue producer.
pub(in crate::package) struct AuxEventProdTag;

/// Zero-sized capability tag for the `Aux` -> `Main` event queue consumer.
pub(in crate::package) struct AuxEventConsTag;

/// Zero-sized capability tag for the `Main` -> `Aux` LED control seqlock.
pub(in crate::package) struct MainToAuxTag;

/// Discrete event pushed from `FloatOutBoyAuxWorker` to `FloatOutBoyMainWorker`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum AuxEvent {
    MotorConfig(MotorConfigSnapshot),
    ImuRate {
        rate: SampleRate,
        at: SystemInstant,
    },
    LedHardware {
        operational: bool,
        uses_b6: bool,
        retry_refresh: bool,
        confirmation_ticks: Option<u32>,
    },
}

/// Compact coalescing LED command and saturation state published from `Main` to `Aux`.
///
/// Full LED hardware/effects configurations are read directly from `active_config`,
/// runtime enable/headlights overrides from `runtime_flags`, and ride frame inputs
/// from `ride_telemetry`.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct AuxLedState {
    pub(in crate::package) replace_seq: u32,
    pub(in crate::package) replace_open: bool,
    pub(in crate::package) effects_seq: u32,
    pub(in crate::package) confirmation_seq: u32,
    pub(in crate::package) confirmation_ticks: u32,
    pub(in crate::package) motor_saturation: f32,
    pub(in crate::package) battery_saturation: f32,
}

// C map: `LEDS_REFRESH_RATE` is `30` at `third_party/float-out-boy/src/leds.h:26`;
// `aux_thd` sleeps `1e6 / LEDS_REFRESH_RATE` at `third_party/float-out-boy/src/main.c:1155`.
const FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ: u32 = 30;
const FLOAT_OUT_BOY_AUX_LOOP_TIME_US: u32 = 1_000_000 / FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ;

const MAIN_WORKER_WORKING_AREA_BYTES: usize = 3_584;
const AUX_WORKER_WORKING_AREA_BYTES: usize = 3_072;
const BACKUP_DISTANCE_METERS: u64 = 200;
const BACKUP_RETRY_COOLDOWN: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_secs(5);
const AUX_MOTOR_CONFIG_REFRESH_INTERVAL: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(500);
const AUX_STARTUP_WAIT_TIMEOUT: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(20);
const MAIN_FREQ_CHECK_DIVIDER: u8 = 16;

pub(in crate::package) fn aux_motor_config_refresh_due(
    last_refresh: SystemInstant,
    now: SystemInstant,
) -> bool {
    now.wrapping_duration_since(last_refresh) > AUX_MOTOR_CONFIG_REFRESH_INTERVAL
}

fn take_beeper_output(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    alert_level: Option<FloatOutBoyBeeperLevel>,
) -> Option<FloatOutBoyBeeperLevel> {
    let level = state.take_beeper_level().or(alert_level);
    let configure = state.take_beeper_configuration_request(local);
    if !local.beeper_pin_configured() {
        return None;
    }
    level.or(configure.then_some(FloatOutBoyBeeperLevel::Low))
}

/// Prepare the source-backed auxiliary LED snapshot for one worker iteration.
///
/// `aux_thd` renders LEDs, conditionally stores the backup, then refreshes motor
/// configuration after a strict half-second interval at
/// `third_party/float-out-boy/src/main.c:1131-1155`.
#[cfg(test)]
pub(crate) fn prepare_float_out_boy_aux_thread_tick(
    state: &mut FloatOutBoyPackageState,
    owner: &super::state::FloatOutBoyInternalLedOwner,
    system_time_ticks: SystemInstant,
) -> (
    super::state::InternalLedStepSnapshot,
    Option<vescpkg_rs::SampleRate>,
) {
    let sample_rate = state.check_frequency_tracking(state.is_running(), system_time_ticks);
    (
        state.take_internal_led_step(owner, system_time_ticks),
        sample_rate,
    )
}

/// Start Float Out Boy runtime threads from loader-owned package state.
///
/// Upstream performs this between loader metadata setup
/// (third_party/float-out-boy/src/main.c:2431-2432) and callback registration
/// (third_party/float-out-boy/src/main.c:2455-2459).
fn initialize_float_out_boy_runtime_state(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
    orientation: vescpkg_rs::ImuOrientation,
) {
    state.refresh_motor_config_runtime_state(telemetry, settings);
    state.initialize_balance_filter(orientation);
}

fn read_float_out_boy_footpads(gpio: vescpkg_rs::Gpio) -> (AdcVoltage, AdcVoltage) {
    let zero = AdcVoltage::new(vescpkg_rs::Voltage::ZERO);
    let sample = |pin| gpio.sample_analog(pin).ok().flatten().unwrap_or(zero);
    (sample(AnalogPin::ADC1), sample(AnalogPin::ADC2))
}

#[cfg(test)]
fn dummy_start_tokens_for_host_spawn() -> FloatOutBoyStartTokens {
    FloatOutBoyStartTokens {
        main_seed: MainWorkerSeed {
            main_state: vescpkg_rs::OwnerCell::<(), super::state::MainStateTag>::new_pair(()).1,
            tx: super::state::MainPublishPerms {
                main_to_imu_tx:
                    vescpkg_rs::Seqlock::<u32, super::imu_callback::MainToImuTag>::new_pair(0).1,
                main_to_imu_cfg_tx:
                    vescpkg_rs::Seqlock::<u32, super::imu_callback::MainToImuCfgTag>::new_pair(0).1,
                main_to_imu_events_tx: vescpkg_rs::Seqlock::<
                    u32,
                    super::imu_callback::MainToImuEventsTag,
                >::new_pair(0)
                .1,
                ride_telemetry_tx: vescpkg_rs::Seqlock::<
                    u32,
                    super::state::packet_response::RideTelemetryTag,
                >::new_pair(0)
                .1,
                active_config_tx:
                    vescpkg_rs::Seqlock::<u32, super::custom_config::ActiveConfigTag>::new_pair(0).1,
                alerts_history_tx:
                    vescpkg_rs::Seqlock::<u32, super::state::alerts::AlertsHistoryTag>::new_pair(0)
                        .1,
                main_to_aux_tx: vescpkg_rs::Seqlock::<u32, MainToAuxTag>::new_pair(0).1,
                main_cmd_rx: vescpkg_rs::SpscQueue::<
                    u8,
                    1,
                    super::callbacks::MainCmdProdTag,
                    super::callbacks::MainCmdConsTag,
                >::new_parts()
                .2,
                aux_event_rx:
                    vescpkg_rs::SpscQueue::<u8, 1, AuxEventProdTag, AuxEventConsTag>::new_parts().2,
            },
        },
        aux_seed: AuxWorkerSeed {
            aux_event_tx:
                vescpkg_rs::SpscQueue::<u8, 1, AuxEventProdTag, AuxEventConsTag>::new_parts().1,
        },
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn spawn_float_out_boy_threads(
    ctx: &mut vescpkg_rs::PackageStartContext<'_, crate::FloatOutBoyPackage>,
    mut tokens: FloatOutBoyStartTokens,
) -> Result<(), vescpkg_rs::PackageStartError> {
    let firmware = ctx.firmware();
    let telemetry = firmware.telemetry();
    let settings = firmware.settings();
    let orientation = firmware.imu().orientation();
    let shared = ctx.shared();
    let _ = shared
        .main_state
        .with_mut(&mut tokens.main_seed.main_state, |state| {
            initialize_float_out_boy_runtime_state(state, &telemetry, settings, orientation);
            shared.publish_pre_worker_snapshots(state, &mut tokens.main_seed.tx);
        });
    #[cfg(test)]
    let (main_seed, aux_seed) = {
        shared.stage_test_seeds(tokens);
        let dummy = dummy_start_tokens_for_host_spawn();
        (dummy.main_seed, dummy.aux_seed)
    };
    #[cfg(not(test))]
    let (main_seed, aux_seed) = (tokens.main_seed, tokens.aux_seed);
    ctx.spawn_worker::<FloatOutBoyMainWorker, MAIN_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB main"),
        main_seed,
    )?;
    ctx.spawn_worker::<FloatOutBoyAuxWorker, AUX_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB aux"),
        aux_seed,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_pending_config_raw(
    shared: &FloatOutBoyShared,
    raw: &mut [u8; FLOAT_OUT_BOY_CONFIG_LEN],
) -> Option<u32> {
    let mut generation = 0_u32;
    shared.pending_config.read_with(|words| {
        generation = config_words_generation(words);
        let _ = unpack_config_words(words, raw);
    })?;
    Some(generation)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_pending_config_mailbox(
    shared: &FloatOutBoyShared,
    state: &mut FloatOutBoyPackageState,
    now: SystemInstant,
) {
    let seq = shared.pending_config.sequence();
    if seq == 0 || seq & 1 != 0 || seq == state.last_pending_config_seq() {
        return;
    }
    let Some(generation) = read_pending_config_raw(shared, state.pending_config_scratch_mut())
    else {
        return;
    };
    if !is_newer_generation(generation, state.last_applied_pending_config_gen()) {
        state.pending_config_scratch_mut().fill(0);
        state.record_pending_config_seq(seq);
        return;
    }
    state.record_pending_config_seen(seq, generation);
    state.apply_pending_config_scratch(now);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_bms_sample_mailbox(shared: &FloatOutBoyShared, state: &mut FloatOutBoyPackageState) {
    let seq = shared.bms_sample.sequence();
    if seq == 0 || seq & 1 != 0 || seq == state.last_bms_sample_seq() {
        return;
    }
    let Some(mailbox) = shared.bms_sample.read() else {
        return;
    };
    state.record_bms_sample_seq(seq);
    state.record_bms_sample(mailbox.sample);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_aux_events_queue(
    shared: &FloatOutBoyShared,
    aux_event_rx: &mut ConsumerPerm<AuxEventConsTag>,
    state: &mut FloatOutBoyPackageState,
) {
    while let Some(event) = shared.aux_events.pop(aux_event_rx) {
        state.ingest_aux_event(event);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_rt_tune_full_mailbox(
    shared: &FloatOutBoyShared,
    state: &mut FloatOutBoyPackageState,
    now: SystemInstant,
) {
    let mut payload = [0_u8; RT_TUNE_FULL_MAX_LEN];
    let Some((generation, len)) = shared
        .rt_tune_full
        .read_with(|words| unpack_rt_tune_full(words, &mut payload))
    else {
        return;
    };
    if !is_newer_generation(generation, state.last_rt_tune_full_gen()) {
        return;
    }
    state.record_rt_tune_full_gen(generation);
    if let Some(slice) = payload.get(..len) {
        let _ = state.apply_tune_config(TuneCommand::Runtime, slice, now);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_main_cmd_queue(
    shared: &FloatOutBoyShared,
    main_cmd_rx: &mut ConsumerPerm<MainCmdConsTag>,
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    let mut wrote_flash = false;
    while let Some(cmd) = shared.main_cmd_queue.pop(main_cmd_rx) {
        match cmd {
            MainCommand::CfgSave => {
                state.request_active_config_persistence();
                wrote_flash |=
                    state.flush_parked_config_persistence(io, now, false, should_terminate);
            }
            MainCommand::CfgRestore => {
                state.queue_config_restore(super::state::RestoreKind::Settings);
            }
            MainCommand::Lock { disabled } => {
                state.queue_config_restore(super::state::RestoreKind::Lock(disabled));
            }
            MainCommand::Handtest { arg } => {
                if let super::state::ModeCommandOutcome::Restore(kind) =
                    state.prepare_handtest_command(&[arg])
                {
                    state.queue_config_restore(kind);
                }
            }
            MainCommand::Flywheel { .. } => {
                if let Some(payload) = cmd.payload_slice()
                    && let super::state::ModeCommandOutcome::Restore(kind) =
                        state.prepare_flywheel_command(payload)
                {
                    state.queue_config_restore(kind);
                }
            }
            MainCommand::TuneDefaults => {
                let _ = state.apply_tune_config(TuneCommand::Defaults, &[], now);
            }
            MainCommand::RtTune { .. } => {
                if let Some(payload) = cmd.payload_slice() {
                    let _ = state.apply_tune_config(TuneCommand::Runtime, payload, now);
                }
            }
            MainCommand::RtTuneFull => apply_rt_tune_full_mailbox(shared, state, now),
            MainCommand::TuneTilt { .. } => {
                if let Some(payload) = cmd.payload_slice() {
                    let _ = state.apply_tune_config(TuneCommand::Tilt, payload, now);
                }
            }
            MainCommand::TuneOther { .. } => {
                if let Some(payload) = cmd.payload_slice() {
                    let _ = state.apply_tune_config(TuneCommand::Other, payload, now);
                }
            }
            MainCommand::Booster { payload } => {
                let _ = state.apply_tune_config(TuneCommand::Booster, &payload, now);
            }
            MainCommand::ChargingState { .. } => {
                if let Some(payload) = cmd.payload_slice() {
                    let _ = state.handle_charging_state_command(now, payload);
                }
            }
            MainCommand::Remote { .. } => {
                if let Some(payload) = cmd.payload_slice() {
                    let _ = state.handle_remote_command(now, payload);
                }
            }
            MainCommand::AlertsClearFatal => state.handle_alerts_control(&[1]),
            MainCommand::LightsControl { mask, value, seq } => {
                let _ = state.apply_lights_control_command(mask, value, seq);
            }
        }
    }
    wrote_flash
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn drain_main_inputs(
    shared: &FloatOutBoyShared,
    main_cmd_rx: &mut ConsumerPerm<MainCmdConsTag>,
    aux_event_rx: &mut ConsumerPerm<AuxEventConsTag>,
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    drain_pending_config_mailbox(shared, state, now);
    drain_bms_sample_mailbox(shared, state);
    drain_aux_events_queue(shared, aux_event_rx, state);
    drain_main_cmd_queue(shared, main_cmd_rx, state, io, now, should_terminate)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn execute_pending_persistence(
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    if let Some(kind) = state.take_queued_config_restore()
        && state.execute_queued_config_restore(io, kind, now, should_terminate)
    {
        return true;
    }
    state.flush_parked_config_persistence(io, now, true, should_terminate)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn log_backup_store_failed(effects: &FirmwareEffects) {
    let mut log = vescpkg_rs::FirmwareLog::<16>::new();
    log.write_bytes(b"backup fail");
    let _ = log.flush(effects);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn maybe_store_odometer_backup(
    state: &FloatOutBoyPackageState,
    io: &mut FirmwareEffects,
    firmware: Firmware,
    now: SystemInstant,
    should_terminate: bool,
    backup_odometer: &mut OdometerMeters,
    backup_failed_at: &mut Option<SystemInstant>,
) {
    let current_odometer = firmware.telemetry().odometer();
    if current_odometer.as_meters() < backup_odometer.as_meters() {
        *backup_odometer = current_odometer;
        return;
    }
    let distance_exceeded = current_odometer
        .as_meters()
        .saturating_sub(backup_odometer.as_meters())
        > BACKUP_DISTANCE_METERS;
    let cooldown_elapsed = backup_failed_at
        .is_none_or(|failed_at| now.wrapping_duration_since(failed_at) > BACKUP_RETRY_COOLDOWN);
    if distance_exceeded && cooldown_elapsed && state.can_store_backup_now(now, should_terminate) {
        if io.inputs().store_backup().is_ok() {
            *backup_odometer = firmware.telemetry().odometer();
            *backup_failed_at = None;
        } else {
            *backup_failed_at = Some(now);
            log_backup_store_failed(io);
        }
    }
}

pub(super) fn prepare_main_thread_state_tick(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    firmware: Firmware,
    input: ControllerInputSnapshot,
    sample: &super::state::MainSample,
) -> (
    Option<FloatOutBoyBeeperLevel>,
    Option<FloatOutBoyHapticAudioCommand>,
    Option<super::state::DataRecorderTrigger>,
    Option<vescpkg_rs::SampleRate>,
) {
    // A callback can commit during sampling. Read time under exclusive ownership
    // so that callback cannot appear to be in the future.
    let clock = firmware.clock();
    let system_time_ticks = clock.now();
    let age = match input.source() {
        ControllerInputSource::Disabled => VescSeconds::ZERO,
        _ => clock.high_res_elapsed_since(input.sampled_at()),
    };
    state.refresh_controller_input(input, system_time_ticks, age);
    let alert_level = state.tick_beeper_at(system_time_ticks);
    let (restore_kind, audio, recorder_trigger) = state.refresh_main_loop_runtime_state_elapsed(
        local,
        sample,
        &firmware.imu(),
        &firmware.motor(),
        system_time_ticks,
    );
    if let Some(kind) = restore_kind {
        state.queue_config_restore(kind);
    }
    let recorder_sample_rate = state.take_changed_imu_filter_frequency();
    (alert_level, audio, recorder_trigger, recorder_sample_rate)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup_config(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    io: &mut FirmwareEffects,
    startup_time: SystemInstant,
) -> Option<bool> {
    let configure = |state: &mut FloatOutBoyPackageState, fallback| {
        state.begin_startup_configure(fallback, startup_time);
        state.initialize_imu_timeout(startup_time);
        state.should_configure_beeper_on_startup()
    };
    let seeded_result = shared.main_state.with_mut(&mut seed.main_state, |state| {
        state
            .startup_config_seeded()
            .then(|| configure(state, None))
    })?;
    if let Some(result) = seeded_result {
        return Some(result);
    }
    let mut config = FloatOutBoyConfigImage::default();
    let outcome = super::state::load_persisted_config_into(io, &mut config);
    shared.main_state.with_mut(&mut seed.main_state, |state| {
        configure(state, Some((&config, outcome)))
    })
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    firmware: Firmware,
    io: &mut FirmwareEffects,
) -> Option<(SystemInstant, bool)> {
    let startup_time = firmware.clock().now();
    let configure_beeper = run_main_thread_startup_config(shared, seed, io, startup_time)?;
    if configure_beeper {
        let _ = firmware
            .gpio()
            .write_digital(DigitalPin::PPM, FloatOutBoyBeeperLevel::Low);
    }
    super::state::migrate_legacy_firmware_imu_settings(io);
    let imu_frequency = firmware.settings().imu_sample_rate();
    let frequency_epoch = firmware.clock().now();
    // Publish startup config immediately so the aux thread initializes LEDs.
    let imu_filter_frequency = shared.main_state.with_mut(&mut seed.main_state, |state| {
        state.finish_startup_configure();
        drain_bms_sample_mailbox(shared, state);
        let rate = state.initialize_frequency_tracking(imu_frequency, frequency_epoch);
        shared.publish_all_main_snapshots(state, &mut seed.tx, frequency_epoch);
        rate
    })?;
    shared.configure_data_recorder_sample_rate(imu_filter_frequency, io);
    shared.signal_startup();
    Some((startup_time, configure_beeper))
}

pub(crate) struct FloatOutBoyMainWorker {
    seed: MainWorkerSeed,
    local: MainLoopLocalState,
    timing: FixedRateLoopTiming,
    loop_timer: vescpkg_rs::HighResInstant,
    backup_odometer: OdometerMeters,
    backup_failed_at: Option<SystemInstant>,
    footpad_adcs: Option<(vescpkg_rs::OwnedAnalogPin, vescpkg_rs::OwnedAnalogPin)>,
    freq_check_counter: u8,
}

impl FloatOutBoyMainWorker {
    fn run_tick(
        &mut self,
        shared: &FloatOutBoyShared,
        firmware: Firmware,
        io: &mut FirmwareEffects,
        elapsed: VescSeconds,
    ) -> Option<FloatOutBoyBeeperLevel> {
        let footpads = match &self.footpad_adcs {
            Some((adc1, adc2)) => {
                let zero = AdcVoltage::new(vescpkg_rs::Voltage::ZERO);
                (adc1.read().unwrap_or(zero), adc2.read().unwrap_or(zero))
            }
            None => read_float_out_boy_footpads(firmware.gpio()),
        };
        let sample = super::state::MainSample {
            footpads,
            telemetry: snapshot_motor_runtime(&firmware.telemetry()),
            elapsed,
        };

        // Physical inputs are sampled before taking `main_state`. `refresh_controller_input`
        // drops a sample whose source no longer matches the committed config.
        let source = shared.runtime_flags().controller_input_source();
        let input = match source {
            ControllerInputSource::Disabled => ControllerInputSnapshot::DISABLED,
            source => ControllerInputSnapshot::sample(source, firmware.inputs(), || {
                firmware.clock().high_res_now()
            }),
        };
        // Drain any IMU recorder samples from the preceding 2 ms window against
        // the ride snapshot that was live when they fired, before Main updates it.
        shared.try_drain_recorder_queue(io);

        let check_freq = self.freq_check_counter == 0;
        self.freq_check_counter = self
            .freq_check_counter
            .wrapping_add(1)
            .wrapping_rem(MAIN_FREQ_CHECK_DIVIDER);

        let (beeper_level, audio, recorder_trigger, recorder_sample_rate) = shared
            .main_state
            .with_mut(&mut self.seed.main_state, |state| {
                let now = firmware.clock().now();
                let should_terminate = firmware.threads().should_terminate();
                let wrote_in_drain = drain_main_inputs(
                    shared,
                    &mut self.seed.tx.main_cmd_rx,
                    &mut self.seed.tx.aux_event_rx,
                    state,
                    io,
                    now,
                    should_terminate,
                );
                let imu_telemetry = shared.read_imu_telemetry();
                if let Some(tel) = imu_telemetry {
                    state.ingest_imu_telemetry(tel);
                }
                let (alert_level, audio, recorder_trigger, mut recorder_sample_rate) =
                    prepare_main_thread_state_tick(
                        state,
                        &mut self.local,
                        firmware,
                        input,
                        &sample,
                    );
                let now = firmware.clock().now();
                let should_terminate = firmware.threads().should_terminate();
                let wrote_in_persistence =
                    execute_pending_persistence(state, io, now, should_terminate);
                if !wrote_in_drain && !wrote_in_persistence {
                    maybe_store_odometer_backup(
                        state,
                        io,
                        firmware,
                        now,
                        should_terminate,
                        &mut self.backup_odometer,
                        &mut self.backup_failed_at,
                    );
                }
                if check_freq
                    && let Some(rate) = state.check_frequency_tracking(state.is_running(), now)
                {
                    recorder_sample_rate = Some(rate);
                }
                let level = take_beeper_output(state, &mut self.local, alert_level);
                shared.publish_main_tick_snapshots(state, &mut self.seed.tx, now);
                (level, audio, recorder_trigger, recorder_sample_rate)
            })
            .unwrap_or((None, None, None, None));

        if let Some(rate) = recorder_sample_rate {
            shared.configure_data_recorder_sample_rate(rate, io);
        }
        if let Some(trigger) = recorder_trigger {
            shared.trigger_data_recorder(trigger, io);
        }
        if let Some(command) = audio {
            command.apply(firmware.audio());
        }
        beeper_level
    }
}

impl vescpkg_rs::Worker<FloatOutBoyShared> for FloatOutBoyMainWorker {
    type Seed = MainWorkerSeed;

    fn start(
        shared: &FloatOutBoyShared,
        seed: Self::Seed,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Self> {
        #[cfg(test)]
        let mut seed = {
            let _ = seed;
            shared.take_test_main_seed()
        };
        #[cfg(not(test))]
        let mut seed = seed;
        let (startup_time, beeper_pin_configured) =
            run_main_thread_startup(shared, &mut seed, *fw, io)?;
        let footpad_adcs = fw
            .gpio()
            .into_analog(AnalogPin::ADC1)
            .ok()
            .and_then(|adc1| {
                fw.gpio()
                    .into_analog(AnalogPin::ADC2)
                    .ok()
                    .map(|adc2| (adc1, adc2))
            });
        let backup_odometer = fw.telemetry().odometer();
        Some(Self {
            seed,
            local: MainLoopLocalState::from_startup(startup_time, beeper_pin_configured),
            timing: FixedRateLoopTiming::from_sample_rate(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            ),
            loop_timer: fw.clock().high_res_now(),
            backup_odometer,
            backup_failed_at: None,
            footpad_adcs,
            freq_check_counter: 0,
        })
    }

    fn initial_sleep(&self) -> Duration {
        self.timing.nominal_sleep()
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(
        &mut self,
        shared: &FloatOutBoyShared,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        let elapsed = fw.clock().high_res_elapsed_since(self.loop_timer);
        self.loop_timer = fw.clock().high_res_now();
        if let Some(level) = self.run_tick(shared, *fw, io, elapsed) {
            let _ = fw.gpio().write_digital(DigitalPin::PPM, level);
        }
        Some(
            self.timing
                .sleep_after_work(fw.clock().high_res_elapsed_since(self.loop_timer)),
        )
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_thread_startup(shared: &FloatOutBoyShared, firmware: Firmware) -> bool {
    let threads = firmware.threads();
    let configured = shared.runtime_flags().startup_configured();
    let ready = if configured {
        !threads.should_terminate()
    } else {
        let startup_signal = shared.startup_signal().clone_handle();
        let Some(ready) = startup_signal.wait_until(&threads, AUX_STARTUP_WAIT_TIMEOUT, || {
            Some(shared.runtime_flags().startup_configured())
        }) else {
            return false;
        };
        ready
    };
    if !ready {
        return false;
    }
    if let Ok(priority) = ThreadPriority::try_new(-1) {
        let _ = threads.set_priority(priority);
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_active_config_image(shared: &FloatOutBoyShared) -> Option<FloatOutBoyConfigImage> {
    let mut raw = [0_u8; FLOAT_OUT_BOY_CONFIG_LEN];
    shared.active_config.read_with(|words| {
        let _ = unpack_config_words(words, &mut raw);
    })?;
    Some(FloatOutBoyConfigImage::from_raw_bytes(raw))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_led_configs_from_active(
    shared: &FloatOutBoyShared,
) -> Option<(FloatOutBoyHardwareLedsConfig, FloatOutBoyLedsConfig)> {
    let image = read_active_config_image(shared)?;
    let hardware = image.led_hardware()?;
    let mut effects = image.led_effects()?;
    let flags = shared.runtime_flags();
    effects.on = flags.lights_enabled();
    effects.headlights_on = flags.headlights_enabled();
    Some((hardware, effects))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_ride_telemetry_for_led(
    shared: &FloatOutBoyShared,
) -> Option<super::state::packet_response::RideTelemetrySnapshot> {
    shared.ride_telemetry.read()
}

pub(crate) struct FloatOutBoyAuxWorker {
    seed: AuxWorkerSeed,
    internal_leds: super::state::FloatOutBoyInternalLedOwner,
    last_motor_config_refresh: SystemInstant,
    last_replace_seq: u32,
    last_effects_seq: u32,
    last_confirm_seq: u32,
    last_operational: Option<bool>,
    last_imu_sample_rate: SampleRate,
}

impl FloatOutBoyAuxWorker {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn push_event(&mut self, shared: &FloatOutBoyShared, event: AuxEvent) -> bool {
        shared
            .aux_events
            .push(&mut self.seed.aux_event_tx, event)
            .is_ok()
    }

    fn resolve_led_command(
        &mut self,
        shared: &FloatOutBoyShared,
        mail: AuxLedState,
    ) -> Option<LedCommand> {
        let mut next_replace_seq = self.last_replace_seq;
        let mut next_effects_seq = self.last_effects_seq;
        let command = if mail.replace_seq != self.last_replace_seq {
            next_replace_seq = mail.replace_seq;
            next_effects_seq = mail.effects_seq;
            if mail.replace_open {
                let configuration = read_led_configs_from_active(shared)?;
                LedCommand::Replace {
                    configuration: Some(configuration),
                }
            } else {
                LedCommand::Replace {
                    configuration: None,
                }
            }
        } else if mail.effects_seq != self.last_effects_seq {
            next_effects_seq = mail.effects_seq;
            let (_, effects) = read_led_configs_from_active(shared)?;
            LedCommand::UpdateConfig(effects)
        } else {
            LedCommand::None
        };
        self.last_replace_seq = next_replace_seq;
        self.last_effects_seq = next_effects_seq;
        Some(command)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn run_led_step(
        &mut self,
        shared: &FloatOutBoyShared,
        firmware: Firmware,
        system_time_ticks: SystemInstant,
    ) {
        let imu_sample_rate = firmware.settings().imu_sample_rate();
        if imu_sample_rate != self.last_imu_sample_rate
            && self.push_event(
                shared,
                AuxEvent::ImuRate {
                    rate: imu_sample_rate,
                    at: system_time_ticks,
                },
            )
        {
            self.last_imu_sample_rate = imu_sample_rate;
        }

        let Some(mail) = shared.main_to_aux.read() else {
            return;
        };
        let Some(command) = self.resolve_led_command(shared, mail) else {
            return;
        };

        let confirmation = if mail.confirmation_seq == self.last_confirm_seq {
            None
        } else {
            self.last_confirm_seq = mail.confirmation_seq;
            Some(SystemInstant::from_ticks(mail.confirmation_ticks))
        };

        let drawing = self.internal_leds.needs_frame_for(&command);
        let ride = if drawing {
            read_ride_telemetry_for_led(shared)
        } else {
            None
        };
        let run_state = ride.as_ref().map_or(FloatOutBoyRunState::Startup, |r| {
            r.ride_data.ride_state().run_state()
        });
        let frame = ride
            .filter(|r| r.ride_data.ride_state().run_state() != FloatOutBoyRunState::Startup)
            .map(|r| {
                let ride_state = r.ride_data.ride_state();
                InternalLedFrameSnapshot {
                    mode: ride_state.mode(),
                    travel_direction: if ride_state.darkride().is_active() {
                        FloatOutBoyLedTravelDirection::Reversed
                    } else {
                        FloatOutBoyLedTravelDirection::Normal
                    },
                    footpad: r.ride_data.footpad().state(),
                    pitch: r.ride_data.pitch(),
                    duty_cycle: r.ride_data.duty_cycle().ratio().as_ratio(),
                    motor_saturation: mail.motor_saturation,
                    battery_saturation: mail.battery_saturation,
                }
            });
        let operational = if matches!(command, LedCommand::Replace { .. }) {
            None
        } else {
            self.last_operational
        };
        let snapshot = InternalLedStepSnapshot {
            command,
            operational,
            confirmation,
            run_state,
            frame,
        };
        let current_time = if snapshot.needs_clock() {
            firmware.clock().uptime().as_seconds()
        } else {
            0.0
        };
        let telemetry = firmware.telemetry();
        let outcome = self
            .internal_leds
            .run_step(&snapshot, &telemetry, current_time, |_| {});
        if snapshot.needs_publication(&outcome)
            && self.push_event(
                shared,
                AuxEvent::LedHardware {
                    operational: outcome.operational,
                    uses_b6: outcome.driver_uses_b6,
                    retry_refresh: outcome.retry_refresh,
                    confirmation_ticks: outcome.confirmation.map(SystemInstant::as_ticks),
                },
            )
        {
            self.last_operational = Some(outcome.operational);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn housekeeping(&mut self, shared: &FloatOutBoyShared, firmware: Firmware, now: SystemInstant) {
        if aux_motor_config_refresh_due(self.last_motor_config_refresh, now) {
            let config = snapshot_motor_config(&firmware.telemetry(), firmware.settings());
            if self.push_event(shared, AuxEvent::MotorConfig(config)) {
                self.last_motor_config_refresh = now;
            }
        }
    }
}

impl vescpkg_rs::Worker<FloatOutBoyShared> for FloatOutBoyAuxWorker {
    type Seed = AuxWorkerSeed;

    fn start(
        shared: &FloatOutBoyShared,
        seed: Self::Seed,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        #[cfg(test)]
        let seed = {
            let _ = seed;
            shared.take_test_aux_seed()
        };
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        if !run_aux_thread_startup(shared, *fw) {
            return None;
        }
        Some(Self {
            seed,
            internal_leds: super::state::FloatOutBoyInternalLedOwner::new(),
            last_motor_config_refresh: SystemInstant::default(),
            last_replace_seq: 0,
            last_effects_seq: 0,
            last_confirm_seq: 0,
            last_operational: None,
            last_imu_sample_rate: SampleRate::from_hertz(0.0),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(
        &mut self,
        shared: &FloatOutBoyShared,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        let system_time_ticks = fw.clock().now();
        self.run_led_step(shared, *fw, system_time_ticks);
        self.housekeeping(shared, *fw, system_time_ticks);
        Some(Duration::from_micros(u64::from(
            FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
        )))
    }
}

#[cfg(test)]
pub(in crate::package) fn drain_main_inputs_only_for_test(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    io: &FirmwareEffects,
    now: SystemInstant,
) {
    let should_terminate = io.firmware().threads().should_terminate();
    let _ = shared.main_state.with_mut(&mut seed.main_state, |state| {
        let _ = drain_main_inputs(
            shared,
            &mut seed.tx.main_cmd_rx,
            &mut seed.tx.aux_event_rx,
            state,
            io,
            now,
            should_terminate,
        );
        let _ = execute_pending_persistence(state, io, now, should_terminate);
    });
}

#[cfg(test)]
pub(in crate::package) fn flush_main_inputs_for_test(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    io: &FirmwareEffects,
    now: SystemInstant,
) {
    let should_terminate = io.firmware().threads().should_terminate();
    let _ = shared.main_state.with_mut(&mut seed.main_state, |state| {
        let _ = drain_main_inputs(
            shared,
            &mut seed.tx.main_cmd_rx,
            &mut seed.tx.aux_event_rx,
            state,
            io,
            now,
            should_terminate,
        );
        let _ = execute_pending_persistence(state, io, now, should_terminate);
        shared.publish_main_to_imu(state, &mut seed.tx);
        shared.publish_ride_telemetry(state, &mut seed.tx.ride_telemetry_tx);
        shared.publish_active_config(state, &mut seed.tx.active_config_tx);
        shared.publish_alerts_history(state, &mut seed.tx.alerts_history_tx);
        shared.runtime_flags.store(state.runtime_flags_snapshot());
        shared.publish_main_to_aux(state, &mut seed.tx.main_to_aux_tx, None);
        shared.lcm_sync.store(state.lcm_sync_snapshot());
    });
}

#[cfg(test)]
mod tests;
