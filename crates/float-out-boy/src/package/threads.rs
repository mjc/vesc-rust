//! Float Out Boy runtime-thread startup helpers.
//!
//! Source oracle: Float Out Boy v1.2.1 `third_party/float-out-boy/src/main.c:2439-2449`
//! spawns the main and aux threads after loader metadata setup and before the registration tail.

use super::FloatOutBoyShared;
use super::callbacks::{MainCommand, RT_TUNE_FULL_MAX_LEN, TuneCommand, unpack_rt_tune_full};
use super::custom_config::unpack_bytes_le;
use super::state::{
    AuxWorkerSeed, ControllerInputSnapshot, ControllerInputSource, FloatOutBoyHapticAudioCommand,
    FloatOutBoyPackageState, FloatOutBoyStartTokens, InternalLedFrameSnapshot,
    InternalLedStepSnapshot, LedCommand, MainConsumerTag, MainWorkerSeed, MotorConfigSnapshot,
    snapshot_motor_config, snapshot_motor_runtime,
};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfig, FloatOutBoyConfigImage};
use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedTravelDirection, FloatOutBoyLedsConfig,
};
use crate::protocol::FloatOutBoyRunState;
use core::time::Duration;
use vescpkg_rs::{
    AdcVoltage, AnalogPin, ConsumerPerm, DigitalPin, Firmware, FirmwareEffects,
    FirmwareMotorTelemetry, FirmwareThreads, FixedRateLoopTiming, OdometerMeters, SampleRate,
    SystemInstant, ThreadPriority, VescSeconds,
};

/// Zero-sized capability tag for the `Aux` -> `Main` event queue producer.
pub(in crate::package) struct AuxEventProdTag;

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
    beeper_pin_configured: &mut bool,
    alert_level: Option<FloatOutBoyBeeperLevel>,
) -> Option<FloatOutBoyBeeperLevel> {
    let level = state.take_beeper_level().or(alert_level);
    let configure = state.take_beeper_configuration_request(beeper_pin_configured);
    if !*beeper_pin_configured {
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
    telemetry: FirmwareMotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
    orientation: vescpkg_rs::ImuOrientation,
) {
    state.refresh_motor_config_runtime_state(telemetry, settings);
    state.initialize_balance_filter(orientation);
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
            initialize_float_out_boy_runtime_state(state, telemetry, settings, orientation);
            shared.publish_pre_worker_snapshots(state, &mut tokens.main_seed.tx);
        });
    ctx.spawn_worker::<FloatOutBoyMainWorker, MAIN_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB main"),
        tokens.main_seed,
    )?;
    ctx.spawn_worker::<FloatOutBoyAuxWorker, AUX_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB aux"),
        tokens.aux_seed,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn take_pending_config_bytes(
    shared: &FloatOutBoyShared,
    pending_ack: Option<u32>,
    raw: &mut [u8; FLOAT_OUT_BOY_CONFIG_LEN],
) -> Option<u32> {
    shared
        .pending_config
        .with_unapplied(|seq, words| {
            if pending_ack == Some(seq) {
                None
            } else {
                unpack_bytes_le(words, raw);
                Some(seq)
            }
        })
        .flatten()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_pending_config_mailbox(
    shared: &FloatOutBoyShared,
    state: &mut FloatOutBoyPackageState,
    now: SystemInstant,
) {
    let mut raw = [0_u8; FLOAT_OUT_BOY_CONFIG_LEN];
    let Some(seq) = take_pending_config_bytes(shared, state.pending_config_ack(), &mut raw) else {
        return;
    };
    state.record_pending_config_ack(seq);
    state.apply_pending_config_bytes(&raw, now);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_bms_sample_mailbox(shared: &FloatOutBoyShared, state: &mut FloatOutBoyPackageState) {
    let Some((seq, sample)) = shared.bms_sample.read_unapplied() else {
        return;
    };
    shared.bms_sample.mark_applied(seq);
    state.record_bms_sample(sample);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_aux_events_queue(
    shared: &FloatOutBoyShared,
    main_rx: &mut ConsumerPerm<MainConsumerTag>,
    state: &mut FloatOutBoyPackageState,
) {
    while let Some(event) = shared.aux_events.pop(main_rx) {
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
    let Some((seq, len)) = shared
        .rt_tune_full
        .with_unapplied(|seq, words| (seq, unpack_rt_tune_full(words, &mut payload)))
    else {
        return;
    };
    shared.rt_tune_full.mark_applied(seq);
    if let Some(slice) = payload.get(..len) {
        let _ = state.apply_tune_config(TuneCommand::Runtime, slice, now);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_main_cmd_queue(
    shared: &FloatOutBoyShared,
    main_rx: &mut ConsumerPerm<MainConsumerTag>,
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    let mut wrote_flash = false;
    while let Some(cmd) = shared.main_cmd_queue.pop(main_rx) {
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
            MainCommand::AlertsClearFatal => {
                state.handle_alerts_control(&[1]);
                state.mark_alerts_dirty();
            }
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
    main_rx: &mut ConsumerPerm<MainConsumerTag>,
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    drain_pending_config_mailbox(shared, state, now);
    drain_bms_sample_mailbox(shared, state);
    drain_aux_events_queue(shared, main_rx, state);
    drain_main_cmd_queue(shared, main_rx, state, io, now, should_terminate)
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
    if distance_exceeded
        && cooldown_elapsed
        && let Some(proof) = state.prove_parked_for_backup(now, should_terminate)
    {
        if super::state::store_backup_when_parked(io, proof).is_ok() {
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
        sample,
        &firmware.imu(),
        firmware.motor(),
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
    let mut config = FloatOutBoyConfig::ZEROED;
    let outcome = super::state::load_persisted_config_into(io, &mut config);
    shared.main_state.with_mut(&mut seed.main_state, |state| {
        configure(state, Some((&config, outcome)))
    })
}

struct MainStartupOutcome {
    beeper_pin: Option<vescpkg_rs::OwnedDigitalOutputPin>,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    firmware: Firmware,
    io: &mut FirmwareEffects,
) -> Option<MainStartupOutcome> {
    let startup_time = firmware.clock().now();
    let configure_beeper = run_main_thread_startup_config(shared, seed, io, startup_time)?;
    let mut beeper_pin = None;
    if configure_beeper
        && let Ok(mut pin) = firmware
            .gpio()
            .into_digital_output(DigitalPin::PPM, vescpkg_rs::DigitalOutputMode::Output)
    {
        let _ = pin.write(FloatOutBoyBeeperLevel::Low);
        beeper_pin = Some(pin);
    }
    super::state::migrate_legacy_firmware_imu_settings(io);
    let imu_frequency = firmware.settings().imu_sample_rate();
    let frequency_epoch = firmware.clock().now();
    // Publish startup config immediately so the aux thread initializes LEDs.
    let imu_filter_frequency = shared.main_state.with_mut(&mut seed.main_state, |state| {
        state.engage_ticks = startup_time;
        state.last_idle_ticks = startup_time;
        state.finish_startup_configure();
        drain_bms_sample_mailbox(shared, state);
        let rate = state.initialize_frequency_tracking(imu_frequency, frequency_epoch);
        shared.publish_all_main_snapshots(state, &mut seed.tx, frequency_epoch);
        rate
    })?;
    shared.configure_data_recorder_sample_rate(imu_filter_frequency, io);
    shared.signal_startup();
    Some(MainStartupOutcome { beeper_pin })
}

pub(crate) struct FloatOutBoyMainWorker {
    seed: MainWorkerSeed,
    beeper_pin: Option<vescpkg_rs::OwnedDigitalOutputPin>,
    timing: FixedRateLoopTiming,
    loop_timer: vescpkg_rs::HighResInstant,
    backup_odometer: OdometerMeters,
    backup_failed_at: Option<SystemInstant>,
    footpad_adcs: Option<(vescpkg_rs::OwnedAnalogPin, vescpkg_rs::OwnedAnalogPin)>,
    freq_check_counter: u8,
}

impl FloatOutBoyMainWorker {
    fn apply_beeper_output(
        &mut self,
        gpio: vescpkg_rs::Gpio,
        configured: bool,
        level: Option<FloatOutBoyBeeperLevel>,
    ) {
        if !configured {
            self.beeper_pin = None;
            return;
        }
        if self.beeper_pin.is_none()
            && let Ok(pin) =
                gpio.into_digital_output(DigitalPin::PPM, vescpkg_rs::DigitalOutputMode::Output)
        {
            self.beeper_pin = Some(pin);
        }
        if let Some(level) = level
            && let Some(pin) = &mut self.beeper_pin
        {
            let _ = pin.write(level);
        }
    }

    fn run_tick(
        &mut self,
        shared: &FloatOutBoyShared,
        firmware: Firmware,
        io: &mut FirmwareEffects,
        elapsed: VescSeconds,
    ) {
        let zero = AdcVoltage::new(vescpkg_rs::Voltage::ZERO);
        if self.footpad_adcs.is_none()
            && let Ok(adc1) = firmware.gpio().into_analog(AnalogPin::ADC1)
            && let Ok(adc2) = firmware.gpio().into_analog(AnalogPin::ADC2)
        {
            self.footpad_adcs = Some((adc1, adc2));
        }
        let footpads = if let Some((adc1, adc2)) = &self.footpad_adcs {
            (adc1.read().unwrap_or(zero), adc2.read().unwrap_or(zero))
        } else {
            (zero, zero)
        };
        let sample = super::state::MainSample {
            footpads,
            telemetry: snapshot_motor_runtime(firmware.telemetry()),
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

        let mut beeper_configured = self.beeper_pin.is_some();
        let (beeper_level, audio, recorder_trigger, recorder_sample_rate) = shared
            .main_state
            .with_mut(&mut self.seed.main_state, |state| {
                let now = firmware.clock().now();
                let should_terminate = firmware.threads().should_terminate();
                let wrote_in_drain = drain_main_inputs(
                    shared,
                    &mut self.seed.tx.rx,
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
                    prepare_main_thread_state_tick(state, firmware, input, &sample);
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
                let level = take_beeper_output(state, &mut beeper_configured, alert_level);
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
        self.apply_beeper_output(firmware.gpio(), beeper_configured, beeper_level);
    }
}

impl vescpkg_rs::Worker<FloatOutBoyShared> for FloatOutBoyMainWorker {
    type Seed = MainWorkerSeed;

    fn start(
        shared: &FloatOutBoyShared,
        mut seed: Self::Seed,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Self> {
        let MainStartupOutcome { beeper_pin } =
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
            beeper_pin,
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
        self.run_tick(shared, *fw, io, elapsed);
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
        let Some(ready) =
            shared
                .startup_signal()
                .wait_until(&threads, AUX_STARTUP_WAIT_TIMEOUT, || {
                    Some(shared.runtime_flags().startup_configured())
                })
        else {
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
        unpack_bytes_le(words, &mut raw);
    })?;
    Some(FloatOutBoyConfigImage::from_raw_bytes(raw))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_led_effects_from_active(shared: &FloatOutBoyShared) -> Option<FloatOutBoyLedsConfig> {
    let image = read_active_config_image(shared)?;
    let mut effects = image.led_effects()?;
    let flags = shared.runtime_flags();
    effects.on = flags.lights_enabled();
    effects.headlights_on = flags.headlights_enabled();
    Some(effects)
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
            let effects = read_led_effects_from_active(shared)?;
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

        let Some((needs_publication, outcome)) =
            shared.aux_leds.with_mut(&mut self.seed.leds_perm, |leds| {
                let drawing = leds.needs_frame_for(&command);
                let ride = if drawing {
                    read_ride_telemetry_for_led(shared)
                } else {
                    None
                };
                let run_state = ride.as_ref().map_or(FloatOutBoyRunState::Startup, |r| {
                    r.ride_data.ride_state().run_state()
                });
                let frame = ride
                    .filter(|r| {
                        r.ride_data.ride_state().run_state() != FloatOutBoyRunState::Startup
                    })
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
                let outcome = leds.run_step(&snapshot, telemetry, current_time, |_| {});
                (snapshot.needs_publication(&outcome), outcome)
            })
        else {
            return;
        };
        if needs_publication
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
            let config = snapshot_motor_config(firmware.telemetry(), firmware.settings());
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
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        if !run_aux_thread_startup(shared, *fw) {
            return None;
        }
        Some(Self {
            seed,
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
        if fw.threads().should_terminate() {
            let _ = shared.aux_leds.with_mut(&mut self.seed.leds_perm, |leds| {
                let _ = leds.close_driver();
            });
            return None;
        }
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
        let _ = drain_main_inputs(shared, &mut seed.tx.rx, state, io, now, should_terminate);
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
        let _ = drain_main_inputs(shared, &mut seed.tx.rx, state, io, now, should_terminate);
        let _ = execute_pending_persistence(state, io, now, should_terminate);
        shared.publish_main_to_imu(state, &mut seed.tx);
        shared.publish_ride_telemetry(state, &mut seed.tx.tx);
        shared.publish_active_config(state, &mut seed.tx.tx);
        shared.publish_alerts_history(state, &mut seed.tx.tx);
        shared.store_runtime_flags(state.runtime_flags_snapshot());
        shared.publish_main_to_aux(state, &mut seed.tx.tx, None);
        shared.lcm_sync.store(state.lcm_sync_snapshot());
    });
}

#[cfg(test)]
mod tests;
