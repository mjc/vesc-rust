//! Float Out Boy runtime-thread startup helpers.
//!
//! Source oracle: Float Out Boy v1.2.1 `third_party/float-out-boy/src/main.c:2439-2449`
//! spawns the main and aux threads after loader metadata setup and before the registration tail.

use super::state::{
    ControllerInputSnapshot, ControllerInputSource, FloatOutBoyHapticAudioCommand,
    FloatOutBoyPackageState, MainLoopLocalState, snapshot_motor_config, snapshot_motor_runtime,
};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::FloatOutBoyConfigImage;
use core::ops::ControlFlow;
use core::time::Duration;
use vescpkg_rs::{
    AdcVoltage, AnalogPin, DigitalPin, Firmware, FirmwareThreads, FixedRateLoopTiming,
    MotorTelemetry, OdometerMeters, ReadToken, ThreadPriority, WriteToken,
};
use vescpkg_rs::{SystemInstant, VescSeconds};

// C map: `LEDS_REFRESH_RATE` is `30` at `third_party/float-out-boy/src/leds.h:26`;
// `aux_thd` sleeps `1e6 / LEDS_REFRESH_RATE` at `third_party/float-out-boy/src/main.c:1155`.
const FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ: u32 = 30;
const FLOAT_OUT_BOY_AUX_LOOP_TIME_US: u32 = 1_000_000 / FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ;

const FLOAT_OUT_BOY_WORKING_AREA_BYTES: usize = 3_072;
const AUX_BACKUP_DISTANCE_METERS: u64 = 200;
const AUX_BACKUP_RETRY_COOLDOWN: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_secs(5);
const AUX_MOTOR_CONFIG_REFRESH_INTERVAL: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(500);
const AUX_STARTUP_WAIT_TIMEOUT: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(20);

pub(in crate::package) fn aux_motor_config_refresh_due(
    last_refresh: SystemInstant,
    now: SystemInstant,
) -> bool {
    now.wrapping_duration_since(last_refresh) > AUX_MOTOR_CONFIG_REFRESH_INTERVAL
}

/// Describe the Float Out Boy runtime threads.
///
/// Upstream passes its position-independent `float_out_boy_thd` and `aux_thd` to spawn
/// with working areas of 1536 and 1024 bytes at
/// third_party/float-out-boy/src/main.c:2438-2445. The Rust main loop reserves
/// 3072 bytes because its entry also performs the persisted-config read moved off
/// VESC's undersized evaluator stack. The auxiliary thread reserves 3072 bytes
/// because it performs Refloat's post-spawn LED hardware setup without
/// consuming the loader's fixed 2048-byte evaluator stack. Its linked LED
/// reconfiguration chain measures 1948 bytes, so it also requests 3072 bytes
/// and retains 2656 usable bytes after VESC/ChibiOS working-area overhead. VESC
/// forwards these byte counts directly to chThdCreateStatic at
/// third_party/vesc/lispBM/lispif_c_lib.c:98-125.
fn float_out_boy_runtime_threads() -> impl vescpkg_rs::ThreadSpecGroup<FloatOutBoyPackageState> {
    (
        vescpkg_rs::ThreadSpec::worker::<FloatOutBoyMainWorker, FLOAT_OUT_BOY_WORKING_AREA_BYTES>(
            vescpkg_rs::thread_name!("FOB main"),
        ),
        vescpkg_rs::ThreadSpec::worker::<FloatOutBoyAuxWorker, FLOAT_OUT_BOY_WORKING_AREA_BYTES>(
            vescpkg_rs::thread_name!("FOB aux"),
        ),
    )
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
pub(crate) fn prepare_float_out_boy_aux_thread_tick(
    state: &mut FloatOutBoyPackageState,
    owner: &super::state::FloatOutBoyInternalLedOwner,
    system_time_ticks: SystemInstant,
) -> super::state::InternalLedStepSnapshot {
    state.check_frequency_tracking(state.is_running(), system_time_ticks);
    state.take_internal_led_step(owner, system_time_ticks)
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
    odometer: OdometerMeters,
) {
    state.refresh_motor_config_runtime_state(telemetry, settings);
    state.initialize_balance_filter(orientation);
    state.initialize_aux_odometer(odometer);
}

fn read_float_out_boy_footpads(gpio: vescpkg_rs::Gpio) -> (AdcVoltage, AdcVoltage) {
    let zero = AdcVoltage::new(vescpkg_rs::Voltage::ZERO);
    let sample = |pin| gpio.sample_analog(pin).ok().flatten().unwrap_or(zero);
    (sample(AnalogPin::ADC1), sample(AnalogPin::ADC2))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub fn start_float_out_boy_runtime_threads(
    start: &mut vescpkg_rs::StatefulPackageStart<'_, FloatOutBoyPackageState>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    let firmware = start.firmware();
    let telemetry = firmware.telemetry();
    let odometer = telemetry.odometer();
    let settings = firmware.settings();
    let orientation = firmware.imu().orientation();
    let startup_signal = vescpkg_rs::FirmwareSemaphore::new()
        .and_then(|semaphore| vescpkg_rs::FallibleArc::try_new(semaphore).ok());
    start.with_runtime_state_mut(|state| {
        initialize_float_out_boy_runtime_state(state, &telemetry, settings, orientation, odometer);
        if let Some(signal) = startup_signal {
            state.install_startup_signal(signal);
        }
    });
    start.spawn_threads(float_out_boy_runtime_threads())
}

type ConfigWrite = (FloatOutBoyConfigImage, WriteToken);

enum MainThreadTickOutcome {
    Finished(Option<FloatOutBoyBeeperLevel>),
    Pending {
        config_read_token: Option<ReadToken>,
        alert_level: Option<FloatOutBoyBeeperLevel>,
    },
}

#[expect(
    clippy::too_many_arguments,
    reason = "main-thread tick keeps worker-owned state separate from locked package state"
)]
fn prepare_main_thread_state_tick(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    firmware: Firmware,
    input: ControllerInputSnapshot,
    telemetry: &super::state::MotorRuntimeSnapshot,
    footpads: (AdcVoltage, AdcVoltage),
    elapsed: VescSeconds,
    write: &mut Option<ConfigWrite>,
) -> (MainThreadTickOutcome, Option<FloatOutBoyHapticAudioCommand>) {
    // A callback can commit during sampling. Read time under the lock so
    // that callback cannot appear to be in the future.
    let clock = firmware.clock();
    let system_time_ticks = clock.now();
    let age = match input.source() {
        ControllerInputSource::Disabled => VescSeconds::ZERO,
        _ => clock.high_res_elapsed_since(input.sampled_at()),
    };
    state.refresh_controller_input(input, system_time_ticks, age);
    let alert_level = state.tick_beeper_at(system_time_ticks);
    let (config_read_token, audio) = state.refresh_main_loop_runtime_state_elapsed(
        local,
        telemetry,
        &firmware.imu(),
        &firmware.motor(),
        footpads,
        system_time_ticks,
        elapsed,
    );
    // Assign only on success. Copying the entire Option also copies 300 bytes
    // under the lock on every idle ARM tick.
    if config_read_token.is_none()
        && let Some(pending) = state.begin_deferred_config_persistence(system_time_ticks)
    {
        *write = Some(pending);
    }
    let outcome = if config_read_token.is_some() || write.is_some() {
        MainThreadTickOutcome::Pending {
            config_read_token,
            alert_level,
        }
    } else {
        MainThreadTickOutcome::Finished(take_beeper_output(state, local, alert_level))
    };
    (outcome, audio)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn finish_pending_main_thread_tick(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    local: &mut MainLoopLocalState,
    config_read_token: Option<ReadToken>,
    config_write: &mut Option<ConfigWrite>,
    alert_level: Option<FloatOutBoyBeeperLevel>,
) -> Option<FloatOutBoyBeeperLevel> {
    if let Some(token) = config_read_token {
        let loaded = ctx.with_effects(super::state::load_persisted_config);
        let now = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.begin_restore_persisted_config(&loaded, now);
            state.finish_config_eeprom_read(token);
        });
        ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        let clock = ctx.firmware().clock();
        ctx.with_state_mut(|state| {
            state.alert_after_configure();
            *config_write = state.begin_deferred_config_persistence(clock.now());
        })?;
    }

    let written = config_write.take().map(|(config, token)| {
        let stored =
            ctx.with_effects(|effects| super::state::store_persisted_config(effects, &config));
        ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        (token, stored, ctx.firmware().clock().now())
    });

    ctx.with_state_mut(|state| {
        if let Some((token, stored, finished_at)) = written {
            state.finish_config_persistence(token, stored, finished_at);
        }
        take_beeper_output(state, local, alert_level)
    })?
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup_config(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    local: &mut MainLoopLocalState,
    startup_time: SystemInstant,
) -> bool {
    let mut configure = |state: &mut FloatOutBoyPackageState, fallback| {
        state.begin_startup_configure(local, fallback, startup_time);
        state.initialize_imu_timeout(startup_time);
        state.take_beeper_configuration_request(local)
    };
    if let Some(result) = ctx
        .with_state_mut(|state| {
            state
                .startup_config_seeded()
                .then(|| configure(state, None))
        })
        .flatten()
    {
        return result;
    }
    let loaded = ctx.with_effects(super::state::load_persisted_config);
    ctx.with_state_mut(|state| configure(state, Some(&loaded)))
        .unwrap_or(false)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    local: &mut MainLoopLocalState,
) {
    let startup_time = ctx.firmware().clock().now();
    let configure_beeper = run_main_thread_startup_config(ctx, local, startup_time);
    if configure_beeper {
        let _ = ctx
            .firmware()
            .gpio()
            .write_digital(DigitalPin::PPM, FloatOutBoyBeeperLevel::Low);
    }
    ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
    let imu_frequency = ctx.firmware().settings().imu_sample_rate();
    let frequency_epoch = ctx.firmware().clock().now();
    // Publish startup config immediately so the aux thread initializes LEDs.
    let startup_signal = ctx
        .with_state_mut(|state| {
            state.finish_startup_configure();
            state.initialize_frequency_tracking(imu_frequency, frequency_epoch);
            state.take_startup_signal()
        })
        .flatten();
    if let Some(signal) = startup_signal {
        signal.signal();
    }
}

pub(crate) struct FloatOutBoyMainWorker {
    local: MainLoopLocalState,
    timing: FixedRateLoopTiming,
    loop_timer: vescpkg_rs::HighResInstant,
}

fn run_main_tick(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    local: &mut MainLoopLocalState,
    elapsed: VescSeconds,
) -> Option<FloatOutBoyBeeperLevel> {
    let firmware = ctx.firmware();
    let footpads = read_float_out_boy_footpads(firmware.gpio());
    let telemetry = snapshot_motor_runtime(&firmware.telemetry());
    let mut config_write = None;
    let mut prepare =
        |state: &mut FloatOutBoyPackageState, local: &mut MainLoopLocalState, input| {
            prepare_main_thread_state_tick(
                state,
                local,
                firmware,
                input,
                &telemetry,
                footpads,
                elapsed,
                &mut config_write,
            )
        };

    // Only physical inputs require leaving the lock to sample firmware.
    // On reentry refresh_controller_input checks both the source and the age.
    let next = ctx.with_state_mut(|state| match state.controller_input_source() {
        ControllerInputSource::Disabled => {
            ControlFlow::Break(prepare(state, local, ControllerInputSnapshot::DISABLED))
        }
        source => ControlFlow::Continue(source),
    })?;
    let (outcome, audio) = match next {
        ControlFlow::Break(tick) => tick,
        ControlFlow::Continue(source) => {
            let input = ControllerInputSnapshot::sample(source, firmware.inputs(), || {
                firmware.clock().high_res_now()
            });
            ctx.with_state_mut(|state| prepare(state, local, input))?
        }
    };
    if let Some(command) = audio {
        command.apply(firmware.audio());
    }
    match outcome {
        MainThreadTickOutcome::Finished(level) => level,
        MainThreadTickOutcome::Pending {
            config_read_token,
            alert_level,
        } => finish_pending_main_thread_tick(
            ctx,
            local,
            config_read_token,
            &mut config_write,
            alert_level,
        ),
    }
}

impl vescpkg_rs::Worker for FloatOutBoyMainWorker {
    type State = FloatOutBoyPackageState;

    fn start(ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Self> {
        let mut local = MainLoopLocalState::default();
        run_main_thread_startup(ctx, &mut local);
        Some(Self {
            local,
            timing: FixedRateLoopTiming::from_sample_rate(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            ),
            loop_timer: ctx.firmware().clock().high_res_now(),
        })
    }

    fn initial_sleep(&self) -> Duration {
        self.timing.nominal_sleep()
    }

    fn step(&mut self, ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Duration> {
        let firmware = ctx.firmware();
        let elapsed = firmware.clock().high_res_elapsed_since(self.loop_timer);
        self.loop_timer = firmware.clock().high_res_now();
        if let Some(level) = run_main_tick(ctx, &mut self.local, elapsed) {
            let _ = firmware.gpio().write_digital(DigitalPin::PPM, level);
        }
        Some(
            self.timing
                .sleep_after_work(firmware.clock().high_res_elapsed_since(self.loop_timer)),
        )
    }
}

fn wait_for_startup_configured(
    threads: &impl FirmwareThreads,
    startup_signal: Option<&vescpkg_rs::FirmwareSemaphore>,
    mut is_configured: impl FnMut() -> Option<bool>,
) -> Option<bool> {
    while !threads.should_terminate() {
        if let Some(signal) = startup_signal {
            let _ = signal.wait_timeout(AUX_STARTUP_WAIT_TIMEOUT);
        } else {
            threads.sleep_for(Duration::from_millis(1));
        }
        if threads.should_terminate() {
            return Some(false);
        }
        if is_configured()? {
            return Some(true);
        }
    }
    Some(false)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_thread_startup(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
) -> Option<OdometerMeters> {
    let firmware = ctx.firmware();
    let threads = firmware.threads();
    let (configured, startup_signal) = ctx.with_state(|state| {
        let configured = state.startup_configured();
        let signal = (!configured)
            .then(|| state.clone_startup_signal())
            .flatten();
        (configured, signal)
    })?;
    let ready = if configured {
        !threads.should_terminate()
    } else {
        wait_for_startup_configured(&threads, startup_signal.as_deref(), || {
            ctx.with_state(FloatOutBoyPackageState::startup_configured)
        })?
    };
    drop(startup_signal);
    if !ready {
        return None;
    }
    let (first, second) = read_float_out_boy_footpads(firmware.gpio());
    let odometer = ctx.with_state_mut(|state| {
        state.setup_loaded_led_hardware_after_threads(first, second);
        state.take_aux_initial_odometer()
    })?;
    if let Ok(priority) = ThreadPriority::try_new(-1) {
        let _ = threads.set_priority(priority);
    }
    Some(odometer.unwrap_or_else(|| firmware.telemetry().odometer()))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_led_step(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    internal_leds: &mut super::state::FloatOutBoyInternalLedOwner,
    system_time_ticks: SystemInstant,
    imu_sample_rate: vescpkg_rs::SampleRate,
) {
    let snapshot = ctx.with_state_mut(|state| {
        state.recalibrate_imu_frequency(imu_sample_rate, system_time_ticks);
        prepare_float_out_boy_aux_thread_tick(state, internal_leds, system_time_ticks)
    });
    // Render and update WS2812 DMA outside the package state lock.
    let Some(snapshot) = snapshot else {
        return;
    };
    let current_time = if snapshot.needs_clock() {
        ctx.firmware().clock().uptime().as_seconds()
    } else {
        0.0
    };
    let telemetry = ctx.firmware().telemetry();
    let outcome = internal_leds.run_step(&snapshot, &telemetry, current_time, |_| {});
    if snapshot.needs_publication(&outcome) {
        let _ = ctx.with_state_mut(|state| state.finish_internal_led_step(outcome));
    }
}

pub(crate) struct FloatOutBoyAuxWorker {
    internal_leds: super::state::FloatOutBoyInternalLedOwner,
    backup_odometer: OdometerMeters,
    backup_failed_at: Option<SystemInstant>,
    last_motor_config_refresh: SystemInstant,
}

impl FloatOutBoyAuxWorker {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn housekeeping(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
        odometer: OdometerMeters,
        now: SystemInstant,
    ) {
        let attempted_backup = odometer.as_meters()
            > self
                .backup_odometer
                .as_meters()
                .saturating_add(AUX_BACKUP_DISTANCE_METERS)
            && self.backup_failed_at.is_none_or(|failed_at| {
                now.wrapping_duration_since(failed_at) > AUX_BACKUP_RETRY_COOLDOWN
            })
            && ctx.with_state(FloatOutBoyPackageState::is_running) == Some(false);
        if attempted_backup {
            if ctx
                .with_effects(|effects| effects.inputs().store_backup())
                .is_ok()
            {
                self.backup_odometer = odometer;
                self.backup_failed_at = None;
            } else {
                self.backup_failed_at = Some(now);
            }
        }

        if aux_motor_config_refresh_due(self.last_motor_config_refresh, now) {
            let firmware = ctx.firmware();
            let config = snapshot_motor_config(&firmware.telemetry(), firmware.settings());
            let _ = ctx.with_state_mut(|state| state.refresh_aux_motor_config(config));
            self.last_motor_config_refresh = now;
        }
    }
}

impl vescpkg_rs::Worker for FloatOutBoyAuxWorker {
    type State = FloatOutBoyPackageState;

    fn start(ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Self> {
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        let initial_odometer = run_aux_thread_startup(ctx)?;
        Some(Self {
            internal_leds: super::state::FloatOutBoyInternalLedOwner::new(),
            backup_odometer: initial_odometer,
            backup_failed_at: None,
            last_motor_config_refresh: SystemInstant::default(),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(&mut self, ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Duration> {
        let firmware = ctx.firmware();
        let odometer = firmware.telemetry().odometer();
        let system_time_ticks = firmware.clock().now();
        run_aux_led_step(
            ctx,
            &mut self.internal_leds,
            system_time_ticks,
            firmware.settings().imu_sample_rate(),
        );
        self.housekeeping(ctx, odometer, system_time_ticks);
        Some(Duration::from_micros(u64::from(
            FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
        )))
    }
}

#[cfg(test)]
mod tests;
