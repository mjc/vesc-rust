//! Float Out Boy runtime-thread startup helpers.
//!
//! Source oracle: Float Out Boy v1.2.1 `third_party/float-out-boy/src/main.c:2439-2449`
//! spawns the main and aux threads after loader metadata setup and before the registration tail.

use super::FloatOutBoyShared;
use super::state::{
    ControllerInputSnapshot, ControllerInputSource, FloatOutBoyHapticAudioCommand,
    FloatOutBoyPackageState, MainLoopLocalState, snapshot_motor_config, snapshot_motor_runtime,
};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::FloatOutBoyConfigImage;
use core::time::Duration;
use vescpkg_rs::{
    AdcVoltage, AnalogPin, DigitalPin, Firmware, FirmwareEffects, FirmwareThreads,
    FixedRateLoopTiming, MotorTelemetry, OdometerMeters, ReadToken, ThreadPriority, WriteToken,
};
use vescpkg_rs::{SystemInstant, VescSeconds};

// C map: `LEDS_REFRESH_RATE` is `30` at `third_party/float-out-boy/src/leds.h:26`;
// `aux_thd` sleeps `1e6 / LEDS_REFRESH_RATE` at `third_party/float-out-boy/src/main.c:1155`.
const FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ: u32 = 30;
const FLOAT_OUT_BOY_AUX_LOOP_TIME_US: u32 = 1_000_000 / FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ;

const MAIN_WORKER_WORKING_AREA_BYTES: usize = 3_584;
const AUX_WORKER_WORKING_AREA_BYTES: usize = 3_072;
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

/// Main keeps motion and tilt history in its working area for the worker lifetime.
/// Aux owns a separate renderer allocation only when the strip is enabled.
type FloatOutBoyWorkerContext<'a> = WorkerContext<'a>;

struct WorkerContext<'a> {
    shared: &'a FloatOutBoyShared,
    firmware: Firmware,
    io: &'a mut FirmwareEffects,
}

impl WorkerContext<'_> {
    fn firmware(&self) -> Firmware {
        self.firmware
    }

    fn with_state_mut<R>(&mut self, f: impl FnOnce(&mut FloatOutBoyPackageState) -> R) -> R {
        self.shared.with_state_mut(self.io, f)
    }

    fn with_effects<R>(&mut self, f: impl FnOnce(&mut FirmwareEffects) -> R) -> R {
        f(self.io)
    }

    fn with_shared_state<R>(
        &mut self,
        f: impl FnOnce(&FloatOutBoyShared, &mut FirmwareEffects) -> R,
    ) -> R {
        f(self.shared, self.io)
    }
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
pub(crate) fn spawn_float_out_boy_threads(
    ctx: &mut vescpkg_rs::PackageStartContext<'_, crate::FloatOutBoyPackage>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    let firmware = ctx.firmware();
    let telemetry = firmware.telemetry();
    let odometer = telemetry.odometer();
    let settings = firmware.settings();
    let orientation = firmware.imu().orientation();
    let shared = ctx.shared();
    shared.with_state_mut(ctx.effects(), |state| {
        initialize_float_out_boy_runtime_state(state, &telemetry, settings, orientation, odometer);
    });
    ctx.spawn_worker::<FloatOutBoyMainWorker, MAIN_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB main"),
        (),
    )?;
    ctx.spawn_worker::<FloatOutBoyAuxWorker, AUX_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB aux"),
        (),
    )
}

struct ActiveConfigSlot {
    image: FloatOutBoyConfigImage,
    write_token: Option<WriteToken>,
}

struct ConfigSlot(Option<ActiveConfigSlot>);

impl ConfigSlot {
    const fn empty() -> Self {
        Self(None)
    }

    fn activate(&mut self) -> Option<&mut ActiveConfigSlot> {
        self.0 = Some(ActiveConfigSlot {
            image: FloatOutBoyConfigImage::default(),
            write_token: None,
        });
        self.0.as_mut()
    }

    fn has_write(&self) -> bool {
        self.0
            .as_ref()
            .is_some_and(|slot| slot.write_token.is_some())
    }

    #[cfg(test)]
    fn into_write(self) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        let slot = self.0?;
        Some((slot.image, slot.write_token?))
    }
}

enum MainThreadTickOutcome {
    Finished(Option<FloatOutBoyBeeperLevel>),
    Pending {
        config_read_token: Option<ReadToken>,
        alert_level: Option<FloatOutBoyBeeperLevel>,
    },
}

fn prepare_main_thread_state_tick(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    firmware: Firmware,
    input: ControllerInputSnapshot,
    sample: &super::state::MainSample,
    config_slot: &mut ConfigSlot,
) -> (
    MainThreadTickOutcome,
    Option<FloatOutBoyHapticAudioCommand>,
    Option<super::state::DataRecorderTrigger>,
    Option<vescpkg_rs::SampleRate>,
) {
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
    let (config_read_token, audio, recorder_trigger) = state
        .refresh_main_loop_runtime_state_elapsed(
            local,
            sample,
            &firmware.imu(),
            &firmware.motor(),
            system_time_ticks,
        );
    let recorder_sample_rate = state.take_changed_imu_filter_frequency();
    // Assign only on success. Copying the entire slot also copies ~288 bytes
    // under the lock on every idle ARM tick.
    if config_read_token.is_none()
        && state.can_begin_deferred_config_persistence(system_time_ticks)
        && let Some(slot) = config_slot.activate()
    {
        slot.write_token =
            state.begin_deferred_config_persistence_into(system_time_ticks, &mut slot.image);
    }
    let outcome = if config_read_token.is_some() || config_slot.has_write() {
        MainThreadTickOutcome::Pending {
            config_read_token,
            alert_level,
        }
    } else {
        MainThreadTickOutcome::Finished(take_beeper_output(state, local, alert_level))
    };
    (outcome, audio, recorder_trigger, recorder_sample_rate)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn finish_pending_main_thread_tick(
    ctx: &mut FloatOutBoyWorkerContext,
    local: &mut MainLoopLocalState,
    config_read_token: Option<ReadToken>,
    config_slot: &mut ConfigSlot,
    alert_level: Option<FloatOutBoyBeeperLevel>,
) -> Option<FloatOutBoyBeeperLevel> {
    if let Some(token) = config_read_token
        && let Some(slot) = config_slot.activate()
    {
        let outcome = ctx.with_effects(|effects| {
            super::state::load_persisted_config_into(effects, &mut slot.image)
        });
        let now = ctx.firmware().clock().now();
        ctx.with_state_mut(|state| {
            state.begin_restore_persisted_config(&slot.image, outcome, now);
            state.finish_config_eeprom_read(token);
        });
        ctx.with_effects(|effects| super::state::migrate_legacy_firmware_imu_settings(effects));
        let clock = ctx.firmware().clock();
        ctx.with_state_mut(|state| {
            state.alert_after_configure();
            slot.write_token =
                state.begin_deferred_config_persistence_into(clock.now(), &mut slot.image);
        });
    }

    let written = if let Some(slot) = config_slot.0.as_mut()
        && let Some(token) = slot.write_token.take()
    {
        let stored =
            ctx.with_effects(|effects| super::state::store_persisted_config(effects, &slot.image));
        ctx.with_effects(|effects| super::state::migrate_legacy_firmware_imu_settings(effects));
        Some((token, stored, ctx.firmware().clock().now()))
    } else {
        None
    };

    ctx.with_state_mut(|state| {
        if let Some((token, stored, finished_at)) = written {
            state.finish_config_persistence(token, stored, finished_at);
        }
        take_beeper_output(state, local, alert_level)
    })
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup_config(
    ctx: &mut FloatOutBoyWorkerContext,
    startup_time: SystemInstant,
) -> bool {
    let configure = |state: &mut FloatOutBoyPackageState, fallback| {
        state.begin_startup_configure(fallback, startup_time);
        state.initialize_imu_timeout(startup_time);
        state.should_configure_beeper_on_startup()
    };
    if let Some(result) = ctx.with_state_mut(|state| {
        state
            .startup_config_seeded()
            .then(|| configure(state, None))
    }) {
        return result;
    }
    let mut config = FloatOutBoyConfigImage::default();
    let outcome =
        ctx.with_effects(|effects| super::state::load_persisted_config_into(effects, &mut config));
    ctx.with_state_mut(|state| configure(state, Some((&config, outcome))))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(ctx: &mut FloatOutBoyWorkerContext) -> (SystemInstant, bool) {
    let startup_time = ctx.firmware().clock().now();
    let configure_beeper = run_main_thread_startup_config(ctx, startup_time);
    if configure_beeper {
        let _ = ctx
            .firmware()
            .gpio()
            .write_digital(DigitalPin::PPM, FloatOutBoyBeeperLevel::Low);
    }
    ctx.with_effects(|effects| super::state::migrate_legacy_firmware_imu_settings(effects));
    let imu_frequency = ctx.firmware().settings().imu_sample_rate();
    let frequency_epoch = ctx.firmware().clock().now();
    // Publish startup config immediately so the aux thread initializes LEDs.
    let imu_filter_frequency = ctx.with_state_mut(|state| {
        state.finish_startup_configure();
        state.initialize_frequency_tracking(imu_frequency, frequency_epoch)
    });
    ctx.with_shared_state(|shared, io| {
        shared.configure_data_recorder_sample_rate(imu_filter_frequency, io);
        shared.signal_startup();
    });
    (startup_time, configure_beeper)
}

pub(crate) struct FloatOutBoyMainWorker {
    local: MainLoopLocalState,
    timing: FixedRateLoopTiming,
    loop_timer: vescpkg_rs::HighResInstant,
}

fn run_main_tick(
    ctx: &mut FloatOutBoyWorkerContext,
    local: &mut MainLoopLocalState,
    elapsed: VescSeconds,
) -> Option<FloatOutBoyBeeperLevel> {
    let firmware = ctx.firmware();
    let imu_telemetry = ctx.shared.read_imu_telemetry();
    let sample = super::state::MainSample {
        footpads: read_float_out_boy_footpads(firmware.gpio()),
        telemetry: snapshot_motor_runtime(&firmware.telemetry()),
        elapsed,
    };
    let mut config_slot = ConfigSlot::empty();
    let mut prepare =
        |state: &mut FloatOutBoyPackageState, local: &mut MainLoopLocalState, input| {
            if let Some(tel) = imu_telemetry {
                state.ingest_imu_telemetry(tel);
            }
            prepare_main_thread_state_tick(state, local, firmware, input, &sample, &mut config_slot)
        };

    // Physical inputs are sampled before the state lock. refresh_controller_input
    // drops a sample whose source no longer matches the committed config.
    let source = ctx.shared.runtime_flags().controller_input_source();
    let input = match source {
        ControllerInputSource::Disabled => ControllerInputSnapshot::DISABLED,
        source => ControllerInputSnapshot::sample(source, firmware.inputs(), || {
            firmware.clock().high_res_now()
        }),
    };
    // Drain any IMU recorder samples from the preceding 2 ms window against
    // the ride snapshot that was live when they fired, before Main updates it.
    ctx.with_shared_state(FloatOutBoyShared::drain_recorder_queue);
    let (outcome, audio, recorder_trigger, recorder_sample_rate) =
        ctx.with_state_mut(|state| prepare(state, local, input));
    ctx.with_shared_state(|shared, io| {
        if let Some(rate) = recorder_sample_rate {
            shared.configure_data_recorder_sample_rate(rate, io);
        }
        if let Some(trigger) = recorder_trigger {
            shared.trigger_data_recorder(trigger, io);
        }
    });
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
            &mut config_slot,
            alert_level,
        ),
    }
}

impl vescpkg_rs::Worker<FloatOutBoyShared> for FloatOutBoyMainWorker {
    type Seed = ();

    fn start(
        shared: &FloatOutBoyShared,
        _seed: Self::Seed,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Self> {
        let mut ctx = FloatOutBoyWorkerContext {
            shared,
            firmware: *fw,
            io,
        };
        let (startup_time, beeper_pin_configured) = run_main_thread_startup(&mut ctx);
        Some(Self {
            local: MainLoopLocalState::from_startup(startup_time, beeper_pin_configured),
            timing: FixedRateLoopTiming::from_sample_rate(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            ),
            loop_timer: ctx.firmware().clock().high_res_now(),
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
        let mut ctx = FloatOutBoyWorkerContext {
            shared,
            firmware: *fw,
            io,
        };
        let firmware = ctx.firmware();
        let elapsed = firmware.clock().high_res_elapsed_since(self.loop_timer);
        self.loop_timer = firmware.clock().high_res_now();
        if let Some(level) = run_main_tick(&mut ctx, &mut self.local, elapsed) {
            let _ = firmware.gpio().write_digital(DigitalPin::PPM, level);
        }
        Some(
            self.timing
                .sleep_after_work(firmware.clock().high_res_elapsed_since(self.loop_timer)),
        )
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_thread_startup(ctx: &mut FloatOutBoyWorkerContext) -> Option<OdometerMeters> {
    let firmware = ctx.firmware();
    let threads = firmware.threads();
    let configured = ctx.shared.runtime_flags().startup_configured();
    let ready = if configured {
        !threads.should_terminate()
    } else {
        let startup_signal =
            ctx.with_shared_state(|shared, _io| shared.startup_signal().clone_handle());
        startup_signal.wait_until(&threads, AUX_STARTUP_WAIT_TIMEOUT, || {
            Some(ctx.shared.runtime_flags().startup_configured())
        })?
    };
    if !ready {
        return None;
    }
    let (first, second) = read_float_out_boy_footpads(firmware.gpio());
    let odometer = ctx.with_state_mut(|state| {
        state.setup_loaded_led_hardware_after_threads(first, second);
        state.take_aux_initial_odometer()
    });
    if let Ok(priority) = ThreadPriority::try_new(-1) {
        let _ = threads.set_priority(priority);
    }
    Some(odometer.unwrap_or_else(|| firmware.telemetry().odometer()))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_led_step(
    ctx: &mut FloatOutBoyWorkerContext,
    internal_leds: &mut super::state::FloatOutBoyInternalLedOwner,
    system_time_ticks: SystemInstant,
    imu_sample_rate: vescpkg_rs::SampleRate,
) {
    let imu_telemetry = ctx.shared.read_imu_telemetry();
    let (snapshot, sample_rate) = ctx.with_state_mut(|state| {
        if let Some(tel) = imu_telemetry {
            state.ingest_imu_telemetry(tel);
        }
        state.recalibrate_imu_frequency(imu_sample_rate, system_time_ticks);
        let (led_step, rate) =
            prepare_float_out_boy_aux_thread_tick(state, internal_leds, system_time_ticks);
        (
            led_step,
            rate.or_else(|| state.take_changed_imu_filter_frequency()),
        )
    });
    if let Some(sample_rate) = sample_rate {
        ctx.with_shared_state(|shared, io| {
            shared.configure_data_recorder_sample_rate(sample_rate, io);
        });
    }
    // Render and update WS2812 DMA outside the package state lock.
    let current_time = if snapshot.needs_clock() {
        ctx.firmware().clock().uptime().as_seconds()
    } else {
        0.0
    };
    let telemetry = ctx.firmware().telemetry();
    let outcome = internal_leds.run_step(&snapshot, &telemetry, current_time, |_| {});
    if snapshot.needs_publication(&outcome) {
        ctx.with_state_mut(|state| state.finish_internal_led_step(outcome));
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
        ctx: &mut FloatOutBoyWorkerContext,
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
            && !ctx.shared.runtime_flags().is_running();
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
            ctx.with_state_mut(|state| state.refresh_aux_motor_config(config));
            self.last_motor_config_refresh = now;
        }
    }
}

impl vescpkg_rs::Worker<FloatOutBoyShared> for FloatOutBoyAuxWorker {
    type Seed = ();

    fn start(
        shared: &FloatOutBoyShared,
        _seed: Self::Seed,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Self> {
        let mut ctx = FloatOutBoyWorkerContext {
            shared,
            firmware: *fw,
            io,
        };
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        let initial_odometer = run_aux_thread_startup(&mut ctx)?;
        Some(Self {
            internal_leds: super::state::FloatOutBoyInternalLedOwner::new(),
            backup_odometer: initial_odometer,
            backup_failed_at: None,
            last_motor_config_refresh: SystemInstant::default(),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(
        &mut self,
        shared: &FloatOutBoyShared,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        let mut ctx = FloatOutBoyWorkerContext {
            shared,
            firmware: *fw,
            io,
        };
        let firmware = ctx.firmware();
        let odometer = firmware.telemetry().odometer();
        let system_time_ticks = firmware.clock().now();
        run_aux_led_step(
            &mut ctx,
            &mut self.internal_leds,
            system_time_ticks,
            firmware.settings().imu_sample_rate(),
        );
        self.housekeeping(&mut ctx, odometer, system_time_ticks);
        Some(Duration::from_micros(u64::from(
            FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
        )))
    }
}

#[cfg(test)]
mod tests;
