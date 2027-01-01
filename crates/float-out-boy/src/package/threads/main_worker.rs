//! Main owns the ride state, the 500 Hz control tick, and parked flash writes.

use crate::beeper::FloatOutBoyBeeperLevel;
use crate::package::FloatOutBoyShared;
use crate::package::state::{
    self, BeeperOutput, ConfigPersistenceOutcome, ControllerInputSnapshot, ControllerInputSource,
    FloatOutBoyHapticAudioCommand, FloatOutBoyPackageState, MainWorkerSeed, snapshot_motor_runtime,
};
use core::time::Duration;
use vescpkg_rs::FirmwareThreads;
use vescpkg_rs::{
    AdcVoltage, AnalogPin, DigitalPin, Firmware, FirmwareEffects, FixedRateLoopTiming,
    OdometerMeters, SystemInstant, VescSeconds,
};

use super::main_inputs::{drain_bms_sample_mailbox, drain_main_inputs};

const BACKUP_DISTANCE_METERS: u64 = 200;
const BACKUP_RETRY_COOLDOWN: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_secs(5);
const MAIN_FREQ_CHECK_DIVIDER: u8 = 16;
const FREQUENCY_CHECK_SPACING: u8 = MAIN_FREQ_CHECK_DIVIDER / 2;

impl BeeperOutput {
    fn apply(self, gpio: vescpkg_rs::Gpio, pin: &mut Option<vescpkg_rs::OwnedDigitalOutputPin>) {
        match self {
            Self::Release => *pin = None,
            Self::Hold => {}
            Self::Write(level) => {
                if pin.is_none() {
                    *pin = gpio
                        .into_digital_output(DigitalPin::PPM, vescpkg_rs::DigitalOutputMode::Output)
                        .ok();
                }
                if let Some(pin) = pin {
                    let _ = pin.write(level);
                }
            }
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn execute_pending_persistence(
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    if let Some(kind) = state.take_queued_config_restore()
        && state.execute_queued_config_restore(io, kind, now, should_terminate)
            == ConfigPersistenceOutcome::Attempted
    {
        return true;
    }
    state.flush_parked_config_persistence(io, now, true, should_terminate)
        == ConfigPersistenceOutcome::Attempted
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn maybe_store_odometer_backup(
    state: &FloatOutBoyPackageState,
    io: &mut FirmwareEffects,
    firmware: Firmware,
    now: SystemInstant,
    should_terminate: bool,
    backup_odometer: &mut OdometerMeters,
    backup_failed_at: &mut Option<SystemInstant>,
) {
    if let Some(backup) = DueBackup::check(
        firmware.telemetry().odometer(),
        now,
        backup_odometer,
        backup_failed_at,
    ) && let Some(proof) = state.prove_parked_for_backup(now, should_terminate)
    {
        backup.store(proof, io, firmware);
    }
}

/// The distance and retry window are fixed until this tick's attempt is consumed.
struct DueBackup<'a> {
    now: SystemInstant,
    baseline: &'a mut OdometerMeters,
    failed_at: &'a mut Option<SystemInstant>,
}

impl<'a> DueBackup<'a> {
    fn check(
        current: OdometerMeters,
        now: SystemInstant,
        baseline: &'a mut OdometerMeters,
        failed_at: &'a mut Option<SystemInstant>,
    ) -> Option<Self> {
        let Some(distance) = current.as_meters().checked_sub(baseline.as_meters()) else {
            *baseline = current;
            return None;
        };
        (distance > BACKUP_DISTANCE_METERS
            && failed_at
                .is_none_or(|then| now.wrapping_duration_since(then) > BACKUP_RETRY_COOLDOWN))
        .then_some(Self {
            now,
            baseline,
            failed_at,
        })
    }

    fn store(self, proof: state::ParkedBackupProof, io: &mut FirmwareEffects, firmware: Firmware) {
        if state::store_backup_when_parked(io, proof).is_ok() {
            *self.baseline = firmware.telemetry().odometer();
            *self.failed_at = None;
        } else {
            *self.failed_at = Some(self.now);
            let _ = io.log_cstr(c"backup fail");
        }
    }
}

struct MainTickOutputs {
    audio: Option<FloatOutBoyHapticAudioCommand>,
    recorder_trigger: Option<state::DataRecorderTrigger>,
    recorder_sample_rate: Option<vescpkg_rs::SampleRate>,
    alert_level: Option<FloatOutBoyBeeperLevel>,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn prepare_main_thread_state_tick_at(
    state: &mut FloatOutBoyPackageState,
    firmware: Firmware,
    input: ControllerInputSnapshot,
    sample: &state::MainSample,
    system_time_ticks: SystemInstant,
) -> MainTickOutputs {
    let age = match input.source() {
        ControllerInputSource::Disabled => VescSeconds::ZERO,
        _ => firmware.clock().high_res_elapsed_since(input.sampled_at()),
    };
    state.refresh_controller_input(input, system_time_ticks, age);
    let alert_level = state.beeper.tick_at(system_time_ticks);
    let effects = state.refresh_main_loop_runtime_state_elapsed(
        sample,
        &firmware.imu(),
        firmware.motor(),
        system_time_ticks,
    );
    if let Some(kind) = effects.restore {
        state.queue_config_restore(kind);
    }
    MainTickOutputs {
        audio: effects.audio,
        recorder_trigger: effects.recorder_trigger,
        recorder_sample_rate: state.take_changed_imu_filter_frequency(),
        alert_level,
    }
}

#[cfg(test)]
pub(super) fn prepare_main_thread_state_tick(
    state: &mut FloatOutBoyPackageState,
    firmware: Firmware,
    input: ControllerInputSnapshot,
    sample: &state::MainSample,
) -> (
    Option<FloatOutBoyBeeperLevel>,
    Option<FloatOutBoyHapticAudioCommand>,
    Option<state::DataRecorderTrigger>,
    Option<vescpkg_rs::SampleRate>,
) {
    // A callback can commit during sampling. Read time under exclusive ownership
    // so that callback cannot appear to be in the future.
    let system_time_ticks = firmware.clock().now();
    let outputs =
        prepare_main_thread_state_tick_at(state, firmware, input, sample, system_time_ticks);
    (
        outputs.alert_level,
        outputs.audio,
        outputs.recorder_trigger,
        outputs.recorder_sample_rate,
    )
}

struct MainStartupOutcome {
    main_state: vescpkg_rs::OwnerPerm<state::MainStateTag>,
    publisher: state::RunningPublisher,
    beeper_pin: Option<vescpkg_rs::OwnedDigitalOutputPin>,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(
    shared: &FloatOutBoyShared,
    mut seed: MainWorkerSeed,
    firmware: Firmware,
    io: &mut FirmwareEffects,
) -> Option<MainStartupOutcome> {
    let startup_time = firmware.clock().now();
    let beeper = shared.main_state.with_mut(&mut seed.main_state, |state| {
        state.begin_startup_configure(io, startup_time);
        state.imu_timeout.init(startup_time);
        state.beeper_output(false, None)
    })?;
    let mut beeper_pin = None;
    beeper.apply(firmware.gpio(), &mut beeper_pin);
    state::migrate_legacy_firmware_imu_settings(io);
    let imu_frequency = firmware.settings().imu_sample_rate();
    let frequency_epoch = firmware.clock().now();
    // Publish startup config immediately so the aux thread initializes LEDs.
    let (imu_filter_frequency, publisher) =
        shared.main_state.with_mut(&mut seed.main_state, |state| {
            state.engage_ticks = startup_time;
            state.last_idle_ticks = startup_time;
            state.finish_startup_configure();
            drain_bms_sample_mailbox(shared, state);
            let rate = state.initialize_frequency_tracking(imu_frequency, frequency_epoch);
            (rate, shared.publish_ready(state, seed.tx, frequency_epoch))
        })?;
    shared.update_recorder(state::DataRecorderOperation::Rate(imu_filter_frequency), io);
    shared.signal_startup();
    Some(MainStartupOutcome {
        main_state: seed.main_state,
        publisher,
        beeper_pin,
    })
}

pub(crate) struct FloatOutBoyMainWorker {
    main_state: vescpkg_rs::OwnerPerm<state::MainStateTag>,
    publisher: state::RunningPublisher,
    pub(super) beeper_pin: Option<vescpkg_rs::OwnedDigitalOutputPin>,
    timing: FixedRateLoopTiming,
    loop_timer: vescpkg_rs::HighResInstant,
    pub(super) backup_odometer: OdometerMeters,
    pub(super) backup_failed_at: Option<SystemInstant>,
    footpad_adcs: Option<(vescpkg_rs::OwnedAnalogPin, vescpkg_rs::OwnedAnalogPin)>,
    freq_check_counter: u8,
    tune_order: u8,
}

impl FloatOutBoyMainWorker {
    #[cold]
    fn acquire_footpad_adcs(&mut self, gpio: vescpkg_rs::Gpio) {
        if let Ok(adc1) = gpio.into_analog(AnalogPin::ADC1)
            && let Ok(adc2) = gpio.into_analog(AnalogPin::ADC2)
        {
            self.footpad_adcs = Some((adc1, adc2));
        }
    }

    fn read_footpads(&mut self, gpio: vescpkg_rs::Gpio) -> (AdcVoltage, AdcVoltage) {
        if self.footpad_adcs.is_none() {
            self.acquire_footpad_adcs(gpio);
        }
        let zero = AdcVoltage::new(vescpkg_rs::Voltage::ZERO);
        if let Some((adc1, adc2)) = &self.footpad_adcs {
            (adc1.read().unwrap_or(zero), adc2.read().unwrap_or(zero))
        } else {
            (zero, zero)
        }
    }

    fn run_tick(
        &mut self,
        shared: &FloatOutBoyShared,
        firmware: Firmware,
        io: &mut FirmwareEffects,
        elapsed: VescSeconds,
    ) {
        let sample = state::MainSample {
            footpads: self.read_footpads(firmware.gpio()),
            telemetry: snapshot_motor_runtime(firmware.telemetry()),
            elapsed,
        };

        let phase = self.freq_check_counter;
        self.freq_check_counter = phase.wrapping_add(1).wrapping_rem(MAIN_FREQ_CHECK_DIVIDER);
        let clock = firmware.clock();
        let effects = shared.main_state.with_mut(&mut self.main_state, |state| {
            // Sample the owned configuration before draining edits. Commit still
            // rejects a stale sample or a source changed during the drain.
            let source = state.controller_input_source();
            let input = match source {
                ControllerInputSource::Disabled => ControllerInputSnapshot::DISABLED,
                source => ControllerInputSnapshot::sample(source, firmware.inputs(), || {
                    firmware.clock().high_res_now()
                }),
            };
            // Pair queued IMU frames with the previous tick before ingesting new inputs.
            shared.try_drain_recorder_queue(state, io);
            let drain_now = clock.now();
            let should_terminate = firmware.threads().should_terminate();
            let wrote_in_drain = drain_main_inputs(
                shared,
                self.publisher.receiver(),
                &mut self.tune_order,
                state,
                io,
                drain_now,
                should_terminate,
            );
            // Poll on the first tick, then every 32 ms, independent of LED retries.
            if phase == 0 {
                state.recalibrate_imu_frequency(firmware.settings().imu_sample_rate(), drain_now);
            }
            shared.with_imu_sample(|sample| state.ingest_imu_telemetry(sample));
            // Read time after ingesting IMU telemetry so a sample committed
            // during sampling or drain cannot appear to be in the future.
            let now = clock.now();
            let outputs = prepare_main_thread_state_tick_at(state, firmware, input, &sample, now);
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
            // Stagger the two tracker checks without changing their cadence.
            if phase.is_multiple_of(FREQUENCY_CHECK_SPACING) {
                let running = state.is_running();
                if phase == 0 {
                    state.check_main_frequency(running, now);
                } else {
                    state.request_imu_frequency_check(running, now);
                }
            }
            let level = state.beeper.take_level().or(outputs.alert_level);
            let beeper = state.beeper_output(self.beeper_pin.is_some(), level);
            self.publisher.publish_tick(shared, state, now);
            let operation = match outputs.recorder_trigger {
                Some(state::DataRecorderTrigger::Start) => {
                    Some(state::DataRecorderOperation::Start {
                        rate: outputs.recorder_sample_rate,
                    })
                }
                Some(state::DataRecorderTrigger::Stop) => {
                    Some(state.data_recorder_stop_operation(outputs.recorder_sample_rate))
                }
                None => outputs
                    .recorder_sample_rate
                    .map(state::DataRecorderOperation::Rate),
            };
            if let Some(operation) = operation {
                shared.update_recorder(operation, io);
            }
            (outputs.audio, beeper)
        });

        if let Some((audio, beeper)) = effects {
            if let Some(command) = audio {
                command.apply(firmware.audio());
            }
            beeper.apply(firmware.gpio(), &mut self.beeper_pin);
        }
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
        let MainStartupOutcome {
            main_state,
            publisher,
            beeper_pin,
        } = run_main_thread_startup(shared, seed, *fw, io)?;
        let backup_odometer = fw.telemetry().odometer();
        let mut worker = Self {
            main_state,
            publisher,
            beeper_pin,
            timing: FixedRateLoopTiming::from_sample_rate(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            ),
            loop_timer: fw.clock().high_res_now(),
            backup_odometer,
            backup_failed_at: None,
            footpad_adcs: None,
            freq_check_counter: 0,
            tune_order: 0,
        };
        worker.acquire_footpad_adcs(fw.gpio());
        Some(worker)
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
        let clock = fw.clock();
        let elapsed = clock.high_res_elapsed_since(self.loop_timer);
        self.loop_timer = clock.high_res_now();
        self.run_tick(shared, *fw, io, elapsed);
        Some(
            self.timing
                .sleep_after_work(clock.high_res_elapsed_since(self.loop_timer)),
        )
    }
}
