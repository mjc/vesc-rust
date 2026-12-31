//! Main owns the ride state, the 500 Hz control tick, and parked flash writes.

use crate::beeper::FloatOutBoyBeeperLevel;
use crate::package::FloatOutBoyShared;
use crate::package::state::{
    self, ConfigPersistenceOutcome, ControllerInputSnapshot, ControllerInputSource,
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

fn take_beeper_output(
    state: &mut FloatOutBoyPackageState,
    beeper_pin_configured: &mut bool,
    alert_level: Option<FloatOutBoyBeeperLevel>,
) -> Option<FloatOutBoyBeeperLevel> {
    let level = state.beeper.take_level().or(alert_level);
    let configure = state.take_beeper_configuration_request(beeper_pin_configured);
    if !*beeper_pin_configured {
        return None;
    }
    level.or(configure.then_some(FloatOutBoyBeeperLevel::Low))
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
        if state::store_backup_when_parked(io, proof).is_ok() {
            *backup_odometer = firmware.telemetry().odometer();
            *backup_failed_at = None;
        } else {
            *backup_failed_at = Some(now);
            let _ = io.log_cstr(c"backup fail");
        }
    }
}

#[derive(Default)]
struct MainTickOutputs {
    beeper_configured: bool,
    beeper_level: Option<FloatOutBoyBeeperLevel>,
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
    outputs: &mut MainTickOutputs,
) {
    let age = match input.source() {
        ControllerInputSource::Disabled => VescSeconds::ZERO,
        _ => firmware.clock().high_res_elapsed_since(input.sampled_at()),
    };
    state.refresh_controller_input(input, system_time_ticks, age);
    outputs.alert_level = state.beeper.tick_at(system_time_ticks);
    let effects = state.refresh_main_loop_runtime_state_elapsed(
        sample,
        &firmware.imu(),
        firmware.motor(),
        system_time_ticks,
    );
    if let Some(kind) = effects.restore {
        state.queue_config_restore(kind);
    }
    outputs.audio = effects.audio;
    outputs.recorder_trigger = effects.recorder_trigger;
    outputs.recorder_sample_rate = state.take_changed_imu_filter_frequency();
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
    let mut outputs = MainTickOutputs::default();
    prepare_main_thread_state_tick_at(
        state,
        firmware,
        input,
        sample,
        system_time_ticks,
        &mut outputs,
    );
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
    let configure_beeper = shared.main_state.with_mut(&mut seed.main_state, |state| {
        state.begin_startup_configure(io, startup_time);
        state.imu_timeout.init(startup_time);
        state.should_configure_beeper_on_startup()
    })?;
    let mut beeper_pin = None;
    if configure_beeper
        && let Ok(mut pin) = firmware
            .gpio()
            .into_digital_output(DigitalPin::PPM, vescpkg_rs::DigitalOutputMode::Output)
    {
        let _ = pin.write(FloatOutBoyBeeperLevel::Low);
        beeper_pin = Some(pin);
    }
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
    shared.configure_data_recorder_sample_rate(imu_filter_frequency, io);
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
        let sample = state::MainSample {
            footpads: self.read_footpads(firmware.gpio()),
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

        let mut outputs = MainTickOutputs {
            beeper_configured: self.beeper_pin.is_some(),
            ..MainTickOutputs::default()
        };
        let clock = firmware.clock();
        let _ = shared.main_state.with_mut(&mut self.main_state, |state| {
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
            shared.with_imu_sample(|sample| state.ingest_imu_telemetry(sample));
            // Read time after ingesting IMU telemetry so a sample committed
            // during sampling or drain cannot appear to be in the future.
            let now = clock.now();
            prepare_main_thread_state_tick_at(state, firmware, input, &sample, now, &mut outputs);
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
                outputs.recorder_sample_rate = Some(rate);
            }
            outputs.beeper_level =
                take_beeper_output(state, &mut outputs.beeper_configured, outputs.alert_level);
            self.publisher.publish_tick(shared, state, now);
        });

        if let Some(rate) = outputs.recorder_sample_rate {
            shared.configure_data_recorder_sample_rate(rate, io);
        }
        if let Some(trigger) = outputs.recorder_trigger {
            shared.trigger_data_recorder(trigger, io);
        }
        if let Some(command) = outputs.audio {
            command.apply(firmware.audio());
        }
        self.apply_beeper_output(
            firmware.gpio(),
            outputs.beeper_configured,
            outputs.beeper_level,
        );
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
