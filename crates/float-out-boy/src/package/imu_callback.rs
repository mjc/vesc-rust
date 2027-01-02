use super::FloatOutBoyShared;
use super::motor_control::{
    DriveSource, IdleBrakeState, MotorCommand, MotorControl, ParkingBrakeMode,
};
use super::state::frequency_tracker::{
    FrequencyTracker, LatencyTracker, TRACKING_POLICY, balance_filter_accel_smoothing,
    imu_start_frequency,
};
use super::state::remote_control::MoveError;
use super::state::{
    ControlAttitude, FloatOutBoyFlywheelOffsets, MainWriterTag, RecorderProdTag, RecorderSampler,
};
use crate::balance::{BalanceFilter, LoopConfig, LoopInput, LoopState};
use crate::config::{
    DEFAULT_BRAKE_CURRENT, DEFAULT_MAHONY_KP, DEFAULT_MAHONY_KP_ROLL, DEFAULT_PARKING_BRAKE_MODE,
    FloatOutBoyConfig,
};
use crate::motor_torque::{MotorTorque, MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use vescpkg_rs::{
    Angle, DirectionalCurrentLimits, ElectricalSpeed, Firmware, FirmwareClock, FirmwareMotorOutput,
    Frequency, HighResInstant, ImuReadSample, MahonyPitchGain, MahonyRollGain, MotorCurrent,
    MotorCurrentLimit, NoSlowIo, ProducerPerm, Ratio, Rpm, SampleRate, SeqlockField, SystemInstant,
    VescSeconds, WireByte, WriterPerm,
};

/// Distinct causality domain for Main-published IMU configuration snapshots.
pub(in crate::package) struct ImuCfgTag;

/// Distinct causality domain for Main-published IMU event snapshots.
pub(in crate::package) struct ImuEventsTag;

/// Zero-sized capability tag for the IMU -> Main telemetry seqlock.
pub(in crate::package) struct ImuToMainTag;

/// Zero-sized write permissions passed from `FloatOutBoyShared` init to `FloatOutBoyImuRead`.
pub(in crate::package) struct ImuChannelPerms {
    pub(in crate::package) imu_tx: WriterPerm<ImuToMainTag>,
    pub(in crate::package) recorder_tx: ProducerPerm<RecorderProdTag>,
}

/// Discriminant for [`ImuToneCommand`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
pub(in crate::package) enum ImuToneKind {
    #[default]
    None,
    Stop,
    PlayTone,
    PlayClick,
}

/// Motor-current tone command published from Main to IMU.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct ImuToneCommand {
    kind: ImuToneKind,
    frequency: Frequency,
    intensity: MotorCurrent,
    click_current: WireByte,
}

impl ImuToneCommand {
    const ZERO: Self = Self {
        kind: ImuToneKind::None,
        frequency: Frequency::from_hertz(0.0),
        intensity: MotorCurrent::ZERO,
        click_current: WireByte::new(0),
    };

    pub(in crate::package) const fn stop() -> Self {
        Self {
            kind: ImuToneKind::Stop,
            ..Self::ZERO
        }
    }

    pub(in crate::package) const fn play_tone(
        frequency: Frequency,
        intensity: MotorCurrent,
    ) -> Self {
        Self {
            kind: ImuToneKind::PlayTone,
            frequency,
            intensity,
            ..Self::ZERO
        }
    }

    pub(in crate::package) const fn play_click(current: WireByte) -> Self {
        Self {
            kind: ImuToneKind::PlayClick,
            click_current: current,
            ..Self::ZERO
        }
    }

    pub(in crate::package) fn apply(self, motor: &mut MotorControl, rate: SampleRate) {
        match self.kind {
            ImuToneKind::None => {}
            ImuToneKind::Stop => motor.stop_tone(),
            ImuToneKind::PlayTone => motor.play_tone(self.frequency, self.intensity, rate),
            ImuToneKind::PlayClick => motor.play_click(self.click_current, rate),
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
pub(in crate::package) enum ImuRateUpdate {
    Initialize,
    #[default]
    Recalibrate,
}

/// Fast per-tick control snapshot published from Main to IMU.
#[derive(Debug, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuFast {
    pub(in crate::package) cfg_ver: vescpkg_rs::SeqlockVersion<ImuCfgTag>,
    pub(in crate::package) events_ver: vescpkg_rs::SeqlockVersion<ImuEventsTag>,
    pub(in crate::package) smoothed_motor_erpm: Rpm,
    #[seqlock(via = u8, encode = FloatOutBoyMode::id, decode = decode_mode)]
    pub(in crate::package) mode: FloatOutBoyMode,
    pub(in crate::package) request: MotorRequest,
}

fn decode_mode(raw: u8) -> FloatOutBoyMode {
    FloatOutBoyMode::from_wire_id(raw).unwrap_or_default()
}

impl MainToImuFast {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MainToImuFast {
            zeroed { smoothed_motor_erpm: vescpkg_rs::pin_init::zeroed() },
            cfg_ver: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            events_ver: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            mode: FloatOutBoyMode::Normal,
            request: MotorRequest::IdleBrake,
        })
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, SeqlockField)]
#[seqlock(inline)]
pub(in crate::package) struct BalanceInput {
    pub(in crate::package) setpoint: Angle,
    pub(in crate::package) brake_tilt: Angle,
    pub(in crate::package) electrical_speed: ElectricalSpeed,
    pub(in crate::package) motor_current: MotorCurrent,
    pub(in crate::package) darkride: FloatOutBoyDarkRideState,
    pub(in crate::package) traction_control: bool,
}

/// Main chooses motor authority. Only the active request's inputs cross the seqlock.
#[derive(Debug, Clone, Copy, PartialEq, SeqlockField)]
#[repr(u8)]
pub(in crate::package) enum MotorRequest {
    Disabled,
    IdleBrake,
    ResumeBrake(IdleBrakeState),
    Remote(MoveError),
    Balance(BalanceInput),
}

/// Slow balance/filter/flywheel configuration payload compared across Main ticks.
#[derive(Debug, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuConfigPayload {
    pub(in crate::package) brake_current: MotorCurrent,
    pub(in crate::package) parking_brake_mode: ParkingBrakeMode,
    pub(in crate::package) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(in crate::package) motor_torque_constant: MotorTorqueConstant,
    pub(in crate::package) active_balance_loop_config: LoopConfig,
    pub(in crate::package) mahony_kp: MahonyPitchGain,
    pub(in crate::package) mahony_kp_roll: MahonyRollGain,
    pub(in crate::package) flywheel_offsets: FloatOutBoyFlywheelOffsets,
}

impl MainToImuConfigPayload {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MainToImuConfigPayload {
            zeroed {},
            brake_current: DEFAULT_BRAKE_CURRENT,
            parking_brake_mode: DEFAULT_PARKING_BRAKE_MODE,
            motor_current_limits: DirectionalCurrentLimits::default(),
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
            active_balance_loop_config: FloatOutBoyConfig::default_balance_loop_config(),
            mahony_kp: DEFAULT_MAHONY_KP,
            mahony_kp_roll: DEFAULT_MAHONY_KP_ROLL,
            flywheel_offsets: FloatOutBoyFlywheelOffsets::default(),
        })
    }
}

/// Main requests retained until the IMU observes their epochs.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuEventsPayload {
    pub(in crate::package) balance_reset_epoch: u32,
    tone_seq: u32,
    tone_cmd: ImuToneCommand,
    pub(in crate::package) imu_rate_epoch: u32,
    pub(in crate::package) imu_rate_update: ImuRateUpdate,
    pub(in crate::package) configured_imu_rate: SampleRate,
    pub(in crate::package) imu_rate_now: SystemInstant,
    pub(in crate::package) imu_check_epoch: u32,
    pub(in crate::package) imu_check_running: bool,
    pub(in crate::package) imu_check_now: SystemInstant,
}

impl MainToImuEventsPayload {
    pub(in crate::package) fn request_tone(&mut self, cmd: ImuToneCommand) {
        self.tone_seq = self.tone_seq.wrapping_add(1);
        self.tone_cmd = cmd;
    }

    pub(in crate::package) fn default_in_place()
    -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MainToImuEventsPayload {
            zeroed {
                balance_reset_epoch: vescpkg_rs::pin_init::zeroed(),
                tone_seq: vescpkg_rs::pin_init::zeroed(),
                imu_rate_epoch: vescpkg_rs::pin_init::zeroed(),
                imu_check_epoch: vescpkg_rs::pin_init::zeroed(),
            },
            tone_cmd: ImuToneCommand::ZERO,
            imu_rate_update: ImuRateUpdate::Recalibrate,
            configured_imu_rate: SampleRate::from_hertz(0.0),
            imu_rate_now: SystemInstant::from_ticks(0),
            imu_check_running: false,
            imu_check_now: SystemInstant::from_ticks(0),
        })
    }
}

/// Complete telemetry snapshot published from the 1 kHz IMU callback to Main/AppData.
#[derive(Debug, Clone, Copy, Default, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct ImuToMainTelemetry {
    pub(in crate::package) balance_current: MotorCurrent,
    pub(in crate::package) booster_torque: MotorTorque,
    pub(in crate::package) balance_pitch: Angle,
    pub(in crate::package) roll: Angle,
    pub(in crate::package) pitch: Angle,
    pub(in crate::package) imu_elapsed: VescSeconds,
    pub(in crate::package) imu_frequency: SampleRate,
    pub(in crate::package) imu_filter_frequency: SampleRate,
    pub(in crate::package) latency_excess_ms: f32,
    pub(in crate::package) last_sample_ticks: SystemInstant,
    pub(in crate::package) idle_brake: IdleBrakeState,
    pub(in crate::package) published: bool,
    pub(in crate::package) applied_balance_reset_epoch: u32,
}

/// Control inputs retained between samples. Events are consumed on commit.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ActiveControl {
    fast: MainToImuFast,
    cfg: MainToImuConfigPayload,
}

#[cfg(test)]
pub(in crate::package) struct MainToImuControl {
    pub(in crate::package) fast: MainToImuFast,
    pub(in crate::package) cfg: MainToImuConfigPayload,
    pub(in crate::package) events: MainToImuEventsPayload,
}

/// Exclusive 1 kHz IMU control-loop state.
///
/// Owned directly by [`FloatOutBoyImuRead`] in production (zero mutexes) and
/// reused by `#[cfg(test)]` helpers so production and tests execute the exact
/// same control math.
#[derive(Debug, Clone, PartialEq)]
pub(in crate::package) struct ImuCore {
    pub(in crate::package) balance_filter: BalanceFilter,
    pub(in crate::package) balance: LoopState,
    pub(in crate::package) motor_control: MotorControl,
    pub(in crate::package) latency_tracker: LatencyTracker,
    pub(in crate::package) imu_frequency: FrequencyTracker,
    pub(in crate::package) balance_filter_accel_smoothing: Ratio,
    pub(in crate::package) move_integral: MotorTorque,
    last_control: ActiveControl,
    last_balance_reset_epoch: u32,
    last_tone_seq: u32,
    last_imu_rate_epoch: u32,
    last_imu_check_epoch: u32,
}

impl ImuCore {
    fn init_in_place(filter: BalanceFilter) -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        let default_rate = SampleRate::from_hertz(620.0);
        vescpkg_rs::init_zeroed_in_place!(ImuCore {
            zeroed {
                move_integral: vescpkg_rs::pin_init::zeroed(),
                last_balance_reset_epoch: vescpkg_rs::pin_init::zeroed(),
                last_tone_seq: vescpkg_rs::pin_init::zeroed(),
                last_imu_rate_epoch: vescpkg_rs::pin_init::zeroed(),
                last_imu_check_epoch: vescpkg_rs::pin_init::zeroed(),
                last_control: vescpkg_rs::init_zeroed_in_place!(ActiveControl {
                    zeroed {
                        fast: MainToImuFast::default_in_place(),
                        cfg: MainToImuConfigPayload::default_in_place(),
                    },
                }),
            },
            balance_filter: filter,
            balance: LoopState::default(),
            motor_control: MotorControl::default(),
            latency_tracker: LatencyTracker::default(),
            imu_frequency: FrequencyTracker::new(
                default_rate,
                SystemInstant::from_ticks(0),
                TRACKING_POLICY,
            ),
            balance_filter_accel_smoothing: balance_filter_accel_smoothing(default_rate),
        })
    }

    fn install_control(&mut self, fast: &MainToImuFast) {
        // Adopt Main's timeout brake once, never on subsequent cached samples.
        if let MotorRequest::ResumeBrake(brake) = fast.request {
            self.motor_control.idle_brake = brake;
        }
        self.last_control.fast = *fast;
    }

    fn configure_filter(&mut self) {
        let cfg = &self.last_control.cfg;
        self.balance_filter
            .configure(cfg.mahony_kp, cfg.mahony_kp_roll);
    }

    pub(in crate::package) fn apply_rate(&mut self, events: &MainToImuEventsPayload) {
        let start = imu_start_frequency(events.configured_imu_rate);
        match events.imu_rate_update {
            ImuRateUpdate::Initialize => {
                self.imu_frequency =
                    FrequencyTracker::new(start, events.imu_rate_now, TRACKING_POLICY);
                self.balance_filter_accel_smoothing =
                    balance_filter_accel_smoothing(self.imu_frequency.filter_frequency());
            }
            ImuRateUpdate::Recalibrate => {
                self.imu_frequency.recalibrate(start, events.imu_rate_now);
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_events(&mut self, events: &MainToImuEventsPayload) {
        if events.imu_rate_epoch != self.last_imu_rate_epoch {
            self.last_imu_rate_epoch = events.imu_rate_epoch;
            self.apply_rate(events);
        }

        if events.imu_check_epoch != self.last_imu_check_epoch {
            self.last_imu_check_epoch = events.imu_check_epoch;
            if let Some(frequency) = self.imu_frequency.check(
                events.imu_check_running,
                events.imu_check_now,
                TRACKING_POLICY,
            ) {
                self.balance_filter_accel_smoothing = balance_filter_accel_smoothing(frequency);
            }
        }

        if events.balance_reset_epoch != self.last_balance_reset_epoch {
            self.last_balance_reset_epoch = events.balance_reset_epoch;
            self.balance = LoopState::default();
            self.move_integral = MotorTorque::ZERO;
        }

        if events.tone_seq != self.last_tone_seq {
            self.last_tone_seq = events.tone_seq;
            events.tone_cmd.apply(
                &mut self.motor_control,
                self.imu_frequency.filter_frequency(),
            );
        }
    }

    fn telemetry_snapshot(
        &self,
        last_sample_ticks: SystemInstant,
        attitude: ControlAttitude,
    ) -> ImuToMainTelemetry {
        ImuToMainTelemetry {
            balance_current: self.balance.balance_current,
            booster_torque: self.balance.booster_torque,
            balance_pitch: attitude.balance_pitch,
            roll: attitude.roll,
            pitch: attitude.pitch,
            imu_elapsed: self.imu_frequency.elapsed(),
            imu_frequency: self.imu_frequency.frequency(),
            imu_filter_frequency: self.imu_frequency.filter_frequency(),
            latency_excess_ms: self.latency_tracker.excess_ms(),
            last_sample_ticks,
            idle_brake: self.motor_control.idle_brake,
            published: true,
            applied_balance_reset_epoch: self.last_balance_reset_epoch,
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn handle_callback_sample(
        &mut self,
        sample: ImuReadSample,
        imu_ready: bool,
        (pitch, roll): (Angle, Angle),
        sampled_at: HighResInstant,
        (clock, motor): (FirmwareClock, FirmwareMotorOutput),
    ) -> Option<AcceptedSample> {
        let entered_at = clock.high_res_now();
        let now = clock.now();
        let age = clock.high_res_elapsed_since(sampled_at);
        self.latency_tracker
            .update(imu_ready, entered_at, sample.period());
        if super::state::FloatOutBoyPackageState::accept_imu_callback_sample(age) {
            let frame = self.run_control_sample_cached(sample, pitch, roll, motor, now);
            Some(AcceptedSample { frame })
        } else {
            None
        }
    }

    pub(in crate::package) fn run_control_sample_cached(
        &mut self,
        sample: ImuReadSample,
        imu_pitch: Angle,
        imu_roll: Angle,
        motor: FirmwareMotorOutput,
        now: SystemInstant,
    ) -> ImuToMainTelemetry {
        let fast = &self.last_control.fast;
        let cfg = &self.last_control.cfg;
        self.imu_frequency.update(sample.period());
        self.balance_filter
            .update(sample, self.balance_filter_accel_smoothing, 0.02);

        let attitude =
            cfg.flywheel_offsets
                .select_control_attitude(fast.mode, imu_pitch, imu_roll, || {
                    self.balance_filter.pitch()
                });

        let command = match fast.request {
            MotorRequest::Balance(input) => {
                let angular_rate = sample.angular_rate();
                let darkride = input.darkride;
                let elapsed = sample.period();
                let target_current = self.balance.advance_balance_loop_elapsed(
                    &cfg.active_balance_loop_config,
                    &LoopInput {
                        setpoint: input.setpoint,
                        brake_tilt_setpoint: input.brake_tilt,
                        balance_pitch: attitude.balance_pitch,
                        raw_pitch: attitude.pitch,
                        pitch_rate: darkride.apply_sign(crate::balance::pitch_rate(
                            imu_roll,
                            angular_rate.pitch(),
                            angular_rate.yaw(),
                        )),
                        motor_erpm: input.electrical_speed,
                        motor_current: input.motor_current,
                        motor_current_limits: cfg.motor_current_limits,
                        mode: fast.mode,
                        motor_torque_constant: cfg.motor_torque_constant,
                    },
                    elapsed,
                );
                if input.traction_control {
                    self.balance.balance_current = MotorCurrent::ZERO;
                } else {
                    self.balance
                        .smooth_current(darkride.apply_sign(target_current), elapsed);
                }
                MotorCommand::Drive(DriveSource::Balance, self.balance.balance_current)
            }
            MotorRequest::Remote(error) => MotorCommand::Drive(
                DriveSource::Remote,
                error.current(
                    &mut self.move_integral,
                    sample.period(),
                    cfg.motor_torque_constant,
                ),
            ),
            MotorRequest::IdleBrake | MotorRequest::ResumeBrake(_) => {
                self.move_integral = MotorTorque::ZERO;
                MotorCommand::IdleBrake(vescpkg_rs::BrakeCurrent::new(cfg.brake_current.current()))
            }
            MotorRequest::Disabled => {
                self.move_integral = MotorTorque::ZERO;
                MotorCommand::Disabled
            }
        };

        let _ = self.motor_control.apply_command(
            motor,
            command,
            cfg.parking_brake_mode,
            fast.smoothed_motor_erpm,
            now,
        );

        self.telemetry_snapshot(now, attitude)
    }
}

pub struct FloatOutBoyImuRead {
    core: ImuCore,
    last_control_seq: vescpkg_rs::SeqlockVersion<MainWriterTag>,
    imu_tx: WriterPerm<ImuToMainTag>,
    recorder_tx: ProducerPerm<RecorderProdTag>,
    recorder: RecorderSampler,
}

impl FloatOutBoyImuRead {
    pub(in crate::package) fn init_in_place(
        perms: ImuChannelPerms,
        filter: BalanceFilter,
    ) -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyImuRead {
            zeroed {
                core: ImuCore::init_in_place(filter),
            },
            last_control_seq: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            imu_tx: perms.imu_tx,
            recorder_tx: perms.recorder_tx,
            recorder: RecorderSampler::default(),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_control_changes(
        &mut self,
        shared: &FloatOutBoyShared,
        fast: &MainToImuFast,
        events: Option<&MainToImuEventsPayload>,
    ) -> Option<()> {
        let control = &mut self.core.last_control;
        if fast.cfg_ver != control.fast.cfg_ver {
            shared
                .main_to_imu_cfg
                .try_read_into_at_version(fast.cfg_ver, &mut control.cfg)
                .then_some(())?;
            self.core.configure_filter();
        }
        if let Some(events) = events {
            self.core.apply_events(events);
        }
        Some(())
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_control(&mut self, shared: &FloatOutBoyShared) -> bool {
        shared
            .main_to_imu
            .try_with_update(self.last_control_seq, |seq, fast| {
                // Resolve changed events before installing a config. Commit the cursor last.
                if fast.events_ver == self.core.last_control.fast.events_ver {
                    self.apply_control_changes(shared, fast, None)?;
                } else {
                    shared
                        .main_to_imu_events
                        .try_with_at_version(fast.events_ver, |events| {
                            self.apply_control_changes(shared, fast, Some(events))
                        })??;
                }
                self.core.install_control(fast);
                self.last_control_seq = seq;
                Some(())
            })
            .flatten()
            .is_some()
    }

    fn process_sample(
        &mut self,
        shared: &FloatOutBoyShared,
        sample: ImuReadSample,
        imu_ready: bool,
        attitude: (Angle, Angle),
        sampled_at: HighResInstant,
        io: (FirmwareClock, FirmwareMotorOutput),
    ) {
        if let Some(accepted) = self
            .core
            .handle_callback_sample(sample, imu_ready, attitude, sampled_at, io)
        {
            accepted.publish(shared, self);
        }
    }
}

/// Only a fresh sample can produce a frame. Publishing consumes it.
pub(in crate::package) struct AcceptedSample {
    frame: ImuToMainTelemetry,
}

impl AcceptedSample {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish(self, shared: &FloatOutBoyShared, handler: &mut FloatOutBoyImuRead) {
        shared
            .imu_to_main
            .write_ref(&mut handler.imu_tx, &self.frame);
        handler
            .recorder
            .capture(shared, &mut handler.recorder_tx, &self.frame);
    }
}

impl vescpkg_rs::ImuReadHandler<FloatOutBoyShared> for FloatOutBoyImuRead {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn read(
        &mut self,
        shared: &FloatOutBoyShared,
        sample: ImuReadSample,
        fw: &Firmware,
        _lock: &mut NoSlowIo,
    ) {
        let clock = fw.clock();
        let imu = fw.imu();
        let sampled_at = clock.high_res_now();
        let imu_ready = imu.is_ready();
        let attitude = imu.try_attitude();
        let motor = fw.motor();

        // Keep the previous control on any torn or mismatched read.
        self.refresh_control(shared);

        let Some(attitude) = attitude else {
            return;
        };

        self.process_sample(
            shared,
            sample,
            imu_ready,
            attitude,
            sampled_at,
            (clock, motor),
        );
    }
}

#[cfg(test)]
mod tests;
