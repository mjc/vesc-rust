use super::FloatOutBoyShared;
use super::motor_control::{MotorCommand, MotorControl, ParkingBrakeMode};
use super::state::frequency_tracker::{
    FrequencyTracker, LatencyTracker, TRACKING_POLICY, balance_filter_accel_smoothing,
    default_balance_filter_accel_smoothing, imu_start_frequency,
};
use super::state::remote_control::request_ready_current;
use super::state::{FloatOutBoyFlywheelOffsets, RecorderProdTag, RecorderSampleFrame};
use crate::balance::{BalanceFilter, LoopConfig, LoopInput, LoopState, PidState};
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorque, MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState};
use vescpkg_rs::{
    Angle, DirectionalCurrentLimits, ElectricalSpeed, Firmware, FirmwareClock, FirmwareMotorOutput,
    Frequency, HighResInstant, ImuOrientation, ImuReadSample, MahonyPitchGain, MahonyRollGain,
    MotorCurrent, MotorCurrentLimit, NoSlowIo, ProducerPerm, Ratio, Rpm, SampleRate, Speed,
    SystemInstant, VescSeconds, WireByte, WriterPerm,
};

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
    pub(in crate::package) kind: ImuToneKind,
    pub(in crate::package) frequency: Frequency,
    pub(in crate::package) intensity: MotorCurrent,
    pub(in crate::package) click_current: WireByte,
}

impl ImuToneCommand {
    pub(in crate::package) const fn none() -> Self {
        Self {
            kind: ImuToneKind::None,
            frequency: Frequency::from_hertz(0.0),
            intensity: MotorCurrent::ZERO,
            click_current: WireByte::new(0),
        }
    }

    pub(in crate::package) const fn stop() -> Self {
        Self {
            kind: ImuToneKind::Stop,
            frequency: Frequency::from_hertz(0.0),
            intensity: MotorCurrent::ZERO,
            click_current: WireByte::new(0),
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
            click_current: WireByte::new(0),
        }
    }

    pub(in crate::package) const fn play_click(current: WireByte) -> Self {
        Self {
            kind: ImuToneKind::PlayClick,
            frequency: Frequency::from_hertz(0.0),
            intensity: MotorCurrent::ZERO,
            click_current: current,
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
pub(in crate::package) enum ImuRateUpdate {
    Initialize,
    #[default]
    Recalibrate,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
pub(in crate::package) enum ImuCheckState {
    Running,
    #[default]
    Stopped,
}

/// Fast per-tick control snapshot published from Main to IMU.
#[derive(Debug, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuFast {
    pub(in crate::package) cfg_gen: u32,
    pub(in crate::package) events_gen: u32,
    pub(in crate::package) brake_current: MotorCurrent,
    pub(in crate::package) setpoint_board: Angle,
    pub(in crate::package) setpoint_brake_tilt: Angle,
    pub(in crate::package) electrical_speed: ElectricalSpeed,
    pub(in crate::package) motor_current: MotorCurrent,
    pub(in crate::package) vehicle_speed: Speed,
    pub(in crate::package) smoothed_motor_erpm: Rpm,
    pub(in crate::package) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(in crate::package) motor_torque_constant: MotorTorqueConstant,
    pub(in crate::package) move_target: Option<Speed>,
    pub(in crate::package) ride_state: FloatOutBoyRideState,
    pub(in crate::package) parking_brake_mode: ParkingBrakeMode,
    pub(in crate::package) traction_control: bool,
}

impl MainToImuFast {
    fn empty_staging() -> Self {
        Self {
            cfg_gen: 0,
            events_gen: 0,
            brake_current: MotorCurrent::ZERO,
            setpoint_board: Angle::ZERO,
            setpoint_brake_tilt: Angle::ZERO,
            electrical_speed: ElectricalSpeed::default(),
            motor_current: MotorCurrent::ZERO,
            vehicle_speed: Speed::ZERO,
            smoothed_motor_erpm: Rpm::ZERO,
            motor_current_limits: DirectionalCurrentLimits::default(),
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
            move_target: None,
            ride_state: FloatOutBoyRideState::default(),
            parking_brake_mode: ParkingBrakeMode::default(),
            traction_control: false,
        }
    }
}

impl Default for MainToImuFast {
    fn default() -> Self {
        let default_config = FloatOutBoyConfigImage::default();
        let motor_control = default_config.motor_control();
        Self {
            cfg_gen: 0,
            events_gen: 0,
            brake_current: motor_control.brake_current(),
            setpoint_board: Angle::ZERO,
            setpoint_brake_tilt: Angle::ZERO,
            electrical_speed: ElectricalSpeed::default(),
            motor_current: MotorCurrent::ZERO,
            vehicle_speed: Speed::ZERO,
            smoothed_motor_erpm: Rpm::ZERO,
            motor_current_limits: DirectionalCurrentLimits::default(),
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
            move_target: None,
            ride_state: FloatOutBoyRideState::default(),
            parking_brake_mode: motor_control.parking_brake_mode(),
            traction_control: false,
        }
    }
}

/// Slow balance/filter/flywheel configuration payload compared across Main ticks.
#[derive(Debug, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuConfigPayload {
    pub(in crate::package) active_balance_loop_config: LoopConfig,
    pub(in crate::package) mahony_kp: MahonyPitchGain,
    pub(in crate::package) mahony_kp_roll: MahonyRollGain,
    pub(in crate::package) flywheel_offsets: FloatOutBoyFlywheelOffsets,
}

impl Default for MainToImuConfigPayload {
    fn default() -> Self {
        let config = FloatOutBoyConfigImage::default();
        let filter = config.filter();
        Self {
            active_balance_loop_config: config.balance_loop_config(),
            mahony_kp: filter.mahony_kp(),
            mahony_kp_roll: filter.mahony_kp_roll(),
            flywheel_offsets: FloatOutBoyFlywheelOffsets::default(),
        }
    }
}

/// Slow config snapshot published from Main to IMU with its generation tag.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuConfig {
    pub(in crate::package) cfg_gen: u32,
    pub(in crate::package) payload: MainToImuConfigPayload,
}

/// Epoch, tone, and orientation events payload compared across Main ticks.
#[derive(Debug, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuEventsPayload {
    pub(in crate::package) balance_reset_epoch: u32,
    pub(in crate::package) filter_init_epoch: u32,
    pub(in crate::package) filter_init_orientation: ImuOrientation,
    pub(in crate::package) tone_seq: u32,
    pub(in crate::package) tone_cmd: ImuToneCommand,
    pub(in crate::package) imu_rate_epoch: u32,
    pub(in crate::package) imu_rate_update: ImuRateUpdate,
    pub(in crate::package) configured_imu_rate: SampleRate,
    pub(in crate::package) imu_rate_now: SystemInstant,
    pub(in crate::package) imu_check_epoch: u32,
    pub(in crate::package) imu_check_state: ImuCheckState,
    pub(in crate::package) imu_check_now: SystemInstant,
}

impl Default for MainToImuEventsPayload {
    fn default() -> Self {
        Self {
            balance_reset_epoch: 0,
            filter_init_epoch: 0,
            filter_init_orientation: BalanceFilter::default().orientation(),
            tone_seq: 0,
            tone_cmd: ImuToneCommand::none(),
            imu_rate_epoch: 0,
            imu_rate_update: ImuRateUpdate::Recalibrate,
            configured_imu_rate: SampleRate::from_hertz(0.0),
            imu_rate_now: SystemInstant::from_ticks(0),
            imu_check_epoch: 0,
            imu_check_state: ImuCheckState::Stopped,
            imu_check_now: SystemInstant::from_ticks(0),
        }
    }
}

/// Slow events snapshot published from Main to IMU with its generation tag.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MainToImuEvents {
    pub(in crate::package) events_gen: u32,
    pub(in crate::package) payload: MainToImuEventsPayload,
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
    pub(in crate::package) brake_timer_ticks: SystemInstant,
    pub(in crate::package) parking_brake_active: bool,
    pub(in crate::package) sample_seq: u32,
    pub(in crate::package) applied_balance_reset_epoch: u32,
}

/// Complete control snapshot cached inside [`ImuCore`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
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
    pub(in crate::package) pid: PidState,
    pub(in crate::package) softstart_pid_limit: MotorCurrent,
    pub(in crate::package) balance_current: MotorCurrent,
    pub(in crate::package) booster_torque: MotorTorque,
    pub(in crate::package) motor_control: MotorControl,
    pub(in crate::package) latency_tracker: LatencyTracker,
    pub(in crate::package) imu_frequency: FrequencyTracker,
    pub(in crate::package) balance_filter_accel_smoothing: Ratio,
    pub(in crate::package) move_integral: MotorTorque,
    pub(in crate::package) last_control: MainToImuControl,
    last_balance_reset_epoch: u32,
    last_filter_init_epoch: u32,
    last_tone_seq: u32,
    last_imu_rate_epoch: u32,
    last_imu_check_epoch: u32,
    sample_seq: u32,
    last_sample_ticks: SystemInstant,
}

#[cfg(test)]
impl Default for ImuCore {
    fn default() -> Self {
        Self::new()
    }
}

fn default_balance_filter() -> BalanceFilter {
    let config = FloatOutBoyConfigImage::default();
    let filter = config.filter();
    let mut balance_filter = BalanceFilter::default();
    balance_filter.configure(filter.mahony_kp(), filter.mahony_kp_roll());
    balance_filter
}

impl ImuCore {
    pub(in crate::package) fn default_in_place()
    -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(ImuCore {
            balance_filter: default_balance_filter(),
            pid: PidState::default(),
            softstart_pid_limit: MotorCurrent::ZERO,
            balance_current: MotorCurrent::ZERO,
            booster_torque: MotorTorque::ZERO,
            motor_control: MotorControl::default(),
            latency_tracker: LatencyTracker::new(),
            imu_frequency: FrequencyTracker::new(
                SampleRate::from_hertz(620.0),
                SystemInstant::from_ticks(0),
                TRACKING_POLICY,
            ),
            balance_filter_accel_smoothing: default_balance_filter_accel_smoothing(),
            move_integral: MotorTorque::ZERO,
            last_control: vescpkg_rs::init_in_place!(MainToImuControl {
                fast: MainToImuFast::default(),
                cfg: MainToImuConfigPayload::default(),
                events: MainToImuEventsPayload::default(),
            }),
            last_balance_reset_epoch: 0,
            last_filter_init_epoch: 0,
            last_tone_seq: 0,
            last_imu_rate_epoch: 0,
            last_imu_check_epoch: 0,
            sample_seq: 0,
            last_sample_ticks: SystemInstant::from_ticks(0),
        })
    }

    #[cfg(test)]
    pub(in crate::package) fn new() -> Self {
        use vescpkg_rs::pin_init::PtrPinWith;
        *core::pin::Pin::into_inner(
            Box::pin_with(Self::default_in_place()).expect("infallible initializer"),
        )
    }

    #[cfg(test)]
    pub(in crate::package) fn apply_control(&mut self, control: &MainToImuControl) {
        self.last_control = *control;
        self.apply_cached_control();
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_cached_control(&mut self) {
        let cfg = &self.last_control.cfg;
        let events = &self.last_control.events;
        if events.filter_init_epoch != self.last_filter_init_epoch {
            self.last_filter_init_epoch = events.filter_init_epoch;
            self.balance_filter = BalanceFilter::from_orientation(events.filter_init_orientation);
            self.balance_filter
                .configure(cfg.mahony_kp, cfg.mahony_kp_roll);
            self.balance_filter_accel_smoothing =
                balance_filter_accel_smoothing(self.imu_frequency.filter_frequency());
        } else if (cfg.mahony_kp, cfg.mahony_kp_roll) != self.balance_filter.configured_gains() {
            self.balance_filter
                .configure(cfg.mahony_kp, cfg.mahony_kp_roll);
        }

        if events.imu_rate_epoch != self.last_imu_rate_epoch {
            self.last_imu_rate_epoch = events.imu_rate_epoch;
            let start = imu_start_frequency(events.configured_imu_rate);
            if events.imu_rate_update == ImuRateUpdate::Initialize {
                self.imu_frequency =
                    FrequencyTracker::new(start, events.imu_rate_now, TRACKING_POLICY);
                self.balance_filter_accel_smoothing =
                    balance_filter_accel_smoothing(self.imu_frequency.filter_frequency());
            } else {
                self.imu_frequency.recalibrate(start, events.imu_rate_now);
            }
        }

        if events.imu_check_epoch != self.last_imu_check_epoch {
            self.last_imu_check_epoch = events.imu_check_epoch;
            if let Some(frequency) = self.imu_frequency.check(
                events.imu_check_state == ImuCheckState::Running,
                events.imu_check_now,
                TRACKING_POLICY,
            ) {
                self.balance_filter_accel_smoothing = balance_filter_accel_smoothing(frequency);
            }
        }

        if events.balance_reset_epoch != self.last_balance_reset_epoch {
            self.last_balance_reset_epoch = events.balance_reset_epoch;
            self.balance_current = MotorCurrent::ZERO;
            self.booster_torque = MotorTorque::ZERO;
            self.pid = PidState::default();
            self.softstart_pid_limit = MotorCurrent::ZERO;
            self.move_integral = MotorTorque::ZERO;
        }

        if events.tone_seq != self.last_tone_seq {
            self.last_tone_seq = events.tone_seq;
            match events.tone_cmd.kind {
                ImuToneKind::None => {}
                ImuToneKind::Stop => self.motor_control.stop_tone(),
                ImuToneKind::PlayTone => self.motor_control.play_tone(
                    events.tone_cmd.frequency,
                    events.tone_cmd.intensity,
                    self.imu_frequency.filter_frequency(),
                ),
                ImuToneKind::PlayClick => self.motor_control.play_click(
                    events.tone_cmd.click_current,
                    self.imu_frequency.filter_frequency(),
                ),
            }
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn balance_loop(&self) -> LoopState {
        LoopState {
            balance_current: self.balance_current,
            booster_torque: self.booster_torque,
            pid: self.pid,
            softstart_pid_limit: self.softstart_pid_limit,
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn set_balance_loop(&mut self, balance: LoopState) {
        self.balance_current = balance.balance_current;
        self.booster_torque = balance.booster_torque;
        self.pid = balance.pid;
        self.softstart_pid_limit = balance.softstart_pid_limit;
    }

    pub(in crate::package) fn telemetry_snapshot(
        &self,
        balance_pitch: Angle,
        roll: Angle,
        pitch: Angle,
    ) -> ImuToMainTelemetry {
        ImuToMainTelemetry {
            balance_current: self.balance_current,
            booster_torque: self.booster_torque,
            balance_pitch,
            roll,
            pitch,
            imu_elapsed: self.imu_frequency.elapsed(),
            imu_frequency: self.imu_frequency.frequency(),
            imu_filter_frequency: self.imu_frequency.filter_frequency(),
            latency_excess_ms: self.latency_tracker.excess_ms(),
            last_sample_ticks: self.last_sample_ticks,
            brake_timer_ticks: self.motor_control.brake_timer_ticks(),
            parking_brake_active: self.motor_control.parking_brake_active(),
            sample_seq: self.sample_seq,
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
        clock: FirmwareClock,
        motor: FirmwareMotorOutput,
    ) -> (bool, SystemInstant, ImuToMainTelemetry) {
        let entered_at = clock.high_res_now();
        let now = clock.now();
        let age = clock.high_res_elapsed_since(sampled_at);
        self.latency_tracker
            .update(imu_ready, entered_at, sample.period());
        if super::state::FloatOutBoyPackageState::accept_imu_callback_sample(age) {
            let frame = self.run_control_sample_cached(sample, pitch, roll, motor, now);
            (true, now, frame)
        } else {
            let frame = self.telemetry_snapshot(self.balance_filter.pitch(), roll, pitch);
            (false, now, frame)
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
        self.last_sample_ticks = now;
        self.sample_seq = self.sample_seq.wrapping_add(1);
        self.imu_frequency.update(sample.period());
        self.balance_filter
            .update(sample, self.balance_filter_accel_smoothing, 0.02);

        let ride_state = fast.ride_state;
        let (pitch, roll, balance_pitch) = if ride_state.mode() == FloatOutBoyMode::Flywheel {
            let (pitch, roll) = cfg
                .flywheel_offsets
                .apply(ride_state.mode(), imu_pitch, imu_roll);
            (pitch, roll, pitch)
        } else {
            (imu_pitch, imu_roll, self.balance_filter.pitch())
        };

        let requested_current = if ride_state.run_state() == FloatOutBoyRunState::Running {
            let angular_rate = sample.angular_rate();
            let darkride = ride_state.darkride();
            let elapsed = sample.period();
            let balance_loop = LoopState {
                balance_current: self.balance_current,
                booster_torque: self.booster_torque,
                pid: self.pid,
                softstart_pid_limit: self.softstart_pid_limit,
            };
            let output = balance_loop.advance_balance_loop_elapsed(
                cfg.active_balance_loop_config,
                LoopInput {
                    setpoint: fast.setpoint_board,
                    brake_tilt_setpoint: fast.setpoint_brake_tilt,
                    balance_pitch,
                    raw_pitch: pitch,
                    pitch_rate: darkride.apply_sign(crate::balance::pitch_rate(
                        imu_roll,
                        angular_rate.pitch(),
                        angular_rate.yaw(),
                    )),
                    motor_erpm: fast.electrical_speed,
                    motor_current: fast.motor_current,
                    motor_current_limits: fast.motor_current_limits,
                    mode: ride_state.mode(),
                    motor_torque_constant: fast.motor_torque_constant,
                },
                elapsed,
            );
            let mut balance = output.state;
            if fast.traction_control {
                balance.balance_current = MotorCurrent::ZERO;
            } else {
                balance.smooth_current(darkride.apply_sign(output.target_current), elapsed);
            }
            self.balance_current = balance.balance_current;
            self.booster_torque = balance.booster_torque;
            self.pid = balance.pid;
            self.softstart_pid_limit = balance.softstart_pid_limit;
            Some(balance.balance_current)
        } else if ride_state.run_state() == FloatOutBoyRunState::Ready {
            request_ready_current(
                fast.move_target,
                &mut self.move_integral,
                fast.vehicle_speed,
                sample.period(),
                fast.motor_torque_constant,
            )
        } else {
            self.move_integral = MotorTorque::ZERO;
            None
        };

        let _ = self.motor_control.apply_command(
            motor,
            MotorCommand::from_request(
                ride_state.run_state(),
                fast.parking_brake_mode,
                fast.brake_current,
                requested_current,
            ),
            fast.smoothed_motor_erpm,
            now,
        );

        self.telemetry_snapshot(balance_pitch, roll, pitch)
    }
}

pub struct FloatOutBoyImuRead {
    core: ImuCore,
    staging_fast: MainToImuFast,
    staging_events: MainToImuEvents,
    last_control_seq: u32,
    last_cfg_gen: u32,
    last_events_gen: u32,
    imu_tx: WriterPerm<ImuToMainTag>,
    recorder_tx: ProducerPerm<RecorderProdTag>,
}

impl FloatOutBoyImuRead {
    pub(in crate::package) fn init_in_place(
        perms: ImuChannelPerms,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyImuRead {
            core: ImuCore::default_in_place(),
            staging_fast: MainToImuFast::empty_staging(),
            staging_events: MainToImuEvents::default(),
            last_control_seq: u32::MAX,
            last_cfg_gen: u32::MAX,
            last_events_gen: u32::MAX,
            imu_tx: perms.imu_tx,
            recorder_tx: perms.recorder_tx,
        })
    }

    #[cfg(test)]
    pub(in crate::package) fn from_perms_for_test(perms: ImuChannelPerms) -> Self {
        Self {
            core: ImuCore::new(),
            staging_fast: MainToImuFast::empty_staging(),
            staging_events: MainToImuEvents::default(),
            last_control_seq: u32::MAX,
            last_cfg_gen: u32::MAX,
            last_events_gen: u32::MAX,
            imu_tx: perms.imu_tx,
            recorder_tx: perms.recorder_tx,
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn set_core_for_test(&mut self, core: ImuCore) {
        self.core = core;
    }

    #[cfg(test)]
    pub(in crate::package) fn into_core_for_test(self) -> ImuCore {
        self.core
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn read_fast_into_staging(&mut self, shared: &FloatOutBoyShared) -> bool {
        shared.main_to_imu.try_read_into(&mut self.staging_fast)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn read_matching_events_into_staging(
        &mut self,
        shared: &FloatOutBoyShared,
        expected_gen: u32,
    ) -> bool {
        shared
            .main_to_imu_events
            .try_read_into(&mut self.staging_events)
            && self.staging_events.events_gen == expected_gen
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn try_apply_matching_cfg(&mut self, shared: &FloatOutBoyShared, expected_gen: u32) -> bool {
        shared
            .main_to_imu_cfg
            .try_read_with(|cfg| {
                if cfg.cfg_gen == expected_gen {
                    self.core.last_control.cfg = cfg.payload;
                    true
                } else {
                    false
                }
            })
            .unwrap_or(false)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_control(&mut self, shared: &FloatOutBoyShared) -> bool {
        let seq = shared.main_to_imu.sequence();
        if seq & 1 != 0 || seq == self.last_control_seq {
            return false;
        }
        if !self.read_fast_into_staging(shared) {
            return false;
        }
        let cfg_gen = self.staging_fast.cfg_gen;
        let events_gen = self.staging_fast.events_gen;
        let events_changed = events_gen != self.last_events_gen;
        if events_changed && !self.read_matching_events_into_staging(shared, events_gen) {
            return false;
        }
        if cfg_gen != self.last_cfg_gen && !self.try_apply_matching_cfg(shared, cfg_gen) {
            return false;
        }
        if events_changed {
            self.core.last_control.events = self.staging_events.payload;
        }
        self.core.last_control.fast = self.staging_fast;
        self.last_cfg_gen = cfg_gen;
        self.last_events_gen = events_gen;
        self.last_control_seq = seq;
        true
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_outputs(
        &mut self,
        shared: &FloatOutBoyShared,
        accepted: bool,
        now: SystemInstant,
        frame: ImuToMainTelemetry,
    ) {
        if !accepted {
            return;
        }
        shared.imu_to_main.write_ref(&mut self.imu_tx, &frame);
        if shared.recorder_active.is_set() {
            let _ = shared.recorder_queue.push(
                &mut self.recorder_tx,
                RecorderSampleFrame::from_imu(now, frame),
            );
        }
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

        // 100% lock-free: fast-path skips copying MainToImuControl when unchanged;
        // on a torn read, falls back to self.core.last_control without waiting.
        if self.refresh_control(shared) {
            self.core.apply_cached_control();
        }

        let Some(attitude) = attitude else {
            return;
        };

        let (accepted, now, frame) = self
            .core
            .handle_callback_sample(sample, imu_ready, attitude, sampled_at, clock, motor);

        self.publish_outputs(shared, accepted, now, frame);
    }
}

#[cfg(test)]
mod tests;
