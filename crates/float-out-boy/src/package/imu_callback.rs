use super::FloatOutBoyShared;
use super::motor_control::{MotorCommand, MotorControl, ParkingBrakeMode};
use super::state::frequency_tracker::{
    FrequencyTracker, LatencyTracker, TRACKING_POLICY, balance_filter_accel_smoothing,
    imu_start_frequency,
};
use super::state::remote_control::request_ready_current;
use super::state::{
    FloatOutBoyFlywheelOffsets, MainWriterTag, RecorderProdTag, RecorderSampleFrame,
};
use crate::balance::{BalanceFilter, LoopConfig, LoopInput, LoopState};
use crate::config::{
    DEFAULT_BRAKE_CURRENT, DEFAULT_MAHONY_KP, DEFAULT_MAHONY_KP_ROLL, DEFAULT_PARKING_BRAKE_MODE,
    FloatOutBoyConfig,
};
use crate::motor_torque::{MotorTorque, MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState};
use vescpkg_rs::{
    Angle, DirectionalCurrentLimits, ElectricalSpeed, Firmware, FirmwareClock, FirmwareMotorOutput,
    Frequency, HighResInstant, ImuOrientation, ImuReadSample, MahonyPitchGain, MahonyRollGain,
    MotorCurrent, MotorCurrentLimit, NoSlowIo, ProducerPerm, Ratio, Rpm, SampleRate, Speed,
    SystemInstant, VescSeconds, WireByte, WriterPerm,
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
    pub(in crate::package) kind: ImuToneKind,
    pub(in crate::package) frequency: Frequency,
    pub(in crate::package) intensity: MotorCurrent,
    pub(in crate::package) click_current: WireByte,
}

/// Interpreted tone request used after reading the flat seqlock payload.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum ImuTone {
    None,
    Stop,
    Continuous {
        frequency: Frequency,
        intensity: MotorCurrent,
    },
    Click {
        current: WireByte,
    },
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

    pub(in crate::package) const fn interpret(self) -> ImuTone {
        match self.kind {
            ImuToneKind::None => ImuTone::None,
            ImuToneKind::Stop => ImuTone::Stop,
            ImuToneKind::PlayTone => ImuTone::Continuous {
                frequency: self.frequency,
                intensity: self.intensity,
            },
            ImuToneKind::PlayClick => ImuTone::Click {
                current: self.click_current,
            },
        }
    }
}

impl ImuTone {
    pub(in crate::package) fn apply(self, motor_control: &mut MotorControl, frequency: SampleRate) {
        match self {
            Self::None => {}
            Self::Stop => motor_control.stop_tone(),
            Self::Continuous {
                frequency: tone_frequency,
                intensity,
            } => motor_control.play_tone(tone_frequency, intensity, frequency),
            Self::Click { current } => motor_control.play_click(current, frequency),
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
    pub(in crate::package) cfg_ver: vescpkg_rs::SeqlockVersion<ImuCfgTag>,
    pub(in crate::package) events_ver: vescpkg_rs::SeqlockVersion<ImuEventsTag>,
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
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MainToImuFast {
            zeroed {
                setpoint_board: vescpkg_rs::pin_init::zeroed(),
                setpoint_brake_tilt: vescpkg_rs::pin_init::zeroed(),
                motor_current: vescpkg_rs::pin_init::zeroed(),
                vehicle_speed: vescpkg_rs::pin_init::zeroed(),
                smoothed_motor_erpm: vescpkg_rs::pin_init::zeroed(),
                traction_control: vescpkg_rs::pin_init::zeroed(),
            },
            cfg_ver: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            events_ver: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            brake_current: DEFAULT_BRAKE_CURRENT,
            electrical_speed: ElectricalSpeed::default(),
            motor_current_limits: DirectionalCurrentLimits::default(),
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
            move_target: None,
            ride_state: FloatOutBoyRideState::default(),
            parking_brake_mode: DEFAULT_PARKING_BRAKE_MODE,
        })
    }
}

impl Default for MainToImuFast {
    fn default() -> Self {
        Self {
            cfg_ver: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            events_ver: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            brake_current: DEFAULT_BRAKE_CURRENT,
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
            parking_brake_mode: DEFAULT_PARKING_BRAKE_MODE,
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

impl MainToImuConfigPayload {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MainToImuConfigPayload {
            zeroed {},
            active_balance_loop_config: FloatOutBoyConfig::default_balance_loop_config(),
            mahony_kp: DEFAULT_MAHONY_KP,
            mahony_kp_roll: DEFAULT_MAHONY_KP_ROLL,
            flywheel_offsets: FloatOutBoyFlywheelOffsets::default(),
        })
    }
}

impl Default for MainToImuConfigPayload {
    fn default() -> Self {
        Self {
            active_balance_loop_config: FloatOutBoyConfig::default_balance_loop_config(),
            mahony_kp: DEFAULT_MAHONY_KP,
            mahony_kp_roll: DEFAULT_MAHONY_KP_ROLL,
            flywheel_offsets: FloatOutBoyFlywheelOffsets::default(),
        }
    }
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
            tone_cmd: ImuToneCommand::default(),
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

impl MainToImuEventsPayload {
    pub(in crate::package) fn default_in_place()
    -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MainToImuEventsPayload {
            zeroed {
                balance_reset_epoch: vescpkg_rs::pin_init::zeroed(),
                filter_init_epoch: vescpkg_rs::pin_init::zeroed(),
                tone_seq: vescpkg_rs::pin_init::zeroed(),
                imu_rate_epoch: vescpkg_rs::pin_init::zeroed(),
                imu_check_epoch: vescpkg_rs::pin_init::zeroed(),
            },
            filter_init_orientation: BalanceFilter::default().orientation(),
            tone_cmd: ImuToneCommand::ZERO,
            imu_rate_update: ImuRateUpdate::Recalibrate,
            configured_imu_rate: SampleRate::from_hertz(0.0),
            imu_rate_now: SystemInstant::from_ticks(0),
            imu_check_state: ImuCheckState::Stopped,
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
    pub(in crate::package) brake_timer_ticks: SystemInstant,
    pub(in crate::package) parking_brake_active: bool,
    pub(in crate::package) sample_seq: u32,
    pub(in crate::package) applied_balance_reset_epoch: u32,
}

/// Control inputs retained between samples. Events are consumed on commit.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ActiveControl {
    fast: MainToImuFast,
    cfg: MainToImuConfigPayload,
}

#[cfg(test)]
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
    pub(in crate::package) balance: LoopState,
    pub(in crate::package) motor_control: MotorControl,
    pub(in crate::package) latency_tracker: LatencyTracker,
    pub(in crate::package) imu_frequency: FrequencyTracker,
    pub(in crate::package) balance_filter_accel_smoothing: Ratio,
    pub(in crate::package) move_integral: MotorTorque,
    last_control: ActiveControl,
    last_balance_reset_epoch: u32,
    last_filter_init_epoch: u32,
    last_tone_seq: u32,
    last_imu_rate_epoch: u32,
    last_imu_check_epoch: u32,
    sample_seq: u32,
    last_sample_ticks: SystemInstant,
}

impl ImuCore {
    pub(in crate::package) fn default_in_place()
    -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        let default_rate = SampleRate::from_hertz(620.0);
        vescpkg_rs::init_zeroed_in_place!(ImuCore {
            zeroed {
                move_integral: vescpkg_rs::pin_init::zeroed(),
                last_balance_reset_epoch: vescpkg_rs::pin_init::zeroed(),
                last_filter_init_epoch: vescpkg_rs::pin_init::zeroed(),
                last_tone_seq: vescpkg_rs::pin_init::zeroed(),
                last_imu_rate_epoch: vescpkg_rs::pin_init::zeroed(),
                last_imu_check_epoch: vescpkg_rs::pin_init::zeroed(),
                sample_seq: vescpkg_rs::pin_init::zeroed(),
                last_sample_ticks: vescpkg_rs::pin_init::zeroed(),
                last_control: vescpkg_rs::init_zeroed_in_place!(ActiveControl {
                    zeroed {
                        fast: MainToImuFast::default_in_place(),
                        cfg: MainToImuConfigPayload::default_in_place(),
                    },
                }),
            },
            balance_filter: BalanceFilter::default(),
            balance: LoopState::default(),
            motor_control: MotorControl::default(),
            latency_tracker: LatencyTracker::new(),
            imu_frequency: FrequencyTracker::new(
                default_rate,
                SystemInstant::from_ticks(0),
                TRACKING_POLICY,
            ),
            balance_filter_accel_smoothing: balance_filter_accel_smoothing(default_rate),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_control_update(&mut self, events: Option<&MainToImuEventsPayload>) {
        let cfg = &self.last_control.cfg;
        if let Some(events) = events.filter(|e| e.filter_init_epoch != self.last_filter_init_epoch)
        {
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

        if let Some(events) = events {
            self.apply_events(events);
        }
    }

    fn apply_events(&mut self, events: &MainToImuEventsPayload) {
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
            self.balance = LoopState::default();
            self.move_integral = MotorTorque::ZERO;
        }

        if events.tone_seq != self.last_tone_seq {
            self.last_tone_seq = events.tone_seq;
            events.tone_cmd.interpret().apply(
                &mut self.motor_control,
                self.imu_frequency.filter_frequency(),
            );
        }
    }

    pub(in crate::package) fn telemetry_snapshot(
        &self,
        balance_pitch: Angle,
        roll: Angle,
        pitch: Angle,
    ) -> ImuToMainTelemetry {
        ImuToMainTelemetry {
            balance_current: self.balance.balance_current,
            booster_torque: self.balance.booster_torque,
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
        (clock, motor): (FirmwareClock, FirmwareMotorOutput),
    ) -> Option<AcceptedSample> {
        let entered_at = clock.high_res_now();
        let now = clock.now();
        let age = clock.high_res_elapsed_since(sampled_at);
        self.latency_tracker
            .update(imu_ready, entered_at, sample.period());
        if super::state::FloatOutBoyPackageState::accept_imu_callback_sample(age) {
            let frame = self.run_control_sample_cached(sample, pitch, roll, motor, now);
            Some(AcceptedSample { now, frame })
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
            let target_current = self.balance.advance_balance_loop_elapsed(
                &cfg.active_balance_loop_config,
                &LoopInput {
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
            if fast.traction_control {
                self.balance.balance_current = MotorCurrent::ZERO;
            } else {
                self.balance
                    .smooth_current(darkride.apply_sign(target_current), elapsed);
            }
            Some(self.balance.balance_current)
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
    staging_events: MainToImuEventsPayload,
    last_control_seq: vescpkg_rs::SeqlockVersion<MainWriterTag>,
    imu_tx: WriterPerm<ImuToMainTag>,
    recorder_tx: ProducerPerm<RecorderProdTag>,
}

impl FloatOutBoyImuRead {
    pub(in crate::package) fn init_in_place(
        perms: ImuChannelPerms,
    ) -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyImuRead {
            zeroed {
                core: ImuCore::default_in_place(),
                staging_events: MainToImuEventsPayload::default_in_place(),
            },
            last_control_seq: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            imu_tx: perms.imu_tx,
            recorder_tx: perms.recorder_tx,
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn read_matching_events_into_staging(
        &mut self,
        shared: &FloatOutBoyShared,
        expected_ver: vescpkg_rs::SeqlockVersion<ImuEventsTag>,
    ) -> bool {
        shared
            .main_to_imu_events
            .try_read_into_at_version(expected_ver, &mut self.staging_events)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn try_apply_matching_cfg(
        &mut self,
        shared: &FloatOutBoyShared,
        expected_ver: vescpkg_rs::SeqlockVersion<ImuCfgTag>,
    ) -> bool {
        shared
            .main_to_imu_cfg
            .try_read_into_at_version(expected_ver, &mut self.core.last_control.cfg)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_control(&mut self, shared: &FloatOutBoyShared) -> bool {
        shared
            .main_to_imu
            .try_with_update(self.last_control_seq, |seq, fast| {
                let cfg_ver = fast.cfg_ver;
                let events_ver = fast.events_ver;
                let events_changed = events_ver != self.core.last_control.fast.events_ver;
                if events_changed && !self.read_matching_events_into_staging(shared, events_ver) {
                    return false;
                }
                if cfg_ver != self.core.last_control.fast.cfg_ver
                    && !self.try_apply_matching_cfg(shared, cfg_ver)
                {
                    return false;
                }
                self.core.last_control.fast = *fast;
                self.last_control_seq = seq;
                self.core
                    .apply_control_update(events_changed.then_some(&self.staging_events));
                true
            })
            .unwrap_or(false)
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
            accepted.publish(shared, &mut self.imu_tx, &mut self.recorder_tx);
        }
    }
}

/// Only a fresh sample can produce a frame. Publishing consumes it.
pub(in crate::package) struct AcceptedSample {
    now: SystemInstant,
    frame: ImuToMainTelemetry,
}

impl AcceptedSample {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish(
        self,
        shared: &FloatOutBoyShared,
        imu_tx: &mut WriterPerm<ImuToMainTag>,
        recorder_tx: &mut ProducerPerm<RecorderProdTag>,
    ) {
        shared.imu_to_main.write_ref(imu_tx, &self.frame);
        if shared.recorder_status.load() == super::state::RecorderStatus::Recording {
            let _ = shared.recorder_queue.push(
                recorder_tx,
                RecorderSampleFrame::from_imu(self.now, &self.frame),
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
