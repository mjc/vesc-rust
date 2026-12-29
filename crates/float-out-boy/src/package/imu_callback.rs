use super::FloatOutBoyShared;
use super::channels::{
    ImuChannelPerms, ImuToMainTag, ImuToMainTelemetry, ImuToneCommand, MainToImuControl,
    RecorderProdTag, RecorderSampleFrame,
};
use super::motor_control::MotorControl;
use super::state::frequency_tracker::{
    FrequencyTracker, LatencyTracker, TRACKING_POLICY, balance_filter_accel_smoothing,
    default_balance_filter_accel_smoothing, imu_start_frequency,
};
use super::state::remote_control::request_ready_current;
use crate::balance::{BalanceFilter, LoopInput, LoopState, PidState};
use crate::motor_torque::MotorTorque;
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::{
    Angle, Firmware, FirmwareClock, HighResInstant, ImuReadSample, MotorCurrent, MotorOutput,
    NoSlowIo, ProducerPerm, Ratio, SampleRate, SystemInstant, WriterPerm,
};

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

impl Default for ImuCore {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuCore {
    pub(in crate::package) fn new() -> Self {
        let default_control = MainToImuControl::default();
        let mut balance_filter = BalanceFilter::default();
        balance_filter.configure(default_control.mahony_kp, default_control.mahony_kp_roll);
        Self {
            balance_filter,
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
            last_control: default_control,
            last_balance_reset_epoch: 0,
            last_filter_init_epoch: 0,
            last_tone_seq: 0,
            last_imu_rate_epoch: 0,
            last_imu_check_epoch: 0,
            sample_seq: 0,
            last_sample_ticks: SystemInstant::from_ticks(0),
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn apply_control(&mut self, control: &MainToImuControl) {
        self.last_control = *control;
        self.apply_cached_control();
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_cached_control(&mut self) {
        let control = &self.last_control;
        if control.filter_init_epoch != self.last_filter_init_epoch {
            self.last_filter_init_epoch = control.filter_init_epoch;
            self.balance_filter = BalanceFilter::from_orientation(control.filter_init_orientation);
            self.balance_filter
                .configure(control.mahony_kp, control.mahony_kp_roll);
            self.balance_filter_accel_smoothing =
                balance_filter_accel_smoothing(self.imu_frequency.filter_frequency());
        } else if (control.mahony_kp, control.mahony_kp_roll)
            != self.balance_filter.configured_gains()
        {
            self.balance_filter
                .configure(control.mahony_kp, control.mahony_kp_roll);
        }

        if control.imu_rate_epoch != self.last_imu_rate_epoch {
            self.last_imu_rate_epoch = control.imu_rate_epoch;
            let start = imu_start_frequency(control.configured_imu_rate);
            if control.imu_rate_update == super::channels::ImuRateUpdate::Initialize {
                self.imu_frequency =
                    FrequencyTracker::new(start, control.imu_rate_now, TRACKING_POLICY);
                self.balance_filter_accel_smoothing =
                    balance_filter_accel_smoothing(self.imu_frequency.filter_frequency());
            } else {
                self.imu_frequency.recalibrate(start, control.imu_rate_now);
            }
        }

        if control.imu_check_epoch != self.last_imu_check_epoch {
            self.last_imu_check_epoch = control.imu_check_epoch;
            if let Some(frequency) = self.imu_frequency.check(
                control.imu_check_state == super::channels::ImuCheckState::Running,
                control.imu_check_now,
                TRACKING_POLICY,
            ) {
                self.balance_filter_accel_smoothing = balance_filter_accel_smoothing(frequency);
            }
        }

        if control.balance_reset_epoch != self.last_balance_reset_epoch {
            self.last_balance_reset_epoch = control.balance_reset_epoch;
            self.balance_current = MotorCurrent::ZERO;
            self.booster_torque = MotorTorque::ZERO;
            self.pid = PidState::default();
            self.softstart_pid_limit = MotorCurrent::ZERO;
            self.move_integral = MotorTorque::ZERO;
        }

        if control.tone_seq != self.last_tone_seq {
            self.last_tone_seq = control.tone_seq;
            match control.tone_cmd {
                ImuToneCommand::None => {}
                ImuToneCommand::Stop => self.motor_control.stop_tone(),
                ImuToneCommand::PlayTone {
                    frequency,
                    intensity,
                } => self.motor_control.play_tone(
                    frequency,
                    intensity,
                    self.imu_frequency.filter_frequency(),
                ),
                ImuToneCommand::PlayClick { current } => self
                    .motor_control
                    .play_click(current, self.imu_frequency.filter_frequency()),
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
        motor: &impl MotorOutput,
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
        motor: &impl MotorOutput,
        now: SystemInstant,
    ) -> ImuToMainTelemetry {
        let control = &self.last_control;
        self.last_sample_ticks = now;
        self.sample_seq = self.sample_seq.wrapping_add(1);
        self.imu_frequency.update(sample.period());
        self.balance_filter
            .update(sample, self.balance_filter_accel_smoothing, 0.02);

        let ride_state = control.ride_state;
        let (pitch, roll, balance_pitch) = if ride_state.mode() == FloatOutBoyMode::Flywheel {
            let (pitch, roll) =
                control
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
                control.active_balance_loop_config,
                LoopInput {
                    setpoint: control.setpoint_board,
                    brake_tilt_setpoint: control.setpoint_brake_tilt,
                    balance_pitch,
                    raw_pitch: pitch,
                    pitch_rate: darkride.apply_sign(crate::balance::pitch_rate(
                        imu_roll,
                        angular_rate.pitch(),
                        angular_rate.yaw(),
                    )),
                    motor_erpm: control.electrical_speed,
                    motor_current: control.motor_current,
                    motor_current_limits: control.motor_current_limits,
                    mode: ride_state.mode(),
                    motor_torque_constant: control.motor_torque_constant,
                },
                elapsed,
            );
            let mut balance = output.state;
            if control.traction_control {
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
                control.move_target,
                &mut self.move_integral,
                control.vehicle_speed,
                sample.period(),
                control.motor_torque_constant,
            )
        } else {
            self.move_integral = MotorTorque::ZERO;
            None
        };

        let _ = self.motor_control.apply(
            motor,
            ride_state.run_state(),
            control.smoothed_motor_erpm,
            now,
            (control.parking_brake_mode, control.brake_current),
            requested_current,
        );

        self.telemetry_snapshot(balance_pitch, roll, pitch)
    }
}

pub struct FloatOutBoyImuRead {
    core: ImuCore,
    last_control_seq: u32,
    imu_tx: WriterPerm<ImuToMainTag>,
    recorder_tx: ProducerPerm<RecorderProdTag>,
}

impl FloatOutBoyImuRead {
    pub(in crate::package) fn init_in_place(
        perms: ImuChannelPerms,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyImuRead {
            core: ImuCore::new(),
            last_control_seq: u32::MAX,
            imu_tx: perms.imu_tx,
            recorder_tx: perms.recorder_tx,
        })
    }

    #[cfg(test)]
    pub(in crate::package) fn from_perms_for_test(perms: ImuChannelPerms) -> Self {
        Self {
            core: ImuCore::new(),
            last_control_seq: u32::MAX,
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
    fn refresh_control(&mut self, shared: &FloatOutBoyShared) -> bool {
        let seq = shared.main_to_imu.sequence();
        if seq & 1 == 0
            && seq != self.last_control_seq
            && shared
                .main_to_imu
                .try_read_into(&mut self.core.last_control)
        {
            self.last_control_seq = seq;
            return true;
        }
        false
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_outputs(
        &mut self,
        shared: &FloatOutBoyShared,
        accepted: bool,
        now: SystemInstant,
        frame: ImuToMainTelemetry,
    ) {
        shared.imu_to_main.write_ref(&mut self.imu_tx, &frame);
        if accepted && shared.recorder_active.is_set() {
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
        let attitude = (imu.pitch(), imu.roll());
        let motor = fw.motor();

        // 100% lock-free: fast-path skips copying MainToImuControl when unchanged;
        // on a torn read, falls back to self.core.last_control without waiting.
        if self.refresh_control(shared) {
            self.core.apply_cached_control();
        }

        let (accepted, now, frame) = self
            .core
            .handle_callback_sample(sample, imu_ready, attitude, sampled_at, clock, &motor);

        self.publish_outputs(shared, accepted, now, frame);
    }
}

#[cfg(test)]
mod tests;
