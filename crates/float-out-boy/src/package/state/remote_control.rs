use crate::config::FloatOutBoyConfig;
use crate::motor_torque::{MotorTorque, MotorTorqueConstant};
use vescpkg_rs::{
    Angle, AngularVelocity, FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier,
    FirmwareInputs, HighResInstant, MotorCurrent, SampleRate, SignedRatio, Speed, SystemInstant,
    TickDuration, VescSeconds,
};

const REMOTE_INPUT_TIMEOUT: VescSeconds = VescSeconds::from_seconds(0.5);
const PPM_AGE_TRUNCATION: VescSeconds = VescSeconds::from_seconds(0.001);
const FRESHNESS_ROUNDING_MARGIN_SECONDS: f32 = 0.000_000_1;
const REMOTE_MOVE_IDLE_TIMEOUT: TickDuration = TickDuration::saturating_from_secs(1);
const REMOTE_COMMAND_MOVE_GRACE: TickDuration = TickDuration::saturating_from_secs(2);
const REMOTE_COMMAND_DEFAULT_MOVE_SPEED: Speed = Speed::from_kilometers_per_hour(5.0);
const REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS: f32 = 10.0;
const INPUT_TILT_MAX_SPEED: AngularVelocity = AngularVelocity::from_degrees_per_second(100.0);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ControllerInputSource {
    Remote,
    Ppm,
}

/// A configured source may be disconnected, but always has a time anchor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ControllerInputSnapshot {
    source: ControllerInputSource,
    sampled_at: HighResInstant,
    reading: Option<(SignedRatio, VescSeconds)>,
}

/// Only a sample admitted for the current source and time can drive the board.
#[derive(Clone, Copy)]
pub(super) struct FreshPhysicalInput(SignedRatio);

impl ControllerInputSource {
    pub(super) fn sample(
        self,
        inputs: FirmwareInputs,
        sampled_at: impl FnOnce() -> HighResInstant,
    ) -> ControllerInputSnapshot {
        ControllerInputSnapshot::sample_with(
            self,
            || match self {
                Self::Remote => inputs
                    .remote()
                    .ok()
                    .map(|remote| (remote.joystick_y().ratio(), remote.age())),
                Self::Ppm => inputs
                    .ppm()
                    .ok()
                    .map(|ppm| (ppm.value().ratio(), ppm.age())),
            },
            sampled_at,
        )
    }
}

impl ControllerInputSnapshot {
    pub(super) fn sample_with(
        source: ControllerInputSource,
        read_input: impl FnOnce() -> Option<(SignedRatio, VescSeconds)>,
        sampled_at: impl FnOnce() -> HighResInstant,
    ) -> Self {
        // Anchor before the firmware age read. At long uptimes the system
        // timestamp may be derived from f32 seconds and stay unchanged over
        // multiple 10 kHz ticks; the high-resolution timer tracks that delay.
        Self {
            source,
            sampled_at: sampled_at(),
            reading: read_input(),
        }
    }

    #[cfg(test)]
    pub(super) fn raw_at(
        self,
        source: ControllerInputSource,
        elapsed: VescSeconds,
    ) -> Option<SignedRatio> {
        self.fresh_at(Some(source), |_| elapsed)
            .map(|input| input.0)
    }

    pub(super) fn fresh_at(
        self,
        expected_source: Option<ControllerInputSource>,
        elapsed_since: impl FnOnce(HighResInstant) -> VescSeconds,
    ) -> Option<FreshPhysicalInput> {
        // `servodec_get_time_since_update()` reports whole milliseconds, so
        // the actual PPM age can approach one millisecond beyond its value.
        let age_uncertainty = match self.source {
            ControllerInputSource::Remote => 0.0,
            ControllerInputSource::Ppm => PPM_AGE_TRUNCATION.as_seconds(),
        };
        let (raw, age) = self
            .reading
            .filter(|_| Some(self.source) == expected_source)?;
        let elapsed_since_sample = elapsed_since(self.sampled_at);
        // Firmware reports age as f32 seconds. Keep a small margin above the
        // strict cutoff and compare directly in seconds. Rounding the age to
        // system ticks can understate arbitrary sub-tick values by 50 us.
        let latest_fresh_age = REMOTE_INPUT_TIMEOUT.as_seconds() - age_uncertainty;
        if elapsed_since_sample.as_seconds() >= 0.0
            && age.as_seconds()
                + elapsed_since_sample.as_seconds()
                + FRESHNESS_ROUNDING_MARGIN_SECONDS
                < latest_fresh_age
        {
            Some(FreshPhysicalInput(raw))
        } else {
            None
        }
    }

    #[cfg(test)]
    pub(super) const fn sampled_at(self) -> HighResInstant {
        self.sampled_at
    }
}

/// Tilt is shared by all sources. Only a live command or physical move owns a speed.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum RemoteMotion {
    #[default]
    TiltOnly,
    Command {
        epoch: SystemInstant,
        target: Option<Speed>,
    },
    Physical {
        idle_epoch: SystemInstant,
        target: Speed,
    },
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct RemoteControlState {
    input: SignedRatio,
    tilt_setpoint: FilteredSlew,
    motion: RemoteMotion,
}

/// Target and measured speed are sampled together on Main. Only the integral
/// depends on IMU sample time. The PI gains are calibrated in km/h.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct MoveError(f32);

impl MoveError {
    pub(super) fn new(target: Speed, measured: Speed) -> Self {
        Self(target.as_kilometers_per_hour() - measured.as_kilometers_per_hour())
    }

    pub(in crate::package) fn current(
        self,
        move_integral: &mut MotorTorque,
        elapsed: VescSeconds,
        torque_constant: MotorTorqueConstant,
    ) -> MotorCurrent {
        let Self(error) = self;
        let integral = (move_integral.as_newton_meters() + error * elapsed.as_seconds()).clamp(
            -REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS,
            REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS,
        );
        *move_integral = MotorTorque::from_newton_meters(integral);
        torque_constant.motor_current_from_torque(MotorTorque::from_newton_meters(
            (1.2 * error + integral).clamp(-10.0, 10.0),
        ))
    }
}

impl FreshPhysicalInput {
    fn resolve(
        self,
        previous_move: Option<SystemInstant>,
        now: SystemInstant,
        disengage_epoch: SystemInstant,
        config: &FloatOutBoyConfig,
    ) -> (SignedRatio, RemoteMotion) {
        let deadband = config.input_tilt_deadband().as_ratio();
        let raw = self.0.as_ratio();
        let normalized = if raw.abs() < deadband {
            0.0
        } else {
            raw.signum() * (raw.abs() - deadband) / (1.0 - deadband)
        };
        let remote = config.remote();
        let maximum = remote.max_move_speed();
        let motion = if normalized == 0.0 {
            // Holding zero speed is different from releasing the motor to idle braking.
            match previous_move {
                Some(idle_epoch)
                    if now
                        .checked_duration_since(idle_epoch)
                        .is_none_or(|age| age <= REMOTE_MOVE_IDLE_TIMEOUT) =>
                {
                    RemoteMotion::Physical {
                        idle_epoch,
                        target: Speed::ZERO,
                    }
                }
                _ => RemoteMotion::TiltOnly,
            }
        } else if maximum > Speed::ZERO
            && now
                .checked_duration_since(disengage_epoch)
                .is_some_and(|age| age > remote.grace_period().saturating_to_ticks())
        {
            RemoteMotion::Physical {
                idle_epoch: now,
                target: Speed::from_kilometers_per_hour(
                    SignedRatio::clamped(normalized).as_ratio() * maximum.as_kilometers_per_hour(),
                ),
            }
        } else {
            RemoteMotion::TiltOnly
        };
        let tilt = if config.input_tilt_inverted() {
            -normalized
        } else {
            normalized
        };
        (SignedRatio::clamped(tilt), motion)
    }
}

impl RemoteControlState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(RemoteControlState {
            zeroed {
                input: vescpkg_rs::pin_init::zeroed(),
                tilt_setpoint: vescpkg_rs::pin_init::zeroed(),
            },
            motion: RemoteMotion::TiltOnly,
        })
    }

    pub(super) const fn move_target(&self) -> Option<Speed> {
        match self.motion {
            RemoteMotion::TiltOnly => None,
            RemoteMotion::Command { target, .. } => target,
            RemoteMotion::Physical { target, .. } => Some(target),
        }
    }

    pub(super) fn reset_runtime_vars(&mut self) {
        self.tilt_setpoint.reset();
        self.motion = match self.motion {
            RemoteMotion::Command { epoch, .. } => RemoteMotion::Command {
                epoch,
                target: None,
            },
            RemoteMotion::TiltOnly | RemoteMotion::Physical { .. } => RemoteMotion::TiltOnly,
        };
    }

    pub(super) fn apply_command(
        &mut self,
        now: SystemInstant,
        disengage_epoch: SystemInstant,
        maximum_move_speed: Speed,
        value: i8,
    ) {
        if value == i8::MIN {
            return;
        }
        let input = SignedRatio::clamped(f32::from(value) / 127.0);

        let target = now
            .checked_duration_since(disengage_epoch)
            .filter(|age| *age > REMOTE_COMMAND_MOVE_GRACE)
            .map(|_| {
                let maximum = if maximum_move_speed > Speed::ZERO {
                    maximum_move_speed
                } else {
                    REMOTE_COMMAND_DEFAULT_MOVE_SPEED
                };
                Speed::from_kilometers_per_hour(input.as_ratio() * maximum.as_kilometers_per_hour())
            });
        self.input = input;
        self.motion = RemoteMotion::Command { epoch: now, target };
    }

    pub(super) fn refresh_input(
        &mut self,
        sample: impl FnOnce() -> Option<FreshPhysicalInput>,
        now: SystemInstant,
        disengage_epoch: SystemInstant,
        config: &FloatOutBoyConfig,
    ) {
        let previous_move = match self.motion {
            RemoteMotion::Command { epoch, .. }
                if now
                    .checked_duration_since(epoch)
                    .is_none_or(|age| age <= REMOTE_INPUT_TIMEOUT.saturating_to_ticks()) =>
            {
                return;
            }
            RemoteMotion::Physical { idle_epoch, .. } => Some(idle_epoch),
            RemoteMotion::Command { .. } | RemoteMotion::TiltOnly => None,
        };
        (self.input, self.motion) = match sample() {
            None => (SignedRatio::from_ratio_const(0.0), RemoteMotion::TiltOnly),
            Some(raw) => raw.resolve(previous_move, now, disengage_epoch, config),
        };
    }

    pub(super) fn configure_input_tilt(
        &mut self,
        filter_time_constant: VescSeconds,
        sample_rate: SampleRate,
    ) {
        let speed_time_constant =
            VescSeconds::from_seconds(filter_time_constant.as_seconds() * 0.25);
        self.tilt_setpoint.configure(
            FilteredSlewConfig {
                time_constant: filter_time_constant,
                engaging_time_constant: speed_time_constant,
                disengaging_time_constant: speed_time_constant,
                winddown_time_constant: VescSeconds::from_seconds(0.2),
            },
            sample_rate,
        );
    }

    pub(super) fn update_input_tilt_elapsed(
        &mut self,
        signed_angle_limit: Angle,
        elapsed: VescSeconds,
    ) -> Angle {
        if elapsed.as_sample_rate().is_none() {
            return self.tilt_setpoint.value();
        }
        let target = signed_angle_limit * self.input.as_ratio();
        self.tilt_setpoint.update(
            target,
            INPUT_TILT_MAX_SPEED,
            FilteredSlewMultiplier::ONE,
            elapsed,
        );
        self.tilt_setpoint.value()
    }

    pub(super) const fn input(&self) -> SignedRatio {
        self.input
    }
}

#[cfg(test)]
#[path = "remote_control/tests.rs"]
mod tests;
