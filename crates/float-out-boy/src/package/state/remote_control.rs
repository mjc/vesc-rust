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

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
pub(in crate::package) enum ControllerInputSource {
    Disabled,
    Remote,
    Ppm,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ControllerInputSnapshot {
    observation: ControllerInputObservation,
    sampled_at: HighResInstant,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum ControllerInputObservation {
    Disabled,
    Remote(Option<(SignedRatio, VescSeconds)>),
    Ppm(Option<(SignedRatio, VescSeconds)>),
}

/// Only a sample admitted for the current source and time can drive the board.
#[derive(Clone, Copy)]
pub(super) struct FreshPhysicalInput(SignedRatio);

impl ControllerInputSnapshot {
    pub(in crate::package) const DISABLED: Self = Self {
        observation: ControllerInputObservation::Disabled,
        sampled_at: HighResInstant::from_ticks(0),
    };

    pub(in crate::package) fn sample(
        source: ControllerInputSource,
        inputs: FirmwareInputs,
        sampled_at: impl FnOnce() -> HighResInstant,
    ) -> Self {
        Self::sample_with(
            source,
            || match source {
                ControllerInputSource::Disabled => None,
                ControllerInputSource::Remote => inputs
                    .remote()
                    .ok()
                    .map(|remote| (remote.joystick_y().ratio(), remote.age())),
                ControllerInputSource::Ppm => inputs
                    .ppm()
                    .ok()
                    .map(|ppm| (ppm.value().ratio(), ppm.age())),
            },
            sampled_at,
        )
    }

    pub(super) fn sample_with(
        source: ControllerInputSource,
        read_input: impl FnOnce() -> Option<(SignedRatio, VescSeconds)>,
        sampled_at: impl FnOnce() -> HighResInstant,
    ) -> Self {
        // Anchor before the firmware age read. At long uptimes the system
        // timestamp may be derived from f32 seconds and stay unchanged over
        // multiple 10 kHz ticks; the high-resolution timer tracks that delay.
        let sampled_at = sampled_at();
        let observation = match source {
            ControllerInputSource::Disabled => ControllerInputObservation::Disabled,
            ControllerInputSource::Remote => ControllerInputObservation::Remote(read_input()),
            ControllerInputSource::Ppm => ControllerInputObservation::Ppm(read_input()),
        };

        Self {
            observation,
            sampled_at,
        }
    }

    #[cfg(test)]
    pub(super) fn raw_at(
        self,
        source: ControllerInputSource,
        elapsed: VescSeconds,
    ) -> Option<SignedRatio> {
        self.fresh_at(source, elapsed).map(|input| input.0)
    }

    pub(super) fn fresh_at(
        self,
        expected_source: ControllerInputSource,
        elapsed_since_sample: VescSeconds,
    ) -> Option<FreshPhysicalInput> {
        // `servodec_get_time_since_update()` reports whole milliseconds, so
        // the actual PPM age can approach one millisecond beyond its value.
        let (sample, age_uncertainty) = match (expected_source, self.observation) {
            (ControllerInputSource::Remote, ControllerInputObservation::Remote(sample)) => {
                (sample, 0.0)
            }
            (ControllerInputSource::Ppm, ControllerInputObservation::Ppm(sample)) => {
                (sample, PPM_AGE_TRUNCATION.as_seconds())
            }
            _ => return None,
        };
        let (raw, age) = sample?;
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

    pub(in crate::package) const fn sampled_at(self) -> HighResInstant {
        self.sampled_at
    }

    pub(in crate::package) const fn source(self) -> ControllerInputSource {
        match self.observation {
            ControllerInputObservation::Disabled => ControllerInputSource::Disabled,
            ControllerInputObservation::Remote(_) => ControllerInputSource::Remote,
            ControllerInputObservation::Ppm(_) => ControllerInputSource::Ppm,
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum RemoteInputOwnership {
    #[default]
    Unclaimed,
    Command {
        epoch: SystemInstant,
    },
    PhysicalMove {
        idle_epoch: SystemInstant,
    },
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct RemoteControlState {
    input: SignedRatio,
    tilt_setpoint: FilteredSlew,
    ownership: RemoteInputOwnership,
    move_target: Option<Speed>,
}

pub(in crate::package) fn request_ready_current(
    move_target: Option<Speed>,
    move_integral: &mut MotorTorque,
    vehicle_speed: Speed,
    elapsed: VescSeconds,
    torque_constant: MotorTorqueConstant,
) -> Option<MotorCurrent> {
    let Some(target) = move_target else {
        *move_integral = MotorTorque::ZERO;
        return None;
    };
    let error = target.as_kilometers_per_hour() - vehicle_speed.as_kilometers_per_hour();
    let integral = (move_integral.as_newton_meters() + error * elapsed.as_seconds()).clamp(
        -REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS,
        REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS,
    );
    *move_integral = MotorTorque::from_newton_meters(integral);
    Some(
        torque_constant.motor_current_from_torque(MotorTorque::from_newton_meters(
            (1.2 * error + integral).clamp(-10.0, 10.0),
        )),
    )
}

impl RemoteControlState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(RemoteControlState {
            zeroed {
                input: vescpkg_rs::pin_init::zeroed(),
                tilt_setpoint: vescpkg_rs::pin_init::zeroed(),
            },
            ownership: RemoteInputOwnership::default(),
            move_target: None,
        })
    }

    pub(super) const fn move_target(&self) -> Option<Speed> {
        self.move_target
    }

    pub(super) fn reset_runtime_vars(&mut self) {
        self.tilt_setpoint.reset();
        self.move_target = None;
        match self.ownership {
            RemoteInputOwnership::Unclaimed | RemoteInputOwnership::Command { .. } => {}
            RemoteInputOwnership::PhysicalMove { .. } => {
                self.ownership = RemoteInputOwnership::Unclaimed;
            }
        }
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

        self.input = input;
        if now
            .checked_duration_since(disengage_epoch)
            .is_some_and(|age| age > REMOTE_COMMAND_MOVE_GRACE)
        {
            let maximum = if maximum_move_speed > Speed::ZERO {
                maximum_move_speed
            } else {
                REMOTE_COMMAND_DEFAULT_MOVE_SPEED
            };
            self.move_target = Some(Speed::from_kilometers_per_hour(
                input.as_ratio() * maximum.as_kilometers_per_hour(),
            ));
        }
        self.ownership = RemoteInputOwnership::Command { epoch: now };
    }

    pub(super) fn refresh_physical_input(
        &mut self,
        raw_input: Option<FreshPhysicalInput>,
        now: SystemInstant,
        disengage_epoch: SystemInstant,
        config: &FloatOutBoyConfig,
    ) {
        let deadband = config.input_tilt_deadband();
        let inverted = config.input_tilt_inverted();
        let maximum_move_speed = config.remote().max_move_speed();
        let move_grace = config.remote().grace_period();
        match self.ownership {
            RemoteInputOwnership::Command { epoch }
                if now
                    .checked_duration_since(epoch)
                    .is_none_or(|age| age <= REMOTE_INPUT_TIMEOUT.saturating_to_ticks()) =>
            {
                return;
            }
            RemoteInputOwnership::Command { .. } => {
                self.ownership = RemoteInputOwnership::Unclaimed;
            }
            RemoteInputOwnership::Unclaimed | RemoteInputOwnership::PhysicalMove { .. } => {}
        }

        let Some(FreshPhysicalInput(raw_input)) = raw_input else {
            self.input = SignedRatio::from_ratio_const(0.0);
            self.move_target = None;
            return;
        };
        let deadband = deadband.as_ratio();
        let raw = raw_input.as_ratio();
        let normalized = if raw.abs() < deadband {
            0.0
        } else {
            raw.signum() * (raw.abs() - deadband) / (1.0 - deadband)
        };
        if normalized == 0.0 {
            self.move_target = match self.ownership {
                RemoteInputOwnership::PhysicalMove { idle_epoch }
                    if now
                        .checked_duration_since(idle_epoch)
                        .is_none_or(|age| age <= REMOTE_MOVE_IDLE_TIMEOUT) =>
                {
                    Some(Speed::ZERO)
                }
                RemoteInputOwnership::Unclaimed
                | RemoteInputOwnership::Command { .. }
                | RemoteInputOwnership::PhysicalMove { .. } => {
                    self.ownership = RemoteInputOwnership::Unclaimed;
                    None
                }
            };
        } else if maximum_move_speed > Speed::ZERO
            && now
                .checked_duration_since(disengage_epoch)
                .is_some_and(|age| age > move_grace.saturating_to_ticks())
        {
            self.move_target = Some(Speed::from_kilometers_per_hour(
                SignedRatio::clamped(normalized).as_ratio()
                    * maximum_move_speed.as_kilometers_per_hour(),
            ));
            self.ownership = RemoteInputOwnership::PhysicalMove { idle_epoch: now };
        }
        self.input = SignedRatio::clamped(if inverted { -normalized } else { normalized });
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
