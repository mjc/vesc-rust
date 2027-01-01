use crate::protocol::FloatOutBoyStopCondition;

use vescpkg_rs::{Angle, Distance, Frequency, Rpm, SystemInstant, VescSeconds};

const REVERSE_STOP_DISTANCE_METERS: f32 = 0.18;
const TARGET_STOP_ANGLE_DEGREES: f32 = 13.0;
const DISTANCE_PER_DEGREE: f32 = REVERSE_STOP_DISTANCE_METERS / TARGET_STOP_ANGLE_DEGREES;
const TIMER_ANGLE_THRESHOLD_DEGREES: f32 = TARGET_STOP_ANGLE_DEGREES / 2.0;
const MOTOR_STEP_DISTANCE_METERS: f32 = 0.01;
const ENTRY_ERPM: f32 = -150.0;

#[derive(Debug, Clone, Copy, PartialEq)]
struct Ramp {
    target: f32,
    current: f32,
}

impl Ramp {
    fn between(start: Angle, target: Angle) -> Option<Self> {
        let distance = (start - target).as_degrees().abs() * DISTANCE_PER_DEGREE;
        (distance >= MOTOR_STEP_DISTANCE_METERS).then_some(Self {
            target: if target.is_positive() {
                -distance
            } else {
                distance
            },
            current: 0.0,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum RampState {
    Ramping { progress: f32, ramp: Ramp },
    Completed(f32),
}

impl RampState {
    fn progress(self) -> f32 {
        match self {
            Self::Ramping { progress, .. } | Self::Completed(progress) => progress,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct ReverseStop {
    start_setpoint: Angle,
    target_setpoint: Angle,
    start_distance_meters: f32,
    ramp: RampState,
    timer: SystemInstant,
}

impl ReverseStop {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(ReverseStop {
            zeroed {
                start_setpoint: vescpkg_rs::pin_init::zeroed(),
                target_setpoint: vescpkg_rs::pin_init::zeroed(),
                start_distance_meters: vescpkg_rs::pin_init::zeroed(),
                timer: vescpkg_rs::pin_init::zeroed(),
            },
            ramp: RampState::Completed(1.0),
        })
    }

    pub(super) const fn new() -> Self {
        Self {
            start_setpoint: Angle::ZERO,
            target_setpoint: Angle::ZERO,
            start_distance_meters: 0.0,
            ramp: RampState::Completed(1.0),
            timer: SystemInstant::from_ticks(0),
        }
    }

    pub(super) fn reset(&mut self, distance: Distance) {
        *self = Self {
            start_distance_meters: distance.as_meters(),
            ..Self::new()
        };
    }

    pub(super) fn update(
        &mut self,
        distance: Distance,
        erpm: Rpm,
        setpoint: Angle,
        now: SystemInstant,
        enabled: bool,
        elapsed: VescSeconds,
    ) {
        let distance_meters = distance.as_meters();
        if (!enabled || erpm.as_revolutions_per_minute() > ENTRY_ERPM)
            && self.ramp.progress() >= 1.0
        {
            self.start_distance_meters = distance_meters;
            return;
        }

        let new_distance = distance_meters - self.start_distance_meters;
        let distance_diff = match self.ramp {
            RampState::Ramping { ramp, .. } => {
                (new_distance - ramp.current) * source_sign(ramp.target)
            }
            RampState::Completed(_) => new_distance,
        };

        if distance_diff < -2.0 * MOTOR_STEP_DISTANCE_METERS {
            self.target_setpoint = if self.target_setpoint.is_positive() {
                Angle::ZERO
            } else {
                Angle::from_degrees(TARGET_STOP_ANGLE_DEGREES)
            };
            self.start_setpoint = setpoint;
            self.start_distance_meters = distance_meters;
            self.ramp = Ramp::between(setpoint, self.target_setpoint).map_or(
                RampState::Completed(1.0),
                |ramp| RampState::Ramping {
                    progress: 0.0,
                    ramp,
                },
            );
            self.timer = now;
            return;
        }

        let RampState::Ramping { ramp, progress } = &mut self.ramp else {
            if distance_diff > 0.0 {
                self.start_distance_meters = distance_meters;
            }
            return;
        };

        if distance_diff > 0.0 {
            ramp.current = new_distance;
        }
        let target_progress = ramp.current / ramp.target;
        let alpha = vesc_units::numeric::ema_alpha_elapsed(Frequency::from_hertz(3.0), elapsed);
        *progress += alpha * (target_progress - *progress);

        if *progress >= 1.0 {
            // Keep the actual progress (including overshoot) for the fault timer.
            self.ramp = RampState::Completed(*progress);
        }
        if !self.target_setpoint.is_positive()
            || setpoint.as_degrees() < TIMER_ANGLE_THRESHOLD_DEGREES
        {
            self.timer = now;
        }
    }

    pub(super) fn setpoint(self) -> Angle {
        self.start_setpoint
            .lerp(self.target_setpoint, self.ramp.progress().clamp(0.0, 1.0))
    }

    pub(super) fn blocks_push_start(enabled: bool, motor_erpm: Rpm) -> bool {
        enabled && motor_erpm.is_negative()
    }

    pub(super) fn active(self) -> bool {
        self.target_setpoint.is_positive() || self.ramp.progress() < 1.0
    }

    pub(super) fn should_enter(self, enabled: bool) -> bool {
        enabled && self.active()
    }

    pub(super) fn check_fault(
        self,
        footpad_pressed: bool,
        now: SystemInstant,
    ) -> Option<FloatOutBoyStopCondition> {
        if !footpad_pressed {
            Some(FloatOutBoyStopCondition::SwitchFull)
        } else if self.should_stop(now) {
            Some(FloatOutBoyStopCondition::ReverseStop)
        } else {
            None
        }
    }

    fn should_stop(self, now: SystemInstant) -> bool {
        let progress = self.ramp.progress();
        let threshold = VescSeconds::from_seconds(3.0 - 2.0 * progress);
        now.wrapping_duration_since(self.timer) > threshold.saturating_to_ticks()
            || self.target_setpoint.is_positive() && progress >= 1.0
    }
}

impl Default for ReverseStop {
    fn default() -> Self {
        Self::new()
    }
}

fn source_sign(value: f32) -> f32 {
    if value < 0.0 { -1.0 } else { 1.0 }
}
