use super::loop_io::{LoopConfig, LoopInput, LoopState, PidState};
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use vescpkg_rs::Rpm;
use vescpkg_rs::{Angle, AngularVelocity, ElectricalSpeed, PidScale};

use vesc_math::sin_cos_bounded;

/// Project pitch and yaw gyro rates onto the board pitch axis using roll.
#[inline]
pub(crate) fn pitch_rate(
    roll: Angle,
    gyro_pitch: AngularVelocity,
    gyro_yaw: AngularVelocity,
) -> AngularVelocity {
    // C map: `imu_update` projects yaw through roll at `imu.c:46-51`.
    let radians = roll.as_radians();
    let bounded = if radians.abs() > 16.0 * core::f32::consts::PI {
        vesc_math::fmod(radians, core::f32::consts::TAU)
    } else {
        radians
    };
    let (sin, cos) = sin_cos_bounded(bounded);
    gyro_pitch * (cos * cos) + gyro_yaw * (sin * cos)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Torques {
    pub(super) angle_proportional: MotorTorque,
    pub(super) rate_damping: MotorTorque,
    pub(super) integral: MotorTorque,
}

impl PidState {
    #[inline]
    const fn angle_scale(self, error: Angle) -> PidScale {
        if error.is_positive() {
            self.kp_accel_scale
        } else {
            self.kp_brake_scale
        }
    }

    #[inline]
    const fn rate_scale(self, rate_damping: MotorTorque) -> PidScale {
        if rate_damping.is_positive() {
            self.kp2_accel_scale
        } else {
            self.kp2_brake_scale
        }
    }
}

#[inline]
fn finite_or_previous_torque(next: MotorTorque, previous: MotorTorque) -> MotorTorque {
    if next.is_finite() {
        next
    } else if previous.is_finite() {
        previous
    } else {
        MotorTorque::ZERO
    }
}

#[inline]
fn smooth_finite_scale(prev: PidScale, target: PidScale, alpha: f32) -> PidScale {
    let next = prev.lerp(target, alpha);
    if next.value().is_finite() {
        next
    } else if prev.value().is_finite() {
        prev
    } else {
        PidScale::UNITY
    }
}

impl LoopState {
    /// Update Float Out Boy's P/I/rate-P currents and scale state for one tick.
    #[inline]
    pub(super) fn update_pid(
        self,
        config: &LoopConfig,
        input: &LoopInput,
        elapsed: vescpkg_rs::VescSeconds,
        alpha_1hz: vescpkg_rs::Ratio,
    ) -> (Torques, Self) {
        let error = input.setpoint - input.balance_pitch;
        let increment = (error * config.ki).scaled_by(PidScale::new(720.0 * elapsed.as_seconds()));
        let integral = self
            .pid
            .integral_torque
            .plus(REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_motor_current(increment));
        let integral = if config.ki_limit.current().is_positive() {
            integral.clamped_to(
                REFLOAT_COMPAT_TORQUE_CONSTANT.torque_limit_from_current_limit(config.ki_limit),
            )
        } else {
            integral
        };
        let integral = finite_or_previous_torque(integral, self.pid.integral_torque);
        // pid.c applies this sample's smoothed scales to this sample's torque.
        let updated = self.with_updated_pid_state(config, input.motor_erpm, integral, alpha_1hz);
        let angle_scale = updated.pid.angle_scale(error);
        let angle_proportional = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(error * config.kp.scaled_by(angle_scale));

        let rate_damping = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(input.pitch_rate * -config.kp2);
        let rate_scale = updated.pid.rate_scale(rate_damping);
        let rate_damping = rate_damping.scaled_by(rate_scale.value());

        let torques = Torques {
            angle_proportional,
            rate_damping,
            integral,
        };

        (torques, updated)
    }

    /// Store integral current and smooth PID scales like upstream `pid_update`.
    #[inline]
    pub(super) fn with_updated_pid_state(
        self,
        config: &LoopConfig,
        motor_erpm: ElectricalSpeed,
        integral: MotorTorque,
        alpha: vescpkg_rs::Ratio,
    ) -> Self {
        let unity = PidScale::new(1.0);
        let erpm = motor_erpm.rpm();
        let ((brake_angle_target, brake_rate_target), (accel_angle_target, accel_rate_target)) =
            if erpm.abs() <= Rpm::from_revolutions_per_minute(500.0) {
                ((unity, unity), (unity, unity))
            } else if erpm.is_positive() {
                ((config.kp_brake, config.kp2_brake), (unity, unity))
            } else {
                ((unity, unity), (config.kp_brake, config.kp2_brake))
            };
        let alpha = alpha.as_ratio();
        Self {
            pid: PidState {
                integral_torque: integral,
                kp_brake_scale: smooth_finite_scale(
                    self.pid.kp_brake_scale,
                    brake_angle_target,
                    alpha,
                ),
                kp2_brake_scale: smooth_finite_scale(
                    self.pid.kp2_brake_scale,
                    brake_rate_target,
                    alpha,
                ),
                kp_accel_scale: smooth_finite_scale(
                    self.pid.kp_accel_scale,
                    accel_angle_target,
                    alpha,
                ),
                kp2_accel_scale: smooth_finite_scale(
                    self.pid.kp2_accel_scale,
                    accel_rate_target,
                    alpha,
                ),
            },
            ..self
        }
    }
}

#[cfg(test)]
mod tests {
    use vesc_math::{cos, sin, sin_cos};

    #[test]
    fn sin_cos_matches_individual_trig_across_flywheel_roll_range() {
        for degrees in -200_i16..=200_i16 {
            let radians = f32::from(degrees).to_radians();
            let (s, c) = sin_cos(radians);
            assert!(
                (s - sin(radians)).abs() < 1e-6,
                "sin mismatch at {degrees} deg: {s} vs {}",
                sin(radians)
            );
            assert!(
                (c - cos(radians)).abs() < 1e-6,
                "cos mismatch at {degrees} deg: {c} vs {}",
                cos(radians)
            );
        }
        let (nan_sin, nan_cos) = sin_cos(f32::NAN);
        assert!(nan_sin.is_nan() && nan_cos.is_nan());
    }
}
