use super::loop_io::{LoopConfig, LoopInput};
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use vescpkg_rs::Rpm;
use vescpkg_rs::{Angle, ElectricalSpeed};

/// Compute upstream's speed-adjusted deadband/ramp/saturated booster target.
#[inline]
pub(super) fn target_torque(
    is_brake: bool,
    config: &LoopConfig,
    motor_erpm: ElectricalSpeed,
    proportional: Angle,
) -> MotorTorque {
    // C map: `booster.c:32-60` selects accel/brake parameters and applies
    // stiffness above 3000 ERPM, reaching full stiffness 10000 ERPM later.
    let (current, mut angle, ramp) = if is_brake {
        (
            config.brkbooster_current,
            config.brkbooster_angle,
            config.brkbooster_ramp,
        )
    } else {
        (
            config.booster_current,
            config.booster_angle,
            config.booster_ramp,
        )
    };
    let mut torque = REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_motor_current(current);
    let stiffness = ((motor_erpm.rpm().abs() - Rpm::from_revolutions_per_minute(3000.0))
        / Rpm::from_revolutions_per_minute(10000.0))
    .clamp(0.0, 1.0);
    if is_brake {
        torque = torque.plus(torque.scaled_by(stiffness));
    } else {
        angle /= 1.0 + stiffness;
    }

    // C map: `booster.c:63-72` applies a deadband, linear ramp, then
    // saturated current in the proportional angle's direction.
    let offset = proportional.abs() - angle;
    if !offset.is_finite() || offset <= Angle::ZERO {
        MotorTorque::ZERO
    } else if offset < ramp {
        torque.scaled_by((offset * proportional.signum()) / ramp)
    } else {
        torque.scaled_by(proportional.signum())
    }
}

impl LoopInput {
    #[inline]
    pub(super) fn filtered_booster_torque(
        &self,
        config: &LoopConfig,
        previous: MotorTorque,
        alpha_1hz: vescpkg_rs::Ratio,
    ) -> MotorTorque {
        // C map: `main.c:921-922` subtracts brake tilt and raw pitch.
        let proportional = self.setpoint - self.brake_tilt_setpoint - self.raw_pitch;
        // C map: Refloat configures booster current as a 1 Hz EMA.
        let target = target_torque(
            self.motor_current.is_negative(),
            config,
            self.motor_erpm,
            proportional,
        );
        let next = previous.lerp(target, alpha_1hz.as_ratio());
        if next.is_finite() {
            next
        } else if previous.is_finite() {
            previous
        } else {
            MotorTorque::ZERO
        }
    }
}
