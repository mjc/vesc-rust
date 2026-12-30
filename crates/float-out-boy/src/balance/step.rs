use super::loop_io::{LoopConfig, LoopInput, LoopOutput, LoopState};
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::{Current, MotorCurrent, MotorCurrentLimit, VescSeconds};

// C map: upstream chooses these scalar current limits and ramp values inside
// `third_party/float-out-boy/src/main.c:924-954`.
const HANDTEST_CURRENT_LIMIT_AMPS: f32 = 7.0;
const FLYWHEEL_CURRENT_LIMIT_AMPS: f32 = 40.0;
const SOFTSTART_CURRENT_RAMP_AMPS_PER_SECOND: f32 = 100.0;

fn valid_elapsed_seconds(elapsed: VescSeconds) -> f32 {
    let seconds = elapsed.as_seconds();
    if seconds.is_finite() && seconds > 0.0 {
        seconds
    } else {
        0.0
    }
}

impl LoopInput {
    #[inline]
    pub(super) fn current_limit(self) -> MotorCurrentLimit {
        match self.mode {
            FloatOutBoyMode::Handtest => {
                MotorCurrentLimit::new(Current::from_amps(HANDTEST_CURRENT_LIMIT_AMPS))
            }
            FloatOutBoyMode::Flywheel => {
                MotorCurrentLimit::new(Current::from_amps(FLYWHEEL_CURRENT_LIMIT_AMPS))
            }
            FloatOutBoyMode::Normal => self
                .motor_current_limits
                .for_current(self.motor_current.current()),
        }
    }
}

impl LoopState {
    #[inline]
    pub(crate) fn advance_balance_loop_elapsed(
        self,
        config: LoopConfig,
        input: LoopInput,
        elapsed: VescSeconds,
    ) -> LoopOutput {
        let alpha_1hz = super::ema_alpha(1.0, elapsed);
        let (pid_torques, state) = self.update_pid(&config, &input, elapsed, alpha_1hz);
        let booster_torque =
            input.filtered_booster_torque(&config, state.booster_torque, alpha_1hz);
        // C map: `third_party/float-out-boy/src/main.c:926-930` adds the rate-P and
        // booster terms before soft-start and current limiting.
        let demand = input
            .motor_torque_constant
            .motor_current_from_torque(pid_torques.rate_damping.plus(booster_torque));
        let (pitch_based_current, softstart_pid_limit) = if state.softstart_pid_limit.current()
            < input.motor_current_limits.positive().current()
        {
            (
                // C map: `third_party/float-out-boy/src/main.c:927-929` clamps only
                // magnitude; sign remains the requested direction.
                MotorCurrentLimit::new(state.softstart_pid_limit.current()).clamp(demand),
                // C map: `third_party/float-out-boy/src/main.c:927-929` advances the
                // soft-start current limit at 100 A/s.
                state.softstart_pid_limit
                    + MotorCurrent::new(Current::from_amps(
                        SOFTSTART_CURRENT_RAMP_AMPS_PER_SECOND * valid_elapsed_seconds(elapsed),
                    )),
            )
        } else {
            (demand, state.softstart_pid_limit)
        };

        // C map: `third_party/float-out-boy/src/main.c:941-942` clamps the requested
        // balance current to the selected magnitude while preserving sign and NaN.
        let target_current = input.current_limit().clamp(
            input.motor_torque_constant.motor_current_from_torque(
                pid_torques.angle_proportional.plus(pid_torques.integral),
            ) + pitch_based_current,
        );
        let state = LoopState {
            booster_torque,
            softstart_pid_limit,
            ..state
        };

        LoopOutput {
            state,
            target_current,
        }
    }

    /// Filter a motor-coordinate target current into `balance_current` with a 25 Hz EMA.
    #[inline]
    pub(crate) fn smooth_current(
        &mut self,
        target: MotorCurrent,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        let next = self
            .balance_current
            .lerp(target, super::ema_alpha(25.0, elapsed).as_ratio());
        if next.is_finite() {
            self.balance_current = next;
        } else if !self.balance_current.is_finite() {
            self.balance_current = MotorCurrent::ZERO;
        }
        self.balance_current
    }
}

#[cfg(test)]
mod tests;
