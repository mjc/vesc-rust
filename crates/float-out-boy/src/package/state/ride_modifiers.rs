use crate::config::{FloatOutBoyBalanceView, FloatOutBoyConfig};
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyWheelSlipState};
use crate::smooth_setpoint::{SmoothSetpoint, SmoothSetpointConfig, SmoothSetpointDirection};
use vesc_units::numeric::WrappedAngleMotion;
#[cfg(test)]
use vescpkg_rs::Current;
use vescpkg_rs::{
    Angle, AngularVelocity, FilteredSlewMultiplier, Frequency, MotorCurrent, PidScale, Rpm,
    SampleRate, VescSeconds,
};

const LOOP_HERTZ_COMPAT: f32 = 720.0;
const TURN_TILT_YAW_CUTOFF: Frequency = Frequency::from_hertz(25.0);
const TURN_TILT_YAW_RATE_LIMIT: AngularVelocity = AngularVelocity::from_degrees_per_second(72.0);
const TURN_TILT_YAW_RATE_THRESHOLD: AngularVelocity =
    AngularVelocity::from_degrees_per_second(30.0);

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct AtrState {
    angle: SmoothSetpoint,
    accel_diff: f32,
    speed_boost: f32,
    transition_target: Angle,
    transition_boost: FilteredSlewMultiplier,
}

impl AtrState {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(AtrState {
            zeroed {
                angle: SmoothSetpoint::default_in_place(),
                accel_diff: vescpkg_rs::pin_init::zeroed(),
                speed_boost: vescpkg_rs::pin_init::zeroed(),
                transition_target: vescpkg_rs::pin_init::zeroed(),
            },
            transition_boost: FilteredSlewMultiplier::ONE,
        })
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TurnTiltState {
    angle: SmoothSetpoint,
    yaw: WrappedAngleMotion,
    yaw_filter_alpha: vescpkg_rs::Ratio,
}

impl TurnTiltState {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(TurnTiltState {
            zeroed {
                angle: SmoothSetpoint::default_in_place(),
                yaw_filter_alpha: vescpkg_rs::pin_init::zeroed(),
            },
            yaw: WrappedAngleMotion::default(),
        })
    }
}

fn combine_torque_offsets(ab: Angle, torque: Angle) -> Angle {
    if ab.has_same_sign(torque) {
        Angle::from_degrees(ab.signum() * ab.as_degrees().abs().max(torque.as_degrees().abs()))
    } else {
        ab + torque
    }
}

fn atr_transition_multiplier(
    setpoint: Angle,
    transition_target: Angle,
    configured: PidScale,
) -> FilteredSlewMultiplier {
    let degrees_diff = (setpoint - transition_target).abs().as_degrees() - 1.0;
    let factor =
        if setpoint.as_degrees() * transition_target.as_degrees() < 0.0 && degrees_diff > 0.0 {
            1.0 + degrees_diff.min(1.0) * (configured.value() - 1.0)
        } else {
            1.0
        };
    FilteredSlewMultiplier::from_factor(factor).unwrap_or(FilteredSlewMultiplier::ONE)
}

fn motor_direction(erpm: Rpm, torque: MotorTorque) -> SmoothSetpointDirection {
    if erpm.abs().as_revolutions_per_minute() > 250.0
        || torque.abs() < MotorTorque::from_newton_meters(18.0)
    {
        SmoothSetpointDirection::from_erpm(erpm)
    } else {
        SmoothSetpointDirection::from_forward(!torque.is_negative())
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn clamp_f32(value: f32, min: f32, max: f32) -> f32 {
    let value = if value.is_finite() { value } else { 0.0 };
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

fn nose_target(config: &FloatOutBoyConfig, erpm: Rpm) -> Angle {
    let abs_erpm = erpm.abs().as_revolutions_per_minute();
    let variable_max = config.tiltback_variable_max();
    let variable_rate = config.tiltback_variable().value() / 1_000.0 * variable_max.signum();
    let variable_max_erpm = if variable_rate == 0.0 {
        0.0
    } else {
        (variable_max.as_degrees() / variable_rate).abs()
    };
    let variable_erpm = clamp_f32(
        abs_erpm
            - config
                .tiltback_variable_erpm()
                .rpm()
                .as_revolutions_per_minute(),
        0.0,
        variable_max_erpm,
    );
    let mut target = variable_rate * variable_erpm * erpm.signum();
    if abs_erpm
        > config
            .tiltback_constant_erpm()
            .rpm()
            .as_revolutions_per_minute()
    {
        target += config.tiltback_constant().as_degrees() * erpm.signum();
    }
    Angle::from_degrees(target)
}

fn torque_target(config: FloatOutBoyBalanceView<'_>, torque: MotorTorque, braking: bool) -> Angle {
    let configured_strength = if braking {
        config.torque_tilt_regen_strength().value()
    } else {
        config.torque_tilt_strength().value()
    };
    let strength = configured_strength / REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let start_torque = REFLOAT_COMPAT_TORQUE_CONSTANT
        .torque_from_current(config.torque_tilt_start_current().current());
    Angle::from_degrees(
        ((torque.abs().as_newton_meters() - start_torque.as_newton_meters()).max(0.0) * strength)
            .min(config.torque_tilt_angle_limit().as_degrees())
            * torque.signum(),
    )
}

fn atr_expected_acceleration(torque: MotorTorque, erpm: Rpm, configured_ratio: PidScale) -> f32 {
    let torque = torque.as_newton_meters();
    let abs_torque = torque.abs();
    let compatibility_constant = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let torque_offset = 8.0 * compatibility_constant;
    let factor = configured_ratio.value() * compatibility_constant;
    if abs_torque < 15.0 {
        (torque - erpm.signum() * torque_offset) / factor
    } else {
        let sign = torque.signum();
        (sign * 15.0 - erpm.signum() * torque_offset) / factor
            + sign * (abs_torque - 15.0) / (factor * 1.3)
    }
}

fn turn_target(
    state: &TurnTiltState,
    config: FloatOutBoyBalanceView<'_>,
    strength: f32,
    erpm: Rpm,
) -> Angle {
    let abs_erpm = erpm.abs().as_revolutions_per_minute();
    let target = if abs_erpm
        < config
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute()
        || state.yaw.aggregate().abs() < config.turn_tilt_start_angle()
        || state.yaw.rate().abs() < TURN_TILT_YAW_RATE_THRESHOLD
    {
        0.0
    } else {
        let mut target =
            state.yaw.rate().abs().as_degrees_per_second() / LOOP_HERTZ_COMPAT * strength;
        let boost_pct = config.turn_tilt_erpm_boost_f32() / 100.0;
        let boost_end = config
            .turn_tilt_erpm_boost_end()
            .as_revolutions_per_minute();
        let boost = if abs_erpm < boost_end {
            1.0 + abs_erpm * boost_pct / boost_end
        } else {
            1.0 + boost_pct
        };
        target *= boost;
        let damper = if abs_erpm < 2_000.0 { 0.5 } else { 1.0 };
        target *= (1.0
            + damper * state.yaw.aggregate().abs().as_degrees()
                / config.turn_tilt_yaw_aggregate().as_degrees())
        .min(2.0);
        let limit = config.turn_tilt_angle_limit().as_degrees().abs();
        clamp_f32(target, -limit, limit) * erpm.signum()
    };
    Angle::from_degrees(target)
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct RideModifierState {
    nose: Angle,
    torque: SmoothSetpoint,
    atr: AtrState,
    brake: SmoothSetpoint,
    turn: TurnTiltState,
}

impl RideModifierState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(RideModifierState {
            zeroed {
                nose: vescpkg_rs::pin_init::zeroed(),
                torque: SmoothSetpoint::default_in_place(),
                atr: AtrState::default_in_place(),
                brake: SmoothSetpoint::default_in_place(),
                turn: TurnTiltState::default_in_place(),
            },
        })
    }
}

/// Only these ATR outputs leave the main worker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct AtrReadings {
    pub(super) accel_diff: f32,
    pub(super) speed_boost: f32,
    pub(super) transition_boost: f32,
}

impl Default for AtrReadings {
    fn default() -> Self {
        RideModifierState::default().results()
    }
}

impl AtrReadings {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(AtrReadings {
            zeroed {
                accel_diff: vescpkg_rs::pin_init::zeroed(),
                speed_boost: vescpkg_rs::pin_init::zeroed(),
            },
            transition_boost: FilteredSlewMultiplier::ONE.factor(),
        })
    }
}

#[derive(Debug, Clone, Copy)]
pub(super) struct RideModifierInput {
    pub(super) base_setpoint: Angle,
    pub(super) remote_setpoint: Angle,
    pub(super) balance_pitch: Angle,
    pub(super) motor_erpm: Rpm,
    pub(super) filtered_torque: MotorTorque,
    pub(super) motor_current: MotorCurrent,
    pub(super) acceleration: vescpkg_rs::RpmPerSecond,
    pub(super) wheelslip: FloatOutBoyWheelSlipState,
}

impl RideModifierInput {
    fn direction(&self) -> SmoothSetpointDirection {
        motor_direction(self.motor_erpm, self.filtered_torque)
    }
}

impl RideModifierState {
    pub(super) const fn results(&self) -> AtrReadings {
        AtrReadings {
            accel_diff: self.atr_accel_diff(),
            speed_boost: self.atr_speed_boost(),
            transition_boost: self.atr_transition_boost(),
        }
    }
    pub(super) const fn atr_transition_boost(&self) -> f32 {
        self.atr.transition_boost.factor()
    }

    pub(super) fn reset(&mut self) {
        self.nose = Angle::ZERO;
        self.torque.reset();
        self.atr.angle.reset();
        self.atr.accel_diff = 0.0;
        self.atr.speed_boost = 0.0;
        self.atr.transition_target = Angle::ZERO;
        self.atr.transition_boost = FilteredSlewMultiplier::ONE;
        self.brake.reset();
        self.turn.angle.reset();
        self.turn.yaw = WrappedAngleMotion::default();
    }

    pub(super) fn aggregate_yaw(&mut self, yaw: Angle, elapsed: VescSeconds) {
        // C map: yaw filtering and aggregation run before the state switch at
        // `third_party/float-out-boy/src/turn_tilt.c:45-72` and
        // `third_party/float-out-boy/src/main.c:800`.
        self.turn.yaw.observe(
            yaw,
            elapsed,
            TURN_TILT_YAW_RATE_LIMIT,
            self.turn.yaw_filter_alpha,
            TURN_TILT_YAW_RATE_THRESHOLD,
        );
    }

    #[cfg(test)]
    pub(super) fn advance(
        &mut self,
        config: &FloatOutBoyConfig,
        input: RideModifierInput,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.advance_elapsed(
            config,
            &input,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn advance_elapsed(
        &mut self,
        config: &FloatOutBoyConfig,
        input: &RideModifierInput,
        elapsed: VescSeconds,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.advance_modifiers(config, input, elapsed);
        self.applied_setpoints(input.base_setpoint, input.remote_setpoint)
    }

    fn advance_modifiers(
        &mut self,
        config: &FloatOutBoyConfig,
        input: &RideModifierInput,
        elapsed: VescSeconds,
    ) {
        if input.wheelslip == FloatOutBoyWheelSlipState::Detected {
            self.wind_down_for_wheelslip();
            return;
        }
        let Some(frequency) = elapsed.as_sample_rate() else {
            return;
        };
        let balance = config.balance();

        let direction = input.direction();
        self.update_nose(config, input.motor_erpm, elapsed);
        self.update_turn(balance, input.motor_erpm, direction, elapsed);
        self.update_torque(balance, input, direction, elapsed);
        self.update_atr(balance, input, direction, elapsed, frequency);
        self.update_brake(balance, input, direction, elapsed);
    }

    fn wind_down_for_wheelslip(&mut self) {
        // C map: each cutoff modifier delegates wheelslip decay to SmoothSetpoint.
        self.turn.angle.wind_down();
        self.torque.wind_down();
        self.atr.angle.wind_down();
        self.atr.transition_target = self.atr.angle.value();
        self.atr.transition_boost = FilteredSlewMultiplier::ONE;
        self.brake.wind_down();
    }

    /// Package the active modifier offsets into the board setpoint and telemetry channels.
    fn applied_setpoints(
        &self,
        base_setpoint: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        let ab = self.atr.angle.value() + self.brake.value();
        let combined_torque = combine_torque_offsets(ab, self.torque.value());
        let modifier = self.nose + self.turn.angle.value() + combined_torque;
        self.package_setpoints(base_setpoint + remote_setpoint + modifier, remote_setpoint)
    }

    /// Package frozen telemetry channels (including `brake_tilt`) without adding
    /// modifier offsets to `board_setpoint`.
    pub(super) fn frozen_setpoints(
        &self,
        base_setpoint: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.package_setpoints(base_setpoint + remote_setpoint, remote_setpoint)
    }

    fn package_setpoints(
        &self,
        board: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        FloatOutBoyRealtimeRuntimeSetpoints::new(
            board,
            self.atr.angle.value(),
            self.brake.value(),
            self.torque.value(),
            self.turn.angle.value(),
            remote_setpoint,
        )
    }

    fn update_nose(&mut self, config: &FloatOutBoyConfig, erpm: Rpm, elapsed: VescSeconds) {
        // C map: constant/variable nose target and rate limit mirror
        // `third_party/float-out-boy/src/main.c:746-758` and configuration at `:165-173`.
        self.nose = vesc_units::numeric::slew_toward(
            self.nose,
            nose_target(config, erpm),
            vesc_units::numeric::angle_step(config.nose_angling_speed(), elapsed),
        );
    }

    fn update_torque(
        &mut self,
        config: FloatOutBoyBalanceView<'_>,
        input: &RideModifierInput,
        direction: SmoothSetpointDirection,
        elapsed: VescSeconds,
    ) {
        self.torque.update(
            torque_target(
                config,
                input.filtered_torque,
                input.motor_current.is_negative(),
            ),
            direction,
            FilteredSlewMultiplier::ONE,
            elapsed,
        );
    }

    fn update_atr(
        &mut self,
        config: FloatOutBoyBalanceView<'_>,
        input: &RideModifierInput,
        direction: SmoothSetpointDirection,
        elapsed: VescSeconds,
        update_rate: SampleRate,
    ) {
        let forward = direction.is_forward();
        let braking = input.motor_current.is_negative();
        let abs_erpm = input.motor_erpm.abs().as_revolutions_per_minute();
        let cutoff_hertz = if abs_erpm > 2_000.0 {
            1.0
        } else if abs_erpm > 1_000.0 {
            6.0
        } else if abs_erpm > 250.0 {
            10.0
        } else {
            0.0
        };
        let accept =
            vesc_units::numeric::ema_alpha(Frequency::from_hertz(cutoff_hertz), update_rate);
        self.atr.accel_diff = if accept == 0.0 {
            0.0
        } else {
            let ratio = if braking {
                config.atr_amps_decel_ratio()
            } else {
                config.atr_amps_accel_ratio()
            };
            let expected =
                atr_expected_acceleration(input.filtered_torque, input.motor_erpm, ratio);
            // The motor tracker reports ERPM/s. ATR gains are calibrated in ERPM per 720 Hz step.
            let measured =
                (input.acceleration.as_rpm_per_second() / LOOP_HERTZ_COMPAT).clamp(-5.0, 5.0);
            let new_diff = expected - measured;
            self.atr.accel_diff * (1.0 - accept) + new_diff * accept
        };
        let mut strength = if forward == (self.atr.accel_diff > 0.0) {
            config.atr_strength_up().value()
        } else {
            config.atr_strength_down().value()
        };
        if abs_erpm > 3_000.0 && !braking {
            let configured = config.atr_speed_boost().value();
            let divisor = if configured.abs() > 0.4 {
                (configured.abs() - 0.4) * 5_000.0 + 3_000.0
            } else {
                3_000.0
            };
            self.atr.speed_boost = ((abs_erpm - 3_000.0) / divisor).min(1.0) * configured;
            strength += strength * self.atr.speed_boost;
        } else {
            self.atr.speed_boost = 0.0;
        }
        let threshold = if braking {
            config.atr_threshold_down().as_degrees()
        } else {
            config.atr_threshold_up().as_degrees()
        };
        let mut target = strength * self.atr.accel_diff;
        target = if target.abs() < threshold {
            0.0
        } else {
            target - target.signum() * threshold
        };
        let limit = config.atr_angle_limit().as_degrees().abs();
        let target = Angle::from_degrees(clamp_f32(target, -limit, limit));
        let transition_alpha =
            vesc_units::numeric::ema_alpha(Frequency::from_hertz(6.0), update_rate);
        self.atr.transition_target = self.atr.transition_target.lerp(target, transition_alpha);
        self.atr.transition_boost = atr_transition_multiplier(
            self.atr.angle.value(),
            self.atr.transition_target,
            config.atr_transition_boost(),
        );
        self.atr
            .angle
            .update(target, direction, self.atr.transition_boost, elapsed);
    }

    fn update_brake(
        &mut self,
        config: FloatOutBoyBalanceView<'_>,
        input: &RideModifierInput,
        direction: SmoothSetpointDirection,
        elapsed: VescSeconds,
    ) {
        let strength = config.brake_tilt_strength().value();
        let mut target = Angle::ZERO;
        if strength != 0.0
            && input.motor_current.is_negative()
            && input.motor_erpm.abs() > Rpm::from_revolutions_per_minute(2_000.0)
        {
            let factor = -(0.5 + (20.0 - strength) / 5.0);
            let offset = input.base_setpoint + input.remote_setpoint - input.balance_pitch;
            let reverse = input.motor_erpm.is_negative();
            if factor < 0.0 && offset.as_degrees().is_sign_negative() != reverse {
                let downhill_diff = if reverse {
                    self.atr.accel_diff
                } else {
                    -self.atr.accel_diff
                };
                let downhill = if downhill_diff > 1.0 {
                    1.0 + downhill_diff / 2.0
                } else {
                    1.0
                };
                if downhill <= 2.0 {
                    target = offset / (factor * downhill);
                }
            }
        }
        self.brake
            .update(target, direction, FilteredSlewMultiplier::ONE, elapsed);
    }

    fn update_turn(
        &mut self,
        config: FloatOutBoyBalanceView<'_>,
        erpm: Rpm,
        direction: SmoothSetpointDirection,
        elapsed: VescSeconds,
    ) {
        let strength = config.turn_tilt_strength().value();
        // C map: turn target gates, boosts, direction, and ramp mirror
        // `src/turn_tilt.c` at the pinned Refloat cutoff.
        // Unlike Refloat C (`turn_tilt.c:89-91`), zero strength smoothly decays
        // an existing offset back to zero mid-ride.
        let target = if strength == 0.0 {
            Angle::ZERO
        } else {
            turn_target(&self.turn, config, strength, erpm)
        };
        self.turn
            .angle
            .update(target, direction, FilteredSlewMultiplier::ONE, elapsed);
    }

    pub(super) fn configure_smooth_setpoints(
        &mut self,
        config: FloatOutBoyBalanceView<'_>,
        frequency: SampleRate,
    ) {
        self.turn.yaw_filter_alpha = vescpkg_rs::Ratio::clamped(vesc_units::numeric::ema_alpha(
            TURN_TILT_YAW_CUTOFF,
            frequency,
        ));
        let winddown_time_constant = VescSeconds::from_seconds(0.2);
        let time_constant = config.turn_tilt_filter_time_constant();
        let speed_time_constant = VescSeconds::from_seconds(time_constant.as_seconds() * 0.5);
        let turn_speed = AngularVelocity::from_degrees_per_second(20.0);
        self.turn.angle.configure(
            SmoothSetpointConfig::symmetric(
                time_constant,
                speed_time_constant,
                speed_time_constant,
                winddown_time_constant,
                turn_speed,
                turn_speed,
            ),
            frequency,
        );
        self.torque
            .configure(config.torque_tilt_filter(winddown_time_constant), frequency);
        let filter = config.atr_filter(winddown_time_constant);
        self.atr.angle.configure(filter, frequency);
        let off_speed = AngularVelocity::from_degrees_per_second(
            filter.off_speed_up.as_degrees_per_second()
                / config.brake_tilt_lingering().value().max(1.0),
        );
        self.brake
            .configure(filter.with_off_speed(off_speed), frequency);
    }

    pub(super) const fn atr_accel_diff(&self) -> f32 {
        self.atr.accel_diff
    }

    pub(super) const fn atr_speed_boost(&self) -> f32 {
        self.atr.speed_boost
    }
}

#[cfg(test)]
mod tests;
