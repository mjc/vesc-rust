use crate::config::{FloatOutBoyBalanceView, FloatOutBoyConfig};
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyWheelSlipState};
use vesc_units::numeric::WrappedAngleMotion;
#[cfg(test)]
use vescpkg_rs::Current;
use vescpkg_rs::{
    Angle, AngularVelocity, FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier, Frequency,
    MotorCurrent, PidScale, Rpm, SampleRate, VescSeconds,
};

const LOOP_HERTZ_COMPAT: f32 = 720.0;
const TURN_TILT_MAX_SPEED: AngularVelocity = AngularVelocity::from_degrees_per_second(20.0);
const TURN_TILT_YAW_CUTOFF: Frequency = Frequency::from_hertz(25.0);
const TURN_TILT_YAW_RATE_LIMIT: AngularVelocity = AngularVelocity::from_degrees_per_second(72.0);
const TURN_TILT_YAW_RATE_THRESHOLD: AngularVelocity =
    AngularVelocity::from_degrees_per_second(30.0);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ModifierDirection {
    Forward,
    Reverse,
}

impl ModifierDirection {
    const fn from_forward(forward: bool) -> Self {
        if forward {
            Self::Forward
        } else {
            Self::Reverse
        }
    }

    fn from_erpm(erpm: Rpm) -> Self {
        Self::from_forward(!erpm.is_negative())
    }

    const fn is_forward(self) -> bool {
        matches!(self, Self::Forward)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct DirectionalSlew {
    slew: FilteredSlew,
    on_speed: AngularVelocity,
    off_speed: AngularVelocity,
}

impl DirectionalSlew {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(DirectionalSlew {
            zeroed {
                slew: vescpkg_rs::pin_init::zeroed(),
                on_speed: vescpkg_rs::pin_init::zeroed(),
                off_speed: vescpkg_rs::pin_init::zeroed(),
            },
        })
    }

    fn configure(
        &mut self,
        config: FilteredSlewConfig,
        on_speed: AngularVelocity,
        off_speed: AngularVelocity,
        frequency: SampleRate,
    ) {
        self.on_speed = on_speed;
        self.off_speed = off_speed;
        self.slew.configure(config, frequency);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn reset(&mut self) {
        self.slew.reset();
    }

    fn speed_limit(&self, target: Angle) -> AngularVelocity {
        let value = self.slew.value();
        if value.as_degrees() * target.as_degrees() < 0.0 {
            self.on_speed.max(self.off_speed)
        } else if value.abs() > target.abs() {
            self.off_speed
        } else {
            self.on_speed
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn update(&mut self, target: Angle, multiplier: FilteredSlewMultiplier, elapsed: VescSeconds) {
        let max_speed = self.speed_limit(target);
        self.slew.update(target, max_speed, multiplier, elapsed);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn wind_down(&mut self) {
        self.slew.wind_down(FilteredSlewMultiplier::ONE);
    }

    const fn value(self) -> Angle {
        self.slew.value()
    }

    #[cfg(test)]
    fn set_value_for_test(&mut self, value: Angle) {
        self.slew.set_value_for_test(value);
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct AtrState {
    angle: DirectionalSlew,
    accel_diff: f32,
    speed_boost: f32,
    transition_target: Angle,
    transition_boost: FilteredSlewMultiplier,
}

impl AtrState {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(AtrState {
            zeroed {
                angle: DirectionalSlew::default_in_place(),
                accel_diff: vescpkg_rs::pin_init::zeroed(),
                speed_boost: vescpkg_rs::pin_init::zeroed(),
                transition_target: vescpkg_rs::pin_init::zeroed(),
            },
            transition_boost: FilteredSlewMultiplier::ONE,
        })
    }

    fn reset(&mut self) {
        self.angle.reset();
        self.accel_diff = 0.0;
        self.speed_boost = 0.0;
        self.transition_target = Angle::ZERO;
        self.transition_boost = FilteredSlewMultiplier::ONE;
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TurnTiltState {
    angle: FilteredSlew,
    yaw: WrappedAngleMotion,
    yaw_filter_alpha: vescpkg_rs::Ratio,
}

impl TurnTiltState {
    fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(TurnTiltState {
            zeroed {
                angle: vescpkg_rs::pin_init::zeroed(),
                yaw_filter_alpha: vescpkg_rs::pin_init::zeroed(),
            },
            yaw: WrappedAngleMotion::default(),
        })
    }

    fn reset(&mut self) {
        self.angle.reset();
        self.yaw = WrappedAngleMotion::default();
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

fn motor_direction(erpm: Rpm, torque: MotorTorque) -> ModifierDirection {
    if erpm.abs().as_revolutions_per_minute() > 250.0
        || torque.abs() < MotorTorque::from_newton_meters(18.0)
    {
        ModifierDirection::from_erpm(erpm)
    } else {
        ModifierDirection::from_forward(!torque.is_negative())
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn clamp_f32(value: f32, min: f32, max: f32) -> f32 {
    (if value.is_finite() { value } else { 0.0 })
        .max(min)
        .min(max)
}

/// Compute Refloat's EMA alpha for a non-negative finite cutoff and strictly
/// positive finite sample rate (guaranteed by `VescSeconds::as_sample_rate`).
#[cfg_attr(target_arch = "arm", inline(never))]
fn ema_alpha_for_rate(cutoff_hz: f32, rate_hz: f32) -> f32 {
    let omega = (core::f32::consts::TAU * cutoff_hz / rate_hz).min(0.5);
    omega - 0.5 * omega * omega
}

fn nose_target(config: &FloatOutBoyConfig, erpm: Rpm) -> Angle {
    let abs_erpm = erpm.abs().as_revolutions_per_minute();
    let variable_max = config.tiltback_variable_max();
    let variable_rate = config.tiltback_variable().value() / 1_000.0 * variable_max.signum();
    let mut target = if variable_rate == 0.0 {
        0.0
    } else {
        let variable_max_erpm = (variable_max.as_degrees() / variable_rate).abs();
        let variable_erpm = clamp_f32(
            abs_erpm
                - config
                    .tiltback_variable_erpm()
                    .rpm()
                    .as_revolutions_per_minute(),
            0.0,
            variable_max_erpm,
        );
        variable_rate * variable_erpm
    };
    if abs_erpm
        > config
            .tiltback_constant_erpm()
            .rpm()
            .as_revolutions_per_minute()
    {
        target += config.tiltback_constant().as_degrees();
    }
    Angle::from_degrees(target * erpm.signum())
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
    let is_linear = abs_torque < 15.0;
    let base_torque = if is_linear {
        torque
    } else {
        torque.signum() * 15.0
    };
    let expected = (base_torque - erpm.signum() * torque_offset) / factor;
    if is_linear {
        expected
    } else {
        expected + torque.signum() * (abs_torque - 15.0) / (factor * 1.3)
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
    torque: DirectionalSlew,
    atr: AtrState,
    brake: DirectionalSlew,
    turn: TurnTiltState,
}

impl RideModifierState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(RideModifierState {
            zeroed {
                nose: vescpkg_rs::pin_init::zeroed(),
                torque: DirectionalSlew::default_in_place(),
                atr: AtrState::default_in_place(),
                brake: DirectionalSlew::default_in_place(),
                turn: TurnTiltState::default_in_place(),
            },
        })
    }
}

/// Only these ATR outputs leave the main worker.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg(test)]
pub(super) struct AtrReadings {
    pub(super) accel_diff: f32,
    pub(super) speed_boost: f32,
    pub(super) transition_boost: f32,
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
    #[cfg(test)]
    fn direction(&self) -> ModifierDirection {
        motor_direction(self.motor_erpm, self.filtered_torque)
    }
}

impl RideModifierState {
    pub(super) const fn accel_diff(&self) -> f32 {
        self.atr.accel_diff
    }

    pub(super) const fn speed_boost(&self) -> f32 {
        self.atr.speed_boost
    }

    pub(super) const fn transition_boost(&self) -> f32 {
        self.atr.transition_boost.factor()
    }

    #[cfg(test)]
    pub(super) const fn results(&self) -> AtrReadings {
        AtrReadings {
            accel_diff: self.accel_diff(),
            speed_boost: self.speed_boost(),
            transition_boost: self.transition_boost(),
        }
    }

    pub(super) fn reset(&mut self) {
        self.nose = Angle::ZERO;
        self.torque.reset();
        self.atr.reset();
        self.brake.reset();
        self.turn.reset();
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

    #[cfg(test)]
    pub(super) fn advance_elapsed(
        &mut self,
        config: &FloatOutBoyConfig,
        input: &RideModifierInput,
        elapsed: VescSeconds,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        let mut out = FloatOutBoyRealtimeRuntimeSetpoints::default();
        self.advance_elapsed_into(config, input, elapsed, &mut out);
        out
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn advance_elapsed_into(
        &mut self,
        config: &FloatOutBoyConfig,
        input: &RideModifierInput,
        elapsed: VescSeconds,
        out: &mut FloatOutBoyRealtimeRuntimeSetpoints,
    ) {
        self.advance_modifiers(config, input, elapsed);
        let ab = self.atr.angle.value() + self.brake.value();
        let modifier =
            self.nose + self.turn.angle.value() + combine_torque_offsets(ab, self.torque.value());
        self.write_setpoints(
            input.base_setpoint + input.remote_setpoint + modifier,
            input.remote_setpoint,
            out,
        );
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

        let direction = motor_direction(input.motor_erpm, input.filtered_torque);
        self.update_nose(config, input.motor_erpm, elapsed);
        self.update_turn(balance, input.motor_erpm, elapsed);
        self.update_torque(balance, input, direction, elapsed);
        self.update_atr(balance, input, direction, elapsed, frequency);
        self.update_brake(balance, input, direction, elapsed);
    }

    fn wind_down_for_wheelslip(&mut self) {
        // C map: each cutoff modifier delegates wheelslip decay to FilteredSlew.
        self.turn.angle.wind_down(FilteredSlewMultiplier::ONE);
        self.torque.wind_down();
        self.atr.angle.wind_down();
        self.atr.transition_target = self.atr.angle.value();
        self.atr.transition_boost = FilteredSlewMultiplier::ONE;
        self.brake.wind_down();
    }

    /// Package frozen telemetry channels (including `brake_tilt`) without adding
    /// modifier offsets to `board_setpoint`.
    #[cfg(test)]
    pub(super) fn frozen_setpoints(
        &self,
        base_setpoint: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        let mut out = FloatOutBoyRealtimeRuntimeSetpoints::default();
        self.frozen_setpoints_into(base_setpoint, remote_setpoint, &mut out);
        out
    }

    /// Write frozen telemetry channels (including `brake_tilt`) directly into `out`
    /// without adding modifier offsets to `board_setpoint`.
    pub(super) fn frozen_setpoints_into(
        &self,
        base_setpoint: Angle,
        remote_setpoint: Angle,
        out: &mut FloatOutBoyRealtimeRuntimeSetpoints,
    ) {
        self.write_setpoints(base_setpoint + remote_setpoint, remote_setpoint, out);
    }

    fn write_setpoints(
        &self,
        board: Angle,
        remote_setpoint: Angle,
        out: &mut FloatOutBoyRealtimeRuntimeSetpoints,
    ) {
        out.set(
            board,
            self.atr.angle.value(),
            self.brake.value(),
            self.torque.value(),
            self.turn.angle.value(),
            remote_setpoint,
        );
    }

    fn update_nose(&mut self, config: &FloatOutBoyConfig, erpm: Rpm, elapsed: VescSeconds) {
        // C map: constant/variable nose target and rate limit mirror
        // `third_party/float-out-boy/src/main.c:746-758` and configuration at `:165-173`.
        // `elapsed` is already validated positive and finite by `as_sample_rate`.
        self.nose = vesc_units::numeric::slew_toward(
            self.nose,
            nose_target(config, erpm),
            config.nose_angling_speed() * elapsed,
        );
    }

    fn update_torque(
        &mut self,
        config: crate::config::FloatOutBoyBalanceView<'_>,
        input: &RideModifierInput,
        _direction: ModifierDirection,
        elapsed: VescSeconds,
    ) {
        self.torque.update(
            torque_target(
                config,
                input.filtered_torque,
                input.motor_current.is_negative(),
            ),
            FilteredSlewMultiplier::ONE,
            elapsed,
        );
    }

    fn update_atr(
        &mut self,
        config: crate::config::FloatOutBoyBalanceView<'_>,
        input: &RideModifierInput,
        direction: ModifierDirection,
        elapsed: VescSeconds,
        update_rate: SampleRate,
    ) {
        let forward = direction.is_forward();
        let braking = input.motor_current.is_negative();
        let abs_erpm = input.motor_erpm.abs().as_revolutions_per_minute();
        let rate_hz = update_rate.as_hertz();
        self.atr.accel_diff = if abs_erpm > 250.0 {
            let cutoff_hertz = if abs_erpm > 2_000.0 {
                1.0
            } else if abs_erpm > 1_000.0 {
                6.0
            } else {
                10.0
            };
            let accept = ema_alpha_for_rate(cutoff_hertz, rate_hz);
            if accept == 0.0 {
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
            }
        } else {
            0.0
        };
        let mut strength = if forward == (self.atr.accel_diff > 0.0) {
            config.atr_strength_up().value()
        } else {
            config.atr_strength_down().value()
        };
        if abs_erpm > 3_000.0 && !braking {
            let configured = config.atr_speed_boost().value();
            let divisor = (configured.abs() - 0.4).max(0.0) * 5_000.0 + 3_000.0;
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
        let transition_alpha = ema_alpha_for_rate(6.0, rate_hz);
        self.atr.transition_target = self.atr.transition_target.lerp(target, transition_alpha);
        self.atr.transition_boost = atr_transition_multiplier(
            self.atr.angle.value(),
            self.atr.transition_target,
            config.atr_transition_boost(),
        );
        self.atr
            .angle
            .update(target, self.atr.transition_boost, elapsed);
    }

    fn update_brake(
        &mut self,
        config: crate::config::FloatOutBoyBalanceView<'_>,
        input: &RideModifierInput,
        _direction: ModifierDirection,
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
            .update(target, FilteredSlewMultiplier::ONE, elapsed);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn update_turn(
        &mut self,
        config: crate::config::FloatOutBoyBalanceView<'_>,
        erpm: Rpm,
        elapsed: VescSeconds,
    ) {
        let strength = config.turn_tilt_strength().value();
        let target = if strength == 0.0 {
            // Unlike Refloat C (`turn_tilt.c:89-91`), which returns early and leaves
            // an existing offset frozen, decay smoothly back to zero mid-ride.
            Angle::ZERO
        } else {
            // C map: turn target gates, boosts, direction, and ramp mirror
            // `src/turn_tilt.c` at the pinned Refloat cutoff.
            turn_target(&self.turn, config, strength, erpm)
        };
        self.turn.angle.update(
            target,
            TURN_TILT_MAX_SPEED,
            FilteredSlewMultiplier::ONE,
            elapsed,
        );
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn configure_smooth_setpoints(
        &mut self,
        config: crate::config::FloatOutBoyBalanceView<'_>,
        frequency: SampleRate,
    ) {
        self.turn.yaw_filter_alpha = vescpkg_rs::Ratio::clamped(vesc_units::numeric::ema_alpha(
            TURN_TILT_YAW_CUTOFF,
            frequency,
        ));
        let winddown_time_constant = VescSeconds::from_seconds(0.2);
        let turn_tc = config.turn_tilt_filter_time_constant();
        let turn_speed_tc = VescSeconds::from_seconds(turn_tc.as_seconds() * 0.5);
        self.turn.angle.configure(
            FilteredSlewConfig {
                time_constant: turn_tc,
                engaging_time_constant: turn_speed_tc,
                disengaging_time_constant: turn_speed_tc,
                winddown_time_constant,
            },
            frequency,
        );
        self.torque.configure(
            FilteredSlewConfig {
                time_constant: config.torque_tilt_filter_time_constant(),
                engaging_time_constant: config.torque_tilt_filter_on_speed_time_constant(),
                disengaging_time_constant: config.torque_tilt_filter_off_speed_time_constant(),
                winddown_time_constant,
            },
            config.torque_tilt_filter_on_speed_limit(),
            config.torque_tilt_filter_off_speed_limit(),
            frequency,
        );
        let atr_config = FilteredSlewConfig {
            time_constant: config.atr_filter_time_constant(),
            engaging_time_constant: config.atr_filter_on_speed_time_constant(),
            disengaging_time_constant: config.atr_filter_off_speed_time_constant(),
            winddown_time_constant,
        };
        let atr_on_speed = config.atr_filter_on_speed_limit();
        let atr_off_speed = config.atr_filter_off_speed_limit();
        self.atr
            .angle
            .configure(atr_config, atr_on_speed, atr_off_speed, frequency);
        let brake_off_speed = AngularVelocity::from_degrees_per_second(
            atr_off_speed.as_degrees_per_second() / config.brake_tilt_lingering().value().max(1.0),
        );
        self.brake
            .configure(atr_config, atr_on_speed, brake_off_speed, frequency);
    }
}

#[cfg(test)]
mod tests;
