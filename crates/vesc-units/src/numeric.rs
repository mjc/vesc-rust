//! Portable numeric helpers for typed motion.

use crate::{Angle, AngularVelocity, Frequency, Ratio, SampleRate, VescSeconds};

/// Fixed-state angular motion tracker with degree-wrap correction.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct WrappedAngleMotion {
    last: Angle,
    rate: AngularVelocity,
    aggregate: Angle,
}

impl WrappedAngleMotion {
    /// Build an explicit motion state from its components.
    #[must_use]
    pub const fn from_parts(last: Angle, rate: AngularVelocity, aggregate: Angle) -> Self {
        Self {
            last,
            rate,
            aggregate,
        }
    }

    /// Observe an angle, low-pass its wrapped rate, and aggregate sustained motion.
    pub fn observe(
        &mut self,
        angle: Angle,
        elapsed: VescSeconds,
        rate_limit: AngularVelocity,
        smoothing: Ratio,
        aggregate_threshold: AngularVelocity,
    ) {
        let mut delta = angle - self.last;
        self.last = angle;
        if delta < Angle::from_degrees(-180.0) {
            delta += Angle::from_degrees(360.0);
        } else if delta > Angle::from_degrees(180.0) {
            delta -= Angle::from_degrees(360.0);
        }
        if !elapsed.is_finite() || !elapsed.is_positive() {
            return;
        }
        let limit = rate_limit.abs();
        let limited = (delta / elapsed).clamp(-limit, limit);
        self.rate = self.rate * smoothing.complement() + limited * smoothing;
        if self.rate.is_negative() != self.aggregate.is_negative() {
            self.aggregate = Angle::ZERO;
        }
        if self.rate.abs() > aggregate_threshold {
            self.aggregate += delta;
        }
    }

    /// Return the filtered wrapped angular rate.
    #[must_use]
    pub const fn rate(&self) -> AngularVelocity {
        self.rate
    }

    /// Return the same-direction accumulated delta.
    #[must_use]
    pub const fn aggregate(&self) -> Angle {
        self.aggregate
    }

    /// Clear filtered and aggregated motion while retaining the last angle.
    pub fn clear_motion(&mut self) {
        self.rate = AngularVelocity::ZERO;
        self.aggregate = Angle::ZERO;
    }
}

/// Ordered scalar value that can be slewed with primitive `f32` arithmetic.
pub trait SlewValue: Copy {
    /// Move `self` toward `target` by at most `step`.
    #[must_use]
    fn slew_toward(self, target: Self, step: Self) -> Self;
}

impl SlewValue for f32 {
    fn slew_toward(self, target: Self, step: Self) -> Self {
        let difference = if target > self {
            target - self
        } else {
            self - target
        };
        if difference < step {
            target
        } else if target > self {
            self + step
        } else {
            self - step
        }
    }
}

impl SlewValue for Angle {
    fn slew_toward(self, target: Self, step: Self) -> Self {
        Self::from_degrees(
            self.as_degrees()
                .slew_toward(target.as_degrees(), step.as_degrees()),
        )
    }
}

/// Move `value` toward `target` by at most `step`.
///
/// `step` is expected to be non-negative. The [`SlewValue`] bound keeps this
/// usable for both primitive `f32` values and [`Angle`] without discarding units.
/// For signed byte levels and unsigned steps use `vesc_math::slew_toward_i8`.
#[must_use]
pub fn slew_toward<T: SlewValue>(value: T, target: T, step: T) -> T {
    value.slew_toward(target, step)
}

/// Convert an angular velocity and measured elapsed time into one typed control-loop step.
#[must_use]
pub fn angle_step(speed: AngularVelocity, elapsed: VescSeconds) -> Angle {
    if elapsed.as_seconds().is_finite() && elapsed.is_positive() {
        speed * elapsed
    } else {
        Angle::ZERO
    }
}

/// Return Refloat's frequency-normalized exponential smoothing coefficient,
/// or `0.0` when either frequency is non-finite or not strictly positive.
#[must_use]
pub fn ema_alpha(cutoff: Frequency, update_rate: SampleRate) -> f32 {
    let cutoff_hz = cutoff.as_hertz();
    let rate_hz = update_rate.as_hertz();
    if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 || !rate_hz.is_finite() || rate_hz <= 0.0 {
        return 0.0;
    }
    let omega = (2.0 * core::f32::consts::PI * cutoff_hz / rate_hz).min(0.5);
    if !omega.is_finite() || omega <= 0.0 {
        return 0.0;
    }
    omega - 0.5 * omega * omega
}

/// Return [`ema_alpha`] for one measured elapsed step, or `0.0` when `elapsed` is not positive.
#[must_use]
pub fn ema_alpha_elapsed(cutoff: Frequency, elapsed: VescSeconds) -> f32 {
    elapsed
        .as_sample_rate()
        .map_or(0.0, |rate| ema_alpha(cutoff, rate))
}
