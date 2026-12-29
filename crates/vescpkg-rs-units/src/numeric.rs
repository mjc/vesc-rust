//! Portable numeric helpers for fixed storage and typed motion.

use core::ops::{Add, Sub};

use crate::{Angle, AngularVelocity, Frequency, Ratio, SampleRate, VescSeconds};

/// Cursor for replacing the oldest value in a small fixed-size ring.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FixedRingIndex<const N: usize>(u8);

impl<const N: usize> FixedRingIndex<N> {
    const VALID_LENGTH: () = assert!(N > 0 && N <= 256);

    /// Replace the current slot, advance with wraparound, and return its old value.
    pub fn replace_and_advance<T: Copy>(&mut self, values: &mut [T; N], value: T) -> T {
        let () = Self::VALID_LENGTH;
        let index = usize::from(self.0);
        let Some(slot) = values.get_mut(index) else {
            return value;
        };
        let previous = core::mem::replace(slot, value);
        self.0 = if index.saturating_add(1) == N {
            0
        } else {
            self.0.saturating_add(1)
        };
        previous
    }
}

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
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "typed angle and velocity operations preserve their units"
    )]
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

/// Move `value` toward `target` by at most `step`.
///
/// `step` is expected to be non-negative. The generic bounds keep this usable
/// for both primitive floats and VESC unit types without discarding units.
/// The difference between endpoints must fit in `T`. For signed byte levels
/// and unsigned steps use [`crate::slew_toward_i8`].
#[expect(
    clippy::arithmetic_side_effects,
    reason = "the caller provides an ordered numeric type and a non-negative step"
)]
pub fn slew_toward<T>(value: T, target: T, step: T) -> T
where
    T: Copy + PartialOrd + Add<Output = T> + Sub<Output = T>,
{
    let difference = if target > value {
        target - value
    } else {
        value - target
    };
    if difference < step {
        target
    } else if target > value {
        value + step
    } else {
        value - step
    }
}

/// Convert an angular velocity and measured elapsed time into one typed control-loop step.
#[must_use]
#[expect(
    clippy::arithmetic_side_effects,
    reason = "typed angular velocity times seconds produces an angle"
)]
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

/// Fixed-state smoothed, rate-limited angle output.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SmoothedAngleSlew {
    ramped_step: Angle,
    setpoint: Angle,
}

impl SmoothedAngleSlew {
    /// Advance toward `target` with caller-owned smoothing and center-window policy.
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "the calculation operates on bounded smoothing and typed angles"
    )]
    pub fn advance(
        &mut self,
        target: Angle,
        step: Angle,
        smoothing: Ratio,
        center_window: Angle,
    ) -> Angle {
        let diff = target - self.setpoint;
        let smoothing = smoothing.as_ratio();
        if diff.abs() < center_window {
            self.ramped_step =
                step * (smoothing * diff.as_degrees() / 2.0) + self.ramped_step * (1.0 - smoothing);
            let centering = self
                .ramped_step
                .abs()
                .min(step * (diff.as_degrees().abs() / 2.0))
                * diff.signum();
            self.setpoint = if diff.abs() < centering.abs() {
                target
            } else {
                self.setpoint + centering
            };
        } else {
            self.ramped_step =
                step * (smoothing * diff.signum()) + self.ramped_step * (1.0 - smoothing);
            self.setpoint += self.ramped_step;
        }
        self.setpoint
    }

    /// Return the current output without advancing it.
    #[must_use]
    pub const fn setpoint(self) -> Angle {
        self.setpoint
    }
}
