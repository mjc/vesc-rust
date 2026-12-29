//! Portable numeric helpers for fixed storage and typed motion.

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
/// For signed byte levels and unsigned steps use [`crate::slew_toward_i8`].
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

/// Approximate `exp(-x)` for `x` in `[0.1, 10.0)` without `std` or `libm`.
///
/// Reduces `x = k * ln(2) + r` with `|r| <= ln(2) / 2` using a high/low split
/// of `ln(2)` so `k * LN2_HI` is exact in `f32`, then evaluates a degree-7
/// Taylor polynomial for `exp(-r)` and scales by `2^-k`.
fn exp_neg(x: f32) -> f32 {
    const MAGIC: f32 = 8_388_608.0; // 2^23: adding this rounds non-negative values to integer.
    const LN2_HI: f32 = 0.693_115_23; // 0x3f31_7000; lower 12 mantissa bits are zero.
    const LN2_LO: f32 = 3.194_618_3e-5; // 0x3805_fdf4; residual so LN2_HI + LN2_LO approximates ln(2).
    const EXPONENT_SCALE: u32 = 0x0080_0000; // 1 << 23.
    const EXPONENT_BIAS: u32 = 127;

    let shifted = x * core::f32::consts::LOG2_E + MAGIC;
    let k = shifted - MAGIC;
    let exponent_drop = shifted.to_bits().saturating_sub(MAGIC.to_bits());
    let neg_r = (k * LN2_HI - x) + k * LN2_LO;
    let p = ((((((neg_r * (1.0 / 5040.0) + (1.0 / 720.0)) * neg_r + (1.0 / 120.0)) * neg_r
        + (1.0 / 24.0))
        * neg_r
        + (1.0 / 6.0))
        * neg_r
        + 0.5)
        * neg_r
        + 1.0)
        * neg_r
        + 1.0;
    let scale = f32::from_bits(
        EXPONENT_BIAS
            .saturating_sub(exponent_drop)
            .saturating_mul(EXPONENT_SCALE),
    );
    p * scale
}

/// Return the continuous-time exponential smoothing coefficient `1 - exp(-elapsed / tau)`,
/// or `0.0` when either duration is non-finite or not strictly positive.
///
/// Matches `mjc/bldc` PR #33 (`util/batt_esr.c`): returns `1.0` for
/// `elapsed / tau >= 10.0`, uses a 4th-order Taylor series for `x < 0.1` to avoid
/// cancellation, and uses a `no_std` range-reduced exponential otherwise.
#[must_use]
pub fn ema_alpha_tau(elapsed: VescSeconds, tau: VescSeconds) -> f32 {
    if !elapsed.is_finite() || !elapsed.is_positive() || !tau.is_finite() || !tau.is_positive() {
        return 0.0;
    }
    let x = elapsed.as_seconds() / tau.as_seconds();
    if !x.is_finite() || x <= 0.0 {
        return 0.0;
    }
    if x >= 10.0 {
        return 1.0;
    }
    if x < 0.1 {
        return x * (1.0 - x * (0.5 - x * (1.0 / 6.0 - x / 24.0)));
    }
    1.0 - exp_neg(x)
}

/// Fixed-state smoothed, rate-limited angle output.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SmoothedAngleSlew {
    ramped_step: Angle,
    setpoint: Angle,
}

impl SmoothedAngleSlew {
    /// Advance toward `target` with caller-owned smoothing and center-window policy.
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
