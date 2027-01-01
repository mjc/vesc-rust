use crate::pin_init;
#[cfg(feature = "math")]
use crate::{Frequency, SampleRate};
use crate::{Ratio, Rpm, RpmPerSecond, VescSeconds};
#[cfg(feature = "math")]
use vesc_units::numeric::ema_alpha;

mod smooth_setpoint;
pub use smooth_setpoint::{FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier};

#[cfg(feature = "math")]
/// Allocation-free direct-form biquad low-pass filter.
#[cfg(feature = "math")]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct BiquadLowPass {
    a0: f32,
    a1: f32,
    a2: f32,
    b1: f32,
    b2: f32,
    z1: f32,
    z2: f32,
    active: bool,
}

#[cfg(feature = "math")]
impl BiquadLowPass {
    /// Build the bypassed filter without clearing its containing slot.
    #[must_use]
    pub fn default_in_place() -> impl crate::pin_init::AlreadyZeroedInit<Self> {
        crate::pin_init::zeroed()
    }

    /// Configure the cutoff, sample rate, and quality factor.
    pub fn configure(&mut self, frequency: Frequency, sample_rate: SampleRate, quality: f32) {
        let cutoff = frequency.as_hertz();
        let rate = sample_rate.as_hertz();
        let ratio = frequency / sample_rate;
        let valid = cutoff.is_finite()
            && cutoff > 0.0
            && rate.is_finite()
            && rate > 0.0
            && quality.is_finite()
            && quality > 0.0
            && ratio.is_finite()
            && ratio > 0.0;
        if !valid {
            *self = Self::default();
            return;
        }
        let k = vesc_math::tan_bounded(
            (core::f32::consts::PI * ratio).min(core::f32::consts::FRAC_PI_2 - 1e-5),
        );
        let norm = 1.0 / (1.0 + k / quality + k * k);
        if !norm.is_finite() {
            *self = Self::default();
            return;
        }
        let a0 = k * k * norm;
        let a1 = 2.0 * a0;
        let a2 = a0;
        let b1 = 2.0 * (k * k - 1.0) * norm;
        let b2 = (1.0 - k / quality + k * k) * norm;
        self.a0 = a0;
        self.a1 = a1;
        self.a2 = a2;
        self.b1 = b1;
        self.b2 = b2;
        self.active = true;
    }

    /// Filter one sample, or return it unchanged while disabled.
    pub fn process(&mut self, input: f32) -> f32 {
        if !self.active {
            return input;
        }
        let output = input * self.a0 + self.z1;
        self.z1 = input * self.a1 + self.z2 - self.b1 * output;
        self.z2 = input * self.a2 - self.b2 * output;
        output
    }

    /// Clear filter history without changing its configuration.
    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum WindowSchedule {
    #[default]
    Unconfigured,
    Steady,
    // Only configure constructs this, after bounding the window to 1..=N.
    Pending(u16),
}

/// Fixed-storage motor speed and acceleration tracker.
///
/// The acceleration value is the rolling average of successive ERPM/s rates;
/// absolute ERPM is independently smoothed with the caller's chosen ratio.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorKinematics<const N: usize> {
    last_erpm: Rpm,
    smoothed_abs_erpm: Rpm,
    absolute_speed_smoothing: Ratio,
    average: RpmPerSecond,
    history: [RpmPerSecond; N],
    next: u16,
    window: u16,
    window_schedule: WindowSchedule,
}

/// Cutoff-based configuration for a fixed-storage motor kinematics tracker.
#[cfg(feature = "math")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorKinematicsConfig {
    absolute_speed_cutoff: Frequency,
    acceleration_cutoff: Frequency,
}

#[cfg(feature = "math")]
impl MotorKinematicsConfig {
    /// Define the absolute-speed EMA and acceleration-window cutoffs.
    #[must_use]
    pub const fn new(absolute_speed_cutoff: Frequency, acceleration_cutoff: Frequency) -> Self {
        Self {
            absolute_speed_cutoff,
            acceleration_cutoff,
        }
    }

    /// Configure a tracker for one package sample rate.
    pub fn configure<const N: usize>(
        self,
        tracker: &mut MotorKinematics<N>,
        sample_rate: SampleRate,
    ) {
        let smoothing = Ratio::clamped(ema_alpha(self.absolute_speed_cutoff, sample_rate));
        let normalized_cutoff = self.acceleration_cutoff / sample_rate;
        let window = if normalized_cutoff.is_finite() && normalized_cutoff > 0.0 {
            usize::try_from(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                crate::sqrt(0.196_202 + normalized_cutoff * normalized_cutoff) / normalized_cutoff,
            ))
            .unwrap_or(N)
        } else {
            1
        };
        tracker.configure(smoothing, window);
    }
}

impl<const N: usize> MotorKinematics<N> {
    /// Patch the non-zero default fields of an already zero-filled `Self`.
    ///
    /// # Safety
    ///
    /// `ptr` must point to valid, aligned, exclusively owned zero-filled
    /// storage for `Self`.
    unsafe fn patch_zeroed_default(ptr: *mut Self) {
        const {
            assert!(N > 0, "MotorKinematics capacity must be greater than zero");
        }
        // SAFETY: Caller guarantees `ptr` is valid, aligned, and zero-filled.
        // Every field in `MotorKinematics` (`Rpm`, `Ratio`, `RpmPerSecond`,
        // `[RpmPerSecond; N]`, `u16`) has a valid all-zero representation matching
        // `Default::default()` except `window` and `window_schedule`, which are
        // explicitly initialized below.
        unsafe {
            core::ptr::addr_of_mut!((*ptr).window).write(1);
            core::ptr::addr_of_mut!((*ptr).window_schedule).write(WindowSchedule::Unconfigured);
        }
    }

    /// Initialize `ptr` to the default state without staging `[RpmPerSecond; N]` on the stack.
    ///
    /// # Safety
    ///
    /// `ptr` must be valid for writes of `Self` and properly aligned.
    unsafe fn write_default(ptr: *mut Self) {
        // SAFETY: Caller guarantees `ptr` is valid for writes and aligned.
        unsafe {
            ptr.write_bytes(0, 1);
            Self::patch_zeroed_default(ptr);
        }
    }
}

impl<const N: usize> Default for MotorKinematics<N> {
    fn default() -> Self {
        let mut slot = core::mem::MaybeUninit::<Self>::uninit();
        // SAFETY: `slot.as_mut_ptr()` is valid for writes and properly aligned,
        // and `write_default` initializes every field of `Self`.
        unsafe {
            Self::write_default(slot.as_mut_ptr());
            slot.assume_init()
        }
    }
}

impl<const N: usize> MotorKinematics<N> {
    /// Construct a default tracker directly in place without staging `[Rpm; N]` on the stack.
    ///
    /// Implements [`pin_init::AlreadyZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks skip re-zeroing `history`.
    #[must_use]
    pub fn default_in_place() -> impl pin_init::AlreadyZeroedInit<Self> {
        let init_fn =
            pin_init::__constrain_zeroed_closure(|mut slot: pin_init::PinUninit<'_, Self>| {
                let ptr = slot.get_mut().as_mut_ptr();
                // SAFETY: `already_zeroed_from_closure` guarantees `*ptr` is
                // zero-filled before invoking this closure, and
                // `patch_zeroed_default` initializes the remaining non-zero fields.
                unsafe {
                    Self::patch_zeroed_default(ptr);
                    Ok(slot.init_ok())
                }
            });
        // SAFETY: `init_fn` completes initialization of an already zero-filled
        // `MotorKinematics<N>` with infallible completion.
        unsafe { pin_init::already_zeroed_from_closure(init_fn) }
    }
}

impl<const N: usize> MotorKinematics<N> {
    /// Configure speed smoothing and the active acceleration window.
    pub fn configure(&mut self, absolute_speed_smoothing: Ratio, window: usize) {
        const {
            assert!(N > 0, "MotorKinematics capacity must be greater than zero");
            assert!(
                N <= u16::MAX as usize,
                "MotorKinematics capacity must fit in u16"
            );
        }
        self.absolute_speed_smoothing = absolute_speed_smoothing;
        let window = u16::try_from(window.clamp(1, N)).unwrap_or(u16::MAX);
        match self.window_schedule {
            WindowSchedule::Unconfigured => {
                self.window = window;
                self.window_schedule = WindowSchedule::Steady;
                self.reset_acceleration();
            }
            WindowSchedule::Steady | WindowSchedule::Pending(_) => {
                if window == self.window {
                    self.window_schedule = WindowSchedule::Steady;
                } else if let WindowSchedule::Steady = self.window_schedule {
                    self.window_schedule = WindowSchedule::Pending(window);
                }
            }
        }
    }

    /// Record one electrical motor-speed sample using measured elapsed time.
    pub fn record(&mut self, motor_erpm: Rpm, elapsed: VescSeconds) {
        self.smoothed_abs_erpm = self
            .smoothed_abs_erpm
            .lerp(motor_erpm.abs(), self.absolute_speed_smoothing.as_ratio());

        let delta = motor_erpm - self.last_erpm;
        self.last_erpm = motor_erpm;
        if !elapsed.is_finite() || !elapsed.is_positive() {
            return;
        }
        let current = delta / elapsed;
        let next_idx = usize::from(self.next);
        let previous = self
            .history
            .get_mut(next_idx)
            .map_or(RpmPerSecond::ZERO, |slot| core::mem::replace(slot, current));
        let divisor = f32::from(self.window);
        self.average += (current - previous) / divisor;

        let next = self.next.saturating_add(1);
        if next == self.window
            && let WindowSchedule::Pending(new_window) = self.window_schedule
        {
            let old_len = usize::from(self.window);
            let new_len = usize::from(new_window);
            if new_window < self.window {
                let removed = self
                    .history
                    .get_mut(new_len..old_len)
                    .unwrap_or_default()
                    .iter_mut()
                    .fold(RpmPerSecond::ZERO, |sum, sample| {
                        sum + core::mem::take(sample)
                    });
                let new_divisor = f32::from(new_window);
                self.average = (self.average - removed / divisor) * (divisor / new_divisor);
            } else if new_window > self.window
                && let Some(added) = self.history.get_mut(old_len..new_len)
            {
                added.fill(self.average);
            }
            self.window = new_window;
            self.window_schedule = WindowSchedule::Steady;
        }

        self.next = if next < self.window { next } else { 0 };
    }

    /// Clear acceleration history while retaining speed smoothing state.
    pub fn reset_acceleration(&mut self) {
        // Shrinking clears retired slots, so only the outgoing window can hold samples.
        self.history
            .get_mut(..usize::from(self.window))
            .unwrap_or_default()
            .fill(RpmPerSecond::ZERO);
        if let WindowSchedule::Pending(window) = self.window_schedule {
            self.window = window;
            self.window_schedule = WindowSchedule::Steady;
        }
        self.average = RpmPerSecond::ZERO;
        self.next = 0;
    }

    /// Return the rolling average ERPM/s acceleration.
    #[must_use]
    pub const fn average(&self) -> RpmPerSecond {
        self.average
    }

    /// Return the smoothed absolute ERPM.
    #[must_use]
    pub const fn smoothed_abs_erpm(&self) -> Rpm {
        self.smoothed_abs_erpm
    }
}

#[cfg(test)]
mod tests {
    #[cfg(feature = "math")]
    use super::BiquadLowPass;
    #[cfg(feature = "math")]
    use super::MotorKinematicsConfig;
    use super::{FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier, MotorKinematics};
    #[cfg(feature = "math")]
    use crate::Frequency;
    use crate::{Angle, AngularVelocity, Ratio, Rpm, RpmPerSecond, SampleRate, VescSeconds};

    #[test]
    fn filtered_slew_preserves_the_second_order_step() {
        let mut state = FilteredSlew::default();
        state.configure(
            FilteredSlewConfig {
                time_constant: VescSeconds::from_seconds(0.2),
                engaging_time_constant: VescSeconds::from_seconds(0.08),
                disengaging_time_constant: VescSeconds::from_seconds(0.16),
                winddown_time_constant: VescSeconds::from_seconds(0.2),
            },
            SampleRate::from_hertz(500.0),
        );

        state.update(
            Angle::from_degrees(10.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            VescSeconds::from_seconds(0.002),
        );

        assert!((state.value().as_degrees() - 0.000_112_55).abs() < 0.000_000_1);
    }

    #[test]
    fn motor_kinematics_tracks_smoothed_speed_and_rolling_delta_average() {
        let mut tracker = MotorKinematics::<3>::default();
        let smoothing = Ratio::from_ratio_const(0.1);
        tracker.configure(smoothing, 3);

        tracker.record(
            Rpm::from_revolutions_per_minute(-10.0),
            VescSeconds::from_seconds(1.0),
        );
        tracker.record(
            Rpm::from_revolutions_per_minute(20.0),
            VescSeconds::from_seconds(1.0),
        );
        tracker.record(
            Rpm::from_revolutions_per_minute(50.0),
            VescSeconds::from_seconds(1.0),
        );

        assert_f32_eq!(
            tracker.smoothed_abs_erpm().as_revolutions_per_minute(),
            7.61
        );
        let average = tracker.average().as_rpm_per_second();
        assert!((average - 50.0 / 3.0).abs() <= f32::EPSILON * average.abs());

        tracker.record(
            Rpm::from_revolutions_per_minute(110.0),
            VescSeconds::from_seconds(1.0),
        );
        assert_f32_eq!(tracker.average().as_rpm_per_second(), 40.0);
    }

    #[test]
    #[cfg(feature = "math")]
    fn motor_kinematics_config_preserves_cutoff_based_smoothing_and_windows() {
        let config =
            MotorKinematicsConfig::new(Frequency::from_hertz(10.0), Frequency::from_hertz(8.0));
        let mut at_500_hz = MotorKinematics::<222>::default();
        config.configure(&mut at_500_hz, SampleRate::from_hertz(500.0));
        let mut at_832_hz = MotorKinematics::<222>::default();
        config.configure(&mut at_832_hz, SampleRate::from_hertz(832.0));
        assert_eq!(at_500_hz.window, 27);
        assert_eq!(at_832_hz.window, 46);

        for step in 1_u8..=27 {
            at_500_hz.record(
                Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
                VescSeconds::from_seconds(0.002),
            );
        }
        for step in 1_u8..=46 {
            at_832_hz.record(
                Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
                VescSeconds::from_seconds(1.0 / 832.0),
            );
        }

        let assert_close = |actual: f32, expected: f32| {
            assert!((actual - expected).abs() <= f32::EPSILON * expected * 4.0);
        };
        assert_close(at_500_hz.average().as_rpm_per_second(), 5_000.0);
        assert_close(at_832_hz.average().as_rpm_per_second(), 8_320.0);

        let mut smoothing = MotorKinematics::<222>::default();
        config.configure(&mut smoothing, SampleRate::from_hertz(500.0));
        smoothing.record(
            Rpm::from_revolutions_per_minute(-1_000.0),
            VescSeconds::from_seconds(0.002),
        );
        assert_close(
            smoothing.smoothed_abs_erpm().as_revolutions_per_minute(),
            117.768_03,
        );
    }

    #[test]
    fn motor_kinematics_resets_only_acceleration_history() {
        let mut tracker = MotorKinematics::<2>::default();
        tracker.configure(Ratio::from_ratio_const(0.5), 2);
        tracker.record(
            Rpm::from_revolutions_per_minute(100.0),
            VescSeconds::from_seconds(1.0),
        );

        tracker.reset_acceleration();

        assert_eq!(tracker.average(), RpmPerSecond::ZERO);
        assert_eq!(
            tracker.smoothed_abs_erpm(),
            Rpm::from_revolutions_per_minute(50.0),
        );
        tracker.record(
            Rpm::from_revolutions_per_minute(110.0),
            VescSeconds::from_seconds(1.0),
        );
        assert_eq!(tracker.average(), RpmPerSecond::from_rpm_per_second(5.0));
    }

    #[test]
    fn motor_kinematics_configure_preserves_acceleration_when_window_is_unchanged() {
        let mut tracker = MotorKinematics::<2>::default();
        tracker.configure(Ratio::from_ratio_const(0.5), 2);
        tracker.record(
            Rpm::from_revolutions_per_minute(100.0),
            VescSeconds::from_seconds(1.0),
        );
        let before = tracker.average();
        assert_ne!(before, RpmPerSecond::ZERO);

        tracker.configure(Ratio::from_ratio_const(0.25), 2);
        assert_eq!(tracker.average(), before);
    }

    #[test]
    fn motor_kinematics_ignores_non_positive_or_non_finite_elapsed() {
        let mut tracker = MotorKinematics::<3>::default();
        tracker.configure(Ratio::from_ratio_const(0.5), 3);
        tracker.record(
            Rpm::from_revolutions_per_minute(100.0),
            VescSeconds::from_seconds(1.0),
        );
        let before = tracker.average();

        for bad_elapsed in [0.0, -0.5, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            tracker.record(
                Rpm::from_revolutions_per_minute(200.0),
                VescSeconds::from_seconds(bad_elapsed),
            );
            assert_eq!(tracker.average(), before);
            assert!(tracker.average().as_rpm_per_second().is_finite());
        }
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_remains_finite_and_stable_at_and_above_nyquist() {
        let mut at_nyquist = BiquadLowPass::default();
        at_nyquist.configure(
            Frequency::from_hertz(250.0),
            SampleRate::from_hertz(500.0),
            0.707,
        );
        let at_out = at_nyquist.process(-6.75);
        assert!(at_out.is_finite());
        assert!((at_out - -6.75).abs() < 0.001);

        let mut above_nyquist = BiquadLowPass::default();
        above_nyquist.configure(
            Frequency::from_hertz(300.0),
            SampleRate::from_hertz(500.0),
            0.707,
        );
        for _ in 0..8 {
            let out = above_nyquist.process(12.5);
            assert!(out.is_finite());
            assert!((out - 12.5).abs() < 0.001);
        }
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_preserves_disabled_samples_and_layout() {
        let mut filter = BiquadLowPass::default();

        filter.configure(Frequency::ZERO, SampleRate::from_hertz(500.0), 0.707);

        assert_eq!(filter.process(-6.75), -6.75);
        assert!(core::mem::size_of::<BiquadLowPass>() <= 32);
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_filters_and_resets_direct_form_history() {
        let mut filter = BiquadLowPass::default();
        filter.configure(
            Frequency::from_hertz(10.0),
            SampleRate::from_hertz(500.0),
            0.707,
        );

        let first = filter.process(20.0);
        assert!((first - 0.072_432_75).abs() < 0.000_001);
        assert!(filter.process(20.0) > first);

        filter.reset();
        assert_eq!(filter.process(0.0), 0.0);
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_bypasses_when_configured_with_invalid_parameters() {
        for (cutoff, rate, quality) in [
            (10.0, 500.0, 0.0),
            (10.0, 500.0, -0.707),
            (10.0, 500.0, f32::NAN),
            (10.0, 500.0, f32::INFINITY),
            (10.0, 500.0, f32::NEG_INFINITY),
            (-10.0, 500.0, 0.707),
            (f32::NAN, 500.0, 0.707),
            (f32::INFINITY, 500.0, 0.707),
            (10.0, 0.0, 0.707),
            (10.0, -500.0, 0.707),
            (10.0, f32::NAN, 0.707),
            (10.0, f32::INFINITY, 0.707),
        ] {
            let mut filter = BiquadLowPass::default();
            filter.configure(
                Frequency::from_hertz(cutoff),
                SampleRate::from_hertz(rate),
                quality,
            );
            assert_f32_eq!(filter.process(12.5), 12.5);
        }
    }

    #[test]
    fn motor_kinematics_default_initializes_all_fields() {
        let expected = MotorKinematics {
            last_erpm: Rpm::ZERO,
            smoothed_abs_erpm: Rpm::ZERO,
            absolute_speed_smoothing: Ratio::from_ratio_const(0.0),
            average: RpmPerSecond::ZERO,
            history: [RpmPerSecond::ZERO; 16],
            next: 0,
            window: 1,
            window_schedule: super::WindowSchedule::Unconfigured,
        };
        assert_eq!(MotorKinematics::<16>::default(), expected);
        let tracker =
            <crate::rust_alloc::boxed::Box<_> as crate::pin_init::PtrPinWith<_>>::pin_with(
                MotorKinematics::<16>::default_in_place(),
            )
            .expect("infallible initializer");
        assert_eq!(*tracker, expected);
    }

    #[test]
    fn acceleration_reset_only_writes_the_active_history() {
        let mut tracker = MotorKinematics::<8>::default();
        let smoothing = Ratio::from_ratio_const(0.5);
        tracker.configure(smoothing, 2);
        let sentinel = RpmPerSecond::from_rpm_per_second(42.0);
        tracker.history.fill(sentinel);
        tracker.reset_acceleration();
        assert_eq!(tracker.history[..2], [RpmPerSecond::ZERO; 2]);
        assert_eq!(tracker.history[2..], [sentinel; 6]);

        tracker.configure(smoothing, 6);
        for speed in 1_u16..=8 {
            tracker.record(
                Rpm::from_revolutions_per_minute(f32::from(speed)),
                VescSeconds::from_seconds(1.0),
            );
        }
        assert_eq!(tracker.average(), RpmPerSecond::from_rpm_per_second(1.0));
    }

    #[test]
    fn shrinking_and_resetting_leaves_no_history_on_reexpansion() {
        let smoothing = Ratio::from_ratio_const(0.5);
        for reset_while_pending in [false, true] {
            let mut tracker = MotorKinematics::<8>::default();
            tracker.configure(smoothing, 8);
            let dt = VescSeconds::from_seconds(1.0);
            for speed in 1_u16..=8 {
                tracker.record(Rpm::from_revolutions_per_minute(f32::from(speed)), dt);
            }
            tracker.configure(smoothing, 2);
            if !reset_while_pending {
                for speed in 9_u16..=16 {
                    tracker.record(Rpm::from_revolutions_per_minute(f32::from(speed)), dt);
                }
            }
            tracker.reset_acceleration();
            assert_eq!(tracker.window, 2);
            assert_eq!(tracker.history, [RpmPerSecond::ZERO; 8]);
            tracker.configure(smoothing, 8);
            tracker.reset_acceleration();
            assert_eq!(tracker.window, 8);
            let speed = tracker.last_erpm;
            for _ in 0..8 {
                tracker.record(speed, dt);
                assert_eq!(tracker.average(), RpmPerSecond::ZERO);
            }
        }
    }

    #[test]
    fn motor_kinematics_applies_bounded_windows_at_wrap_or_reset() {
        let mut tracker = MotorKinematics::<4>::default();
        let smoothing = Ratio::from_ratio_const(0.5);
        let dt = VescSeconds::from_seconds(1.0);
        tracker.configure(smoothing, 2);
        tracker.configure(smoothing, usize::MAX);
        tracker.record(Rpm::from_revolutions_per_minute(10.0), dt);
        assert_eq!(tracker.window, 2);
        tracker.record(Rpm::from_revolutions_per_minute(20.0), dt);
        // Expansion continues at the first newly added slot.
        assert_eq!((tracker.window, tracker.next), (4, 2));
        assert_eq!(tracker.average(), RpmPerSecond::from_rpm_per_second(10.0));

        tracker.configure(smoothing, 0);
        tracker.reset_acceleration();
        assert_eq!((tracker.window, tracker.next), (1, 0));
        tracker.record(Rpm::from_revolutions_per_minute(23.0), dt);
        assert_eq!(tracker.average(), RpmPerSecond::from_rpm_per_second(3.0));
    }

    #[test]
    fn motor_kinematics_preserves_steady_acceleration_across_window_resizes() {
        let dt = VescSeconds::from_seconds(0.002);
        let rate = 5_000.0_f32;
        for (initial_window, next_window) in [(8, 4), (4, 12), (27, 26), (12, 16), (16, 6)] {
            let mut tracker = MotorKinematics::<32>::default();
            tracker.configure(Ratio::from_ratio_const(0.25), initial_window);
            let mut erpm = 0.0_f32;
            for _ in 0..(initial_window * 2) {
                erpm += rate * dt.as_seconds();
                tracker.record(Rpm::from_revolutions_per_minute(erpm), dt);
            }
            assert!(
                (tracker.average().as_rpm_per_second() - rate).abs() < 1.0,
                "pre-resize average mismatch for {initial_window} -> {next_window}"
            );

            tracker.configure(Ratio::from_ratio_const(0.25), next_window);
            for step in 0..(initial_window + next_window + 4) {
                erpm += rate * dt.as_seconds();
                tracker.record(Rpm::from_revolutions_per_minute(erpm), dt);
                let avg = tracker.average().as_rpm_per_second();
                assert!(
                    (avg - rate).abs() < 2.0,
                    "resize {initial_window} -> {next_window} spiked at step {step}: got {avg}"
                );
            }
        }
    }
}
