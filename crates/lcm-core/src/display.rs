//! Pure display targets. Hardware PWM, LED timing and beeper cadence are separate.
use crate::{Board, Motion, Telemetry};

/// Number of pixels on the LCM status bar.
const BAR_PIXELS: usize = 10;
/// Half-bar split for left (`0..5`) and right (`5..10`) footpad indicators.
const HALF_BAR_PIXELS: usize = BAR_PIXELS / 2;
/// Default `[riding, idle, status_bar]` brightness percentages when omitted.
const DEFAULT_BRIGHTNESS: [u8; 3] = [100, 20, 20];
/// Minimum absolute ERPM required before updating forward/reverse headlight direction.
const DIRECTION_ERPM_DEADBAND: u32 = 100;
/// Parked pitch range (degrees) where the headlight is hidden to indicate lifting.
const LIFT_HIDE_PITCH_RANGE: core::ops::Range<u8> = 76..105;
/// Duty percentage at which the status bar switches from battery to duty gauge.
const DUTY_BAR_MIN: u8 = 70;
/// Duty percentage that latches the alarm buzzer and red duty bar.
const DUTY_ALARM_SET: u8 = 90;
/// Duty percentage below which the latched alarm clears (hysteresis).
const DUTY_ALARM_CLEAR: u8 = 85;
/// Battery percentage threshold for the critical red bar.
const BATTERY_CRITICAL_MAX: u8 = 5;
/// Battery percentage threshold for the low amber bar.
const BATTERY_LOW_MAX: u8 = 15;

// Exact fixed-point multiply-shift helpers keep 32-bit software division
// (`u32_div_rem`) out of Cortex-M0 images.
#[inline(always)]
const fn clamp_percent(percent: u8) -> u8 {
    if percent > 100 { 100 } else { percent }
}

/// Exact `percent * 255 / 100` for `percent in 0..=100`.
#[inline(always)]
const fn scale_percent_to_u8(percent: u8) -> u8 {
    ((clamp_percent(percent) as u32 * 5_223) >> 11) as u8
}

/// Exact `value / 10` for `value in 0..=255`.
#[inline(always)]
const fn div_by_10(value: u8) -> usize {
    ((value as u32 * 205) >> 11) as usize
}

/// Exact `value.div_ceil(10)` for `value in 0..=100`.
#[inline(always)]
const fn div_ceil_10(value: u8) -> usize {
    (((value as u32 + 9) * 205) >> 11) as usize
}

/// Exact `value / 3` for `value in 0..=255`.
#[inline(always)]
const fn div_by_3(value: u8) -> u8 {
    ((value as u32 * 171) >> 9) as u8
}

/// Validated brightness levels derived from one telemetry frame.
#[derive(Clone, Copy)]
struct Brightness {
    ride: u8,
    idle: u8,
    bar_intensity: u8,
}

impl Brightness {
    #[inline(always)]
    const fn from_telemetry(raw: Option<[u8; 3]>) -> Self {
        let [ride, idle, bar] = match raw {
            Some(levels) => levels,
            None => DEFAULT_BRIGHTNESS,
        };
        Self {
            ride: clamp_percent(ride),
            idle: clamp_percent(idle),
            bar_intensity: scale_percent_to_u8(bar),
        }
    }
}

/// Semantic status-bar colors resolved against a single `intensity` byte (`0..=255`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BarColor {
    Red,
    Green,
    Blue,
    Amber,
    White,
}

impl BarColor {
    #[inline(always)]
    const fn to_rgb(self, intensity: u8) -> [u8; 3] {
        match self {
            Self::Red => [intensity, 0, 0],
            Self::Green => [0, intensity, 0],
            Self::Blue => [0, 0, intensity],
            Self::Amber => [intensity, div_by_3(intensity), 0],
            Self::White => [intensity; 3],
        }
    }
}

/// Mutually exclusive status-bar rendering target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BarPattern {
    /// Leave all pixels dark (normal riding with healthy battery and duty < 70%).
    Off,
    /// Fill the first `count` (`1..=10`) pixels with `color`.
    Gauge { count: usize, color: BarColor },
    /// Light the left (`0..5`) and/or right (`5..10`) parked footpad zones.
    Footpads { left: bool, right: bool },
}

impl BarPattern {
    #[inline(always)]
    fn paint(self, pixels: &mut [[u8; 3]; BAR_PIXELS], intensity: u8) {
        match self {
            Self::Off => {}
            Self::Gauge { count, color } => {
                let rgb = color.to_rgb(intensity);
                for pixel in pixels.iter_mut().take(count) {
                    *pixel = rgb;
                }
            }
            Self::Footpads { left, right } => {
                let rgb = BarColor::Blue.to_rgb(intensity);
                let (left_half, right_half) = pixels.split_at_mut(HALF_BAR_PIXELS);
                if left {
                    left_half.fill(rgb);
                }
                if right {
                    right_half.fill(rgb);
                }
            }
        }
    }
}

#[inline(always)]
const fn signed_headlight(magnitude: u8, reverse: bool) -> i8 {
    let level = magnitude as i8;
    if reverse { -level } else { level }
}

/// Select the status-bar pattern for battery percentage when no higher-priority
/// fault, duty gauge, or parked footpad indicator is active.
#[inline(always)]
fn classify_battery_bar(percent: u8, parked: bool) -> BarPattern {
    let color = match percent {
        0..=BATTERY_CRITICAL_MAX => BarColor::Red,
        6..=BATTERY_LOW_MAX => BarColor::Amber,
        _ if parked => BarColor::White,
        _ => return BarPattern::Off,
    };
    let count = div_ceil_10(percent);
    BarPattern::Gauge {
        count: if count == 0 { 1 } else { count },
        color,
    }
}

#[inline(always)]
const fn is_parked(motion: Motion) -> bool {
    match motion {
        Motion::Parked { .. } => true,
        Motion::Riding { .. } => false,
    }
}

/// Select the highest-priority status-bar pattern for one telemetry sample.
#[inline(always)]
fn classify_bar(board: Board, t: &Telemetry) -> BarPattern {
    if t.fault != 0 {
        return BarPattern::Gauge {
            count: BAR_PIXELS,
            color: BarColor::Red,
        };
    }
    match t.motion {
        Motion::Riding { duty, .. } if duty >= DUTY_BAR_MIN => {
            return BarPattern::Gauge {
                count: div_by_10(clamp_percent(duty)),
                color: if duty >= DUTY_ALARM_SET {
                    BarColor::Red
                } else {
                    BarColor::Green
                },
            };
        }
        Motion::Parked { .. } if t.pads != 0 => {
            return BarPattern::Footpads {
                left: t.pads & 1 != 0,
                right: t.pads & 2 != 0,
            };
        }
        Motion::Riding { .. } | Motion::Parked { .. } => {}
    }
    classify_battery_bar(board.battery(t.decivolts), is_parked(t.motion))
}

/// Logical ten-pixel status bar. Each pixel is RGB, prior to GRB serialization.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Lights {
    /// Signed brightness percent. Negative selects the reverse direction.
    pub headlight: i8,
    /// Requested color per pixel.
    pub pixels: [[u8; 3]; BAR_PIXELS],
    /// Request the duty or fault warning cadence.
    pub alarm: bool,
}

/// History for light direction and alarm hysteresis.
#[derive(Default)]
pub struct Display {
    reverse: bool,
    warning: bool,
}

impl Display {
    /// Compute a target from a fresh sample. A missing sample must not be
    /// interpreted as parked or as permission to switch power off.
    pub fn render(&mut self, board: Board, t: &Telemetry) -> Lights {
        let mut out = Lights::default();
        self.render_into(board, t, &mut out);
        out
    }

    /// Compute a target in place from a fresh sample, avoiding returning the
    /// 32-byte [`Lights`] struct by value on stack-constrained targets.
    #[inline(never)]
    pub fn render_into(&mut self, board: Board, t: &Telemetry, out: &mut Lights) {
        let brightness = Brightness::from_telemetry(t.brightness);
        *out = Lights::default();
        let (headlight, duty) = self.update_headlight(t, brightness);
        out.headlight = headlight;
        out.alarm = self.update_alarm(t.fault, duty);
        classify_bar(board, t).paint(&mut out.pixels, brightness.bar_intensity);
    }

    /// Update latched riding direction and return `(signed_headlight, active_duty)`.
    #[inline(always)]
    fn update_headlight(&mut self, t: &Telemetry, brightness: Brightness) -> (i8, u8) {
        match t.motion {
            Motion::Riding { duty, inverted } => {
                if t.erpm.unsigned_abs() > DIRECTION_ERPM_DEADBAND {
                    self.reverse = (t.erpm < 0) ^ inverted;
                }
                (signed_headlight(brightness.ride, self.reverse), duty)
            }
            Motion::Parked { pitch } => {
                self.reverse = false;
                let headlight = if LIFT_HIDE_PITCH_RANGE.contains(&pitch) {
                    0
                } else {
                    signed_headlight(brightness.idle, false)
                };
                (headlight, 0)
            }
        }
    }

    /// Apply ALCM duty alarm hysteresis (latch >= 90%, clear < 85%) plus motor faults.
    #[inline(always)]
    fn update_alarm(&mut self, fault: u8, duty: u8) -> bool {
        self.warning = duty >= DUTY_ALARM_SET || (self.warning && duty >= DUTY_ALARM_CLEAR);
        fault != 0 || self.warning
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{RefloatState, Source};

    fn sample(motion: Motion) -> Telemetry {
        Telemetry {
            source: Source::Refloat,
            motion,
            state: Some(RefloatState::FaultStartup),
            pads: 0,
            handtest: false,
            fault: 0,
            erpm: 0,
            input_centiamps: 0,
            decivolts: 600,
            brightness: Some([80, 20, 50]),
        }
    }

    #[test]
    fn fixed_point_helpers_match_exact_integer_division() {
        for p in 0..=100u8 {
            assert_eq!(scale_percent_to_u8(p), (u16::from(p) * 255 / 100) as u8);
            assert_eq!(div_ceil_10(p), usize::from(p.div_ceil(10)));
        }
        assert_eq!(scale_percent_to_u8(200), 255);
        for v in 0..=255u8 {
            assert_eq!(div_by_10(v), usize::from(v / 10));
            assert_eq!(div_by_3(v), v / 3);
        }
    }

    #[test]
    fn classify_bar_respects_priority_order() {
        let mut t = sample(Motion::Riding {
            duty: 95,
            inverted: false,
        });
        t.fault = 3;
        assert_eq!(
            classify_bar(Board::PintV, &t),
            BarPattern::Gauge {
                count: 10,
                color: BarColor::Red
            }
        );

        t.fault = 0;
        assert_eq!(
            classify_bar(Board::PintV, &t),
            BarPattern::Gauge {
                count: 9,
                color: BarColor::Red
            }
        );

        t.motion = Motion::Riding {
            duty: 75,
            inverted: false,
        };
        assert_eq!(
            classify_bar(Board::PintV, &t),
            BarPattern::Gauge {
                count: 7,
                color: BarColor::Green
            }
        );

        t.motion = Motion::Parked { pitch: 0 };
        t.pads = 0b11;
        assert_eq!(
            classify_bar(Board::PintV, &t),
            BarPattern::Footpads {
                left: true,
                right: true
            }
        );
    }

    #[test]
    fn darkride_and_erpm_deadband_preserve_headlight_direction() {
        let mut display = Display::default();
        let mut t = sample(Motion::Riding {
            duty: 30,
            inverted: false,
        });
        t.erpm = -500;
        assert_eq!(display.render(Board::PintV, &t).headlight, -80);

        // Inside deadband (|erpm| <= 100), latched reverse direction holds.
        t.erpm = 100;
        assert_eq!(display.render(Board::PintV, &t).headlight, -80);

        // Darkride inverts negative ERPM back to forward polarity.
        t.motion = Motion::Riding {
            duty: 30,
            inverted: true,
        };
        t.erpm = -500;
        assert_eq!(display.render(Board::PintV, &t).headlight, 80);
    }
}
