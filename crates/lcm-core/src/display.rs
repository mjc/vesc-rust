//! Pure display targets. Hardware PWM, LED timing and beeper cadence are separate.
use crate::{Board, Motion, Telemetry};

/// Default `[riding, idle, status_bar]` brightness percentages when omitted.
const DEFAULT_BRIGHTNESS: [u8; 3] = [100, 20, 20];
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

#[inline(always)]
const fn red(value: u8) -> [u8; 3] {
    [value, 0, 0]
}

#[inline(always)]
const fn green(value: u8) -> [u8; 3] {
    [0, value, 0]
}

#[inline(always)]
const fn blue(value: u8) -> [u8; 3] {
    [0, 0, value]
}

#[inline(always)]
const fn amber(value: u8) -> [u8; 3] {
    [value, value / 3, 0]
}

#[inline(always)]
const fn white(value: u8) -> [u8; 3] {
    [value; 3]
}

#[inline(always)]
const fn clamp_headlight(percent: u8, reverse: bool) -> i8 {
    let magnitude = if percent > 100 { 100 } else { percent } as i8;
    if reverse { -magnitude } else { magnitude }
}

/// Logical ten-pixel status bar. Each pixel is RGB, prior to GRB serialization.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Lights {
    /// Signed brightness percent. Negative selects the reverse direction.
    pub headlight: i8,
    /// Requested color per pixel.
    pub pixels: [[u8; 3]; 10],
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
        let [ride, idle, bar] = t.brightness.unwrap_or(DEFAULT_BRIGHTNESS);
        let mut out = Lights::default();
        let duty = match t.motion {
            Motion::Riding { duty, inverted } => {
                if t.erpm.unsigned_abs() > 100 {
                    self.reverse = (t.erpm < 0) ^ inverted;
                }
                out.headlight = clamp_headlight(ride, self.reverse);
                duty
            }
            Motion::Parked { pitch } => {
                self.reverse = false;
                out.headlight = if LIFT_HIDE_PITCH_RANGE.contains(&pitch) {
                    0
                } else {
                    clamp_headlight(idle, false)
                };
                0
            }
        };
        // ALCM duty policy: visible from 70%, alarm at 90%, clear below 85%.
        self.warning = duty >= DUTY_ALARM_SET || (self.warning && duty >= DUTY_ALARM_CLEAR);
        out.alarm = t.fault != 0 || self.warning;
        let value = (u16::from(bar.min(100)) * 255 / 100) as u8;
        if t.fault != 0 {
            out.pixels.fill(red(value));
        } else if duty >= DUTY_BAR_MIN {
            let color = if duty >= DUTY_ALARM_SET {
                red(value)
            } else {
                green(value)
            };
            out.pixels[..usize::from(duty.min(100) / 10)].fill(color);
        } else {
            let parked = matches!(t.motion, Motion::Parked { .. });
            if parked && t.pads != 0 {
                if t.pads & 1 != 0 {
                    out.pixels[..5].fill(blue(value));
                }
                if t.pads & 2 != 0 {
                    out.pixels[5..].fill(blue(value));
                }
            } else {
                let percent = board.battery(t.decivolts);
                let color = match percent {
                    0..=BATTERY_CRITICAL_MAX => red(value),
                    6..=BATTERY_LOW_MAX => amber(value),
                    _ if parked => white(value),
                    _ => return out,
                };
                out.pixels[..usize::from(percent.div_ceil(10).max(1))].fill(color);
            }
        }
        out
    }
}
