//! Pure display targets. Hardware PWM, LED timing and beeper cadence are separate.
use crate::{Board, Motion, Telemetry};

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
        let [ride, idle, bar] = t.brightness.unwrap_or([100, 20, 20]);
        let mut out = Lights::default();
        let duty = match t.motion {
            Motion::Riding { duty, inverted } => {
                if t.erpm.unsigned_abs() > 100 {
                    self.reverse = (t.erpm < 0) ^ inverted;
                }
                out.headlight = if self.reverse {
                    -(ride.min(100) as i8)
                } else {
                    ride.min(100) as i8
                };
                duty
            }
            Motion::Parked { pitch } => {
                self.reverse = false;
                out.headlight = if (76..105).contains(&pitch) {
                    0
                } else {
                    idle.min(100) as i8
                };
                0
            }
        };
        // ALCM duty policy: visible from 70%, alarm at 90%, clear below 85%.
        self.warning = duty >= 90 || (self.warning && duty >= 85);
        out.alarm = t.fault != 0 || self.warning;
        let value = (u16::from(bar.min(100)) * 255 / 100) as u8;
        let red = [value, 0, 0];
        if t.fault != 0 {
            out.pixels.fill(red);
        } else if duty >= 70 {
            let color = if duty >= 90 { red } else { [0, value, 0] };
            out.pixels[..usize::from(duty.min(100) / 10)].fill(color);
        } else {
            let parked = matches!(t.motion, Motion::Parked { .. });
            if parked && t.pads != 0 {
                let blue = [0, 0, value];
                if t.pads & 1 != 0 {
                    out.pixels[..5].fill(blue);
                }
                if t.pads & 2 != 0 {
                    out.pixels[5..].fill(blue);
                }
            } else {
                let percent = board.battery(t.decivolts);
                let color = match percent {
                    0..=5 => red,
                    6..=15 => [value, value / 3, 0],
                    _ if parked => [value; 3],
                    _ => return out,
                };
                out.pixels[..usize::from(percent.div_ceil(10).max(1))].fill(color);
            }
        }
        out
    }
}
