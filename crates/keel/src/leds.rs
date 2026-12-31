use crate::control::ArmedMode;
use vescpkg_rs::Ratio;
use vescpkg_rs::leds::{
    Color, Footpads, Gauge, Grb, OutputDrive, OutputPin, Pattern, PixelContext, Solid, SolidPixels,
    Ws2812Strip, scale_pct_to_u8,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum FootpadState {
    #[default]
    None = 0,
    Left = 1,
    Right = 2,
    Both = 3,
}

impl FootpadState {
    pub(crate) fn from_adc(adc: [vescpkg_rs::Voltage; 2]) -> Self {
        let left = super::inputs::pad_pressed(adc[0]);
        let right = super::inputs::pad_pressed(adc[1]);
        match (left, right) {
            (false, false) => Self::None,
            (true, false) => Self::Left,
            (false, true) => Self::Right,
            (true, true) => Self::Both,
        }
    }

    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Left => 1,
            Self::Right => 2,
            Self::Both => 3,
        }
    }
}

pub(crate) const LED_COUNT: usize = 10;
const LED_COUNT_U8: u8 = 10;
pub(crate) const STATUS_LED_DMA_PULSES: usize = LED_COUNT * 3 * 8 + 1;
pub(crate) const STATUS_BRIGHTNESS_PERCENT: u8 = 20;
const STATUS_BRIGHTNESS: u8 = scale_pct_to_u8(STATUS_BRIGHTNESS_PERCENT);

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg(test)]
pub(crate) enum LedActivity {
    Disarmed {
        footpads: FootpadState,
    },
    ArmedIdle {
        footpads: FootpadState,
    },
    Driving {
        ride_mode: bool,
        warning: bool,
        footpads: FootpadState,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum StatusLedSnapshot {
    Fault,
    Disarmed {
        footpads: FootpadState,
        battery: Ratio,
    },
    ArmedIdle {
        footpads: FootpadState,
        battery: Ratio,
    },
    DrivingWarning,
    DrivingNormal {
        mode: ArmedMode,
        footpads: FootpadState,
    },
}

impl StatusLedSnapshot {
    #[cfg(test)]
    pub(crate) const fn from_activity(activity: LedActivity, fault: bool, battery: Ratio) -> Self {
        if fault {
            return Self::Fault;
        }
        match activity {
            LedActivity::Disarmed { footpads } => Self::Disarmed { footpads, battery },
            LedActivity::ArmedIdle { footpads } => Self::ArmedIdle { footpads, battery },
            LedActivity::Driving { warning: true, .. } => Self::DrivingWarning,
            LedActivity::Driving {
                ride_mode,
                warning: false,
                footpads,
            } => Self::DrivingNormal {
                mode: if ride_mode {
                    ArmedMode::Ride
                } else {
                    ArmedMode::Handtest
                },
                footpads,
            },
        }
    }

    const fn is_fault(self) -> bool {
        match self {
            Self::Fault => true,
            Self::Disarmed { .. }
            | Self::ArmedIdle { .. }
            | Self::DrivingWarning
            | Self::DrivingNormal { .. } => false,
        }
    }
}

#[cfg(test)]
const OFF: [u8; 3] = [0, 0, 0];
const FOOTPAD_COLOR: Color = Color::rgb(0, 192, 255).scaled(STATUS_BRIGHTNESS);

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct FootpadFade {
    left: f32,
    right: f32,
    last_update: Option<vescpkg_rs::SystemInstant>,
}

impl FootpadFade {
    fn update(&mut self, snapshot: StatusLedSnapshot, now: vescpkg_rs::SystemInstant) {
        if snapshot.is_fault() {
            self.left = 0.0;
            self.right = 0.0;
            self.last_update = Some(now);
            return;
        }
        let dt = self
            .last_update
            .and_then(|previous| now.checked_duration_since(previous))
            .map_or(0.0, |duration| duration.as_vesc_seconds().as_seconds());
        self.last_update = Some(now);
        let targets = footpad_targets(snapshot);
        self.left = rate_limit(self.left, if targets.0 { 1.0 } else { 0.0 }, dt);
        self.right = rate_limit(self.right, if targets.1 { 1.0 } else { 0.0 }, dt);
    }

    const fn levels(self) -> (f32, f32) {
        (self.left, self.right)
    }
}

fn footpad_targets(snapshot: StatusLedSnapshot) -> (bool, bool) {
    let state = match snapshot {
        StatusLedSnapshot::Disarmed { footpads, .. }
        | StatusLedSnapshot::ArmedIdle { footpads, .. } => footpads,
        StatusLedSnapshot::DrivingNormal {
            mode: ArmedMode::Ride,
            footpads,
        } => match footpads {
            FootpadState::Left | FootpadState::Right => footpads,
            FootpadState::None | FootpadState::Both => FootpadState::None,
        },
        StatusLedSnapshot::Fault
        | StatusLedSnapshot::DrivingWarning
        | StatusLedSnapshot::DrivingNormal {
            mode: ArmedMode::Handtest,
            ..
        } => FootpadState::None,
    };
    (
        state.bits() & FootpadState::Left.bits() != 0,
        state.bits() & FootpadState::Right.bits() != 0,
    )
}

fn rate_limit(current: f32, target: f32, elapsed_seconds: f32) -> f32 {
    let max_change = (elapsed_seconds * 10.0).max(0.0);
    if target > current {
        (current + max_change).min(target)
    } else {
        (current - max_change).max(target)
    }
}

#[derive(Clone, Copy)]
enum BaseBar {
    Solid(Solid),
    Gauge(Gauge),
}

impl Pattern for BaseBar {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        match self {
            Self::Solid(solid) => solid.sample(ctx),
            Self::Gauge(gauge) => gauge.sample(ctx),
        }
    }
}

fn level_to_u8(level: f32) -> u8 {
    vesc_protocol::buffer::saturating_trunc_f32_to_u8(level * 255.0 + 0.5)
}

fn status_bar_pattern(snapshot: StatusLedSnapshot, sensor_levels: (f32, f32)) -> impl Pattern {
    let (base, overlay_allowed) = match snapshot {
        StatusLedSnapshot::Fault => (BaseBar::Solid(Solid(Color::RED)), false),
        StatusLedSnapshot::Disarmed { battery, .. } => {
            let (lit, soc_color) = battery_soc_gauge(battery);
            let dim = Color::rgb(
                soc_color.red() >> 2,
                soc_color.green() >> 2,
                soc_color.blue() >> 2,
            );
            (BaseBar::Gauge(Gauge::new(lit, dim)), true)
        }
        StatusLedSnapshot::ArmedIdle { battery, .. } => {
            let (lit, soc_color) = battery_soc_gauge(battery);
            (BaseBar::Gauge(Gauge::new(lit, soc_color).centered()), true)
        }
        StatusLedSnapshot::DrivingWarning => (BaseBar::Solid(Solid(Color::rgb(255, 72, 0))), false),
        StatusLedSnapshot::DrivingNormal { mode, .. } => {
            // Low-current mint indicator; ride mode slightly shifts the hue.
            let color = if mode == ArmedMode::Ride {
                Color::rgb(42, 89, 65)
            } else {
                Color::rgb(48, 80, 64)
            };
            (BaseBar::Solid(Solid(color)), true)
        }
    };

    let (left, right) = if overlay_allowed {
        (level_to_u8(sensor_levels.0), level_to_u8(sensor_levels.1))
    } else {
        (0, 0)
    };
    let blend = left.max(right);
    Footpads::new(left, right, FOOTPAD_COLOR)
        .with_inner_dim()
        .over(base, blend)
}

#[cfg(test)]
pub(crate) fn encode_status_bar(snapshot: StatusLedSnapshot, out: &mut [[u8; 3]; LED_COUNT]) {
    let (left, right) = if snapshot.is_fault() {
        (false, false)
    } else {
        footpad_targets(snapshot)
    };
    let levels = (if left { 1.0 } else { 0.0 }, if right { 1.0 } else { 0.0 });
    encode_status_bar_with_levels(snapshot, levels, out);
}

#[cfg(test)]
fn encode_status_bar_with_levels(
    snapshot: StatusLedSnapshot,
    sensor_levels: (f32, f32),
    out: &mut [[u8; 3]; LED_COUNT],
) {
    let pattern = status_bar_pattern(snapshot, sensor_levels);
    for (idx, slot) in out.iter_mut().enumerate() {
        let pos = u8::try_from(idx).unwrap_or(u8::MAX);
        let color = pattern.sample(PixelContext {
            pos,
            len: LED_COUNT_U8,
            phase: 0,
        });
        *slot = [color.red(), color.green(), color.blue()];
    }
}

fn battery_soc_gauge(battery_fraction: Ratio) -> (u8, Color) {
    let fraction = battery_fraction.as_ratio();
    let max_leds = u8::try_from(LED_COUNT).unwrap_or(u8::MAX);
    let lit = if battery_fraction.is_zero() {
        0
    } else {
        let scaled = fraction * f32::from(max_leds);
        vesc_protocol::buffer::saturating_trunc_f32_to_u8(scaled)
            .saturating_add(1)
            .min(max_leds)
    };
    let color = if fraction >= 0.5 {
        Color::rgb(0, 180, 0)
    } else if fraction >= 0.2 {
        Color::rgb(220, 150, 0)
    } else {
        Color::rgb(220, 0, 0)
    };
    (lit, color)
}

const MIN_PAINT_INTERVAL: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(20);

pub(crate) struct StatusLeds {
    strip: Option<Ws2812Strip>,
    footpad_fade: FootpadFade,
    last_paint: Option<vescpkg_rs::SystemInstant>,
}

impl StatusLeds {
    pub(crate) const fn new() -> Self {
        Self {
            strip: None,
            footpad_fade: FootpadFade {
                left: 0.0,
                right: 0.0,
                last_update: None,
            },
            last_paint: None,
        }
    }

    pub(crate) fn open(
        &mut self,
        fw: vescpkg_rs::Firmware,
        pin: OutputPin,
        dma_buffer: Option<&vescpkg_rs::leds::DmaBuffer<STATUS_LED_DMA_PULSES>>,
    ) -> bool {
        if let Some(strip) = self.strip.as_mut() {
            if strip.is_operational() {
                return true;
            }
            if strip.try_stop().is_err() {
                return false;
            }
            self.strip = None;
        }
        #[cfg(feature = "alloc")]
        let opened = Ws2812Strip::open(pin, OutputDrive::PushPull);
        #[cfg(not(feature = "alloc"))]
        let opened = {
            let Some(dma_buffer) = dma_buffer else {
                return false;
            };
            // SAFETY: KeelShared owns this in-place buffer for the package
            // lifetime, and `Keel::stop` retains the package if teardown fails
            // and leaves the claim set.
            #[expect(
                unsafe_code,
                reason = "package runtime pins the shared DMA buffer in its payload"
            )]
            // SAFETY: KeelShared owns this in-place buffer for the package
            // lifetime, and `Keel::stop` retains the package if teardown fails
            // and leaves the claim set.
            unsafe {
                dma_buffer.open_ws2812(pin, OutputDrive::PushPull)
            }
        };
        #[cfg(feature = "alloc")]
        let _ = dma_buffer;
        let Ok(mut strip) = opened else {
            return false;
        };
        if strip
            .write_source(&SolidPixels::new(Grb::OFF, LED_COUNT))
            .is_err()
        {
            if strip.try_stop().is_err() {
                self.strip = Some(strip);
            }
            return false;
        }
        // Keep the initial off frame and reset intact until MIN_PAINT_INTERVAL elapses.
        self.last_paint = Some(fw.clock().now());
        self.strip = Some(strip);
        true
    }

    pub(crate) fn close(&mut self) -> bool {
        if let Some(strip) = self.strip.as_mut()
            && strip.try_stop().is_err()
        {
            return false;
        }
        self.strip = None;
        self.last_paint = None;
        true
    }

    pub(crate) fn paint(
        &mut self,
        snapshot: StatusLedSnapshot,
        now: vescpkg_rs::SystemInstant,
    ) -> bool {
        self.footpad_fade.update(snapshot, now);
        let Some(strip) = self.strip.as_mut().filter(|strip| strip.is_operational()) else {
            return false;
        };
        if self
            .last_paint
            .is_some_and(|prev| now.wrapping_duration_since(prev) < MIN_PAINT_INTERVAL)
        {
            return true;
        }
        let pattern = status_bar_pattern(snapshot, self.footpad_fade.levels());
        let ok = strip
            .write_pattern::<Grb>(&pattern, LED_COUNT_U8, 0)
            .is_ok();
        if ok {
            self.last_paint = Some(now);
        }
        ok
    }
}

#[cfg(test)]
mod tests;
