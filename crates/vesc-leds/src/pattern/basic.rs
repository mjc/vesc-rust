//! Fundamental stateless and buffer-backed LED [`Pattern`] building blocks.

use crate::pattern::{Pattern, PixelContext};
use crate::pixel::{Color, Pixel};

/// Fill every pixel with a single [`Color`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Solid(pub Color);

impl Pattern for Solid {
    #[inline]
    fn sample(&self, _ctx: PixelContext) -> Color {
        self.0
    }
}

/// Wrap an existing pixel slice as a [`Pattern`] so stateful effects (such as
/// fire, sparkle, or decay buffers) compose cleanly with stateless overlays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Canvas<'a, P: Pixel>(pub &'a [P]);

impl<P: Pixel> Pattern for Canvas<'_, P> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        self.0
            .get(usize::from(ctx.pos))
            .copied()
            .map_or(Color::OFF, Pixel::to_color)
    }
}

/// Fixed-size multi-stop color gradient evaluated purely in integers.
///
/// `N` should be at least 2; `sample_at(0)` returns `stops[0]` and
/// `sample_at(255)` returns `stops[N - 1]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gradient<const N: usize> {
    stops: [Color; N],
}

impl<const N: usize> Gradient<N> {
    /// Create a gradient from evenly spaced color stops.
    #[inline]
    #[must_use]
    pub const fn new(stops: [Color; N]) -> Self {
        Self { stops }
    }

    /// Evaluate the gradient at `t` in `0..=255`.
    #[inline]
    #[must_use]
    pub fn sample_at(&self, t: u8) -> Color {
        let Some(&first) = self.stops.first() else {
            return Color::OFF;
        };
        let segments = N.saturating_sub(1);
        if segments == 0 {
            return first;
        }
        if t == u8::MAX {
            return self.stops.last().copied().unwrap_or(first);
        }
        let scaled = usize::from(t).saturating_mul(segments);
        let idx = scaled >> 8;
        let frac = scaled.to_le_bytes()[0];
        if let (Some(&lo), Some(&hi)) = (self.stops.get(idx), self.stops.get(idx.saturating_add(1)))
        {
            lo.blend(hi, frac)
        } else {
            self.stops.last().copied().unwrap_or(first)
        }
    }
}

/// Bar gauge filling `count` LEDs with an optional fractional leading LED.
///
/// Supports both left-aligned gauges (battery / duty bars) and center-out
/// gauges (such as Keel's armed-idle bar).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gauge {
    /// Number of full-brightness LEDs.
    pub count: u8,
    /// Optional intensity (`0..=255`) for the leading pixel right after `count`.
    pub lead_scale: u8,
    /// Bar color.
    pub color: Color,
    /// When `true`, center the `count` lit LEDs in the middle of the strip.
    pub centered: bool,
}

impl Gauge {
    /// Create a left-aligned gauge with `count` full LEDs.
    #[inline]
    #[must_use]
    pub const fn new(count: u8, color: Color) -> Self {
        Self {
            count,
            lead_scale: 0,
            color,
            centered: false,
        }
    }

    /// Create a gauge from a `0..=100` percentage over `len` LEDs, with a
    /// proportional fractional leading pixel (zero division).
    #[inline]
    #[must_use]
    pub const fn from_percent(percent: u8, len: u8, color: Color) -> Self {
        let pct = if percent > 100 { 100 } else { percent };
        // Scale `pct * len` by `256 / 100` into Q8.8 fixed-point via `scale_ratio_floor`.
        let q8 = vesc_math::scale_ratio_floor::<256, 100, 25_500>(
            u32::from_le_bytes([pct, 0, 0, 0]).wrapping_mul(u32::from_le_bytes([len, 0, 0, 0])),
        );
        let [lead_scale, count, ..] = q8.to_le_bytes();
        Self {
            count,
            lead_scale: if count >= len { 0 } else { lead_scale },
            color,
            centered: false,
        }
    }

    /// Set the fractional leading pixel brightness (`0..=255`).
    #[inline]
    #[must_use]
    pub const fn with_lead(mut self, lead_scale: u8) -> Self {
        self.lead_scale = lead_scale;
        self
    }

    /// Render the gauge centered in the middle of the strip.
    #[inline]
    #[must_use]
    pub const fn centered(mut self) -> Self {
        self.centered = true;
        self
    }
}

impl Pattern for Gauge {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        if self.centered {
            let half = ctx.len >> 1;
            let start = half.saturating_sub(self.count >> 1);
            let end = half.saturating_add(self.count.div_ceil(2));
            if ctx.pos >= start && ctx.pos < end {
                self.color
            } else {
                Color::OFF
            }
        } else if ctx.pos < self.count {
            self.color
        } else if ctx.pos == self.count && self.lead_scale != 0 {
            self.color.scaled(self.lead_scale)
        } else {
            Color::OFF
        }
    }
}

/// Split left/right footpad indicator pattern.
///
/// Lights the left half of the strip proportionally to `left` and the right
/// half proportionally to `right`. Optionally dims the two inner center LEDs
/// to `60%` (`153 / 255`, matching Refloat/Keel's center notch).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Footpads {
    /// Left footpad brightness (`0..=255`).
    pub left: u8,
    /// Right footpad brightness (`0..=255`).
    pub right: u8,
    /// Indicator color.
    pub color: Color,
    /// Dim the innermost LED of each half to 60% (`153 / 255`).
    pub inner_dim: bool,
}

impl Footpads {
    /// Create a footpad indicator with crisp halves (`inner_dim = false`).
    #[inline]
    #[must_use]
    pub const fn new(left: u8, right: u8, color: Color) -> Self {
        Self {
            left,
            right,
            color,
            inner_dim: false,
        }
    }

    /// Dim the innermost LED of each half to 60% to visually separate the two pads.
    #[inline]
    #[must_use]
    pub const fn with_inner_dim(mut self) -> Self {
        self.inner_dim = true;
        self
    }
}

impl Pattern for Footpads {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        if ctx.len == 0 {
            return Color::OFF;
        }
        let left_end = ctx.len.div_ceil(2).saturating_sub(1);
        let right_start = ctx.len.saturating_sub(left_end).saturating_sub(1);
        let mut level = 0_u8;
        if self.left != 0 && ctx.pos <= left_end {
            level = if self.inner_dim && ctx.pos == left_end {
                vesc_math::scale_u8(self.left, 153)
            } else {
                self.left
            };
        }
        if self.right != 0 && ctx.pos >= right_start {
            let right_level = if self.inner_dim && ctx.pos == right_start {
                vesc_math::scale_u8(self.right, 153)
            } else {
                self.right
            };
            if right_level > level {
                level = right_level;
            }
        }
        self.color.scaled(level)
    }
}
