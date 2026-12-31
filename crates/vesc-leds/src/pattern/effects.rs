//! Reusable animated LED [`Pattern`] effects (breathing, rainbows, waves,
//! trails, and strobes).

use crate::pattern::{Pattern, PixelContext, s4_pos, sq, tri_wave};
use crate::pixel::Color;

/// Smoothly pulsing solid color driven by [`tri_wave`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Breathe {
    /// Peak color.
    pub color: Color,
    /// Floor brightness (`0..=255`) at the trough of the wave.
    pub min_level: u8,
}

impl Breathe {
    /// Create a full-range breathing effect (`0..=255`).
    #[inline]
    #[must_use]
    pub const fn new(color: Color) -> Self {
        Self {
            color,
            min_level: 0,
        }
    }

    /// Set a non-zero floor brightness so the strip never goes fully dark.
    #[inline]
    #[must_use]
    pub const fn with_min_level(mut self, min_level: u8) -> Self {
        self.min_level = min_level;
        self
    }
}

impl Pattern for Breathe {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let span = u8::MAX.wrapping_sub(self.min_level);
        let level = self
            .min_level
            .wrapping_add(vesc_math::scale_u8(span, tri_wave(ctx.phase)));
        self.color.scaled(level)
    }
}

/// Scrolling rainbow gradient using division-free HSV conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rainbow {
    /// Brightness value (`0..=255`).
    pub value: u8,
    /// Hue step between adjacent pixels (`25` ≈ one full wheel across 10 LEDs).
    pub hue_step: u8,
}

impl Rainbow {
    /// Create a full-brightness scrolling rainbow.
    #[inline]
    #[must_use]
    pub const fn new(value: u8, hue_step: u8) -> Self {
        Self { value, hue_step }
    }
}

impl Pattern for Rainbow {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let hue = ctx.phase.wrapping_add(ctx.pos.wrapping_mul(self.hue_step));
        Color::from_hsv(hue, self.value)
    }
}

/// Soft traveling triangle wave in one color.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Wave {
    /// Peak color.
    pub color: Color,
    /// Phase step per LED.
    pub phase_step: u8,
}

impl Wave {
    /// Create a traveling wave pattern.
    #[inline]
    #[must_use]
    pub const fn new(color: Color, phase_step: u8) -> Self {
        Self { color, phase_step }
    }
}

impl Pattern for Wave {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let p = ctx
            .phase
            .wrapping_sub(ctx.pos.wrapping_mul(self.phase_step));
        self.color.scaled(tri_wave(p))
    }
}

/// Traveling squared-falloff trail (building block for comets and magnetic eddies).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trail {
    /// Trail color.
    pub color: Color,
    /// Phase offset per LED (`26` ≈ one wrap per 10 LEDs).
    pub spatial_step: u8,
    /// Falloff steepness in Q4.4 fixed-point (`31` matches `EddyCurrent`).
    pub falloff_q4: u8,
    /// Extra phase shift.
    pub phase_offset: u8,
    /// Reverse travel direction.
    pub reverse: bool,
}

impl Trail {
    /// Create a forward-traveling trail.
    #[inline]
    #[must_use]
    pub const fn new(color: Color, spatial_step: u8, falloff_q4: u8) -> Self {
        Self {
            color,
            spatial_step,
            falloff_q4,
            phase_offset: 0,
            reverse: false,
        }
    }

    /// Shift the trail's phase.
    #[inline]
    #[must_use]
    pub const fn with_phase_offset(mut self, phase_offset: u8) -> Self {
        self.phase_offset = phase_offset;
        self
    }

    /// Travel in the opposite direction.
    #[inline]
    #[must_use]
    pub const fn reversed_travel(mut self) -> Self {
        self.reverse = true;
        self
    }

    /// Compute the scalar trail intensity (`0..=255`) at `ctx`.
    #[inline]
    #[must_use]
    pub const fn intensity_at(&self, ctx: PixelContext) -> u8 {
        let off = ctx.pos.wrapping_mul(self.spatial_step);
        let p = if self.reverse {
            ctx.phase.wrapping_add(off).wrapping_add(self.phase_offset)
        } else {
            ctx.phase.wrapping_sub(off).wrapping_add(self.phase_offset)
        };
        let tail = s4_pos(p, self.falloff_q4);
        sq(u8::MAX.wrapping_sub(tail))
    }
}

impl Pattern for Trail {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        self.color.scaled(self.intensity_at(ctx))
    }
}

/// Two-color alternating strobe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Strobe {
    /// First color.
    pub primary: Color,
    /// Second color.
    pub secondary: Color,
    /// Bit of `phase` that toggles colors (for example `4` toggles every 16 ticks).
    pub toggle_bit: u8,
}

impl Strobe {
    /// Create a two-color strobe toggling on `phase & (1 << toggle_bit)`.
    #[inline]
    #[must_use]
    pub const fn new(primary: Color, secondary: Color, toggle_bit: u8) -> Self {
        Self {
            primary,
            secondary,
            toggle_bit: toggle_bit & 7,
        }
    }
}

impl Pattern for Strobe {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        if (ctx.phase >> (self.toggle_bit & 7)) & 1 == 0 {
            self.primary
        } else {
            self.secondary
        }
    }
}
