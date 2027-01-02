//! Declarative, zero-allocation, integer-only 1D LED patterns and combinators.
//!
//! Patterns implement [`Pattern`] (a pure `(pos, len, phase) -> Color` shader)
//! and compose like `Iterator` adapters via `.brightness()`, `.over()`,
//! `.add()`, `.reversed()`, `.mirrored()`, `.mask()`, and `.gamma()`.
//!
//! Every primitive uses integer math only (zero `f32`, zero software division
//! on Cortex-M0), so the same pattern definitions compile tightly on both
//! 16 KB Cortex-M0 LCM firmware and STM32F4 VESC packages.

pub mod basic;
pub mod effects;
pub mod ferrous;

pub use basic::{Canvas, Footpads, Gauge, Gradient, Solid};
pub use effects::{Breathe, Rainbow, Strobe, Trail, Wave};
pub use ferrous::{EddyCurrent, Interference, Temper, Weld};

use crate::pixel::{Color, Pixel};

/// Per-pixel coordinates passed to [`Pattern::sample`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PixelContext {
    /// Zero-based LED index (`0..len`).
    pub pos: u8,
    /// Total number of LEDs on the strip (`1..=255`).
    pub len: u8,
    /// Wrapping 8-bit animation phase (`0..=255`).
    pub phase: u8,
}

/// Triangle wave spanning `0..=255` over one 256-tick period.
#[inline]
#[must_use]
pub const fn tri_wave(phase: u8) -> u8 {
    if phase & 0x80 == 0 {
        phase << 1
    } else {
        (u8::MAX.wrapping_sub(phase)) << 1
    }
}

/// Pulse `intensity` over `50%..=100%` using a triangle wave.
#[inline]
#[must_use]
pub const fn pulse_half(intensity: u8, phase: u8) -> u8 {
    vesc_math::scale_u8(
        intensity,
        128_u8.wrapping_add(vesc_math::scale_u8(127, tri_wave(phase))),
    )
}

/// Scale a `0..=100` percentage onto `0..=255` without linking division.
#[inline]
#[must_use]
pub const fn scale_pct_to_u8(percent: u8) -> u8 {
    let clamped = if percent > 100 { 100 } else { percent };
    vesc_math::scale_ratio_floor::<255, 100, 100>(u32::from_le_bytes([clamped, 0, 0, 0]))
        .to_le_bytes()[0]
}

#[inline]
pub(super) const fn clamp_u8_u16(x: u16) -> u8 {
    if x >= 255 { 255 } else { x.to_le_bytes()[0] }
}

#[inline]
pub(super) const fn s4_pos(x: u8, k: u8) -> u8 {
    let v = (u16::from_le_bytes([x, 0]).wrapping_mul(u16::from_le_bytes([k, 0]))) >> 4;
    clamp_u8_u16(v)
}

#[inline]
pub(super) const fn sq(x: u8) -> u8 {
    vesc_math::scale_u8(x, x)
}

/// A declarative 1D LED pattern that samples one [`Color`] per LED.
///
/// Combinators return lightweight zero-allocation wrapper types so LLVM fuses
/// the whole pipeline into one tight integer loop with zero dynamic dispatch.
pub trait Pattern {
    /// Compute the color at `ctx`.
    #[must_use]
    fn sample(&self, ctx: PixelContext) -> Color;

    /// Scale output brightness by `level / 255`.
    #[inline]
    #[must_use]
    fn brightness(self, level: u8) -> Scaled<Self>
    where
        Self: Sized,
    {
        Scaled { inner: self, level }
    }

    /// Flip LED order (`pos -> len - 1 - pos`).
    #[inline]
    #[must_use]
    fn reversed(self) -> Reversed<Self>
    where
        Self: Sized,
    {
        Reversed { inner: self }
    }

    /// Mirror symmetrically around the center of the strip.
    #[inline]
    #[must_use]
    fn mirrored(self) -> Mirrored<Self>
    where
        Self: Sized,
    {
        Mirrored { inner: self }
    }

    /// Restrict output to `[start..end)`, returning [`Color::OFF`] outside.
    #[inline]
    #[must_use]
    fn mask(self, start: u8, end: u8) -> Masked<Self>
    where
        Self: Sized,
    {
        Masked {
            inner: self,
            start,
            end,
        }
    }

    /// Apply quadratic gamma (`round(c^2 / 255)`) at output.
    #[inline]
    #[must_use]
    fn gamma(self) -> Gamma<Self>
    where
        Self: Sized,
    {
        Gamma { inner: self }
    }

    /// Alpha-blend `self` on top of `base` by `alpha / 255`.
    #[inline]
    #[must_use]
    fn over<B: Pattern>(self, base: B, alpha: u8) -> Blend<B, Self>
    where
        Self: Sized,
    {
        Blend {
            base,
            overlay: self,
            alpha,
        }
    }

    /// Add `other` onto `self` with per-channel saturation at `255`.
    #[inline]
    #[must_use]
    fn add<B: Pattern>(self, other: B) -> Add<Self, B>
    where
        Self: Sized,
    {
        Add {
            first: self,
            second: other,
        }
    }

    /// Yield one color per position. Patterns can prepare shared work once per frame.
    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        (0..len).map(move |pos| self.sample(PixelContext { pos, len, phase }))
    }

    /// Write up to 255 pixels directly in wire order.
    fn render_into<P: Pixel>(&self, dst: &mut [P], phase: u8) {
        let len = u8::try_from(dst.len()).unwrap_or(u8::MAX);
        for (slot, color) in dst.iter_mut().zip(self.frame(len, phase)) {
            *slot = P::from_color(color);
        }
    }
}

impl<T: Pattern + ?Sized> Pattern for &T {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        (**self).sample(ctx)
    }
    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        (**self).frame(len, phase)
    }
}

// ---------------------------------------------------------------------------
// Combinators
// ---------------------------------------------------------------------------

/// Brightness-scaled pattern produced by [`Pattern::brightness`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scaled<P> {
    inner: P,
    level: u8,
}

impl<P: Pattern> Pattern for Scaled<P> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        self.inner.sample(ctx).scaled(self.level)
    }
    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        self.inner.frame(len, phase).map(|c| c.scaled(self.level))
    }
}

/// Direction-reversed pattern produced by [`Pattern::reversed`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reversed<P> {
    inner: P,
}

impl<P: Pattern> Pattern for Reversed<P> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let pos = ctx.len.saturating_sub(1).saturating_sub(ctx.pos);
        self.inner.sample(PixelContext { pos, ..ctx })
    }
    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        self.inner.frame(len, phase).rev()
    }
}

/// Center-mirrored pattern produced by [`Pattern::mirrored`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mirrored<P> {
    inner: P,
}

impl<P: Pattern> Pattern for Mirrored<P> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let half = ctx.len >> 1;
        let len = ctx.len.div_ceil(2).max(1);
        let pos = if ctx.pos < len {
            len.saturating_sub(1).saturating_sub(ctx.pos)
        } else {
            ctx.pos.saturating_sub(half)
        };
        self.inner.sample(PixelContext { pos, len, ..ctx })
    }
}

/// Range-masked pattern produced by [`Pattern::mask`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Masked<P> {
    inner: P,
    start: u8,
    end: u8,
}

impl<P: Pattern> Pattern for Masked<P> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        if ctx.pos >= self.start && ctx.pos < self.end {
            self.inner.sample(ctx)
        } else {
            Color::OFF
        }
    }
}

/// Gamma-corrected pattern produced by [`Pattern::gamma`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gamma<P> {
    inner: P,
}

impl<P: Pattern> Pattern for Gamma<P> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        self.inner.sample(ctx).gamma()
    }
}

/// Alpha-blended pattern produced by [`Pattern::over`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Blend<B, O> {
    base: B,
    overlay: O,
    alpha: u8,
}

impl<B: Pattern, O: Pattern> Pattern for Blend<B, O> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        if self.alpha == 0 {
            return self.base.sample(ctx);
        }
        let fg = self.overlay.sample(ctx);
        if self.alpha == u8::MAX {
            return fg;
        }
        self.base.sample(ctx).blend(fg, self.alpha)
    }
}

/// Saturating additive blend produced by [`Pattern::add`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Add<A, B> {
    first: A,
    second: B,
}

impl<A: Pattern, B: Pattern> Pattern for Add<A, B> {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        self.first.sample(ctx).add_sat(self.second.sample(ctx))
    }
    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        self.first
            .frame(len, phase)
            .zip(self.second.frame(len, phase))
            .map(|(a, b)| a.add_sat(b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pixel::Grb;

    #[test]
    fn combinators_compose_gauge_and_footpads_cleanly() {
        let base = Gauge::new(5, Color::GREEN).brightness(128);
        let scene = Footpads::new(255, 0, Color::CYAN)
            .with_inner_dim()
            .over(base, 255);
        let mut frame = [Grb::OFF; 10];
        scene.render_into(&mut frame, 0);
        assert_eq!(frame[0], Grb::from(Color::CYAN));
        assert_eq!(frame[4], Grb::from(Color::CYAN.scaled(153)));
        assert_eq!(frame[5], Grb::OFF);
    }

    #[test]
    fn centered_gauge_lights_middle_leds() {
        let mut frame = [Grb::OFF; 10];
        Gauge::new(4, Color::RED)
            .centered()
            .render_into(&mut frame, 0);
        for (i, px) in frame.iter().enumerate() {
            if (3..7).contains(&i) {
                assert_eq!(*px, Grb::RED, "index {i}");
            } else {
                assert_eq!(*px, Grb::OFF, "index {i}");
            }
        }
    }

    #[test]
    fn reversed_and_masked_combinators_transform_positions() {
        let mut frame = [Grb::OFF; 10];
        Gauge::new(3, Color::BLUE)
            .reversed()
            .render_into(&mut frame, 0);
        assert_eq!(frame[0], Grb::OFF);
        assert_eq!(frame[6], Grb::OFF);
        assert_eq!(frame[7], Grb::BLUE);
        assert_eq!(frame[9], Grb::BLUE);

        let mut masked = [Grb::OFF; 10];
        Solid(Color::RED).mask(2, 5).render_into(&mut masked, 0);
        assert_eq!(masked[1], Grb::OFF);
        assert_eq!(masked[2], Grb::RED);
        assert_eq!(masked[4], Grb::RED);
        assert_eq!(masked[5], Grb::OFF);
    }

    #[test]
    fn signature_patterns_render_non_zero_frames_without_panicking() {
        for phase in [0_u8, 64, 128, 192, 255] {
            let mut buf = [Grb::OFF; 10];
            Temper.render_into(&mut buf, phase);
            assert!(buf.iter().any(|&p| p != Grb::OFF));
            Interference.render_into(&mut buf, phase);
            assert!(buf.iter().any(|&p| p != Grb::OFF));
            EddyCurrent.render_into(&mut buf, phase);
            assert!(buf.iter().any(|&p| p != Grb::OFF));
            Weld.render_into(&mut buf, phase);
            assert!(buf.iter().any(|&p| p != Grb::OFF));
        }
    }

    #[test]
    fn gradient_hits_exact_endpoints_and_midpoint() {
        const G: Gradient<2> = Gradient::new([Color::RED, Color::BLUE]);
        const G3: Gradient<3> = Gradient::new([Color::OFF, Color::OFF, Color::RED]);
        assert_eq!(G.sample_at(0), Color::RED);
        assert_eq!(G.sample_at(255), Color::BLUE);
        let mid = G.sample_at(128);
        assert!(mid.red() > 120 && mid.blue() > 120);

        assert_eq!(G3.sample_at(0), Color::OFF);
        assert_eq!(G3.sample_at(255), Color::RED);
    }

    #[test]
    fn mirrored_handles_odd_even_and_single_pixel_strips() {
        let canvas = Canvas(&[Grb::RED, Grb::GREEN, Grb::BLUE]);
        let mirrored = canvas.mirrored();

        let mut odd = [Grb::OFF; 5];
        mirrored.render_into(&mut odd, 0);
        assert_eq!(
            odd,
            [Grb::BLUE, Grb::GREEN, Grb::RED, Grb::GREEN, Grb::BLUE]
        );

        let mut even = [Grb::OFF; 4];
        mirrored.render_into(&mut even, 0);
        assert_eq!(even, [Grb::GREEN, Grb::RED, Grb::RED, Grb::GREEN]);

        let mut single = [Grb::OFF; 1];
        mirrored.render_into(&mut single, 0);
        assert_eq!(single, [Grb::RED]);
    }

    #[test]
    fn strobe_masks_public_toggle_bit_on_sample() {
        let strobe = Strobe {
            primary: Color::RED,
            secondary: Color::BLUE,
            toggle_bit: 8,
        };
        assert_eq!(
            strobe.sample(PixelContext {
                pos: 0,
                len: 1,
                phase: 0
            }),
            Color::RED
        );
        assert_eq!(
            strobe.sample(PixelContext {
                pos: 0,
                len: 1,
                phase: 1
            }),
            Color::BLUE
        );
    }
}
