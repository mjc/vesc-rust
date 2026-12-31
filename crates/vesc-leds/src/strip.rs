//! Progressive hardware traits for WS2812 strips.
//!
//! - **[`LedStrip`]** is the universal base implemented by every driver
//!   (Cortex-M0 bitbang, STM32 DWT bitbang, STM32 DMA, and host mocks).
//! - **[`PixelSink`]** and **[`PixelSource`]** let buffered drivers (like STM32
//!   DMA) stream patterns and chained heterogeneous strips directly into DMA
//!   pulses with zero intermediate pixel buffers.

use crate::pattern::{Pattern, PixelContext};
use crate::pixel::Pixel;

/// Universal WS2812 output trait implemented by both bitbang and DMA drivers.
///
/// Use [`LedStrip::write`] for contiguous pixels. To compose a frame with
/// [`crate::Ws2812`], use DMA directly or call [`LedStrip::buffered`].
pub trait LedStrip {
    /// Driver-specific failure (`core::convert::Infallible` on infallible
    /// bare-metal drivers such as Cortex-M0 bitbang).
    type Error;

    /// Borrow scratch space to draw a whole frame before starting transmission.
    /// Allow three bytes per RGB pixel and four per RGBW pixel.
    #[must_use]
    fn buffered<'a>(&'a mut self, scratch: &'a mut [u8]) -> crate::Buffered<'a, Self>
    where
        Self: Sized,
    {
        crate::Buffered {
            strip: self,
            scratch,
        }
    }

    /// Submit a frame of raw wire-order bytes. The driver controls latch timing.
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if the underlying driver cannot send the frame.
    fn write_bytes(&mut self, wire_bytes: &[u8]) -> Result<(), Self::Error>;

    /// Transmit a contiguous slice of wire-order [`Pixel`]s (`&[Grb]`, `&[Grbw]`, etc.).
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if the underlying driver cannot send the frame.
    #[inline]
    fn write<P: Pixel>(&mut self, pixels: &[P]) -> Result<(), Self::Error> {
        self.write_bytes(P::slice_as_bytes(pixels))
    }
}

/// Streaming destination for wire-order pixels (for example a DMA pulse buffer).
pub trait PixelSink {
    /// Failure returned when the sink runs out of capacity or fails to write.
    type Error;

    /// Append raw wire-order bytes to the current frame.
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if `bytes` exceed the frame buffer capacity.
    fn write_wire_bytes(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;

    /// Append a single wire-order pixel.
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if the pixel does not fit in the frame.
    #[inline]
    fn push<P: Pixel>(&mut self, pixel: P) -> Result<(), Self::Error> {
        self.write_wire_bytes(pixel.as_wire_bytes())
    }

    /// Append a contiguous slice of wire-order pixels.
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if the slice does not fit in the frame.
    #[inline]
    fn write_pixels<P: Pixel>(&mut self, pixels: &[P]) -> Result<(), Self::Error> {
        self.write_wire_bytes(P::slice_as_bytes(pixels))
    }

    /// Sample `pattern` across `0..len` and stream each pixel straight into the
    /// sink without an intermediate pixel array.
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if `len` pixels do not fit in the frame.
    #[inline]
    fn write_pattern<P: Pixel>(
        &mut self,
        pattern: &impl Pattern,
        len: u8,
        phase: u8,
    ) -> Result<(), Self::Error> {
        for pos in 0..len {
            let color = pattern.sample(PixelContext { pos, len, phase });
            self.push(P::from_color(color))?;
        }
        Ok(())
    }

    /// Stream a composable [`PixelSource`] (slice, [`SolidPixels`],
    /// [`ReversedPixels`], or a tuple of sources) into the sink.
    ///
    /// # Errors
    ///
    /// Returns [`Self::Error`] if the source exceeds the frame capacity.
    #[inline]
    fn write_source(&mut self, source: &impl PixelSource) -> Result<(), Self::Error>
    where
        Self: Sized,
    {
        source.write_to(self)
    }
}

/// Composable, replayable source of wire-order pixels with a known byte length.
///
/// Implemented for `&[P]`, `[P; N]`, [`SolidPixels`], [`ReversedPixels`], and
/// tuples `(A, B)` / `(A, B, C)` so daisy-chained strips with mixed RGB/RGBW
/// layouts compose without intermediate copies.
pub trait PixelSource {
    /// Total number of wire bytes this source will emit.
    fn byte_len(&self) -> usize;

    /// Stream all wire bytes into `sink`.
    ///
    /// # Errors
    ///
    /// Propagates any error returned by `sink`.
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error>;
}

impl<P: Pixel> PixelSource for [P] {
    #[inline]
    fn byte_len(&self) -> usize {
        size_of_val(self)
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        sink.write_pixels(self)
    }
}

impl<P: Pixel, const N: usize> PixelSource for [P; N] {
    #[inline]
    fn byte_len(&self) -> usize {
        N.saturating_mul(P::CHANNELS)
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        sink.write_pixels(self)
    }
}

impl<T: PixelSource + ?Sized> PixelSource for &T {
    #[inline]
    fn byte_len(&self) -> usize {
        (**self).byte_len()
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        (**self).write_to(sink)
    }
}

/// Repeat one pixel `count` times without allocating an array.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SolidPixels<P: Pixel> {
    /// Pixel color to emit.
    pub color: P,
    /// Number of LEDs to fill.
    pub count: usize,
}

impl<P: Pixel> SolidPixels<P> {
    /// Create a solid-color run of `count` pixels.
    #[inline]
    #[must_use]
    pub const fn new(color: P, count: usize) -> Self {
        Self { color, count }
    }
}

impl<P: Pixel> PixelSource for SolidPixels<P> {
    #[inline]
    fn byte_len(&self) -> usize {
        self.count.saturating_mul(P::CHANNELS)
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        for _ in 0..self.count {
            sink.push(self.color)?;
        }
        Ok(())
    }
}

/// Emit a pixel slice in reverse physical order without copying it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReversedPixels<'a, P: Pixel>(pub &'a [P]);

impl<P: Pixel> PixelSource for ReversedPixels<'_, P> {
    #[inline]
    fn byte_len(&self) -> usize {
        size_of_val(self.0)
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        for &pixel in self.0.iter().rev() {
            sink.push(pixel)?;
        }
        Ok(())
    }
}

impl<A: PixelSource, B: PixelSource> PixelSource for (A, B) {
    #[inline]
    fn byte_len(&self) -> usize {
        self.0.byte_len().saturating_add(self.1.byte_len())
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        self.0.write_to(sink)?;
        self.1.write_to(sink)
    }
}

impl<A: PixelSource, B: PixelSource, C: PixelSource> PixelSource for (A, B, C) {
    #[inline]
    fn byte_len(&self) -> usize {
        self.0
            .byte_len()
            .saturating_add(self.1.byte_len())
            .saturating_add(self.2.byte_len())
    }

    #[inline]
    fn write_to<S: PixelSink>(&self, sink: &mut S) -> Result<(), S::Error> {
        self.0.write_to(sink)?;
        self.1.write_to(sink)?;
        self.2.write_to(sink)
    }
}
