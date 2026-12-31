//! Construct whole WS2812 frames in the storage each output uses.
//!
//! A DMA strip encodes pixels straight into timer pulses. A bitbang strip
//! borrows a byte buffer so rendering finishes before the first timed pulse.
//! The same renderer works in either mode.
//!
//! ```
//! use vesc_leds::{Color, Gauge, Grb, LedStrip, Ws2812};
//!
//! fn status<S: Ws2812>(bar: &mut S) -> Result<(), S::Error> {
//!     bar.write_pattern::<Grb>(&Gauge::new(5, Color::GREEN), 10, 0)
//! }
//!
//! // A DMA strip can call status directly. A byte-oriented driver needs
//! // three bytes per GRB pixel. The caller owns and can reuse this storage.
//! fn bitbang<S: LedStrip>(strip: &mut S) -> Result<(), vesc_leds::BufferError<S::Error>> {
//!     status(&mut strip.buffered(&mut [0; 30]))
//! }
//! ```

#![cfg_attr(
    not(feature = "alloc"),
    doc = "
The STM32F4 driver requires allocation even when `stm32f4` is selected.
```compile_fail
use vesc_leds::ws2812::stm32f4::Ws2812Strip;
```
"
)]

/// HK32F030M timed GPIO output at 32 MHz with two flash wait states.
#[cfg(any(
    test,
    all(feature = "hk32f030m", target_arch = "arm", target_os = "none")
))]
pub mod hk32f030m;

#[cfg(all(feature = "stm32f4", feature = "alloc"))]
pub mod stm32f4;

use core::marker::PhantomData;

use crate::{LedStrip, Pattern, Pixel, PixelSink, PixelSource};

/// A strip that can assemble a frame incrementally before transmitting it.
///
/// The concrete type selects the storage and transport at compile time.
/// Use [`LedStrip::write`] for pixels already in wire order.
pub trait Ws2812: LedStrip {
    /// Destination borrowed for one draw, such as DMA pulses or wire bytes.
    type Writer<'a>: PixelSink<Error = Self::Error>;

    /// Build one frame, filling unwritten bytes with zero (off). A zero-byte
    /// draw skips both the callback and transmission.
    ///
    /// # Errors
    ///
    /// Propagates preparation, drawing and transmission failures. Returning
    /// an error from `draw` prevents submission of the incomplete frame.
    fn draw(
        &mut self,
        byte_count: usize,
        draw: impl FnOnce(&mut Self::Writer<'_>) -> Result<(), Self::Error>,
    ) -> Result<(), Self::Error>;

    /// Sample a pattern once per pixel in wire format `P`.
    ///
    /// # Errors
    ///
    /// Returns any error from [`Self::draw`].
    fn write_pattern<P: Pixel>(
        &mut self,
        pattern: &impl Pattern,
        len: u8,
        phase: u8,
    ) -> Result<(), Self::Error> {
        self.draw(usize::from(len) * P::CHANNELS, |out| {
            out.write_pattern::<P>(pattern, len, phase)
        })
    }

    /// Send a single frame, including mixed RGB and RGBW sources.
    ///
    /// # Errors
    ///
    /// Returns any error from [`Self::draw`].
    fn write_source(&mut self, source: &impl PixelSource) -> Result<(), Self::Error> {
        self.draw(source.byte_len(), |out| out.write_source(source))
    }
}

/// Failure while building or sending a buffered frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufferError<E> {
    /// The requested frame exceeds the scratch buffer or a write exceeds the frame.
    TooManyBytes,
    /// The underlying strip failed to transmit the frame.
    Output(E),
}

impl<E: core::fmt::Display> core::fmt::Display for BufferError<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::TooManyBytes => f.write_str("WS2812 frame exceeds available space"),
            Self::Output(error) => error.fmt(f),
        }
    }
}

impl<E: core::error::Error + 'static> core::error::Error for BufferError<E> {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Output(error) => Some(error),
            Self::TooManyBytes => None,
        }
    }
}

/// A [`LedStrip`] with caller-owned storage for [`Ws2812::draw`].
///
/// Construct with [`LedStrip::buffered`]. Direct byte and pixel writes
/// bypass the scratch buffer and retain the strip's original size limits.
pub struct Buffered<'a, S> {
    pub(crate) strip: &'a mut S,
    pub(crate) scratch: &'a mut [u8],
}

impl<S: LedStrip> LedStrip for Buffered<'_, S> {
    type Error = BufferError<S::Error>;

    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
        self.strip.write_bytes(bytes).map_err(BufferError::Output)
    }
}

impl<S: LedStrip> Ws2812 for Buffered<'_, S> {
    type Writer<'a> = WireWriter<'a, S::Error>;

    fn draw(
        &mut self,
        byte_count: usize,
        draw: impl FnOnce(&mut Self::Writer<'_>) -> Result<(), Self::Error>,
    ) -> Result<(), Self::Error> {
        if byte_count == 0 {
            return Ok(());
        }
        let bytes = self
            .scratch
            .get_mut(..byte_count)
            .ok_or(BufferError::TooManyBytes)?;
        let mut writer = WireWriter {
            remaining: bytes,
            output: PhantomData,
        };
        draw(&mut writer)?;
        writer.remaining.fill(0);
        self.strip.write_bytes(bytes).map_err(BufferError::Output)
    }
}

/// Wire-order destination borrowed by a [`Buffered`] strip during a draw.
pub struct WireWriter<'a, E> {
    remaining: &'a mut [u8],
    output: PhantomData<fn() -> E>,
}

impl<E> PixelSink for WireWriter<'_, E> {
    type Error = BufferError<E>;

    fn write_wire_bytes(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
        let dst = self
            .remaining
            .split_off_mut(..bytes.len())
            .ok_or(BufferError::TooManyBytes)?;
        dst.copy_from_slice(bytes);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Grb, SolidPixels};

    #[derive(Default)]
    struct Output(usize);

    impl LedStrip for Output {
        type Error = &'static str;
        fn write_bytes(&mut self, _: &[u8]) -> Result<(), Self::Error> {
            self.0 += 1;
            Err("offline")
        }
    }

    #[test]
    fn empty_and_rejected_frames_never_reach_the_strip() {
        let mut output = Output::default();
        let mut scratch = [0; 6];
        let mut strip = output.buffered(&mut scratch);
        assert_eq!(strip.draw(0, |_| panic!("empty")), Ok(()));
        assert_eq!(
            strip.draw(7, |_| panic!("too large")),
            Err(BufferError::TooManyBytes)
        );
        assert_eq!(
            strip.draw(5, |out| {
                out.push(Grb::RED)?;
                out.push(Grb::GREEN)
            }),
            Err(BufferError::TooManyBytes)
        );
        assert_eq!(
            strip.write_source(&SolidPixels::new(Grb::BLUE, usize::MAX)),
            Err(BufferError::TooManyBytes)
        );
        assert_eq!(output.0, 0);
    }

    #[test]
    fn exact_fit_preserves_the_transport_error() {
        let mut output = Output::default();
        let mut scratch = [0; 3];
        assert_eq!(
            output.buffered(&mut scratch).write_source(&[Grb::RED]),
            Err(BufferError::Output("offline"))
        );
        assert_eq!(scratch, [0, 255, 0]);
        assert_eq!(output.0, 1);
    }
}
