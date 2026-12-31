//! LED pixels, patterns and rendering work without allocation.
//! Enable `alloc` for STM32F4 timer/DMA output. On device, install a DMA-capable
//! allocator or use the SDK's `global-allocator` feature.
#![cfg_attr(feature = "alloc", doc = include_str!("leds/dma.md"))]
#![cfg_attr(
    not(feature = "alloc"),
    doc = "
The STM32 driver is unavailable without allocation.
```compile_fail
use vescpkg_rs::leds::Ws2812Strip;
```
"
)]

#[cfg(feature = "alloc")]
pub mod dma;
#[cfg(feature = "alloc")]
pub(crate) mod pin;

#[cfg(feature = "alloc")]
pub use dma::{
    CustomOutputPin, FrameWriter, GpioPort, OutputDrive, OutputPin, TimerChannel, Ws2812Error,
    Ws2812Strip,
};
pub use vesc_leds::{
    Add, Blend, Breathe, BufferError, Buffered, Canvas, Color, EddyCurrent, Footpads, Gamma, Gauge,
    Gradient, Grb, Grbw, Interference, LedStrip, Masked, Mirrored, Pattern, Pixel, PixelContext,
    PixelSink, PixelSource, Rainbow, Reversed, ReversedPixels, Rgb, Rgbw, Scaled, Solid,
    SolidPixels, Strobe, Temper, Trail, Wave, Weld, Wrgb, Ws2812, pulse_half, pulses_for_leds,
    scale_pct_to_u8, tri_wave,
};

#[cfg(all(test, feature = "alloc"))]
mod tests;
