//! Integer-only WS2812 pixel types, declarative 1D patterns,
//! and progressive strip traits shared across VESC STM32 packages and
//! Cortex-M0 lighting controllers (such as `ferrous-wheel-lcm`).
//!
//! # Architecture
//!
//! 1. **[`pixel`] — Wire-order colors & SWAR packed-`u32` math:** [`Grb`],
//!    [`Rgb`], [`Grbw`], [`Rgbw`], and [`Wrgb`] store channels in exact wire
//!    order so transmitting a slice needs no runtime byte-swapping. [`Color`]
//!    and every [`Pixel`] type support exact half-up `round(c * s / 255)`
//!    scaling and blending across all four channels in parallel using pure
//!    integer SWAR arithmetic (no floats, no software division on Cortex-M0).
//! 2. **[`pattern`] — Declarative 1D shaders:** implement [`Pattern`] or compose
//!    built-in primitives ([`Solid`], [`Gauge`], [`Footpads`], [`Gradient`],
//!    [`Breathe`], [`Rainbow`], [`Wave`], [`Trail`], [`Strobe`], [`Temper`],
//!    [`Interference`], [`EddyCurrent`], [`Weld`]) with zero-cost combinators
//!    (`.brightness()`, `.over()`, `.add()`, `.reversed()`, `.mirrored()`,
//!    `.mask()`, `.gamma()`).
//! 3. **[`strip`] — Progressive hardware traits:** [`LedStrip`] is the
//!    base for bitbang and DMA. [`Ws2812`] draws patterns and [`PixelSource`]s
//!    directly into DMA pulses or a borrowed byte buffer.
//!
//! # Drivers
//!
//! Pixels, patterns and HK32 GPIO output need no allocator. Enable both
//! `stm32f4` and `alloc` for timer/DMA output on STM32F4. The global allocator
//! must return DMA1-accessible memory.
//!
//! # Quick example
//!
//! ```
//! use vesc_leds::{Color, Footpads, Gauge, Grb, Pattern};
//!
//! let bar = Gauge::from_percent(75, 10, Color::GREEN).brightness(51);
//! let scene = Footpads::new(255, 0, Color::CYAN).over(bar, 255);
//!
//! let mut frame = [Grb::OFF; 10];
//! scene.render_into(&mut frame, 0);
//! assert_ne!(frame[0], Grb::OFF);
//! ```

#![no_std]
#![forbid(unused_extern_crates)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::missing_safety_doc, clippy::undocumented_unsafe_blocks)]
#![cfg_attr(
    not(test),
    deny(
        clippy::panic,
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::indexing_slicing
    )
)]

#[cfg(any(
    test,
    all(feature = "hk32f030m", target_arch = "arm", target_os = "none")
))]
pub use ws2812::hk32f030m;
pub mod pattern;
pub mod pixel;
pub mod strip;
pub mod ws2812;

#[cfg(all(feature = "stm32f4", feature = "alloc"))]
pub use ws2812::stm32f4;

pub use ws2812::{BufferError, Buffered, Ws2812};

pub use pattern::{
    Add, Blend, Breathe, Canvas, EddyCurrent, Footpads, Gamma, Gauge, Gradient, Interference,
    Masked, Mirrored, Pattern, PixelContext, Rainbow, Reversed, Scaled, Solid, Strobe, Temper,
    Trail, Wave, Weld, pulse_half, scale_pct_to_u8, tri_wave,
};
pub use pixel::{Color, Grb, Grbw, Pixel, Rgb, Rgbw, Wrgb, pulses_for_leds};
pub use strip::{LedStrip, PixelSink, PixelSource, ReversedPixels, SolidPixels};
