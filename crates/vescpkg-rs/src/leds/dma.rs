//! VESC bindings for the STM32F4 driver. Enable the SDK's `alloc` feature.

pub use super::pin::HardwareLease;
pub use vesc_leds::stm32f4::{
    CustomOutputPin, FrameWriter, GpioPort, ONE_PULSE, OutputDrive, OutputPin, RESET_PULSE,
    TimerChannel, Ws2812Error, ZERO_PULSE, encode_byte, encode_bytes,
};

/// A timer/DMA strip using VESC firmware leases and pad configuration.
/// # Examples
///
/// Streaming a pattern from a worker without an intermediate pixel buffer:
///
/// ```
/// use core::time::Duration;
/// use vescpkg_rs::leds::{Grb, OutputDrive, OutputPin, Rainbow, Ws2812Strip};
/// use vescpkg_rs::{Firmware, FirmwareEffects, Worker};
///
/// struct RainbowBar {
///     strip: Ws2812Strip,
///     phase: u8,
/// }
///
/// impl Worker<()> for RainbowBar {
///     type Seed = ();
///
///     fn start(_: &(), (): (), _: &Firmware, _: &mut FirmwareEffects) -> Option<Self> {
///         let strip = Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull).ok()?;
///         Some(Self { strip, phase: 0 })
///     }
///
///     fn step(&mut self, _: &(), _: &Firmware, _: &mut FirmwareEffects) -> Option<Duration> {
///         let pattern = Rainbow::new(64, 25);
///         self.strip.write_pattern::<Grb>(&pattern, 10, self.phase).ok()?;
///         self.phase = self.phase.wrapping_add(3);
///         Some(Duration::from_millis(33))
///     }
/// }
/// ```
pub type Ws2812Strip = vesc_leds::stm32f4::Ws2812Strip<HardwareLease>;
