//! STM32 WS2812 pad routes, output drive selection, and exclusive GPIO/timer
//! peripheral leasing.

#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::{AtomicU8, Ordering};

use crate::GpioError;
use crate::gpio::PadLease;

use super::dma::Ws2812Error;

/// A pad that [`Ws2812Strip`](super::Ws2812Strip) can drive.
///
/// The hardware driver needs a pad that is wired inside the chip to a suitable
/// timer and DMA stream, which is why only certain pads work. For others, use
/// [`Ws2812Bitbang`](super::Ws2812Bitbang).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputPin {
    /// Pad `PB6`, the servo/PPM pin on many VESCs.
    ///
    /// Uses TIM4 channel 1 and DMA1 stream 0, channel 2.
    B6,
    /// Pad `PB7`.
    ///
    /// Uses TIM4 channel 2 and DMA1 stream 3, channel 2.
    B7,
    /// Pad `PC6`.
    ///
    /// Uses TIM3 channel 1 and DMA1 stream 4, channel 5. The official VESC
    /// package library does not define this mapping.
    C6,
    /// Pad `PC7`.
    ///
    /// Uses TIM3 channel 2 and DMA1 stream 5, channel 5. The official VESC
    /// package library does not define this mapping.
    C7,
    /// Another supported pad, checked by [`CustomOutputPin::for_stm32f4_af2`].
    Custom(CustomOutputPin),
}

/// The port half of an STM32 pad name: the `B` in `PB6`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum GpioPort {
    /// GPIOA.
    A = 0,
    /// GPIOB.
    B = 1,
    /// GPIOC.
    C = 2,
    /// GPIOD.
    D = 3,
}

/// A timer output that can produce WS2812 pulses.
///
/// The STM32F405 datasheet lists which timer channels reach each pad, in the
/// alternate function table under AF2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimerChannel {
    /// TIM3 channel 1.
    Tim3Ch1,
    /// TIM3 channel 2.
    Tim3Ch2,
    /// TIM3 channel 3.
    Tim3Ch3,
    /// TIM3 channel 4.
    Tim3Ch4,
    /// TIM4 channel 1.
    Tim4Ch1,
    /// TIM4 channel 2.
    Tim4Ch2,
    /// TIM4 channel 3.
    Tim4Ch3,
}

/// A pad beyond the named [`OutputPin`] variants, checked to have a working
/// timer and DMA route.
///
/// # Examples
///
/// The check is a `const fn`, so an unsupported pad can fail the build:
///
/// ```
/// use vescpkg_rs::leds::{CustomOutputPin, GpioPort, OutputPin, TimerChannel};
///
/// const LED_PIN: OutputPin =
///     match CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4) {
///         Some(pin) => OutputPin::Custom(pin),
///         None => panic!("PC9 has no usable timer route"),
///     };
/// # let _ = LED_PIN;
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CustomOutputPin(pub(crate) CompactPinHardware);

impl CustomOutputPin {
    /// Look up the route for a pad and timer channel, or return `None` if the
    /// chip has none.
    ///
    /// | Pads | Timer channel |
    /// | --- | --- |
    /// | `PA6`, `PB4`, `PC6` | [`TimerChannel::Tim3Ch1`] |
    /// | `PA7`, `PB5`, `PC7` | [`TimerChannel::Tim3Ch2`] |
    /// | `PB1`, `PC9` | [`TimerChannel::Tim3Ch4`] |
    /// | `PB6`, `PD12` | [`TimerChannel::Tim4Ch1`] |
    /// | `PB7`, `PD13` | [`TimerChannel::Tim4Ch2`] |
    ///
    /// Channel 3 of either timer is not supported, because both need DMA1
    /// stream 7.
    ///
    /// This only checks the chip. Whether your board connects the pad to the
    /// LEDs, and leaves it free for them, is up to you to confirm. The pad's port
    /// must also be clocked, which the VESC firmware does at startup.
    #[must_use]
    pub const fn for_stm32f4_af2(port: GpioPort, pin: u8, timer: TimerChannel) -> Option<Self> {
        use GpioPort::{A, B, C, D};
        use TimerChannel::{Tim3Ch1, Tim3Ch2, Tim3Ch4, Tim4Ch1, Tim4Ch2};

        // DS8626, alternate function mapping. TimerDma holds the RM0090 routes.
        let route = match (port, pin, timer) {
            (A | C, 6, Tim3Ch1) | (B, 4, Tim3Ch1) => TimerDma::TIM3_CH1,
            (A | C, 7, Tim3Ch2) | (B, 5, Tim3Ch2) => TimerDma::TIM3_CH2,
            (B, 1, Tim3Ch4) | (C, 9, Tim3Ch4) => TimerDma::TIM3_CH4,
            (B, 6, Tim4Ch1) | (D, 12, Tim4Ch1) => TimerDma::TIM4_CH1,
            (B, 7, Tim4Ch2) | (D, 13, Tim4Ch2) => TimerDma::TIM4_CH2,
            _ => return None,
        };
        Some(Self(CompactPinHardware::new(port, pin, route)))
    }
}

/// How the pad drives the data wire.
///
/// This depends on how the board is wired. Choose
/// [`PushPull`](Self::PushPull) unless there is a pull-up resistor on the data
/// line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputDrive {
    /// The pad only pulls the wire low. An external resistor pulls it high.
    ///
    /// With a pull-up to 5 V this gives 5 V data from a 3.3 V chip, provided the
    /// pad is 5 V-tolerant. Without a pull-up the LEDs receive nothing.
    OpenDrain,
    /// The pad drives the wire both high, to 3.3 V, and low.
    PushPull,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CompactPinHardware {
    pub(crate) gpio_pin: u8,
    pub(crate) timer: TimerDma,
}

impl CompactPinHardware {
    pub(crate) const fn new(port: GpioPort, pin: u8, timer: TimerDma) -> Self {
        // High nibble selects the GPIO port, low nibble selects its pad.
        Self {
            gpio_pin: ((port as u8) << 4) | pin,
            timer,
        }
    }

    /// Return the GPIO port's register base address.
    pub(crate) const fn gpio_base(self) -> usize {
        0x4002_0000 + (self.gpio_pin >> 4) as usize * 0x400
    }

    /// Return the pad number within its GPIO port.
    pub(crate) const fn pad(self) -> u32 {
        (self.gpio_pin & 0x0f) as u32
    }

    pub(crate) const fn for_pin(pin: OutputPin) -> Self {
        match pin {
            OutputPin::B6 => Self::new(GpioPort::B, 6, TimerDma::TIM4_CH1),
            OutputPin::B7 => Self::new(GpioPort::B, 7, TimerDma::TIM4_CH2),
            OutputPin::C6 => Self::new(GpioPort::C, 6, TimerDma::TIM3_CH1),
            OutputPin::C7 => Self::new(GpioPort::C, 7, TimerDma::TIM3_CH2),
            OutputPin::Custom(CustomOutputPin(hw)) => hw,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct TimerDma {
    pub(crate) and_channel: u8,
    pub(crate) dma_stream_offset: u8,
    pub(crate) dma_flag_shift: u8,
}

impl TimerDma {
    const TIM4_CH1: Self = Self::new(0x80, 0, 0);
    const TIM4_CH2: Self = Self::new(0x81, 3, 22);
    const TIM3_CH1: Self = Self::new(0, 4, 0);
    const TIM3_CH2: Self = Self::new(1, 5, 6);
    const TIM3_CH4: Self = Self::new(3, 2, 16);

    const fn new(and_channel: u8, dma_stream: u8, dma_flag_shift: u8) -> Self {
        Self {
            and_channel,
            dma_stream_offset: 0x10 + dma_stream * 0x18,
            dma_flag_shift,
        }
    }

    pub(crate) const fn is_tim4(self) -> bool {
        self.and_channel & 0x80 != 0
    }
}

#[cfg(not(target_arch = "arm"))]
static WS2812_LEASES: AtomicU8 = AtomicU8::new(0);

#[cfg(not(target_arch = "arm"))]
pub(crate) fn reset_host_leases() {
    WS2812_LEASES.store(0, Ordering::Release);
}

#[cfg(target_arch = "arm")]
type TimerLeaseBits = crate::runtime::CallbackFlags;
#[cfg(not(target_arch = "arm"))]
type TimerLeaseBits = AtomicU8;

/// Exclusive claim on TIM3 or TIM4, released on drop.
struct TimerLease {
    bits: &'static TimerLeaseBits,
    mask: u8,
}

impl TimerLease {
    fn try_claim(hardware: CompactPinHardware) -> Result<Self, Ws2812Error> {
        #[cfg(target_arch = "arm")]
        let bits =
            crate::runtime::current_callback_flags().ok_or(Ws2812Error::RuntimeUnavailable)?;
        #[cfg(not(target_arch = "arm"))]
        let bits = &WS2812_LEASES;

        // Setup and teardown reset the whole timer, so its channels share a bit.
        let mask = if hardware.timer.is_tim4() {
            1 << 0
        } else {
            1 << 1
        };

        #[cfg(target_arch = "arm")]
        let claimed = bits.try_claim_ws2812(mask);
        #[cfg(not(target_arch = "arm"))]
        let claimed = bits.fetch_or(mask, Ordering::AcqRel) & mask == 0;

        // Build the guard only after claiming, or its `Drop` would release a lease
        // that belongs to another strip.
        if claimed {
            Ok(Self { bits, mask })
        } else {
            Err(Ws2812Error::PeripheralBusy)
        }
    }
}

impl Drop for TimerLease {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        self.bits.release_ws2812(self.mask);
        #[cfg(not(target_arch = "arm"))]
        self.bits.fetch_and(!self.mask, Ordering::Release);
    }
}

/// Exclusive claim on everything a DMA strip drives, released on drop.
pub(super) struct HardwareLease {
    _timer: TimerLease,
    _pad: PadLease,
}

impl HardwareLease {
    pub(super) fn try_claim(pin: OutputPin) -> Result<Self, Ws2812Error> {
        let hardware = CompactPinHardware::for_pin(pin);
        Ok(Self {
            _timer: TimerLease::try_claim(hardware)?,
            _pad: PadLease::try_claim(hardware.gpio_base(), hardware.pad()).map_err(|error| {
                match error {
                    GpioError::Unavailable => Ws2812Error::RuntimeUnavailable,
                    _ => Ws2812Error::PeripheralBusy,
                }
            })?,
        })
    }
}
