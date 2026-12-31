/// A pad that [`Ws2812Strip`](super::Ws2812Strip) can drive.
///
/// Each pad needs a supported timer channel and DMA stream. See
/// [`CustomOutputPin::for_stm32f4_af2`] for the complete routing table.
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
/// use vesc_leds::stm32f4::{CustomOutputPin, GpioPort, OutputPin, TimerChannel};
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

impl OutputPin {
    /// The GPIO port address and pad number to claim before enabling the timer.
    #[must_use]
    pub const fn pad(self) -> (usize, u32) {
        let route = CompactPinHardware::for_pin(self);
        (route.gpio_base(), route.pad())
    }

    /// True for TIM4, false for TIM3. All channels on one timer share its reset.
    #[must_use]
    pub const fn uses_tim4(self) -> bool {
        CompactPinHardware::for_pin(self).timer.is_tim4()
    }
}
#[cfg(any(test, target_arch = "arm"))]
pub(crate) const DMA1_BASE: usize = 0x4002_6000;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCMR1: usize = 0x18;
#[cfg(any(test, target_arch = "arm"))]
pub(crate) const TIM_CCR1: usize = 0x34;
#[cfg(test)]
pub(crate) const TIM_CCR2: usize = 0x38;
#[cfg(test)]
pub(crate) const TIM_CCR4: usize = 0x40;
#[cfg(target_arch = "arm")]
pub(super) const TIM_PERIOD: u32 = 104;
/// Expand a pin's compact route into the full register map.
#[cfg(any(test, target_arch = "arm"))]
#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn stream_for<L: super::Lease>(pin: OutputPin) -> super::Stm32F4CircularDmaPwm<L> {
    let hardware = CompactPinHardware::for_pin(pin);
    let is_tim4 = hardware.timer.is_tim4();
    let channel = hardware.timer.and_channel & 0x03;
    super::Stm32F4CircularDmaPwm::new(super::Stm32F4CircularDmaPwmConfig {
        gpio: hardware.gpio_base(),
        gpio_pin: hardware.pad(),
        timer: 0x4000_0400 + (usize::from(is_tim4) << 10),
        timer_ccr: TIM_CCR1 + (usize::from(channel) << 2),
        timer_ccmr: TIM_CCMR1 + (usize::from(channel & 2) << 1),
        timer_ccmr_shift: u32::from(channel & 1) << 3,
        timer_ccer_shift: u32::from(channel) << 2,
        timer_dma_source: 0x0200 << channel,
        rcc_apb1_peripheral: 0x0000_0002 << u32::from(is_tim4),
        dma_stream: DMA1_BASE + usize::from(hardware.timer.dma_stream_offset),
        dma_channel: if is_tim4 { 0x0400_0000 } else { 0x0a00_0000 },
        dma_flag_shift: u32::from(hardware.timer.dma_flag_shift),
    })
}
