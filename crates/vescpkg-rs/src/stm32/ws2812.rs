//! Drive WS2812 addressable LED strips, also sold as NeoPixels.
//!
//! Each LED on a strip contains its own controller. You send one color per LED
//! down a single data wire, and every LED takes the first color it receives and
//! passes the rest along. This module offers two drivers for that wire. Both
//! take a slice of [`Rgb`] or [`Rgbw`] pixels, so you rarely need to think about
//! the signal itself.
//!
//! # Quick start
//!
//! Light the first two LEDs of a ten-LED strip on STM32 pad `PB6`:
//!
//! ```
//! use vescpkg_rs::stm32::ws2812::{
//!     OutputDrive, OutputPin, Rgb, Ws2812Error, Ws2812Strip, pulses_for_leds,
//! };
//!
//! type StatusBar = Ws2812Strip<{ pulses_for_leds::<Rgb>(10) }>;
//!
//! fn light_status_bar() -> Result<StatusBar, Ws2812Error> {
//!     let mut bar = StatusBar::try_open_full(OutputPin::B6, OutputDrive::PushPull)?;
//!     bar.write(&[Rgb::RED, Rgb::GREEN.scaled(64)])?;
//!     Ok(bar)
//! }
//! ```
//!
//! Keep the returned strip for as long as you want to update the LEDs. Dropping
//! it stops the driver and frees the pin.
//!
//! # Choosing a driver
//!
//! | | [`Ws2812Strip`] | [`Ws2812Bitbang`] |
//! | --- | --- | --- |
//! | Works on | `PB6`, `PB7`, `PC6`, `PC7` and the [`CustomOutputPin`] routes | Any [`DigitalPin`](crate::DigitalPin) |
//! | CPU cost of a write | Fills a buffer, then returns | Busy for the whole frame, about 30 µs per RGB LED |
//! | Heap memory | 48 bytes per RGB LED, 64 per RGBW LED | None |
//! | Interrupted mid-frame | Unaffected | May retry, or glitch on some LEDs |
//!
//! **If your LEDs are on one of the listed pads, use [`Ws2812Strip`].** It hands
//! the frame to two pieces of STM32 hardware: a timer that produces the pulses
//! and a DMA controller that feeds the timer from memory without the CPU.
//!
//! Use [`Ws2812Bitbang`] when no such pad is free. "Bitbang" means the CPU
//! switches the pin itself, in software.
//!
//! `PB6` is port B, pad 6, in STM32 terms. The same pad often has a second name
//! printed on the board or used by the firmware. On many VESCs, for example,
//! `PB6` is the servo/PPM pin, [`DigitalPin::PPM`](crate::DigitalPin::PPM).
//!
//! # One owner per pin
//!
//! Opening a strip takes exclusive ownership of its pad. While it is open, a
//! second strip on the pad, or a GPIO handle for any board pin wired to it,
//! fails with a "busy" error instead of fighting over the wire. The pad is
//! freed when the strip is dropped.
//!
//! [`Ws2812Strip`] also owns its timer. `PB6` and `PB7` share TIM4, while `PC6`
//! and `PC7` share TIM3, so only one strip per timer can be open.
//!
//! These claims cover code that uses this SDK. They cannot see the VESC firmware
//! itself, so make sure the pin is not also assigned a job in VESC Tool.
//!
//! # Wiring
//!
//! - Connect the strip's ground to the VESC's ground, even when the strip has
//!   its own power supply.
//! - Connect the data pin to the end of the strip marked `DIN`. Data only
//!   travels one way.
//! - Budget up to about 60 mA per LED at full white. A small regulator on the
//!   controller cannot power a long strip.
//! - An STM32 pin outputs 3.3 V, and some 5 V strips do not reliably read that
//!   as high. A level shifter fixes this, as does [`OutputDrive::OpenDrain`]
//!   with an external pull-up resistor to 5 V on a 5 V-tolerant pad.
//!
//! # When to write
//!
//! Call the drivers from a [`Worker`](crate::Worker), not from a callback that
//! has to return quickly. LEDs hold their last color on their own, so you only
//! need to write when something changes.
//!
//! LEDs show a new frame once the wire has been low for a while, which is called
//! the latch or reset time. Early WS2812s need only a few microseconds. Newer
//! WS2812Bs need up to about 300 µs.
//!
//! [`Ws2812Strip::write`] returns while the frame is still being sent, and
//! writing again too early cuts that frame short. Leave at least 30 µs per RGB
//! LED plus 300 µs between writes. For 50 LEDs that is 1.8 ms, so any ordinary
//! animation rate is fine.
//!
//! # Troubleshooting
//!
//! | Symptom | Likely cause |
//! | --- | --- |
//! | Red and green are swapped | The strip expects RGB order. Use [`ColorOrder::Rgb`]. |
//! | Colors drift along the strip in a repeating pattern | [`Rgb`] sent to an RGBW strip, or the reverse. |
//! | Nothing lights up | `DIN` and `DOUT` swapped, no common ground, or [`OutputDrive::OpenDrain`] without a pull-up. |
//! | Random flicker or wrong first LED | 3.3 V data into a 5 V strip, or writes too close together. |
//! | LEDs stay lit after the package stops | Expected. Write [`Rgb::OFF`] before dropping the strip. |
//!
//! # Lower-level access
//!
//! [`Ws2812Strip::paint`] lets you fill the timer pulses directly, and
//! [`Ws2812Bitbang::write_bytes`] sends bytes exactly as given, which also
//! covers LEDs with an unusual channel order. The `unsafe` functions `setup`,
//! `quiesce`, `restart` and `teardown`, available on ARM targets, are for
//! drivers that manage pins and buffers themselves.

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
use core::sync::atomic::{AtomicBool, AtomicUsize};
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::{AtomicU8, Ordering};

use crate::GpioError;
use crate::gpio::PadLease;

#[path = "ws2812_bitbang.rs"]
mod bitbang;
#[path = "ws2812_pixel.rs"]
mod pixel;
pub use bitbang::{
    DEFAULT_MAX_RETRIES as BITBANG_DEFAULT_MAX_RETRIES, Ws2812Bitbang, Ws2812BitbangError,
    Ws2812BitbangTiming,
};
#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) use bitbang::{
    host_copy_last_frame as host_bitbang_copy_last_frame,
    host_frame_count as host_bitbang_frame_count,
    host_last_frame_len as host_bitbang_last_frame_len,
    host_retry_count as host_bitbang_retry_count,
    set_host_fail_cycle_counter as set_host_bitbang_fail_cycle_counter,
    set_host_fail_pin_resolve as set_host_bitbang_fail_pin_resolve,
    set_host_preempt_failures as set_host_bitbang_preempt_failures,
};
pub use pixel::{ColorOrder, Pixel, Rgb, Rgbw, pulses_for_leds};

/// A pad that [`Ws2812Strip`] can drive.
///
/// The hardware driver needs a pad that is wired inside the chip to a suitable
/// timer and DMA stream, which is why only certain pads work. For others, use
/// [`Ws2812Bitbang`].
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
/// use vescpkg_rs::stm32::ws2812::{CustomOutputPin, GpioPort, OutputPin, TimerChannel};
///
/// const LED_PIN: OutputPin =
///     match CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4) {
///         Some(pin) => OutputPin::Custom(pin),
///         None => panic!("PC9 has no usable timer route"),
///     };
/// # let _ = LED_PIN;
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CustomOutputPin(CompactPinHardware);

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

/// An error from [`Ws2812Strip`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Ws2812Error {
    /// The pulse count is below 2, above `MAX_PULSES`, or above 65,535, the
    /// most one DMA transfer can send.
    InvalidPulseCount,
    /// The pad or its STM32 timer is already in use: by another strip, or by a
    /// GPIO handle for a board pin that is wired to the same pad.
    PeripheralBusy,
    /// The package is not running, so there is nowhere to record pin ownership.
    RuntimeUnavailable,
    /// The firmware heap has no room for the pulse buffer, which takes two bytes
    /// per pulse.
    AllocationFailed,
    /// The timer or DMA stream could not be started. The DMA stream may be in
    /// use by the firmware.
    HardwareSetupFailed,
    /// The strip stopped after an earlier error. Close it and open a new one.
    NotOperational,
    /// DMA did not stop, or reported an error in the previous frame.
    QuiesceFailed,
    /// The closure passed to [`Ws2812Strip::paint`] returned `false`.
    EncodeFailed,
    /// DMA could not be started again with the new frame.
    RestartFailed,
    /// [`Ws2812Strip::write`] was given more pixels than the strip was opened for.
    /// Nothing was sent, and the strip is still usable.
    TooManyPixels,
}

impl_error!(Ws2812Error {
    InvalidPulseCount => "WS2812 pulse count must be between 2 and MAX_PULSES within u16::MAX",
    PeripheralBusy => "WS2812 output pin or shared STM32 timer is already owned",
    RuntimeUnavailable => "package runtime is unavailable for WS2812 peripheral leasing",
    AllocationFailed => "failed to allocate pinned WS2812 DMA pulse buffer",
    HardwareSetupFailed => "STM32 WS2812 timer/DMA setup failed",
    NotOperational => "WS2812 strip is not operational",
    QuiesceFailed => "STM32 WS2812 DMA quiesce failed",
    EncodeFailed => "WS2812 pulse encoder rejected the frame",
    RestartFailed => "STM32 WS2812 DMA restart failed",
    TooManyPixels => "pixel slice exceeds the strip buffer capacity",
});

/// Timer value for a `0` bit: high for 31 of 105 ticks at 84 MHz, about 370 ns.
pub const ZERO_PULSE: u16 = 31;
/// Timer value for a `1` bit: high for 72 of 105 ticks at 84 MHz, about 860 ns.
pub const ONE_PULSE: u16 = 72;
/// Timer value that ends a frame by holding the wire low.
pub const RESET_PULSE: u16 = 0;

/// Convert one byte to its eight timer pulses, most significant bit first.
///
/// Only needed with [`Ws2812Strip::paint`].
///
/// # Examples
///
/// ```
/// use vescpkg_rs::stm32::ws2812::{ONE_PULSE, ZERO_PULSE, encode_byte};
///
/// let pulses = encode_byte(0b1000_0001);
/// assert_eq!(pulses[0], ONE_PULSE);
/// assert_eq!(pulses[1], ZERO_PULSE);
/// assert_eq!(pulses[7], ONE_PULSE);
/// ```
#[must_use]
pub const fn encode_byte(byte: u8) -> [u16; 8] {
    const fn bit_pulse(byte: u8, bit: u8) -> u16 {
        if byte & bit == 0 {
            ZERO_PULSE
        } else {
            ONE_PULSE
        }
    }

    [
        bit_pulse(byte, 0x80),
        bit_pulse(byte, 0x40),
        bit_pulse(byte, 0x20),
        bit_pulse(byte, 0x10),
        bit_pulse(byte, 0x08),
        bit_pulse(byte, 0x04),
        bit_pulse(byte, 0x02),
        bit_pulse(byte, 0x01),
    ]
}

#[cfg(not(target_arch = "arm"))]
static WS2812_LEASES: AtomicU8 = AtomicU8::new(0);

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
mod host_mock {
    use core::sync::atomic::AtomicU64;

    use super::{
        AtomicBool, AtomicU8, AtomicUsize, CompactPinHardware, CustomOutputPin, Ordering,
        OutputDrive, OutputPin, TimerDma,
    };

    const NONE_TAG: u8 = u8::MAX;
    const CUSTOM_PIN_TAG: u8 = 4;

    pub(super) static FAIL_SETUP: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_QUIESCE: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_RESTART: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_TEARDOWN: AtomicBool = AtomicBool::new(false);
    pub(super) static SETUP_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static QUIESCE_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static RESTART_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static TEARDOWN_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static RETAINED_BUFFER_COUNT: AtomicUsize = AtomicUsize::new(0);
    static LAST_PIN: AtomicU64 = AtomicU64::new(u64::MAX);
    pub(super) static LAST_DRIVE: AtomicU8 = AtomicU8::new(NONE_TAG);
    pub(super) static LAST_PULSE_COUNT: AtomicUsize = AtomicUsize::new(0);

    const fn encode_pin(pin: OutputPin) -> u64 {
        match pin {
            OutputPin::B6 => 0,
            OutputPin::B7 => 1,
            OutputPin::C6 => 2,
            OutputPin::C7 => 3,
            OutputPin::Custom(CustomOutputPin(hw)) => u64::from_le_bytes([
                CUSTOM_PIN_TAG,
                hw.gpio_pin,
                hw.timer.and_channel,
                hw.timer.dma_stream_offset,
                hw.timer.dma_flag_shift,
                0,
                0,
                0,
            ]),
        }
    }

    const fn decode_pin(encoded: u64) -> Option<OutputPin> {
        match encoded.to_le_bytes() {
            [0, ..] => Some(OutputPin::B6),
            [1, ..] => Some(OutputPin::B7),
            [2, ..] => Some(OutputPin::C6),
            [3, ..] => Some(OutputPin::C7),
            [
                CUSTOM_PIN_TAG,
                gpio_pin,
                and_channel,
                dma_stream_offset,
                dma_flag_shift,
                ..,
            ] => Some(OutputPin::Custom(CustomOutputPin(CompactPinHardware {
                gpio_pin,
                timer: TimerDma {
                    and_channel,
                    dma_stream_offset,
                    dma_flag_shift,
                },
            }))),
            _ => None,
        }
    }

    const fn encode_drive(drive: OutputDrive) -> u8 {
        match drive {
            OutputDrive::OpenDrain => 0,
            OutputDrive::PushPull => 1,
        }
    }

    const fn decode_drive(tag: u8) -> Option<OutputDrive> {
        match tag {
            0 => Some(OutputDrive::OpenDrain),
            1 => Some(OutputDrive::PushPull),
            _ => None,
        }
    }

    pub(super) fn reset() {
        super::WS2812_LEASES.store(0, Ordering::Release);
        FAIL_SETUP.store(false, Ordering::Release);
        FAIL_QUIESCE.store(false, Ordering::Release);
        FAIL_RESTART.store(false, Ordering::Release);
        FAIL_TEARDOWN.store(false, Ordering::Release);
        SETUP_COUNT.store(0, Ordering::Release);
        QUIESCE_COUNT.store(0, Ordering::Release);
        RESTART_COUNT.store(0, Ordering::Release);
        TEARDOWN_COUNT.store(0, Ordering::Release);
        RETAINED_BUFFER_COUNT.store(0, Ordering::Release);
        LAST_PIN.store(u64::MAX, Ordering::Release);
        LAST_DRIVE.store(NONE_TAG, Ordering::Release);
        LAST_PULSE_COUNT.store(0, Ordering::Release);
    }

    pub(super) fn record_setup(pin: OutputPin, drive: OutputDrive, pulse_count: usize) -> bool {
        SETUP_COUNT.fetch_add(1, Ordering::AcqRel);
        LAST_PIN.store(encode_pin(pin), Ordering::Release);
        LAST_DRIVE.store(encode_drive(drive), Ordering::Release);
        LAST_PULSE_COUNT.store(pulse_count, Ordering::Release);
        !FAIL_SETUP.load(Ordering::Acquire)
    }

    pub(super) fn record_quiesce() -> bool {
        QUIESCE_COUNT.fetch_add(1, Ordering::AcqRel);
        !FAIL_QUIESCE.load(Ordering::Acquire)
    }

    pub(super) fn record_restart() -> bool {
        RESTART_COUNT.fetch_add(1, Ordering::AcqRel);
        !FAIL_RESTART.load(Ordering::Acquire)
    }

    pub(super) fn record_teardown() -> bool {
        TEARDOWN_COUNT.fetch_add(1, Ordering::AcqRel);
        !FAIL_TEARDOWN.load(Ordering::Acquire)
    }

    pub(super) fn record_retained_buffer() {
        RETAINED_BUFFER_COUNT.fetch_add(1, Ordering::AcqRel);
    }

    pub(super) fn last_setup() -> Option<(OutputPin, OutputDrive, usize)> {
        let pin = decode_pin(LAST_PIN.load(Ordering::Acquire))?;
        let drive = decode_drive(LAST_DRIVE.load(Ordering::Acquire))?;
        let pulses = LAST_PULSE_COUNT.load(Ordering::Acquire);
        Some((pin, drive, pulses))
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn reset_host_state() {
    host_mock::reset();
    bitbang::reset_host_state();
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_setup(fail: bool) {
    host_mock::FAIL_SETUP.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_quiesce(fail: bool) {
    host_mock::FAIL_QUIESCE.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_restart(fail: bool) {
    host_mock::FAIL_RESTART.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_teardown(fail: bool) {
    host_mock::FAIL_TEARDOWN.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_setup_count() -> usize {
    host_mock::SETUP_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_quiesce_count() -> usize {
    host_mock::QUIESCE_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_restart_count() -> usize {
    host_mock::RESTART_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_teardown_count() -> usize {
    host_mock::TEARDOWN_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_retained_buffer_count() -> usize {
    host_mock::RETAINED_BUFFER_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_last_setup() -> Option<(OutputPin, OutputDrive, usize)> {
    host_mock::last_setup()
}

const fn peripheral_lease_mask(pin: OutputPin) -> u8 {
    // Setup and teardown pulse the timer's RCC reset bit.
    if CompactPinHardware::for_pin(pin).timer.is_tim4() {
        1 << 0
    } else {
        1 << 1
    }
}

#[cfg(target_arch = "arm")]
#[derive(Clone, Copy)]
struct PeripheralLeases(&'static crate::runtime::CallbackFlags);

#[cfg(not(target_arch = "arm"))]
#[derive(Clone, Copy)]
struct PeripheralLeases(&'static AtomicU8);

#[cfg(target_arch = "arm")]
impl PeripheralLeases {
    fn try_claim(self, mask: u8) -> bool {
        self.0.try_claim_ws2812(mask)
    }

    fn release(self, mask: u8) {
        self.0.release_ws2812(mask);
    }
}

#[cfg(not(target_arch = "arm"))]
impl PeripheralLeases {
    fn try_claim(self, mask: u8) -> bool {
        let mut current = self.0.load(Ordering::Acquire);
        loop {
            if current & mask != 0 {
                return false;
            }
            match self.0.compare_exchange_weak(
                current,
                current | mask,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return true,
                Err(actual) => current = actual,
            }
        }
    }

    fn release(self, mask: u8) {
        self.0.fetch_and(!mask, Ordering::Release);
    }
}

#[cfg_attr(
    not(all(not(test), target_arch = "arm")),
    allow(
        clippy::unnecessary_wraps,
        reason = "ARM firmware returns Err(RuntimeUnavailable) when no runtime header is installed"
    )
)]
fn peripheral_leases() -> Result<PeripheralLeases, Ws2812Error> {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::runtime::current_callback_flags()
            .map(PeripheralLeases)
            .ok_or(Ws2812Error::RuntimeUnavailable)
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        Ok(PeripheralLeases(&WS2812_LEASES))
    }
}

fn claim_pad_lease(pin: OutputPin) -> Result<PadLease, Ws2812Error> {
    let hardware = CompactPinHardware::for_pin(pin);
    PadLease::try_claim(hardware.gpio_base(), hardware.pad()).map_err(|error| match error {
        GpioError::Unavailable => Ws2812Error::RuntimeUnavailable,
        _ => Ws2812Error::PeripheralBusy,
    })
}

fn claim_peripheral_lease(leases: PeripheralLeases, pin: OutputPin) -> Result<u8, Ws2812Error> {
    let mask = peripheral_lease_mask(pin);
    if leases.try_claim(mask) {
        Ok(mask)
    } else {
        Err(Ws2812Error::PeripheralBusy)
    }
}

fn release_peripheral_lease(leases: PeripheralLeases, mask: u8) {
    leases.release(mask);
}

unsafe fn hw_setup(pin: OutputPin, drive: OutputDrive, pulses: &mut [u16]) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) holds the exclusive peripheral lease
        // and keeps the pinned DMA half-word buffer live until quiesce or teardown.
        unsafe { setup(pin, drive, pulses) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        host_mock::record_setup(pin, drive, pulses.len())
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = (pin, drive, pulses);
        true
    }
}

unsafe fn hw_quiesce(pin: OutputPin) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) exclusively owns the live stream and
        // retains its pinned DMA buffer even if quiesce fails.
        unsafe { quiesce(pin) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = pin;
        host_mock::record_quiesce()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = pin;
        true
    }
}

unsafe fn hw_restart(pin: OutputPin, pulses: &[u16]) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) exclusively owns the quiesced stream
        // and keeps its pinned DMA buffer live and immutable until quiesce/teardown.
        unsafe { restart(pin, pulses) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = (pin, pulses);
        host_mock::record_restart()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = (pin, pulses);
        true
    }
}

unsafe fn hw_teardown(pin: OutputPin) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) exclusively owns the stream and
        // retains the DMA source buffer and lease when teardown returns `false`.
        unsafe { teardown(pin) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = pin;
        host_mock::record_teardown()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = pin;
        true
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StripState {
    Running,
    Quiesced,
    Faulted,
    Closed,
}

/// A WS2812 strip driven by a timer and DMA.
///
/// See the [module documentation](self) for wiring and for help choosing
/// between this and [`Ws2812Bitbang`].
///
/// # Size
///
/// `MAX_PULSES` is the most pulses this type can hold: one per bit, plus one to
/// end the frame. Work it out with [`pulses_for_leds`]. If you are new to Rust,
/// this is a const generic, much like a non-type template parameter in C++. The
/// size is part of the type, so a type alias keeps the rest of the code tidy.
///
/// On the controller the pulses live on the firmware heap, at two bytes each, so
/// moving a `Ws2812Strip` is cheap and safe while a frame is being sent.
///
/// # Closing
///
/// Dropping the strip stops the hardware and frees the pin, like a C++
/// destructor. The LEDs keep their last color, so write [`Rgb::OFF`] first if
/// they should go dark, and give that frame time to finish.
///
/// If the hardware refuses to stop, dropping the strip leaks its memory and
/// keeps the pin claimed until the package stops. That is deliberate, because
/// DMA might still be reading the memory. Call [`close`](Self::close) if you
/// want to find out and retry.
///
/// # Examples
///
/// Updating from a worker:
///
/// ```
/// use core::time::Duration;
/// use vescpkg_rs::stm32::ws2812::{
///     OutputDrive, OutputPin, Rgb, Ws2812Strip, pulses_for_leds,
/// };
/// use vescpkg_rs::{Firmware, FirmwareEffects, Worker};
///
/// const LEDS: usize = 10;
/// type Strip = Ws2812Strip<{ pulses_for_leds::<Rgb>(LEDS) }>;
///
/// struct Chaser {
///     strip: Strip,
///     lit: usize,
/// }
///
/// impl Worker<()> for Chaser {
///     type Seed = ();
///
///     fn start(_: &(), (): (), _: &Firmware, _: &mut FirmwareEffects) -> Option<Self> {
///         let strip = Strip::try_open_full(OutputPin::B6, OutputDrive::PushPull).ok()?;
///         Some(Self { strip, lit: 0 })
///     }
///
///     fn step(&mut self, _: &(), _: &Firmware, _: &mut FirmwareEffects) -> Option<Duration> {
///         let mut pixels = [Rgb::OFF; LEDS];
///         if let Some(pixel) = pixels.get_mut(self.lit) {
///             *pixel = Rgb::BLUE.scaled(32);
///         }
///         self.lit = (self.lit + 1) % LEDS;
///
///         // Returning `None` ends the worker if the strip has failed.
///         self.strip.write(&pixels).ok()?;
///         Some(Duration::from_millis(50))
///     }
/// }
/// ```
#[must_use = "dropping Ws2812Strip tears down DMA and releases its peripheral lease unless hardware stop fails; call close to retry"]
pub struct Ws2812Strip<const MAX_PULSES: usize> {
    pin: OutputPin,
    drive: OutputDrive,
    color_order: ColorOrder,
    storage: super::DmaHalfWordStorage<MAX_PULSES>,
    state: StripState,
    lease_mask: u8,
    leases: PeripheralLeases,
    /// Present until teardown succeeds.
    pad_lease: Option<PadLease>,
}

impl<const MAX_PULSES: usize> core::fmt::Debug for Ws2812Strip<MAX_PULSES> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ws2812Strip")
            .field("pin", &self.pin)
            .field("drive", &self.drive)
            .field("color_order", &self.color_order)
            .field("state", &self.state)
            .field("pulse_count", &self.storage.len())
            .finish_non_exhaustive()
    }
}

impl<const MAX_PULSES: usize> PartialEq for Ws2812Strip<MAX_PULSES> {
    fn eq(&self, other: &Self) -> bool {
        self.pin == other.pin
            && self.drive == other.drive
            && self.color_order == other.color_order
            && self.state == other.state
            && self.storage == other.storage
    }
}

impl<const MAX_PULSES: usize> Ws2812Strip<MAX_PULSES> {
    /// Open a strip that uses only `pulse_count` of its `MAX_PULSES`, and turn
    /// its LEDs off.
    ///
    /// Use this when the number of LEDs is only known at run time, such as from a
    /// setting. Get `pulse_count` from [`pulses_for_leds`]. When the number is
    /// fixed, [`try_open_full`](Self::try_open_full) is simpler.
    ///
    /// # Errors
    ///
    /// - [`InvalidPulseCount`](Ws2812Error::InvalidPulseCount) if `pulse_count`
    ///   is out of range.
    /// - [`PeripheralBusy`](Ws2812Error::PeripheralBusy) if the pad or its timer
    ///   is in use.
    /// - [`RuntimeUnavailable`](Ws2812Error::RuntimeUnavailable) if the package
    ///   is not running.
    /// - [`AllocationFailed`](Ws2812Error::AllocationFailed) if the heap is full.
    /// - [`HardwareSetupFailed`](Ws2812Error::HardwareSetupFailed) if the timer
    ///   or DMA does not start.
    ///
    /// After an error the pad is free again, unless DMA could not be stopped.
    pub fn try_open(
        pin: OutputPin,
        drive: OutputDrive,
        pulse_count: usize,
    ) -> Result<Self, Ws2812Error> {
        if pulse_count < 2 || pulse_count > MAX_PULSES || pulse_count > usize::from(u16::MAX) {
            return Err(Ws2812Error::InvalidPulseCount);
        }
        let leases = peripheral_leases()?;
        let lease_mask = claim_peripheral_lease(leases, pin)?;
        // Returning early drops `pad_lease`, which frees the pad.
        let pad_lease = match claim_pad_lease(pin) {
            Ok(pad_lease) => pad_lease,
            Err(error) => {
                release_peripheral_lease(leases, lease_mask);
                return Err(error);
            }
        };
        let mut storage = super::DmaHalfWordStorage::<MAX_PULSES>::new();
        if !storage.prepare(pulse_count) {
            release_peripheral_lease(leases, lease_mask);
            return Err(Ws2812Error::AllocationFailed);
        }
        let Some(pulses) = storage.as_mut_slice() else {
            storage.release();
            release_peripheral_lease(leases, lease_mask);
            return Err(Ws2812Error::AllocationFailed);
        };
        if let Some((reset, data)) = pulses.split_last_mut() {
            data.fill(ZERO_PULSE);
            *reset = RESET_PULSE;
        }
        // SAFETY: `lease_mask` grants exclusive ownership of `pin`'s timer/DMA
        // tuple, and `storage` holds a pinned DMA buffer that remains allocated
        // until teardown succeeds.
        let started = unsafe { hw_setup(pin, drive, pulses) };
        if !started {
            // SAFETY: rolling back the exclusively leased peripheral after failed setup.
            let rolled_back = unsafe { hw_teardown(pin) };
            if rolled_back {
                storage.release();
                release_peripheral_lease(leases, lease_mask);
            } else {
                storage.retain();
                pad_lease.retain();
                #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
                host_mock::record_retained_buffer();
            }
            return Err(Ws2812Error::HardwareSetupFailed);
        }
        Ok(Self {
            pin,
            drive,
            color_order: ColorOrder::Grb,
            storage,
            state: StripState::Running,
            lease_mask,
            leases,
            pad_lease: Some(pad_lease),
        })
    }

    /// Open a strip sized by its type, using all `MAX_PULSES` pulses.
    ///
    /// This is the usual way to open a strip. Let [`pulses_for_leds`] work out
    /// `MAX_PULSES` from the number of LEDs. If the length is only known at run
    /// time, use [`try_open`](Self::try_open).
    ///
    /// # Errors
    ///
    /// Fails for the same reasons as [`try_open`](Self::try_open).
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::{
    ///     OutputDrive, OutputPin, Rgbw, Ws2812Error, Ws2812Strip, pulses_for_leds,
    /// };
    ///
    /// type Headlight = Ws2812Strip<{ pulses_for_leds::<Rgbw>(16) }>;
    ///
    /// fn open_headlight() -> Result<Headlight, Ws2812Error> {
    ///     Headlight::try_open_full(OutputPin::C7, OutputDrive::PushPull)
    /// }
    /// ```
    pub fn try_open_full(pin: OutputPin, drive: OutputDrive) -> Result<Self, Ws2812Error> {
        Self::try_open(pin, drive, MAX_PULSES)
    }

    /// Set the order in which the LEDs expect their colors.
    ///
    /// The default is [`ColorOrder::Grb`], which suits WS2812, WS2812B and SK6812
    /// LEDs. Change it if red and green come out swapped. It takes effect on the
    /// next [`write`](Self::write).
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::{
    ///     ColorOrder, OutputDrive, OutputPin, Rgb, Ws2812Error, Ws2812Strip, pulses_for_leds,
    /// };
    ///
    /// type Strip = Ws2812Strip<{ pulses_for_leds::<Rgb>(8) }>;
    ///
    /// fn open_rgb_ordered() -> Result<Strip, Ws2812Error> {
    ///     let strip = Strip::try_open_full(OutputPin::B6, OutputDrive::PushPull)?;
    ///     Ok(strip.with_color_order(ColorOrder::Rgb))
    /// }
    /// ```
    pub fn with_color_order(mut self, order: ColorOrder) -> Self {
        self.color_order = order;
        self
    }

    /// Return the color order that [`write`](Self::write) uses.
    #[must_use]
    pub const fn color_order(&self) -> ColorOrder {
        self.color_order
    }

    /// Return the pad this strip drives.
    #[must_use]
    pub const fn pin(&self) -> OutputPin {
        self.pin
    }

    /// Return how the pad drives the data wire.
    #[must_use]
    pub const fn drive(&self) -> OutputDrive {
        self.drive
    }

    /// Return the number of pulses in a frame, including the one that ends it.
    #[must_use]
    pub const fn pulse_count(&self) -> usize {
        self.storage.len()
    }

    /// Return whether the strip is started and has not failed.
    ///
    /// This stays `true` between frames. It does not mean that a frame is being
    /// sent right now.
    #[must_use]
    pub const fn is_operational(&self) -> bool {
        match self.state {
            StripState::Running => true,
            StripState::Quiesced | StripState::Faulted | StripState::Closed => false,
        }
    }

    /// Return whether the strip was stopped cleanly and can be restarted.
    #[must_use]
    pub const fn is_quiesced(&self) -> bool {
        match self.state {
            StripState::Quiesced => true,
            StripState::Running | StripState::Faulted | StripState::Closed => false,
        }
    }

    /// Stop sending, but keep the pin, the timer and the pulses.
    ///
    /// If a frame is being sent, it is cut short. Does nothing if the strip is
    /// already stopped. [`write`](Self::write) and [`paint`](Self::paint) do this
    /// for you.
    ///
    /// # Errors
    ///
    /// - [`NotOperational`](Ws2812Error::NotOperational) if the strip has failed.
    /// - [`QuiesceFailed`](Ws2812Error::QuiesceFailed) if DMA does not stop
    ///   cleanly. The strip then counts as failed.
    pub fn quiesce(&mut self) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Quiesced => return Ok(()),
            StripState::Running => {}
            StripState::Faulted | StripState::Closed => return Err(Ws2812Error::NotOperational),
        }
        // SAFETY: `self` exclusively owns this live stream and retains `self.storage`
        // even when `hw_quiesce` fails.
        if unsafe { hw_quiesce(self.pin) } {
            self.state = StripState::Quiesced;
            Ok(())
        } else {
            self.state = StripState::Faulted;
            Err(Ws2812Error::QuiesceFailed)
        }
    }

    /// Send the current pulses again after [`quiesce`](Self::quiesce).
    ///
    /// # Errors
    ///
    /// - [`NotOperational`](Ws2812Error::NotOperational) if the strip is not
    ///   stopped, or has failed.
    /// - [`RestartFailed`](Ws2812Error::RestartFailed) if DMA does not start. The
    ///   strip then counts as failed.
    pub fn restart(&mut self) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Quiesced => {}
            StripState::Running | StripState::Faulted | StripState::Closed => {
                return Err(Ws2812Error::NotOperational);
            }
        }
        let Some(pulses) = self.storage.as_slice() else {
            self.state = StripState::Faulted;
            return Err(Ws2812Error::RestartFailed);
        };
        // SAFETY: `self` exclusively owns the quiesced stream and keeps `self.storage`
        // live and immutable until the next successful quiesce or teardown.
        if unsafe { hw_restart(self.pin, pulses) } {
            self.state = StripState::Running;
            Ok(())
        } else {
            self.state = StripState::Faulted;
            Err(Ws2812Error::RestartFailed)
        }
    }

    /// Fill in the timer pulses yourself, then send them.
    ///
    /// Most code should call [`write`](Self::write). Use `paint` when pixels come
    /// from somewhere other than a slice and you want to avoid a copy, or when
    /// your LEDs need a layout that [`Pixel`] does not cover.
    ///
    /// `encode` receives every pulse except the final one that ends the frame.
    /// There is one pulse per bit, in the order they are sent, each either
    /// [`ZERO_PULSE`] or [`ONE_PULSE`]. The slice still holds the previous frame,
    /// so fill in all of it. Return `true` to send the frame.
    ///
    /// Like `write`, this returns while the frame is still being sent, and cuts
    /// short any earlier frame that has not finished.
    ///
    /// # Errors
    ///
    /// - [`EncodeFailed`](Ws2812Error::EncodeFailed) if `encode` returns `false`.
    ///   Nothing is sent, and the strip stays usable.
    /// - [`NotOperational`](Ws2812Error::NotOperational),
    ///   [`QuiesceFailed`](Ws2812Error::QuiesceFailed) or
    ///   [`RestartFailed`](Ws2812Error::RestartFailed) if the strip has failed or
    ///   the hardware does not respond.
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::{Ws2812Error, Ws2812Strip, encode_byte};
    ///
    /// /// Set every color byte on the strip to the same value.
    /// fn fill<const N: usize>(strip: &mut Ws2812Strip<N>, level: u8) -> Result<(), Ws2812Error> {
    ///     strip.paint(|pulses| {
    ///         for byte in pulses.chunks_exact_mut(8) {
    ///             byte.copy_from_slice(&encode_byte(level));
    ///         }
    ///         true
    ///     })
    /// }
    /// ```
    pub fn paint(&mut self, encode: impl FnOnce(&mut [u16]) -> bool) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Running => self.quiesce()?,
            StripState::Quiesced => {}
            StripState::Faulted | StripState::Closed => return Err(Ws2812Error::NotOperational),
        }
        let encoded = self
            .storage
            .as_mut_slice()
            .and_then(<[_]>::split_last_mut)
            .is_some_and(|(reset, data)| {
                let ok = encode(data);
                *reset = RESET_PULSE;
                ok
            });
        if !encoded {
            return Err(Ws2812Error::EncodeFailed);
        }
        self.restart()
    }

    /// Show `pixels` on the strip, starting with the LED nearest the controller.
    ///
    /// LEDs past the end of `pixels` turn off, so an empty slice clears the strip.
    ///
    /// Returns once the hardware has started sending, not when it has finished.
    /// Writing again before the frame is out cuts it short. See
    /// [When to write](self#when-to-write) for how long to leave.
    ///
    /// Use the same pixel type every time: [`Rgb`] for three-color LEDs and
    /// [`Rgbw`] for LEDs with a white channel.
    ///
    /// # Errors
    ///
    /// - [`TooManyPixels`](Ws2812Error::TooManyPixels) if `pixels` does not fit.
    ///   The LEDs keep showing the previous frame.
    /// - [`QuiesceFailed`](Ws2812Error::QuiesceFailed) or
    ///   [`RestartFailed`](Ws2812Error::RestartFailed) if the hardware
    ///   misbehaves. The strip then has to be closed and opened again.
    /// - [`NotOperational`](Ws2812Error::NotOperational) if that already happened
    ///   on an earlier call.
    ///
    /// # Examples
    ///
    /// Show a battery level from 0 to 10 as a bar of green LEDs:
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::{Rgb, Ws2812Error, Ws2812Strip, pulses_for_leds};
    ///
    /// type StatusBar = Ws2812Strip<{ pulses_for_leds::<Rgb>(10) }>;
    ///
    /// fn show_level(bar: &mut StatusBar, level: usize) -> Result<(), Ws2812Error> {
    ///     let lit = [Rgb::GREEN.scaled(64); 10];
    ///     // The LEDs beyond `level` turn off.
    ///     bar.write(&lit[..level.min(lit.len())])
    /// }
    /// ```
    pub fn write<P: Pixel>(&mut self, pixels: &[P]) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Running | StripState::Quiesced => {}
            StripState::Faulted | StripState::Closed => return Err(Ws2812Error::NotOperational),
        }
        let needed = pixels
            .len()
            .checked_mul(P::CHANNELS)
            .and_then(|bytes| bytes.checked_mul(8));
        let data_capacity = self.pulse_count().saturating_sub(1);
        if needed.is_none_or(|count| count > data_capacity) {
            return Err(Ws2812Error::TooManyPixels);
        }
        let order = self.color_order;
        self.paint(|data| {
            let mut out = data.iter_mut();
            for &pixel in pixels {
                for byte in pixel.to_wire(order) {
                    for pulse in encode_byte(byte) {
                        let Some(slot) = out.next() else {
                            return false;
                        };
                        *slot = pulse;
                    }
                }
            }
            for slot in out {
                *slot = ZERO_PULSE;
            }
            true
        })
    }

    /// Stop the hardware and free the pin, reporting whether it worked.
    ///
    /// Dropping the strip does the same thing. Call `close` when you want the
    /// chance to retry.
    ///
    /// # Errors
    ///
    /// Gives the strip back if DMA does not stop. It accepts no more frames, but
    /// it still owns the pin and memory, so you can call `close` again later.
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::Ws2812Strip;
    ///
    /// /// Close the strip, trying once more if the hardware was slow to stop.
    /// fn close_with_retry<const N: usize>(strip: Ws2812Strip<N>) -> Result<(), Ws2812Strip<N>> {
    ///     strip.close().or_else(Ws2812Strip::close)
    /// }
    /// ```
    pub fn close(mut self) -> Result<(), Self> {
        if self.try_teardown_inner() {
            Ok(())
        } else {
            Err(self)
        }
    }

    fn try_teardown_inner(&mut self) -> bool {
        match self.state {
            StripState::Closed => return true,
            StripState::Running | StripState::Quiesced | StripState::Faulted => {}
        }
        self.state = StripState::Faulted;
        // SAFETY: `self` exclusively owns the leased stream; storage and lease are
        // released only after `hw_teardown` confirms DMA has stopped.
        if !unsafe { hw_teardown(self.pin) } {
            return false;
        }
        self.state = StripState::Closed;
        self.storage.release();
        self.pad_lease = None;
        release_peripheral_lease(self.leases, self.lease_mask);
        true
    }

    /// Borrow host fixture pulses for package-driver characterization.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    #[must_use]
    pub fn pulses_for_test(&self) -> &[u16] {
        self.storage.as_slice().unwrap_or_default()
    }
}

impl<const MAX_PULSES: usize> Drop for Ws2812Strip<MAX_PULSES> {
    fn drop(&mut self) {
        let needs_teardown = match self.state {
            StripState::Closed => false,
            StripState::Running | StripState::Quiesced | StripState::Faulted => true,
        };
        if needs_teardown && !self.try_teardown_inner() {
            // Hardware did not confirm DMA shutdown: retain `self.storage`
            // permanently (suppressing `DmaHalfWordBuffer::drop` on ARM) and keep
            // `self.lease_mask` claimed so no subsequent strip can alias the
            // stuck peripheral.
            self.storage.retain();
            if let Some(pad_lease) = self.pad_lease.take() {
                pad_lease.retain();
            }
            #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
            host_mock::record_retained_buffer();
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DmaBufferState {
    Uninit,
    Stopped,
    Running,
}

/// Pulse storage for code that drives the hardware through its own callbacks.
///
/// Most packages want [`Ws2812Strip`], which manages this for them.
///
/// The buffer tracks whether DMA may be reading it. It allows changes only while
/// DMA is stopped, and frees its memory only after a successful
/// [`teardown`](Self::teardown).
#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub struct Ws2812DmaBuffer<const N: usize> {
    storage: super::DmaHalfWordStorage<N>,
    state: DmaBufferState,
}

impl<const N: usize> Ws2812DmaBuffer<N> {
    /// Create an empty buffer without allocating.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            storage: super::DmaHalfWordStorage::new(),
            state: DmaBufferState::Uninit,
        }
    }

    /// Allocate `pulse_count` pulses, set every LED to off, and call `setup` to
    /// start DMA.
    ///
    /// Returns `false` if the buffer is already in use, allocation fails, or
    /// `setup` returns `false`. In that last case `rollback` runs before the
    /// memory is freed, and it must leave DMA stopped.
    #[must_use]
    pub fn setup(
        &mut self,
        pulse_count: usize,
        setup: impl FnOnce(&mut [u16]) -> bool,
        rollback: impl FnOnce(),
    ) -> bool {
        match self.state {
            DmaBufferState::Uninit => {}
            DmaBufferState::Stopped | DmaBufferState::Running => return false,
        }
        if !self.storage.prepare(pulse_count) {
            return false;
        }
        let Some((reset, data)) = self.storage.as_mut_slice().and_then(<[_]>::split_last_mut)
        else {
            self.storage.release();
            return false;
        };
        data.fill(ZERO_PULSE);
        *reset = RESET_PULSE;
        if setup(self.storage.as_mut_slice().unwrap_or_default()) {
            self.state = DmaBufferState::Running;
            true
        } else {
            rollback();
            self.storage.release();
            false
        }
    }

    /// Call `quiesce` to stop DMA, `encode` to fill in the new pulses, and
    /// `restart` to send them.
    ///
    /// Returns `false` as soon as one of them does. The buffer then accepts no
    /// more updates until it is torn down and set up again.
    #[must_use]
    pub fn update(
        &mut self,
        encode: impl FnOnce(&mut [u16]) -> bool,
        quiesce: impl FnOnce() -> bool,
        restart: impl FnOnce(&[u16]) -> bool,
    ) -> bool {
        match self.state {
            DmaBufferState::Uninit | DmaBufferState::Stopped => return false,
            DmaBufferState::Running => {}
        }
        if !quiesce() {
            self.state = DmaBufferState::Stopped;
            return false;
        }
        let encoded = self
            .storage
            .as_mut_slice()
            .and_then(<[_]>::split_last_mut)
            .is_some_and(|(_, data)| encode(data));
        if !encoded {
            self.state = DmaBufferState::Stopped;
            return false;
        }
        if self.storage.as_slice().is_some_and(restart) {
            self.state = DmaBufferState::Running;
            true
        } else {
            self.state = DmaBufferState::Stopped;
            false
        }
    }

    /// Call `teardown` to stop DMA, then free the memory.
    ///
    /// If `teardown` returns `false`, DMA may still be reading the buffer, so the
    /// memory is kept and you can try again.
    #[must_use]
    pub fn teardown(&mut self, teardown: impl FnOnce() -> bool) -> bool {
        match self.state {
            DmaBufferState::Uninit => return true,
            DmaBufferState::Stopped | DmaBufferState::Running => {}
        }
        self.state = DmaBufferState::Stopped;
        if !teardown() {
            return false;
        }
        self.state = DmaBufferState::Uninit;
        self.storage.release();
        true
    }

    /// Return whether the buffer is ready for [`update`](Self::update).
    #[must_use]
    pub const fn is_operational(&self) -> bool {
        match self.state {
            DmaBufferState::Running => true,
            DmaBufferState::Uninit | DmaBufferState::Stopped => false,
        }
    }

    /// Borrow host fixture pulses for package-driver characterization.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    #[must_use]
    pub fn pulses_for_test(&self) -> &[u16] {
        self.storage.as_slice().unwrap_or_default()
    }
}

impl<const N: usize> Default for Ws2812DmaBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(any(test, target_arch = "arm"))]
const DMA1_BASE: usize = 0x4002_6000;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCMR1: usize = 0x18;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCMR2: usize = 0x1c;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCR1: usize = 0x34;
#[cfg(test)]
const TIM_CCR2: usize = 0x38;
#[cfg(test)]
const TIM_CCR4: usize = 0x40;
#[cfg(target_arch = "arm")]
const TIM_PERIOD: u32 = 104;
#[cfg(target_arch = "arm")]
const PAL_MODE_INPUT: u32 = 0;
#[cfg(any(test, target_arch = "arm"))]
const PAL_MODE_ALTERNATE_2_MID_SPEED: u32 = 2 | (2 << 7) | (1 << 3);
#[cfg(any(test, target_arch = "arm"))]
const PAL_OPEN_DRAIN: u32 = 1 << 2;

#[cfg(any(test, target_arch = "arm"))]
const fn output_mode(drive: OutputDrive) -> u32 {
    PAL_MODE_ALTERNATE_2_MID_SPEED
        | match drive {
            OutputDrive::OpenDrain => PAL_OPEN_DRAIN,
            OutputDrive::PushPull => 0,
        }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CompactPinHardware {
    gpio_pin: u8,
    timer: TimerDma,
}

impl CompactPinHardware {
    const fn new(port: GpioPort, pin: u8, timer: TimerDma) -> Self {
        // High nibble selects the GPIO port, low nibble selects its pad.
        Self {
            gpio_pin: ((port as u8) << 4) | pin,
            timer,
        }
    }

    /// Return the GPIO port's register base address.
    const fn gpio_base(self) -> usize {
        0x4002_0000 + (self.gpio_pin >> 4) as usize * 0x400
    }

    /// Return the pad number within its GPIO port.
    const fn pad(self) -> u32 {
        (self.gpio_pin & 0x0f) as u32
    }

    const fn for_pin(pin: OutputPin) -> Self {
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
struct TimerDma {
    and_channel: u8,
    dma_stream_offset: u8,
    dma_flag_shift: u8,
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

    const fn is_tim4(self) -> bool {
        self.and_channel & 0x80 != 0
    }
}

#[cfg(any(test, target_arch = "arm"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PinHardware {
    gpio: usize,
    gpio_pin: u32,
    timer: usize,
    timer_ccr: usize,
    timer_ccmr: usize,
    timer_ccmr_shift: u32,
    timer_ccer_shift: u32,
    timer_dma_source: u32,
    rcc_apb1_peripheral: u32,
    dma_stream: usize,
    dma_channel: u32,
    dma_flag_shift: u32,
}

#[cfg(any(test, target_arch = "arm"))]
impl PinHardware {
    const fn for_pin(pin: OutputPin) -> Self {
        let compact = CompactPinHardware::for_pin(pin);
        let is_tim4 = compact.timer.is_tim4();
        let channel = (compact.timer.and_channel & 0x03) as u32;
        let channel_usize = channel as usize;
        Self {
            gpio: compact.gpio_base(),
            gpio_pin: compact.pad(),
            timer: if is_tim4 { 0x4000_0800 } else { 0x4000_0400 },
            timer_ccr: TIM_CCR1 + channel_usize * 4,
            timer_ccmr: if channel >= 2 { TIM_CCMR2 } else { TIM_CCMR1 },
            timer_ccmr_shift: (channel & 1) * 8,
            timer_ccer_shift: channel * 4,
            timer_dma_source: 0x0200 << channel,
            rcc_apb1_peripheral: if is_tim4 { 0x0000_0004 } else { 0x0000_0002 },
            dma_stream: DMA1_BASE + compact.timer.dma_stream_offset as usize,
            dma_channel: if is_tim4 { 0x0400_0000 } else { 0x0a00_0000 },
            dma_flag_shift: compact.timer.dma_flag_shift as u32,
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn stream_for(pin: OutputPin) -> super::Stm32F4CircularDmaPwm {
        let hw = Self::for_pin(pin);
        super::Stm32F4CircularDmaPwm::new(super::Stm32F4CircularDmaPwmConfig {
            gpio: hw.gpio,
            gpio_pin: hw.gpio_pin,
            timer: hw.timer,
            timer_ccr: hw.timer_ccr,
            timer_ccmr: hw.timer_ccmr,
            timer_ccmr_shift: hw.timer_ccmr_shift,
            timer_ccer_shift: hw.timer_ccer_shift,
            timer_dma_source: hw.timer_dma_source,
            rcc_apb1_peripheral: hw.rcc_apb1_peripheral,
            dma_stream: hw.dma_stream,
            dma_channel: hw.dma_channel,
            dma_flag_shift: hw.dma_flag_shift,
        })
    }
}

/// Set up the timer and DMA for `pin` and send `pulses` once.
///
/// # Safety
///
/// The caller must exclusively own the selected GPIO pad, timer channel, and
/// DMA stream. `pulses` must remain allocated at the same address and must not
/// be mutated until [`quiesce`] or a successful [`teardown`] stops DMA.
#[cfg(target_arch = "arm")]
#[must_use]
pub unsafe fn setup(pin: OutputPin, drive: OutputDrive, pulses: &mut [u16]) -> bool {
    // SAFETY: the caller owns the source-mapped tuple and buffer for
    // the complete DMA lifetime, exactly as required by the generic stream.
    unsafe {
        PinHardware::stream_for(pin).setup(output_mode(drive), PAL_MODE_INPUT, TIM_PERIOD, pulses)
    }
}

/// Stop DMA so the caller may mutate or replace the pulse buffer.
///
/// # Safety
///
/// The caller must own a live stream previously created by [`setup`] for
/// `pin`, and must keep its source buffer allocated even when this returns
/// `false`.
#[cfg(target_arch = "arm")]
#[must_use]
pub unsafe fn quiesce(pin: OutputPin) -> bool {
    // SAFETY: the caller retains exclusive ownership and the live source
    // buffer under this function's documented contract.
    unsafe { PinHardware::stream_for(pin).quiesce() }
}

/// Restart DMA with an updated stable pulse buffer.
///
/// # Safety
///
/// The caller must exclusively own the stream, must have successfully
/// quiesced it, and must keep `pulses` live and immutable until the next
/// successful [`quiesce`] or [`teardown`].
#[cfg(target_arch = "arm")]
#[must_use]
pub unsafe fn restart(pin: OutputPin, pulses: &[u16]) -> bool {
    // SAFETY: the caller has quiesced this exclusively owned tuple and keeps
    // `pulses` stable for the restarted DMA lifetime.
    unsafe { PinHardware::stream_for(pin).restart(pulses) }
}

/// Stop and reset the WS2812 peripherals and return the pad to input.
///
/// # Safety
///
/// The caller must exclusively own the stream created by [`setup`]. When this
/// returns `false`, the DMA source buffer and owning state must remain live.
#[cfg(target_arch = "arm")]
#[must_use]
pub unsafe fn teardown(pin: OutputPin) -> bool {
    // SAFETY: the caller owns the live tuple and retains the source buffer if
    // the generic stream cannot confirm DMA shutdown.
    unsafe { PinHardware::stream_for(pin).teardown(PAL_MODE_INPUT) }
}

#[cfg(test)]
#[path = "ws2812_tests.rs"]
mod tests;
