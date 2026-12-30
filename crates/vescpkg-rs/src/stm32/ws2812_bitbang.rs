//! WS2812 output from the CPU, for pins the timer driver cannot reach.
//!
//! The public documentation is on [`Ws2812Bitbang`] and in the parent module.
//!
//! Each bit is a high pulse whose length carries the value, followed by a low
//! gap whose length barely matters. Interrupts are therefore masked only during
//! the high pulse, and one that is already waiting runs in the next gap. The gap
//! is measured, because if it lasts too long the LEDs take it as the end of the
//! frame.

#[cfg(target_arch = "arm")]
use core::ptr;
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};

use crate::stm32::Stm32Pad;
use crate::{
    DigitalOutputLevel, DigitalPin, FirmwareClock, FirmwareEffects, HighResInstant,
    OwnedDigitalOutputPin,
};

use super::{ColorOrder, OutputDrive, Pixel};

/// How many times [`Ws2812Bitbang`] retries an interrupted frame by default.
pub const DEFAULT_MAX_RETRIES: u8 = 3;

const MIN_CALIBRATED_CYCLES_PER_US: u32 = 48;
const MAX_CALIBRATED_CYCLES_PER_US: u32 = 600;
const STM32_GPIO_PIN_LIMIT: u32 = 16;

#[cfg(target_arch = "arm")]
const COREDEBUG_DEMCR: usize = 0xE000_EDFC;
#[cfg(target_arch = "arm")]
const COREDEBUG_DEMCR_TRCENA: u32 = 1 << 24;
#[cfg(target_arch = "arm")]
const DWT_CTRL: usize = 0xE000_1000;
#[cfg(target_arch = "arm")]
const DWT_CTRL_CYCCNTENA: u32 = 1 << 0;
#[cfg(target_arch = "arm")]
const DWT_CYCCNT: usize = 0xE000_1004;
#[cfg(target_arch = "arm")]
const PAL_MODE_OUTPUT_MID_SPEED: u32 = 1 | (1 << 3);

/// Signal timing for [`Ws2812Bitbang`].
///
/// Start from [`WS2812B`](Self::WS2812B) or [`SK6812`](Self::SK6812). To adjust
/// one value for an unusual strip, use struct update syntax:
///
/// ```
/// use vescpkg_rs::stm32::ws2812::Ws2812BitbangTiming;
///
/// const LONG_RESET: Ws2812BitbangTiming = Ws2812BitbangTiming {
///     reset_us: 500,
///     ..Ws2812BitbangTiming::WS2812B
/// };
/// assert!(LONG_RESET.is_valid());
/// ```
///
/// Every bit starts with the wire high. A short high pulse is a `0`, a long one
/// is a `1`, and the wire is low for the rest of the bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ws2812BitbangTiming {
    /// How long the wire is high for a `0` bit, in nanoseconds.
    ///
    /// This is the tightest limit in the protocol. Much above 500 ns, LEDs start
    /// to read a `1`.
    pub t0h_ns: u32,
    /// How long the wire is high for a `1` bit, in nanoseconds.
    ///
    /// Interrupts are blocked for this long.
    pub t1h_ns: u32,
    /// The shortest time from the start of one bit to the next, in nanoseconds.
    pub period_ns: u32,
    /// The shortest time the wire is low between bits, in nanoseconds.
    pub min_low_ns: u32,
    /// The longest the wire may be low between bits before the driver restarts
    /// the frame, in nanoseconds.
    ///
    /// Keep this below the time your LEDs take to reset. Otherwise they may show
    /// a partial frame before the driver notices.
    pub max_low_ns: u32,
    /// How long to hold the wire low between frames so the LEDs reset, in
    /// microseconds.
    ///
    /// If this is too short, the LEDs treat the next frame as more of the last.
    pub reset_us: u32,
}

impl Ws2812BitbangTiming {
    /// Timing for WS2812 and WS2812B LEDs.
    ///
    /// The 300 µs reset covers newer WS2812Bs, which need at least 250 µs. Older
    /// ones need much less, and the extra wait does them no harm.
    pub const WS2812B: Self = Self {
        t0h_ns: 350,
        t1h_ns: 800,
        period_ns: 1_250,
        min_low_ns: 450,
        max_low_ns: 35_000,
        reset_us: 300,
    };

    /// Timing for SK6812 LEDs, including the RGBW version.
    pub const SK6812: Self = Self {
        t0h_ns: 300,
        t1h_ns: 600,
        period_ns: 1_200,
        min_low_ns: 450,
        max_low_ns: 50_000,
        reset_us: 80,
    };

    /// Return whether the values are consistent and within the range the driver
    /// supports.
    ///
    /// Opening a strip checks this for you. The function is `const`, so you can
    /// also check a custom timing at compile time:
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::Ws2812BitbangTiming;
    ///
    /// const _: () = assert!(Ws2812BitbangTiming::SK6812.is_valid());
    /// ```
    #[must_use]
    pub const fn is_valid(self) -> bool {
        self.t0h_ns >= 150
            && self.t0h_ns < self.t1h_ns
            && self.min_low_ns >= 250
            && self.t1h_ns.saturating_add(self.min_low_ns) <= self.period_ns
            && self.max_low_ns > self.period_ns
            && self.reset_us >= 50
            && self.reset_us <= 1_000
    }
}

impl Default for Ws2812BitbangTiming {
    fn default() -> Self {
        Self::WS2812B
    }
}

/// Precomputed `DWT->CYCCNT` cycle thresholds derived from calibrated
/// `cycles_per_us`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct BitbangTimingCycles {
    pub(crate) t0h: u32,
    pub(crate) t1h: u32,
    pub(crate) period: u32,
    pub(crate) min_low: u32,
    pub(crate) max_low: u32,
    pub(crate) reset_us: u32,
}

const fn ns_to_cycles(cycles_per_us: u32, ns: u32) -> Option<u32> {
    let Some(scaled) = (cycles_per_us as u64).checked_mul(ns as u64) else {
        return None;
    };
    let Some(rounded_num) = scaled.checked_add(500) else {
        return None;
    };
    let rounded = rounded_num / 1_000;
    if rounded == 0 || rounded > u32::MAX as u64 {
        return None;
    }
    let [b0, b1, b2, b3, ..] = rounded.to_le_bytes();
    Some(u32::from_le_bytes([b0, b1, b2, b3]))
}

impl BitbangTimingCycles {
    pub(crate) const fn from_cycles_per_us(
        cycles_per_us: u32,
        timing: Ws2812BitbangTiming,
    ) -> Option<Self> {
        if !timing.is_valid()
            || cycles_per_us < MIN_CALIBRATED_CYCLES_PER_US
            || cycles_per_us > MAX_CALIBRATED_CYCLES_PER_US
        {
            return None;
        }
        let Some(t0h) = ns_to_cycles(cycles_per_us, timing.t0h_ns) else {
            return None;
        };
        let Some(t1h) = ns_to_cycles(cycles_per_us, timing.t1h_ns) else {
            return None;
        };
        let Some(period) = ns_to_cycles(cycles_per_us, timing.period_ns) else {
            return None;
        };
        let Some(min_low) = ns_to_cycles(cycles_per_us, timing.min_low_ns) else {
            return None;
        };
        let Some(max_low) = ns_to_cycles(cycles_per_us, timing.max_low_ns) else {
            return None;
        };
        if t0h >= t1h || t1h >= period || max_low <= period {
            return None;
        }
        Some(Self {
            t0h,
            t1h,
            period,
            min_low,
            max_low,
            reset_us: timing.reset_us,
        })
    }
}

/// An error from [`Ws2812Bitbang`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Ws2812BitbangError {
    /// This board does not connect the pin to a usable STM32 pad.
    PinUnavailable,
    /// The firmware refused to set the pin low.
    OutputFailed,
    /// The CPU's cycle counter, which times the pulses, is not running or gave an
    /// implausible clock speed.
    CycleCounterUnavailable,
    /// The [`Ws2812BitbangTiming`] failed [`is_valid`](Ws2812BitbangTiming::is_valid).
    InvalidTiming,
    /// Every attempt was interrupted for too long.
    ///
    /// The strip is still usable, and may show part of the frame until the next
    /// successful write.
    Preempted,
}

impl_error!(Ws2812BitbangError {
    PinUnavailable => "GPIO pin did not resolve to a valid STM32 pad (0..16)",
    OutputFailed => "failed to drive idle-low level on WS2812 bitbang pin",
    CycleCounterUnavailable => "Cortex-M DWT cycle counter is unavailable or failed calibration",
    InvalidTiming => "WS2812 bitbang timing parameters are out of valid range",
    Preempted => "WS2812 bitbang frame was preempted on all retry attempts",
});

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
mod host_mock {
    use super::{AtomicBool, AtomicU8, AtomicUsize, Ordering};

    const MAX_CAPTURED_BYTES: usize = 64;

    pub(super) static FAIL_PIN_RESOLVE: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_CYCLE_COUNTER: AtomicBool = AtomicBool::new(false);
    pub(super) static PREEMPT_FAILURES_REMAINING: AtomicUsize = AtomicUsize::new(0);
    pub(super) static FRAME_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static RETRY_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static LAST_FRAME_LEN: AtomicUsize = AtomicUsize::new(0);
    static LAST_FRAME_BYTES: [AtomicU8; MAX_CAPTURED_BYTES] =
        [const { AtomicU8::new(0) }; MAX_CAPTURED_BYTES];

    pub(super) fn reset() {
        FAIL_PIN_RESOLVE.store(false, Ordering::Release);
        FAIL_CYCLE_COUNTER.store(false, Ordering::Release);
        PREEMPT_FAILURES_REMAINING.store(0, Ordering::Release);
        FRAME_COUNT.store(0, Ordering::Release);
        RETRY_COUNT.store(0, Ordering::Release);
        LAST_FRAME_LEN.store(0, Ordering::Release);
        for slot in &LAST_FRAME_BYTES {
            slot.store(0, Ordering::Release);
        }
    }

    pub(super) fn try_consume_preempt_failure() -> bool {
        let mut current = PREEMPT_FAILURES_REMAINING.load(Ordering::Acquire);
        loop {
            if current == 0 {
                return false;
            }
            match PREEMPT_FAILURES_REMAINING.compare_exchange_weak(
                current,
                current - 1,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return true,
                Err(actual) => current = actual,
            }
        }
    }

    pub(super) fn record_retry() {
        RETRY_COUNT.fetch_add(1, Ordering::AcqRel);
    }

    pub(super) fn record_frame(bytes: impl Iterator<Item = u8>) {
        FRAME_COUNT.fetch_add(1, Ordering::AcqRel);
        let mut len = 0_usize;
        for (index, byte) in bytes.enumerate() {
            if let Some(slot) = LAST_FRAME_BYTES.get(index) {
                slot.store(byte, Ordering::Release);
            }
            len = len.saturating_add(1);
        }
        LAST_FRAME_LEN.store(len, Ordering::Release);
    }

    pub(super) fn copy_last_frame(dst: &mut [u8]) -> usize {
        let len = LAST_FRAME_LEN
            .load(Ordering::Acquire)
            .min(MAX_CAPTURED_BYTES)
            .min(dst.len());
        for (out, slot) in dst.iter_mut().take(len).zip(LAST_FRAME_BYTES.iter()) {
            *out = slot.load(Ordering::Acquire);
        }
        len
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn reset_host_state() {
    host_mock::reset();
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_pin_resolve(fail: bool) {
    host_mock::FAIL_PIN_RESOLVE.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_cycle_counter(fail: bool) {
    host_mock::FAIL_CYCLE_COUNTER.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_preempt_failures(count: usize) {
    host_mock::PREEMPT_FAILURES_REMAINING.store(count, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_frame_count() -> usize {
    host_mock::FRAME_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_retry_count() -> usize {
    host_mock::RETRY_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_last_frame_len() -> usize {
    host_mock::LAST_FRAME_LEN.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_copy_last_frame(dst: &mut [u8]) -> usize {
    host_mock::copy_last_frame(dst)
}

enum BitbangPinOwner {
    Owned(OwnedDigitalOutputPin),
    Raw(Stm32Pad),
}

/// Compute STM32F4 `GPIOx_BSRR` `(set_mask, reset_mask)` for `pin` (`0..16`).
#[must_use]
pub(crate) const fn bsrr_masks(pin: u32) -> Option<(u32, u32)> {
    if pin >= STM32_GPIO_PIN_LIMIT {
        return None;
    }
    Some((1_u32 << pin, 1_u32 << (pin + 16)))
}

/// A WS2812 strip driven directly by the CPU, on any digital pin.
///
/// Prefer [`Ws2812Strip`](super::Ws2812Strip) if your LEDs are on a pad it
/// supports. The [module documentation](super) compares the two.
///
/// <div class="warning">
///
/// This driver has not been tested on a controller yet. Check it with the wheel
/// off the ground before you rely on it.
///
/// </div>
///
/// # Effect on motor control
///
/// The VESC firmware controls the motor from an interrupt that runs thousands of
/// times per second, and delaying it disturbs the motor. Many WS2812 drivers
/// block interrupts for a whole frame, which is 1.5 ms for 50 LEDs.
///
/// This one blocks them for one high pulse at a time, at most about 0.8 µs, and
/// lets them run between bits. An interrupt can still start that much late, once
/// per bit. The effect on motor control has not been measured.
///
/// # Effect on your code
///
/// [`write`](Self::write) keeps the CPU busy until the frame is sent, about 30 µs
/// per RGB LED or 40 µs per RGBW LED. Lower-priority threads do not run in the
/// meantime. Call it from a worker that can spare the time.
///
/// It needs a [`FirmwareEffects`], which the SDK passes to code that may do slow
/// work. Callbacks that must return quickly, such as
/// [`ImuReadHandler`](crate::ImuReadHandler), receive a
/// [`NoSlowIo`](crate::NoSlowIo) instead, so writing LEDs from one is a compile
/// error rather than a control problem.
///
/// # Interrupted frames
///
/// An interrupt between two bits stretches the low gap. If the gap grows beyond
/// [`max_low_ns`](Ws2812BitbangTiming::max_low_ns), the driver gives up on the
/// frame, waits for the LEDs to reset, and starts again. After
/// [`max_retries`](Self::max_retries) extra attempts it returns
/// [`Preempted`](Ws2812BitbangError::Preempted).
///
/// Early WS2812s have been measured to reset after a gap of only about 6 µs, well
/// under the default limit of 35 µs. On those, an interrupt can split a frame
/// without the driver noticing, which looks like flicker. Lowering the limit
/// turns that into retries, but a long frame may then never get through. For
/// those LEDs, use [`Ws2812Strip`](super::Ws2812Strip).
///
/// # Examples
///
/// ```
/// use vescpkg_rs::stm32::ws2812::{Rgb, Ws2812Bitbang};
/// use vescpkg_rs::{DigitalOutputMode, DigitalPin, Firmware, FirmwareEffects};
///
/// fn open_strip(fw: &Firmware, io: &FirmwareEffects) -> Option<Ws2812Bitbang> {
///     let pin = fw
///         .gpio()
///         .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
///         .ok()?;
///     let mut strip = Ws2812Bitbang::try_open(pin, io).ok()?;
///     strip.write(&[Rgb::new(0, 40, 0); 8], io).ok()?;
///     Some(strip)
/// }
/// ```
#[must_use = "dropping Ws2812Bitbang drives the line LOW and releases the owned GPIO pin"]
pub struct Ws2812Bitbang {
    owner: BitbangPinOwner,
    #[cfg(target_arch = "arm")]
    bsrr: *mut u32,
    #[cfg(target_arch = "arm")]
    set_mask: u32,
    #[cfg(target_arch = "arm")]
    reset_mask: u32,
    color_order: ColorOrder,
    cycles_per_us: u32,
    timing: BitbangTimingCycles,
    max_retries: u8,
    last_frame_end: HighResInstant,
}

/// Wire bytes of a pixel slice. Cloning it restarts a frame without a buffer.
#[derive(Clone)]
struct PixelBytes<'a, P: Pixel> {
    pixels: core::slice::Iter<'a, P>,
    order: ColorOrder,
    current: Option<P::Wire>,
    index: usize,
}

impl<'a, P: Pixel> PixelBytes<'a, P> {
    fn new(pixels: &'a [P], order: ColorOrder) -> Self {
        Self {
            pixels: pixels.iter(),
            order,
            current: None,
            index: 0,
        }
    }
}

impl<P: Pixel> Iterator for PixelBytes<'_, P> {
    type Item = u8;

    fn next(&mut self) -> Option<u8> {
        loop {
            if let Some(&byte) = self
                .current
                .as_ref()
                .and_then(|wire| wire.as_ref().get(self.index))
            {
                self.index = self.index.saturating_add(1);
                return Some(byte);
            }
            let pixel = *self.pixels.next()?;
            self.current = Some(pixel.to_wire(self.order));
            self.index = 0;
        }
    }
}

// SAFETY: `Ws2812Bitbang` owns its underlying GPIO pin exclusively (`!Copy`,
// `!Clone`) and writes only to that pin's atomic `GPIOx_BSRR` bits during
// `&mut self` calls.
unsafe impl Send for Ws2812Bitbang {}

impl core::fmt::Debug for Ws2812Bitbang {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ws2812Bitbang")
            .field("color_order", &self.color_order)
            .field("cycles_per_us", &self.cycles_per_us)
            .field("max_retries", &self.max_retries)
            .finish_non_exhaustive()
    }
}

impl Ws2812Bitbang {
    /// Open a strip of WS2812 or WS2812B LEDs on `pin`.
    ///
    /// Get the pin from
    /// [`Gpio::into_digital_output`](crate::Gpio::into_digital_output). Use
    /// [`DigitalOutputMode::Output`](crate::DigitalOutputMode::Output) unless the
    /// board has a pull-up resistor on the data line, in which case use
    /// [`OpenDrain`](crate::DigitalOutputMode::OpenDrain).
    ///
    /// The strip takes over the pin. Get it back with
    /// [`into_pin`](Self::into_pin), or drop the strip to free it. The LEDs do not
    /// change until the first write.
    ///
    /// Opening takes about 100 µs, while the driver measures the CPU clock to
    /// work out its timing.
    ///
    /// # Errors
    ///
    /// Any error frees the pin.
    ///
    /// - [`PinUnavailable`](Ws2812BitbangError::PinUnavailable) if this board
    ///   does not have the pin.
    /// - [`OutputFailed`](Ws2812BitbangError::OutputFailed) if the firmware
    ///   refuses to drive it.
    /// - [`CycleCounterUnavailable`](Ws2812BitbangError::CycleCounterUnavailable)
    ///   if the CPU clock cannot be measured.
    pub fn try_open(
        pin: OwnedDigitalOutputPin,
        io: &FirmwareEffects,
    ) -> Result<Self, Ws2812BitbangError> {
        Self::try_open_with_timing(pin, Ws2812BitbangTiming::WS2812B, io)
    }

    /// Open a strip with specific signal timing, such as
    /// [`Ws2812BitbangTiming::SK6812`].
    ///
    /// Otherwise the same as [`try_open`](Self::try_open).
    ///
    /// # Errors
    ///
    /// The same as `try_open`, plus
    /// [`InvalidTiming`](Ws2812BitbangError::InvalidTiming) if `timing` fails
    /// [`Ws2812BitbangTiming::is_valid`].
    pub fn try_open_with_timing(
        mut pin: OwnedDigitalOutputPin,
        timing: Ws2812BitbangTiming,
        io: &FirmwareEffects,
    ) -> Result<Self, Ws2812BitbangError> {
        if !timing.is_valid() {
            return Err(Ws2812BitbangError::InvalidTiming);
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        if host_mock::FAIL_PIN_RESOLVE.load(Ordering::Acquire) {
            return Err(Ws2812BitbangError::PinUnavailable);
        }
        #[cfg(target_arch = "arm")]
        let (bsrr, set_mask, reset_mask) = {
            // SAFETY: `pin` (`OwnedDigitalOutputPin`) holds the exclusive runtime
            // GPIO lease for `pin.pin()` and is moved into `Self`.
            let pad = unsafe { Stm32Pad::from_pin(pin.pin()) }
                .ok_or(Ws2812BitbangError::PinUnavailable)?;
            let Some((set_mask, reset_mask)) = bsrr_masks(pad.pin()) else {
                return Err(Ws2812BitbangError::PinUnavailable);
            };
            (pad.bsrr_ptr(), set_mask, reset_mask)
        };
        #[cfg(not(target_arch = "arm"))]
        if bsrr_masks(pin.pin().raw().0).is_none() {
            return Err(Ws2812BitbangError::PinUnavailable);
        }
        pin.write(DigitalOutputLevel::Low)
            .map_err(|_| Ws2812BitbangError::OutputFailed)?;

        let clock = io.firmware().clock();
        let cycles_per_us = calibrate_cycles_per_us(clock);
        if cycles_per_us == 0 {
            return Err(Ws2812BitbangError::CycleCounterUnavailable);
        }
        let cycles = BitbangTimingCycles::from_cycles_per_us(cycles_per_us, timing)
            .ok_or(Ws2812BitbangError::InvalidTiming)?;

        Ok(Self {
            owner: BitbangPinOwner::Owned(pin),
            #[cfg(target_arch = "arm")]
            bsrr,
            #[cfg(target_arch = "arm")]
            set_mask,
            #[cfg(target_arch = "arm")]
            reset_mask,
            color_order: ColorOrder::Grb,
            cycles_per_us,
            timing: cycles,
            max_retries: DEFAULT_MAX_RETRIES,
            last_frame_end: current_high_res(clock),
        })
    }

    /// Open a strip on an STM32 pad that has no [`DigitalPin`] name.
    ///
    /// Use [`try_open`](Self::try_open) whenever the pin has a name, because the
    /// SDK can only check ownership of named pins. The pad becomes an output now
    /// and goes back to being an input when the strip is dropped.
    ///
    /// # Safety
    ///
    /// Until the strip is dropped, the caller must ensure that:
    ///
    /// - nothing else, including the firmware and [`Ws2812Strip`](super::Ws2812Strip),
    ///   uses the pad;
    /// - the clock for the pad's GPIO port is enabled in `RCC_AHB1ENR`;
    /// - driving the pad in the chosen `drive` mode cannot damage what is
    ///   connected to it.
    ///
    /// # Errors
    ///
    /// - [`InvalidTiming`](Ws2812BitbangError::InvalidTiming) if `timing` fails
    ///   [`Ws2812BitbangTiming::is_valid`].
    /// - [`PinUnavailable`](Ws2812BitbangError::PinUnavailable) if the pad number
    ///   is above 15.
    /// - [`CycleCounterUnavailable`](Ws2812BitbangError::CycleCounterUnavailable)
    ///   if the CPU clock cannot be measured.
    pub unsafe fn try_open_pad(
        mut pad: Stm32Pad,
        drive: OutputDrive,
        timing: Ws2812BitbangTiming,
        io: &FirmwareEffects,
    ) -> Result<Self, Ws2812BitbangError> {
        if !timing.is_valid() {
            return Err(Ws2812BitbangError::InvalidTiming);
        }
        let Some((set_mask, reset_mask)) = bsrr_masks(pad.pin()) else {
            return Err(Ws2812BitbangError::PinUnavailable);
        };
        #[cfg(not(target_arch = "arm"))]
        let _ = (set_mask, reset_mask);
        let clock = io.firmware().clock();
        let cycles_per_us = calibrate_cycles_per_us(clock);
        if cycles_per_us == 0 {
            return Err(Ws2812BitbangError::CycleCounterUnavailable);
        }
        let cycles = BitbangTimingCycles::from_cycles_per_us(cycles_per_us, timing)
            .ok_or(Ws2812BitbangError::InvalidTiming)?;
        #[cfg(target_arch = "arm")]
        let bsrr = pad.bsrr_ptr();

        #[cfg(target_arch = "arm")]
        {
            let mode = PAL_MODE_OUTPUT_MID_SPEED
                | match drive {
                    OutputDrive::OpenDrain => super::PAL_OPEN_DRAIN,
                    OutputDrive::PushPull => 0,
                };
            // SAFETY: caller guarantees exclusive pad ownership and electrical safety.
            unsafe {
                pad.clear();
                pad.set_mode(mode);
            }
        }
        #[cfg(not(target_arch = "arm"))]
        let _ = (&mut pad, drive);

        Ok(Self {
            owner: BitbangPinOwner::Raw(pad),
            #[cfg(target_arch = "arm")]
            bsrr,
            #[cfg(target_arch = "arm")]
            set_mask,
            #[cfg(target_arch = "arm")]
            reset_mask,
            color_order: ColorOrder::Grb,
            cycles_per_us,
            timing: cycles,
            max_retries: DEFAULT_MAX_RETRIES,
            last_frame_end: current_high_res(clock),
        })
    }

    /// Set the order in which the LEDs expect their colors.
    ///
    /// The default is [`ColorOrder::Grb`], which suits WS2812, WS2812B and SK6812
    /// LEDs. Change it if red and green come out swapped. It takes effect on the
    /// next [`write`](Self::write).
    pub fn with_color_order(mut self, order: ColorOrder) -> Self {
        self.color_order = order;
        self
    }

    /// Return the color order that [`write`](Self::write) uses.
    #[must_use]
    pub const fn color_order(&self) -> ColorOrder {
        self.color_order
    }

    /// Return the CPU clock speed measured when the strip was opened, in MHz.
    #[must_use]
    pub const fn cycles_per_us(&self) -> u32 {
        self.cycles_per_us
    }

    /// Return the pin this strip drives, or `None` if it was opened with
    /// [`try_open_pad`](Self::try_open_pad).
    #[must_use]
    pub const fn digital_pin(&self) -> Option<DigitalPin> {
        match &self.owner {
            BitbangPinOwner::Owned(pin) => Some(pin.pin()),
            BitbangPinOwner::Raw(_) => None,
        }
    }

    /// Set how many times to retry an interrupted frame. The default is 3.
    ///
    /// Each retry can take as long as the frame itself, so this limits how long a
    /// write can block. Use 0 to skip interrupted frames instead, which suits
    /// animations that will soon draw another.
    pub const fn set_max_retries(&mut self, retries: u8) {
        self.max_retries = retries;
    }

    /// Return how many times an interrupted frame is retried.
    #[must_use]
    pub const fn max_retries(&self) -> u8 {
        self.max_retries
    }

    /// Send bytes to the LEDs exactly as given.
    ///
    /// Most code should call [`write`](Self::write), which puts the colors in the
    /// right order. With this method that is your job: WS2812B LEDs expect green,
    /// red, then blue for each LED. [`color_order`](Self::color_order) has no
    /// effect here.
    ///
    /// Blocks until the frame is sent, about 10 µs per byte, after waiting for the
    /// LEDs to reset from the previous one. Does nothing if `bytes` is empty.
    ///
    /// Callbacks that must return quickly cannot call this, because they do not
    /// have a [`FirmwareEffects`]:
    ///
    /// ```compile_fail
    /// use vescpkg_rs::stm32::ws2812::Ws2812Bitbang;
    /// use vescpkg_rs::NoSlowIo;
    ///
    /// fn reject_in_imu_callback(strip: &mut Ws2812Bitbang, lock: &mut NoSlowIo) {
    ///     let _ = strip.write_bytes(&[0, 255, 0], lock);
    /// }
    /// ```
    ///
    /// # Errors
    ///
    /// [`Preempted`](Ws2812BitbangError::Preempted) if every attempt was
    /// interrupted for too long.
    pub fn write_bytes(
        &mut self,
        bytes: &[u8],
        io: &FirmwareEffects,
    ) -> Result<(), Ws2812BitbangError> {
        if bytes.is_empty() {
            return Ok(());
        }
        self.write_stream(&bytes.iter().copied(), io)
    }

    /// Show `pixels` on the strip, starting with the LED nearest the controller.
    ///
    /// Blocks until the frame is sent, about 30 µs per [`Rgb`](super::Rgb) LED or
    /// 40 µs per [`Rgbw`](super::Rgbw) LED, after waiting for the LEDs to reset
    /// from the previous one. An interrupted frame is sent again from the first
    /// pixel, which takes longer. See [`set_max_retries`](Self::set_max_retries).
    ///
    /// LEDs past the end of `pixels` keep their color, because this driver does
    /// not know how long the strip is. To turn them off, include
    /// [`Rgb::OFF`](super::Rgb::OFF) pixels for them. An empty slice does nothing.
    /// [`Ws2812Strip::write`](super::Ws2812Strip::write) differs on both points.
    ///
    /// # Errors
    ///
    /// [`Preempted`](Ws2812BitbangError::Preempted) if every attempt was
    /// interrupted for too long. The strip is still usable, but some LEDs may
    /// show part of the frame.
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::FirmwareEffects;
    /// use vescpkg_rs::stm32::ws2812::{Rgb, Ws2812Bitbang, Ws2812BitbangError};
    ///
    /// /// Light one LED of an eight-LED strip and turn the others off.
    /// fn show_position(
    ///     strip: &mut Ws2812Bitbang,
    ///     position: usize,
    ///     io: &FirmwareEffects,
    /// ) -> Result<(), Ws2812BitbangError> {
    ///     let mut pixels = [Rgb::OFF; 8];
    ///     if let Some(pixel) = pixels.get_mut(position) {
    ///         *pixel = Rgb::BLUE.scaled(32);
    ///     }
    ///     strip.write(&pixels, io)
    /// }
    /// ```
    pub fn write<P: Pixel>(
        &mut self,
        pixels: &[P],
        io: &FirmwareEffects,
    ) -> Result<(), Ws2812BitbangError> {
        if pixels.is_empty() {
            return Ok(());
        }
        self.write_stream(&PixelBytes::new(pixels, self.color_order), io)
    }

    fn write_stream<I>(&mut self, bytes: &I, io: &FirmwareEffects) -> Result<(), Ws2812BitbangError>
    where
        I: Iterator<Item = u8> + Clone,
    {
        let clock = io.firmware().clock();
        self.wait_remaining_latch(clock);

        let attempts = usize::from(self.max_retries).saturating_add(1);
        for attempt in 0..attempts {
            if self.transmit_frame_once(bytes.clone()) {
                self.last_frame_end = current_high_res(clock);
                return Ok(());
            }
            // Frame aborted mid-way: hold line LOW for a full latch reset with
            // interrupts enabled so the strip resets cleanly to pixel 0.
            self.drive_low_idle();
            wait_micros(clock, self.timing.reset_us);
            self.last_frame_end = current_high_res(clock);
            if attempt + 1 < attempts {
                #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
                host_mock::record_retry();
            }
        }
        Err(Ws2812BitbangError::Preempted)
    }

    /// Close the strip and get its pin back, set low.
    ///
    /// Returns `None` if the strip was opened with
    /// [`try_open_pad`](Self::try_open_pad). The LEDs keep their last color.
    #[must_use]
    pub fn into_pin(mut self) -> Option<OwnedDigitalOutputPin> {
        self.drive_low_idle();
        // Move the owner out cleanly without running Drop's teardown twice.
        let this = core::mem::ManuallyDrop::new(self);
        // SAFETY: `this` is wrapped in `ManuallyDrop`, so `owner` is read
        // exactly once and never dropped again.
        let owner = unsafe { core::ptr::read(&raw const this.owner) };
        match owner {
            BitbangPinOwner::Owned(pin) => Some(pin),
            BitbangPinOwner::Raw(mut pad) => {
                #[cfg(target_arch = "arm")]
                // SAFETY: returning the exclusively owned pad to input on close.
                unsafe {
                    pad.set_mode(super::PAL_MODE_INPUT);
                }
                let _ = &mut pad;
                None
            }
        }
    }

    fn drive_low_idle(&mut self) {
        #[cfg(target_arch = "arm")]
        // SAFETY: `bsrr` and `reset_mask` target only our exclusively owned pin.
        unsafe {
            write_bsrr(self.bsrr, self.reset_mask);
        }
        #[cfg(not(target_arch = "arm"))]
        if let BitbangPinOwner::Owned(pin) = &mut self.owner {
            let _ = pin.write(DigitalOutputLevel::Low);
        }
    }

    fn wait_remaining_latch(&self, clock: FirmwareClock) {
        let last_end = self.last_frame_end;
        let reset_us = u16::try_from(self.timing.reset_us).unwrap_or(1_000);
        let latch_seconds = f32::from(reset_us) * 1.0e-6_f32;
        #[cfg(target_arch = "arm")]
        {
            // Bounded spin with interrupts enabled; typical 30 Hz frames pass
            // immediately on the first check.
            let mut spins = 0_u32;
            while clock.high_res_elapsed_since(last_end).as_seconds() < latch_seconds {
                core::hint::spin_loop();
                spins = spins.wrapping_add(1);
                if spins > 200_000 {
                    break;
                }
            }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            let _ = (clock, last_end, latch_seconds);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn transmit_frame_once(&mut self, bytes: impl Iterator<Item = u8>) -> bool {
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `bsrr`, `set_mask`, and `reset_mask` belong to our
            // exclusively owned STM32F4 GPIO pin, and `DWT->CYCCNT` was
            // enabled and verified during `try_open`.
            unsafe {
                transmit_arm_per_bit(
                    self.bsrr,
                    self.set_mask,
                    self.reset_mask,
                    self.timing,
                    bytes,
                )
            }
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        {
            self.drive_low_idle();
            if host_mock::try_consume_preempt_failure() {
                return false;
            }
            host_mock::record_frame(bytes);
            true
        }
        #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
        {
            self.drive_low_idle();
            let _ = bytes;
            true
        }
    }
}

impl Drop for Ws2812Bitbang {
    fn drop(&mut self) {
        self.drive_low_idle();
        if let BitbangPinOwner::Raw(pad) = &mut self.owner {
            #[cfg(target_arch = "arm")]
            // SAFETY: returning the exclusively owned raw pad to input on drop.
            unsafe {
                pad.set_mode(super::PAL_MODE_INPUT);
            }
            let _ = pad;
        }
    }
}

#[cfg(target_arch = "arm")]
fn current_high_res(clock: FirmwareClock) -> HighResInstant {
    clock.high_res_now()
}

#[cfg(not(target_arch = "arm"))]
fn current_high_res(_clock: FirmwareClock) -> HighResInstant {
    HighResInstant::from_ticks(0)
}

#[cfg(target_arch = "arm")]
fn wait_micros(clock: FirmwareClock, micros: u32) {
    let target_s = f32::from(u16::try_from(micros).unwrap_or(1_000)) * 1.0e-6_f32;
    let start = clock.high_res_now();
    let mut spins = 0_u32;
    while clock.high_res_elapsed_since(start).as_seconds() < target_s {
        core::hint::spin_loop();
        spins = spins.wrapping_add(1);
        if spins > 200_000 {
            break;
        }
    }
}

#[cfg(not(target_arch = "arm"))]
fn wait_micros(_clock: FirmwareClock, _micros: u32) {}

#[cfg(target_arch = "arm")]
#[inline]
unsafe fn read_mmio(address: usize) -> u32 {
    // SAFETY: caller guarantees `address` is a valid, aligned Cortex-M4 MMIO register.
    unsafe { ptr::read_volatile(ptr::without_provenance(address)) }
}

#[cfg(target_arch = "arm")]
#[inline]
unsafe fn write_mmio(address: usize, value: u32) {
    // SAFETY: caller guarantees `address` is a valid, aligned Cortex-M4 MMIO register.
    unsafe { ptr::write_volatile(ptr::without_provenance_mut(address), value) }
}

#[cfg(target_arch = "arm")]
#[inline]
unsafe fn read_cyccnt() -> u32 {
    // SAFETY: `DWT_CYCCNT` is a read-only 32-bit Cortex-M4 cycle counter register.
    unsafe { read_mmio(DWT_CYCCNT) }
}

#[cfg(target_arch = "arm")]
#[inline]
unsafe fn write_bsrr(bsrr: *mut u32, mask: u32) {
    // SAFETY: `bsrr` points to `GPIOx_BSRR` for our exclusively owned pin.
    unsafe { ptr::write_volatile(bsrr, mask) }
}

#[cfg(target_arch = "arm")]
#[inline]
unsafe fn mask_interrupts() -> u32 {
    let primask: u32;
    // SAFETY: privileged Cortex-M4 interrupt save+mask; omitting `nomem` keeps
    // MMIO BSRR writes strictly ordered inside the critical section.
    unsafe {
        core::arch::asm!(
            "mrs {primask}, PRIMASK",
            "cpsid i",
            primask = out(reg) primask,
            options(nostack, preserves_flags),
        );
    }
    primask
}

#[cfg(target_arch = "arm")]
#[inline]
unsafe fn restore_interrupts(primask: u32) {
    // SAFETY: restores the exact `PRIMASK` captured by `mask_interrupts`;
    // omitting `nomem` prevents the compiler from sinking BSRR writes past it.
    unsafe {
        core::arch::asm!(
            "msr PRIMASK, {primask}",
            primask = in(reg) primask,
            options(nostack, preserves_flags),
        );
    }
}

#[cfg(target_arch = "arm")]
fn enable_dwt_cyccnt() -> bool {
    // SAFETY: enabling `CoreDebug->DEMCR.TRCENA` and `DWT->CTRL.CYCCNTENA` is
    // idempotent on Cortex-M4 and leaves any existing debugger trace active.
    unsafe {
        let demcr = read_mmio(COREDEBUG_DEMCR);
        if demcr & COREDEBUG_DEMCR_TRCENA == 0 {
            write_mmio(COREDEBUG_DEMCR, demcr | COREDEBUG_DEMCR_TRCENA);
        }
        let ctrl = read_mmio(DWT_CTRL);
        if ctrl & DWT_CTRL_CYCCNTENA == 0 {
            write_mmio(DWT_CTRL, ctrl | DWT_CTRL_CYCCNTENA);
        }
        let start = read_cyccnt();
        for _ in 0..64 {
            core::hint::spin_loop();
            if read_cyccnt() != start {
                return true;
            }
        }
    }
    false
}

#[cfg(target_arch = "arm")]
fn sample_clock_pair(clock: FirmwareClock) -> Option<(HighResInstant, u32)> {
    // Bracket the `high_res_now` call with two `CYCCNT` reads and reject if an
    // ISR fired across the bracket so the pair skew stays negligible.
    for _ in 0..8 {
        // SAFETY: `DWT->CYCCNT` was enabled by `enable_dwt_cyccnt`.
        let before = unsafe { read_cyccnt() };
        let now = clock.high_res_now();
        // SAFETY: `DWT->CYCCNT` was enabled by `enable_dwt_cyccnt`.
        let after = unsafe { read_cyccnt() };
        let span = after.wrapping_sub(before);
        if span <= 512 {
            return Some((now, before.wrapping_add(span / 2)));
        }
    }
    None
}

#[cfg(target_arch = "arm")]
#[cfg_attr(target_arch = "arm", inline(never))]
fn calibrate_cycles_per_us(clock: FirmwareClock) -> u32 {
    if !enable_dwt_cyccnt() {
        return 0;
    }
    let Some((t0, c0)) = sample_clock_pair(clock) else {
        return 0;
    };
    let mut spins = 0_u32;
    while clock.high_res_elapsed_since(t0).as_seconds() < 100.0e-6_f32 {
        core::hint::spin_loop();
        spins = spins.wrapping_add(1);
        if spins > 250_000 {
            return 0;
        }
    }
    let Some((t1, c1)) = sample_clock_pair(clock) else {
        return 0;
    };
    let dt_us_f = clock.high_res_elapsed_since(t0).as_seconds() * 1_000_000.0_f32;
    let _ = t1;
    let dcycles = c1.wrapping_sub(c0);
    if !(50.0_f32..=10_000.0_f32).contains(&dt_us_f) || dcycles == 0 {
        return 0;
    }
    let dt_us = vesc_protocol::buffer::saturating_trunc_f32_to_u32(dt_us_f + 0.5_f32);
    if dt_us < 50 {
        return 0;
    }
    let cycles_per_us = dcycles.saturating_add(dt_us / 2) / dt_us;
    if !(MIN_CALIBRATED_CYCLES_PER_US..=MAX_CALIBRATED_CYCLES_PER_US).contains(&cycles_per_us) {
        return 0;
    }
    cycles_per_us
}

#[cfg(not(target_arch = "arm"))]
fn calibrate_cycles_per_us(_clock: FirmwareClock) -> u32 {
    #[cfg(any(test, feature = "test-support"))]
    if host_mock::FAIL_CYCLE_COUNTER.load(Ordering::Acquire) {
        return 0;
    }
    // Nominal STM32F405 VESC clock rate (168 MHz) for host tests.
    168
}

/// Stream `bytes` MSB-first using per-bit `PRIMASK` masking around HIGH only.
///
/// # Safety
///
/// `bsrr` must be a valid `GPIOx_BSRR` pointer, `set_mask`/`reset_mask` must
/// address only the caller's exclusively owned output pin, and `DWT->CYCCNT`
/// must be running.
#[cfg(target_arch = "arm")]
#[inline(never)]
unsafe fn transmit_arm_per_bit(
    bsrr: *mut u32,
    set_mask: u32,
    reset_mask: u32,
    timing: BitbangTimingCycles,
    bytes: impl Iterator<Item = u8>,
) -> bool {
    // SAFETY: caller guarantees exclusive pin ownership on `bsrr`.
    unsafe { write_bsrr(bsrr, reset_mask) };

    let mut have_prev = false;
    let mut prev_rise = 0_u32;
    let mut prev_fall = 0_u32;

    for byte in bytes {
        let mut mask = 0x80_u8;
        while mask != 0 {
            let high_cycles = if byte & mask != 0 {
                timing.t1h
            } else {
                timing.t0h
            };
            if have_prev {
                // Interrupts remain ENABLED during the entire LOW gap.
                loop {
                    // SAFETY: `DWT->CYCCNT` is running per caller contract.
                    let now = unsafe { read_cyccnt() };
                    let low_elapsed = now.wrapping_sub(prev_fall);
                    if low_elapsed > timing.max_low {
                        return false;
                    }
                    if now.wrapping_sub(prev_rise) >= timing.period && low_elapsed >= timing.min_low
                    {
                        break;
                    }
                }
            }

            // SAFETY: critical section spans only the single-bit HIGH pulse
            // (<= ~0.80 us) and restores the caller's exact PRIMASK before exit.
            let (rise, fall) = unsafe {
                let primask = mask_interrupts();
                let rise = read_cyccnt();
                // Re-check after masking to close the window between the LOW
                // loop exit and `cpsid i`.
                if have_prev && rise.wrapping_sub(prev_fall) > timing.max_low {
                    restore_interrupts(primask);
                    return false;
                }
                write_bsrr(bsrr, set_mask);
                while read_cyccnt().wrapping_sub(rise) < high_cycles {}
                write_bsrr(bsrr, reset_mask);
                let fall = read_cyccnt();
                restore_interrupts(primask);
                (rise, fall)
            };

            prev_rise = rise;
            prev_fall = fall;
            have_prev = true;
            mask >>= 1;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DigitalOutputMode, DigitalPin};

    #[test]
    fn timing_cycles_scale_accurately_across_cortex_m_clocks() {
        // STM32F405 @ 168 MHz
        let f405 = BitbangTimingCycles::from_cycles_per_us(168, Ws2812BitbangTiming::WS2812B)
            .expect("168 MHz WS2812B");
        assert_eq!(f405.t0h, 59); // 351 ns
        assert_eq!(f405.t1h, 134); // 798 ns
        assert_eq!(f405.period, 210); // 1250 ns
        assert_eq!(f405.min_low, 76); // 452 ns
        assert_eq!(f405.max_low, 5_880); // 35 us
        assert_eq!(f405.reset_us, 300);

        // STM32F411 @ 100 MHz
        let f411 = BitbangTimingCycles::from_cycles_per_us(100, Ws2812BitbangTiming::WS2812B)
            .expect("100 MHz WS2812B");
        assert_eq!(f411.t0h, 35);
        assert_eq!(f411.t1h, 80);
        assert_eq!(f411.period, 125);

        // STM32F446 @ 180 MHz SK6812
        let sk = BitbangTimingCycles::from_cycles_per_us(180, Ws2812BitbangTiming::SK6812)
            .expect("180 MHz SK6812");
        assert_eq!(sk.t0h, 54);
        assert_eq!(sk.t1h, 108);
        assert_eq!(sk.period, 216);
        assert_eq!(sk.max_low, 9_000);

        // Out-of-range clocks and invalid timing fail cleanly
        assert!(
            BitbangTimingCycles::from_cycles_per_us(16, Ws2812BitbangTiming::WS2812B).is_none()
        );
        assert!(
            BitbangTimingCycles::from_cycles_per_us(1_000, Ws2812BitbangTiming::WS2812B).is_none()
        );
        let bad = Ws2812BitbangTiming {
            t0h_ns: 900,
            t1h_ns: 800,
            ..Ws2812BitbangTiming::WS2812B
        };
        assert!(!bad.is_valid());
        assert!(BitbangTimingCycles::from_cycles_per_us(168, bad).is_none());
    }

    #[test]
    fn bsrr_masks_match_stm32f4_set_and_reset_halves() {
        assert_eq!(bsrr_masks(0), Some((1 << 0, 1 << 16)));
        assert_eq!(bsrr_masks(6), Some((1 << 6, 1 << 22)));
        assert_eq!(bsrr_masks(15), Some((1 << 15, 1 << 31)));
        assert_eq!(bsrr_masks(16), None);
        assert_eq!(bsrr_masks(u32::MAX), None);
    }

    #[test]
    fn bitbang_owns_pin_lease_writes_frames_and_releases_on_drop() {
        let _guard = crate::gpio::lock_and_reset_leases();
        reset_host_state();
        let effects = FirmwareEffects::new_for_test();
        let fw = effects.firmware();

        let pin = fw
            .gpio()
            .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
            .expect("claim HW_1");
        let mut strip = Ws2812Bitbang::try_open(pin, &effects).expect("open bitbang");
        assert_eq!(strip.digital_pin(), Some(DigitalPin::HW_1));
        assert_eq!(strip.cycles_per_us(), 168);

        // Pin remains exclusively leased while strip is alive.
        assert_eq!(
            fw.gpio()
                .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
                .err(),
            Some(crate::GpioError::Busy)
        );

        let frame = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        strip.write_bytes(&frame, &effects).expect("write frame");
        assert_eq!(host_frame_count(), 1);
        assert_eq!(host_retry_count(), 0);
        assert_eq!(host_last_frame_len(), 6);
        let mut captured = [0_u8; 6];
        assert_eq!(host_copy_last_frame(&mut captured), 6);
        assert_eq!(captured, frame);

        // Empty slice is a no-op.
        strip.write_bytes(&[], &effects).expect("empty write");
        assert_eq!(host_frame_count(), 1);

        drop(strip);
        // Pin lease is released on drop.
        let reclaimed = fw
            .gpio()
            .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
            .expect("reclaim HW_1 after drop");
        drop(reclaimed);
    }

    #[test]
    fn bitbang_retries_on_preemption_and_fails_when_exhausted() {
        let _guard = crate::gpio::lock_and_reset_leases();
        reset_host_state();
        let effects = FirmwareEffects::new_for_test();
        let fw = effects.firmware();

        let pin = fw
            .gpio()
            .into_digital_output(DigitalPin::HW_2, DigitalOutputMode::Output)
            .expect("claim HW_2");
        let mut strip = Ws2812Bitbang::try_open(pin, &effects).expect("open bitbang");
        strip.set_max_retries(2);

        // Two preemptions followed by success on the 3rd attempt.
        set_host_preempt_failures(2);
        strip
            .write_bytes(&[0xaa, 0xbb, 0xcc], &effects)
            .expect("succeeds on 3rd attempt");
        assert_eq!(host_frame_count(), 1);
        assert_eq!(host_retry_count(), 2);

        // Three preemptions exhaust 1 + 2 attempts.
        set_host_preempt_failures(3);
        assert_eq!(
            strip.write_bytes(&[0x01, 0x02, 0x03], &effects),
            Err(Ws2812BitbangError::Preempted)
        );
        assert_eq!(host_frame_count(), 1);
        assert_eq!(host_retry_count(), 4);

        // Recovering the pin via `into_pin` keeps the lease owned until dropped.
        let recovered = strip.into_pin().expect("recover OwnedDigitalOutputPin");
        assert_eq!(recovered.pin(), DigitalPin::HW_2);
        assert_eq!(
            fw.gpio()
                .into_digital_output(DigitalPin::HW_2, DigitalOutputMode::Output)
                .err(),
            Some(crate::GpioError::Busy)
        );
        drop(recovered);
        assert!(
            fw.gpio()
                .into_digital_output(DigitalPin::HW_2, DigitalOutputMode::Output)
                .is_ok()
        );
    }

    #[test]
    fn bitbang_open_failure_releases_owned_pin_lease() {
        let _guard = crate::gpio::lock_and_reset_leases();
        reset_host_state();
        let effects = FirmwareEffects::new_for_test();
        let fw = effects.firmware();

        set_host_fail_cycle_counter(true);
        let pin = fw
            .gpio()
            .into_digital_output(DigitalPin::PPM, DigitalOutputMode::Output)
            .expect("claim PPM");
        assert_eq!(
            Ws2812Bitbang::try_open(pin, &effects).err(),
            Some(Ws2812BitbangError::CycleCounterUnavailable)
        );
        // Pin lease must be released on open error.
        set_host_fail_cycle_counter(false);
        set_host_fail_pin_resolve(true);
        let pin = fw
            .gpio()
            .into_digital_output(DigitalPin::PPM, DigitalOutputMode::Output)
            .expect("reclaim PPM");
        assert_eq!(
            Ws2812Bitbang::try_open(pin, &effects).err(),
            Some(Ws2812BitbangError::PinUnavailable)
        );
        // Still released after PinUnavailable.
        assert!(
            fw.gpio()
                .into_digital_output(DigitalPin::PPM, DigitalOutputMode::Output)
                .is_ok()
        );
    }

    #[test]
    fn bitbang_write_streams_pixels_matches_write_bytes_and_retries_full_frame() {
        use super::super::{Rgb, Rgbw};

        let _guard = crate::gpio::lock_and_reset_leases();
        reset_host_state();
        let effects = FirmwareEffects::new_for_test();
        let fw = effects.firmware();

        let pin = fw
            .gpio()
            .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
            .expect("claim HW_1");
        let mut strip = Ws2812Bitbang::try_open(pin, &effects).expect("open bitbang");
        assert_eq!(strip.color_order(), ColorOrder::Grb);

        // Empty slice is a no-op.
        strip.write::<Rgb>(&[], &effects).expect("empty write");
        assert_eq!(host_frame_count(), 0);

        let pixels = [Rgb::new(0x11, 0x22, 0x33), Rgb::new(0x44, 0x55, 0x66)];
        let grb_bytes = [0x22_u8, 0x11, 0x33, 0x55, 0x44, 0x66];
        strip.write(&pixels, &effects).expect("write GRB pixels");
        assert_eq!(host_frame_count(), 1);
        let mut from_write = [0_u8; 6];
        assert_eq!(host_copy_last_frame(&mut from_write), 6);
        assert_eq!(from_write, grb_bytes);

        strip
            .write_bytes(&grb_bytes, &effects)
            .expect("write raw GRB bytes");
        let mut from_write_bytes = [0_u8; 6];
        assert_eq!(host_copy_last_frame(&mut from_write_bytes), 6);
        assert_eq!(from_write, from_write_bytes);

        // Retry restarts from pixel 0 and sends the complete frame.
        set_host_preempt_failures(1);
        let retry_pixels = [Rgb::RED, Rgb::GREEN, Rgb::BLUE];
        strip
            .write(&retry_pixels, &effects)
            .expect("retry sends full frame");
        assert_eq!(host_retry_count(), 1);
        let mut retried = [0_u8; 9];
        assert_eq!(host_copy_last_frame(&mut retried), 9);
        assert_eq!(retried, [0, 255, 0, 255, 0, 0, 0, 0, 255]);

        // RGB order and RGBW (white byte always last).
        let mut strip = strip.with_color_order(ColorOrder::Rgb);
        assert_eq!(strip.color_order(), ColorOrder::Rgb);
        let rgbw = [Rgbw::new(0x10, 0x20, 0x30, 0x40), Rgbw::OFF];
        strip.write(&rgbw, &effects).expect("write RGBW pixels");
        let mut captured_rgbw = [0_u8; 8];
        assert_eq!(host_copy_last_frame(&mut captured_rgbw), 8);
        assert_eq!(captured_rgbw, [0x10, 0x20, 0x30, 0x40, 0, 0, 0, 0]);
        assert_eq!(host_last_frame_len(), 8);

        // Confirm iterator clones restart from byte 0 even after advancing.
        let mut iter = PixelBytes::new(&pixels, ColorOrder::Grb);
        assert_eq!(iter.next(), Some(0x22));
        let fresh = PixelBytes::new(&pixels, ColorOrder::Grb);
        let restarted = fresh.clone();
        assert!(restarted.eq(grb_bytes));
        assert_eq!(iter.next(), Some(0x11));
    }
}
