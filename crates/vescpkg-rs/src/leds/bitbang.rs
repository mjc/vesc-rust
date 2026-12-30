//! WS2812 output from the CPU, for pins the timer driver cannot reach.
//!
//! The public documentation is on [`Ws2812Bitbang`] and in the parent module.
//!
//! Each bit is a high pulse whose length carries the value, followed by a low
//! gap whose length barely matters. Interrupts are therefore masked only during
//! the high pulse, and one that is already waiting runs in the next gap. The gap
//! is measured, because if it lasts too long the LEDs take it as the end of the
//! frame.

use core::ops::RangeInclusive;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};

use crate::stm32::Stm32Pad;
use crate::{
    DigitalOutputLevel, DigitalPin, FirmwareClock, FirmwareEffects, HighResInstant,
    OwnedDigitalOutputPin,
};

use super::{LedStrip, OutputDrive, Pixel};

#[cfg(target_arch = "arm")]
#[path = "bitbang_arm.rs"]
mod arm;
#[cfg(target_arch = "arm")]
use arm as backend;
#[cfg(not(target_arch = "arm"))]
use host_mock as backend;

/// How many times [`Ws2812Bitbang`] retries an interrupted frame by default.
pub const DEFAULT_MAX_RETRIES: u8 = 3;

/// CPU clock speeds that calibration accepts, in MHz.
const CALIBRATED_CYCLES_PER_US: RangeInclusive<u32> = 48..=600;

/// Signal timing for [`Ws2812Bitbang`].
///
/// Start from [`WS2812B`](Self::WS2812B) or [`SK6812`](Self::SK6812). To adjust
/// one value for an unusual strip, use struct update syntax:
///
/// ```
/// use vescpkg_rs::leds::Ws2812BitbangTiming;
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
    /// use vescpkg_rs::leds::Ws2812BitbangTiming;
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

/// A [`Ws2812BitbangTiming`] converted to CPU cycles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct BitbangTimingCycles {
    t0h: u32,
    t1h: u32,
    period: u32,
    min_low: u32,
    max_low: u32,
    reset_us: u16,
}

impl BitbangTimingCycles {
    fn new(cycles_per_us: u32, timing: Ws2812BitbangTiming) -> Option<Self> {
        if !timing.is_valid() || !CALIBRATED_CYCLES_PER_US.contains(&cycles_per_us) {
            return None;
        }
        // Rounds to the nearest cycle.
        let cycles = |ns| {
            let scaled = u64::from(cycles_per_us) * u64::from(ns);
            u32::try_from((scaled + 500) / 1_000).ok()
        };
        Some(Self {
            t0h: cycles(timing.t0h_ns)?,
            t1h: cycles(timing.t1h_ns)?,
            period: cycles(timing.period_ns)?,
            min_low: cycles(timing.min_low_ns)?,
            max_low: cycles(timing.max_low_ns)?,
            reset_us: u16::try_from(timing.reset_us).ok()?,
        })
    }
}

/// The low gap grew too long, so the LEDs may have taken it as the end of the
/// frame.
#[derive(Debug)]
struct FrameAborted;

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

/// Stands in for the hardware on the host, recording frames for tests.
#[cfg(not(target_arch = "arm"))]
#[cfg_attr(
    not(any(test, feature = "test-support")),
    allow(dead_code, reason = "only tests read the recorded frames")
)]
mod host_mock {
    use super::{
        AtomicBool, AtomicU8, AtomicUsize, BitbangTimingCycles, DigitalPin, FirmwareClock,
        FrameAborted, HighResInstant, Ordering, Stm32Pad, bsrr_masks,
    };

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

    pub(super) struct DataLine;

    impl DataLine {
        pub(super) unsafe fn for_pin(_pin: DigitalPin) -> Option<Self> {
            (!FAIL_PIN_RESOLVE.load(Ordering::Acquire)).then_some(Self)
        }

        pub(super) unsafe fn for_pad(pad: &Stm32Pad) -> Option<Self> {
            bsrr_masks(pad.pin()).map(|_| Self)
        }
    }

    pub(super) fn transmit(
        _line: &DataLine,
        _timing: &BitbangTimingCycles,
        bytes: &[u8],
    ) -> Result<(), FrameAborted> {
        let failures = PREEMPT_FAILURES_REMAINING.load(Ordering::Acquire);
        if let Some(remaining) = failures.checked_sub(1) {
            PREEMPT_FAILURES_REMAINING.store(remaining, Ordering::Release);
            return Err(FrameAborted);
        }
        FRAME_COUNT.fetch_add(1, Ordering::AcqRel);
        LAST_FRAME_LEN.store(bytes.len(), Ordering::Release);
        for (slot, &byte) in LAST_FRAME_BYTES.iter().zip(bytes) {
            slot.store(byte, Ordering::Release);
        }
        Ok(())
    }

    pub(super) fn record_retry() {
        RETRY_COUNT.fetch_add(1, Ordering::AcqRel);
    }

    /// Nominal STM32F405 clock speed.
    pub(super) fn calibrate_cycles_per_us(_clock: FirmwareClock) -> Option<u32> {
        (!FAIL_CYCLE_COUNTER.load(Ordering::Acquire)).then_some(168)
    }

    pub(super) const fn now(_clock: FirmwareClock) -> HighResInstant {
        HighResInstant::from_ticks(0)
    }

    pub(super) const fn wait_since(
        _clock: FirmwareClock,
        _start: HighResInstant,
        _micros: u16,
    ) -> bool {
        true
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

enum PinOwner {
    Digital(OwnedDigitalOutputPin),
    Pad(#[expect(dead_code, reason = "held so that dropping it resets the pad")] OutputPad),
}

/// A pad in output mode, which becomes an input again when dropped.
struct OutputPad(
    #[cfg_attr(
        not(target_arch = "arm"),
        expect(dead_code, reason = "the host has no pad to reset")
    )]
    Stm32Pad,
);

impl OutputPad {
    /// Drive `pad` low.
    ///
    /// # Safety
    ///
    /// The caller must exclusively own `pad`, and driving it must be safe for
    /// whatever is connected to it.
    unsafe fn new(mut pad: Stm32Pad, drive: OutputDrive) -> Self {
        #[cfg(target_arch = "arm")]
        // SAFETY: forwarded to the caller.
        unsafe {
            pad.clear();
            pad.set_mode(
                crate::stm32::ws2812::PAL_MODE_OUTPUT_MID_SPEED
                    | crate::stm32::ws2812::open_drain_bit(drive),
            );
        }
        #[cfg(not(target_arch = "arm"))]
        let _ = (&mut pad, drive);
        Self(pad)
    }
}

impl Drop for OutputPad {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        // SAFETY: `new` requires exclusive ownership of the pad.
        unsafe {
            self.0.set_mode(crate::stm32::ws2812::PAL_MODE_INPUT);
        }
    }
}

/// Return the bits of `GPIOx_BSRR` that set and reset `pin`, if it is below 16.
fn bsrr_masks(pin: u32) -> Option<(u32, u32)> {
    (pin < 16).then(|| (1 << pin, 1 << (pin + 16)))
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
/// use vescpkg_rs::leds::{Grb, Ws2812Bitbang};
/// use vescpkg_rs::{DigitalOutputMode, DigitalPin, Firmware, FirmwareEffects};
///
/// fn open_strip(fw: &Firmware, io: &FirmwareEffects) -> Option<Ws2812Bitbang> {
///     let pin = fw
///         .gpio()
///         .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
///         .ok()?;
///     let mut strip = Ws2812Bitbang::try_open(pin, io).ok()?;
///     strip.write(&[Grb::new(0, 40, 0); 8], io).ok()?;
///     Some(strip)
/// }
/// ```
#[must_use = "dropping Ws2812Bitbang releases its pin"]
pub struct Ws2812Bitbang {
    owner: PinOwner,
    /// Low whenever no frame is being sent.
    line: backend::DataLine,
    cycles_per_us: u32,
    timing: BitbangTimingCycles,
    max_retries: u8,
    last_frame_end: HighResInstant,
}

impl core::fmt::Debug for Ws2812Bitbang {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ws2812Bitbang")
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
    /// Opening takes about 500 µs, while the driver measures the CPU clock to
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
        // SAFETY: `pin` holds the exclusive lease and moves into the strip.
        let line = unsafe { backend::DataLine::for_pin(pin.pin()) }
            .ok_or(Ws2812BitbangError::PinUnavailable)?;
        pin.write(DigitalOutputLevel::Low)
            .map_err(|_| Ws2812BitbangError::OutputFailed)?;
        Self::new(PinOwner::Digital(pin), line, timing, io.firmware().clock())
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
        pad: Stm32Pad,
        drive: OutputDrive,
        timing: Ws2812BitbangTiming,
        io: &FirmwareEffects,
    ) -> Result<Self, Ws2812BitbangError> {
        // SAFETY: the caller owns the pad until the strip is dropped.
        let line = unsafe { backend::DataLine::for_pad(&pad) }
            .ok_or(Ws2812BitbangError::PinUnavailable)?;
        // SAFETY: the caller owns the pad and vouches for driving it.
        let pad = unsafe { OutputPad::new(pad, drive) };
        Self::new(PinOwner::Pad(pad), line, timing, io.firmware().clock())
    }

    fn new(
        owner: PinOwner,
        line: backend::DataLine,
        timing: Ws2812BitbangTiming,
        clock: FirmwareClock,
    ) -> Result<Self, Ws2812BitbangError> {
        let cycles_per_us = backend::calibrate_cycles_per_us(clock)
            .ok_or(Ws2812BitbangError::CycleCounterUnavailable)?;
        let timing = BitbangTimingCycles::new(cycles_per_us, timing)
            .ok_or(Ws2812BitbangError::InvalidTiming)?;
        Ok(Self {
            owner,
            line,
            cycles_per_us,
            timing,
            max_retries: DEFAULT_MAX_RETRIES,
            last_frame_end: backend::now(clock),
        })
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
            PinOwner::Digital(pin) => Some(pin.pin()),
            PinOwner::Pad(_) => None,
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
    /// Most code should call [`write`](Self::write), which takes colors. With this
    /// method the byte order is your job: WS2812B LEDs expect green, red, then
    /// blue for each LED.
    ///
    /// Blocks until the frame is sent, about 10 µs per byte, after waiting for the
    /// LEDs to reset from the previous one. Does nothing if `bytes` is empty.
    ///
    /// Callbacks that must return quickly cannot call this, because they do not
    /// have a [`FirmwareEffects`]:
    ///
    /// ```compile_fail
    /// use vescpkg_rs::leds::Ws2812Bitbang;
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
        let clock = io.firmware().clock();
        for attempt in 0..=self.max_retries {
            backend::wait_since(clock, self.last_frame_end, self.timing.reset_us);
            #[cfg(not(target_arch = "arm"))]
            if attempt > 0 {
                host_mock::record_retry();
            }
            #[cfg(target_arch = "arm")]
            let _ = attempt;
            let result = backend::transmit(&self.line, &self.timing, bytes);
            self.last_frame_end = backend::now(clock);
            if result.is_ok() {
                return Ok(());
            }
        }
        Err(Ws2812BitbangError::Preempted)
    }

    /// Show `pixels` on the strip, starting with the LED nearest the controller.
    ///
    /// Blocks until the frame is sent, about 30 µs per [`Grb`](super::Grb) LED or
    /// 40 µs per [`Grbw`](super::Grbw) LED, after waiting for the LEDs to reset
    /// from the previous one. An interrupted frame is sent again from the first
    /// pixel, which takes longer. See [`set_max_retries`](Self::set_max_retries).
    ///
    /// LEDs past the end of `pixels` keep their color, because this driver does
    /// not know how long the strip is. To turn them off, include
    /// [`Grb::OFF`](super::Grb::OFF) pixels for them. An empty slice does nothing.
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
    /// use vescpkg_rs::leds::{Grb, Ws2812Bitbang, Ws2812BitbangError};
    ///
    /// /// Light one LED of an eight-LED strip and turn the others off.
    /// fn show_position(
    ///     strip: &mut Ws2812Bitbang,
    ///     position: usize,
    ///     io: &FirmwareEffects,
    /// ) -> Result<(), Ws2812BitbangError> {
    ///     let mut pixels = [Grb::OFF; 8];
    ///     if let Some(pixel) = pixels.get_mut(position) {
    ///         *pixel = Grb::BLUE.scaled(32);
    ///     }
    ///     strip.write(&pixels, io)
    /// }
    /// ```
    pub fn write<P: Pixel>(
        &mut self,
        pixels: &[P],
        io: &FirmwareEffects,
    ) -> Result<(), Ws2812BitbangError> {
        self.write_bytes(P::slice_as_bytes(pixels), io)
    }

    /// Borrow this bitbang strip together with `io` as a universal [`LedStrip`].
    ///
    /// Generic display code written against [`LedStrip`] can then drive
    /// bitbang, DMA ([`Ws2812Strip`](super::Ws2812Strip)), and Cortex-M0 LCM
    /// strips identically, while still refusing to compile inside hot callbacks
    /// that lack [`FirmwareEffects`].
    #[must_use]
    pub fn with_io<'a>(&'a mut self, io: &'a FirmwareEffects) -> Ws2812BitbangSession<'a> {
        Ws2812BitbangSession { strip: self, io }
    }

    /// Close the strip and get its pin back, set low.
    ///
    /// Returns `None` if the strip was opened with
    /// [`try_open_pad`](Self::try_open_pad). The LEDs keep their last color.
    #[must_use]
    pub fn into_pin(self) -> Option<OwnedDigitalOutputPin> {
        match self.owner {
            PinOwner::Digital(pin) => Some(pin),
            PinOwner::Pad(_) => None,
        }
    }
}

/// Zero-cost borrow pairing a [`Ws2812Bitbang`] strip with [`FirmwareEffects`]
/// so it implements the universal [`LedStrip`] trait.
pub struct Ws2812BitbangSession<'a> {
    strip: &'a mut Ws2812Bitbang,
    io: &'a FirmwareEffects,
}

impl LedStrip for Ws2812BitbangSession<'_> {
    type Error = Ws2812BitbangError;

    fn write_bytes(&mut self, wire_bytes: &[u8]) -> Result<(), Self::Error> {
        self.strip.write_bytes(wire_bytes, self.io)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DigitalOutputMode, DigitalPin};

    #[test]
    fn timing_cycles_scale_accurately_across_cortex_m_clocks() {
        // STM32F405 @ 168 MHz
        let f405 =
            BitbangTimingCycles::new(168, Ws2812BitbangTiming::WS2812B).expect("168 MHz WS2812B");
        assert_eq!(f405.t0h, 59); // 351 ns
        assert_eq!(f405.t1h, 134); // 798 ns
        assert_eq!(f405.period, 210); // 1250 ns
        assert_eq!(f405.min_low, 76); // 452 ns
        assert_eq!(f405.max_low, 5_880); // 35 us
        assert_eq!(f405.reset_us, 300);

        // STM32F411 @ 100 MHz
        let f411 =
            BitbangTimingCycles::new(100, Ws2812BitbangTiming::WS2812B).expect("100 MHz WS2812B");
        assert_eq!(f411.t0h, 35);
        assert_eq!(f411.t1h, 80);
        assert_eq!(f411.period, 125);

        // STM32F446 @ 180 MHz SK6812
        let sk =
            BitbangTimingCycles::new(180, Ws2812BitbangTiming::SK6812).expect("180 MHz SK6812");
        assert_eq!(sk.t0h, 54);
        assert_eq!(sk.t1h, 108);
        assert_eq!(sk.period, 216);
        assert_eq!(sk.max_low, 9_000);

        // Out-of-range clocks and invalid timing fail cleanly
        assert!(BitbangTimingCycles::new(16, Ws2812BitbangTiming::WS2812B).is_none());
        assert!(BitbangTimingCycles::new(1_000, Ws2812BitbangTiming::WS2812B).is_none());
        let bad = Ws2812BitbangTiming {
            t0h_ns: 900,
            t1h_ns: 800,
            ..Ws2812BitbangTiming::WS2812B
        };
        assert!(!bad.is_valid());
        assert!(BitbangTimingCycles::new(168, bad).is_none());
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
    fn bitbang_write_sends_pixels_as_wire_bytes_and_retries_the_whole_frame() {
        use super::super::{Grb, Rgbw};

        let _guard = crate::gpio::lock_and_reset_leases();
        reset_host_state();
        let effects = FirmwareEffects::new_for_test();
        let pin = effects
            .firmware()
            .gpio()
            .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
            .expect("claim HW_1");
        let mut strip = Ws2812Bitbang::try_open(pin, &effects).expect("open bitbang");

        strip.write::<Grb>(&[], &effects).expect("empty write");
        assert_eq!(host_frame_count(), 0);

        set_host_preempt_failures(1);
        strip
            .write(&[Grb::new(0x11, 0x22, 0x33), Grb::RED], &effects)
            .expect("retry sends the whole frame");
        assert_eq!((host_frame_count(), host_retry_count()), (1, 1));
        let mut frame = [0; 6];
        assert_eq!(host_copy_last_frame(&mut frame), 6);
        assert_eq!(frame, [0x22, 0x11, 0x33, 0, 255, 0]);

        strip
            .write(&[Rgbw::new(1, 2, 3, 4)], &effects)
            .expect("write RGBW pixel");
        let mut frame = [0; 4];
        assert_eq!(host_copy_last_frame(&mut frame), 4);
        assert_eq!(frame, [1, 2, 3, 4]);
    }
}
