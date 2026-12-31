//! Safe STM32 timer + DMA WS2812 strip driver.
//!
//! Use [`Ws2812Strip`] directly from this module or through [`crate::leds`].
//! For `unsafe` direct access to the underlying timer/DMA registers without SDK
//! leasing, see [`crate::stm32::ws2812`].

#[cfg(not(target_arch = "arm"))]
extern crate alloc as host_alloc;

use core::mem::ManuallyDrop;

use vesc_leds::{LedStrip, Pattern, Pixel, PixelSink, PixelSource, Ws2812};

#[cfg(target_arch = "arm")]
use crate::stm32::DmaHalfWordBuffer;
use crate::stm32::ws2812::encode_bytes_exact;
#[cfg(not(target_arch = "arm"))]
use crate::stm32::ws2812::host_mock::{Stream, stream_for};
#[cfg(target_arch = "arm")]
use crate::stm32::{Stm32F4CircularDmaPwm as Stream, ws2812::stream_for};

pub use super::pin::{CustomOutputPin, GpioPort, OutputDrive, OutputPin, TimerChannel};
pub use crate::stm32::ws2812::{ONE_PULSE, RESET_PULSE, ZERO_PULSE, encode_byte, encode_bytes};

use super::pin::HardwareLease;

/// An error from [`Ws2812Strip`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Ws2812Error {
    /// The pulse count is below 2 or above 65,535, the most one DMA transfer
    /// can send.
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
    /// The strip stopped after an earlier error, or has already been stopped.
    NotOperational,
    /// DMA did not stop, or reported an error in the previous frame.
    QuiesceFailed,
    /// The closure passed to [`Ws2812Strip::paint`] returned `false`.
    EncodeFailed,
    /// DMA could not be started again with the new frame.
    RestartFailed,
    /// DMA could not be confirmed stopped during [`Ws2812Strip::try_stop`].
    /// The buffer and pin lease remain safely retained so you can retry.
    TeardownFailed,
    /// More pixels or bytes were written to a [`FrameWriter`] than the frame
    /// capacity declared for [`Ws2812Strip::draw`].
    TooManyPixels,
}

impl_error!(Ws2812Error {
    InvalidPulseCount => "WS2812 pulse count must be between 2 and u16::MAX",
    PeripheralBusy => "WS2812 output pin or shared STM32 timer is already owned",
    RuntimeUnavailable => "package runtime is unavailable for WS2812 peripheral leasing",
    AllocationFailed => "failed to allocate pinned WS2812 DMA pulse buffer",
    HardwareSetupFailed => "STM32 WS2812 timer/DMA setup failed",
    NotOperational => "WS2812 strip is not operational",
    QuiesceFailed => "STM32 WS2812 DMA quiesce failed",
    EncodeFailed => "WS2812 pulse encoder rejected the frame",
    RestartFailed => "STM32 WS2812 DMA restart failed",
    TeardownFailed => "STM32 WS2812 DMA teardown failed",
    TooManyPixels => "pixel write exceeds the frame buffer capacity",
});

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StripState {
    /// Pad and timer are leased; DMA has not been started yet.
    Idle,
    /// DMA is set up and has started (or finished) sending a frame.
    Running,
    /// DMA was cleanly quiesced and can be rewritten and restarted.
    Quiesced,
    /// Hardware error or stopped; refuses new frames.
    Faulted,
}

/// Dynamic DMA half-word storage without const-generic capacity bounds.
///
/// On ARM, backed directly by [`DmaHalfWordBuffer`] (`VESC_IF->malloc`).
/// On host targets, backed by a `Vec<u16>` so tests stay lean and stack-light.
#[derive(Debug)]
struct DynamicDmaPulses {
    #[cfg(target_arch = "arm")]
    words: Option<DmaHalfWordBuffer>,
    #[cfg(not(target_arch = "arm"))]
    words: host_alloc::vec::Vec<u16>,
    len: usize,
}

impl DynamicDmaPulses {
    const fn new() -> Self {
        Self {
            #[cfg(target_arch = "arm")]
            words: None,
            #[cfg(not(target_arch = "arm"))]
            words: host_alloc::vec::Vec::new(),
            len: 0,
        }
    }

    const fn len(&self) -> usize {
        self.len
    }

    fn capacity(&self) -> usize {
        #[cfg(target_arch = "arm")]
        {
            self.words.as_ref().map_or(0, DmaHalfWordBuffer::capacity)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            self.words.len()
        }
    }

    fn ensure_capacity(&mut self, pulse_count: usize) -> bool {
        if pulse_count == 0 {
            return false;
        }
        if self.capacity() < pulse_count {
            #[cfg(target_arch = "arm")]
            {
                let Some(buf) = DmaHalfWordBuffer::new(pulse_count) else {
                    return false;
                };
                self.words = Some(buf);
            }
            #[cfg(not(target_arch = "arm"))]
            {
                self.words.resize(pulse_count, 0);
            }
        }
        self.len = pulse_count;
        true
    }

    fn as_slice(&self) -> Option<&[u16]> {
        if self.len == 0 {
            return None;
        }
        #[cfg(target_arch = "arm")]
        {
            self.words.as_ref()?.as_slice(self.len)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            self.words.get(..self.len)
        }
    }

    fn as_mut_slice(&mut self) -> Option<&mut [u16]> {
        let len = self.len;
        if len == 0 {
            return None;
        }
        #[cfg(target_arch = "arm")]
        {
            self.words.as_mut()?.as_mut_slice(len)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            self.words.get_mut(..len)
        }
    }

    fn release(&mut self) {
        #[cfg(target_arch = "arm")]
        if let Some(buf) = self.words.take() {
            buf.release();
        }
        #[cfg(not(target_arch = "arm"))]
        self.words.clear();
        self.len = 0;
    }

    fn retain(&mut self) {
        #[cfg(target_arch = "arm")]
        if let Some(buf) = self.words.take() {
            buf.retain();
        }
        #[cfg(not(target_arch = "arm"))]
        self.words.clear();
        self.len = 0;
    }
}

impl PartialEq for DynamicDmaPulses {
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}

/// Streaming pixel writer passed to [`Ws2812Strip::draw`].
///
/// Implements [`PixelSink`] so pixels, slices, [`PixelSource`]s, and
/// declarative [`Pattern`]s encode straight into DMA pulse memory with zero
/// intermediate pixel buffer. Any unwritten pulses at the end of the frame are
/// padded to [`ZERO_PULSE`] (off) automatically.
pub struct FrameWriter<'a> {
    remaining: &'a mut [u16],
}

impl<'a> FrameWriter<'a> {
    fn new(data_pulses: &'a mut [u16]) -> Self {
        Self {
            remaining: data_pulses,
        }
    }

    /// Fill any unwritten trailing pulses with [`ZERO_PULSE`] (off).
    fn finish_zero_pad(self) {
        self.remaining.fill(ZERO_PULSE);
    }
}

impl PixelSink for FrameWriter<'_> {
    type Error = Ws2812Error;

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_wire_bytes(&mut self, bytes: &[u8]) -> Result<(), Ws2812Error> {
        let needed = bytes
            .len()
            .checked_mul(8)
            .ok_or(Ws2812Error::TooManyPixels)?;
        if self.remaining.len() < needed {
            return Err(Ws2812Error::TooManyPixels);
        }
        let current = core::mem::take(&mut self.remaining);
        let Some((dst, rest)) = current.split_at_mut_checked(needed) else {
            return Err(Ws2812Error::TooManyPixels);
        };
        encode_bytes_exact(dst, bytes);
        self.remaining = rest;
        Ok(())
    }
}

/// A WS2812 strip driven by an STM32 timer and DMA.
///
/// See the [`crate::leds`] module documentation for wiring and for help choosing
/// between this and [`Ws2812Bitbang`](super::Ws2812Bitbang).
///
/// Opening a strip claims its pad and timer without sending a frame. The DMA
/// pulse buffer lives on the firmware heap (two bytes per bit, allocated on the
/// first write or up front via [`reserve`](Self::reserve)), so moving a
/// `Ws2812Strip` is cheap and safe even while a frame is being transmitted.
///
/// # Closing
///
/// Dropping the strip stops the hardware and frees the pin. If the hardware
/// refuses to stop, dropping safely retains the buffer and pin lease until the
/// package stops so DMA can never read freed memory. Call
/// [`try_stop`](Self::try_stop) (or [`close`](Self::close)) when you want to
/// detect and retry teardown failures.
///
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
#[must_use = "dropping Ws2812Strip tears down DMA and releases its peripheral lease unless hardware stop fails; call try_stop to retry"]
pub struct Ws2812Strip {
    pin: OutputPin,
    drive: OutputDrive,
    storage: DynamicDmaPulses,
    state: StripState,
    /// Present until the hardware has stopped.
    lease: Option<HardwareLease>,
}

impl core::fmt::Debug for Ws2812Strip {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ws2812Strip")
            .field("pin", &self.pin)
            .field("drive", &self.drive)
            .field("state", &self.state)
            .field("pulse_count", &self.storage.len())
            .finish_non_exhaustive()
    }
}

impl PartialEq for Ws2812Strip {
    fn eq(&self, other: &Self) -> bool {
        self.pin == other.pin
            && self.drive == other.drive
            && self.state == other.state
            && self.storage == other.storage
    }
}

impl Ws2812Strip {
    /// Claim `pin` and its STM32 timer without starting DMA yet.
    ///
    /// The first [`write`](Self::write), [`write_pattern`](Self::write_pattern),
    /// or [`draw`](Self::draw) allocates the exact DMA pulse buffer needed and
    /// transmits immediately — no startup sleep is required. Call
    /// [`reserve`](Self::reserve) or [`reserve_bytes`](Self::reserve_bytes)
    /// right after `open` if you want allocation failures to surface at startup.
    ///
    /// # Errors
    ///
    /// - [`PeripheralBusy`](Ws2812Error::PeripheralBusy) if the pad or its timer
    ///   is already owned.
    /// - [`RuntimeUnavailable`](Ws2812Error::RuntimeUnavailable) if the package
    ///   runtime is unavailable.
    pub fn open(pin: OutputPin, drive: OutputDrive) -> Result<Self, Ws2812Error> {
        let lease = HardwareLease::try_claim(pin)?;
        Ok(Self {
            pin,
            drive,
            storage: DynamicDmaPulses::new(),
            state: StripState::Idle,
            lease: Some(lease),
        })
    }

    /// Pre-allocate DMA pulse storage for `leds` pixels of layout `P` without
    /// starting transmission.
    ///
    /// # Errors
    ///
    /// Returns [`InvalidPulseCount`](Ws2812Error::InvalidPulseCount),
    /// [`AllocationFailed`](Ws2812Error::AllocationFailed),
    /// [`NotOperational`](Ws2812Error::NotOperational), or
    /// [`QuiesceFailed`](Ws2812Error::QuiesceFailed).
    pub fn reserve<P: Pixel>(&mut self, leds: usize) -> Result<(), Ws2812Error> {
        let bytes = leds
            .checked_mul(P::CHANNELS)
            .ok_or(Ws2812Error::InvalidPulseCount)?;
        self.reserve_bytes(bytes)
    }

    /// Pre-allocate DMA pulse storage for `byte_count` wire bytes (`byte_count * 8 + 1`
    /// pulses) without starting transmission.
    ///
    /// # Errors
    ///
    /// Returns [`InvalidPulseCount`](Ws2812Error::InvalidPulseCount),
    /// [`AllocationFailed`](Ws2812Error::AllocationFailed),
    /// [`NotOperational`](Ws2812Error::NotOperational), or
    /// [`QuiesceFailed`](Ws2812Error::QuiesceFailed).
    pub fn reserve_bytes(&mut self, byte_count: usize) -> Result<(), Ws2812Error> {
        self.prepare_bytes(byte_count, &mut stream_for(self.pin))
            .map(|_| ())
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn prepare_bytes(
        &mut self,
        byte_count: usize,
        stream: &mut Stream,
    ) -> Result<&mut [u16], Ws2812Error> {
        let pulse_count = byte_count
            .checked_mul(8)
            .and_then(|bits| bits.checked_add(1))
            .ok_or(Ws2812Error::InvalidPulseCount)?;
        self.prepare_buffer(pulse_count, stream)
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

    /// Return the active number of pulses in the current frame (including the
    /// trailing reset pulse), or `0` before the first frame or reservation.
    #[must_use]
    pub const fn pulse_count(&self) -> usize {
        self.storage.len()
    }

    /// Return whether the strip is open and ready for frames (idle or running).
    #[must_use]
    pub const fn is_operational(&self) -> bool {
        self.lease.is_some() && matches!(self.state, StripState::Idle | StripState::Running)
    }

    /// Return whether the strip was stopped cleanly and can be restarted.
    #[must_use]
    pub const fn is_quiesced(&self) -> bool {
        matches!(self.state, StripState::Quiesced)
    }

    /// Stop sending, but keep the pin, the timer and the pulses.
    ///
    /// If a frame is being sent, it is cut short. Does nothing if the strip is
    /// already quiesced or idle. [`write`](Self::write), [`draw`](Self::draw),
    /// and [`paint`](Self::paint) handle this automatically.
    ///
    /// # Errors
    ///
    /// - [`NotOperational`](Ws2812Error::NotOperational) if the strip has failed
    ///   or was stopped.
    /// - [`QuiesceFailed`](Ws2812Error::QuiesceFailed) if DMA does not stop
    ///   cleanly. The strip then counts as failed.
    pub fn quiesce(&mut self) -> Result<(), Ws2812Error> {
        self.quiesce_stream(&mut stream_for(self.pin))
    }

    // Only pass the route resolved from this strip's leased pin. Keep it local
    // to the operation so quiesce and restart share one register map.
    fn quiesce_stream(&mut self, stream: &mut Stream) -> Result<(), Ws2812Error> {
        if self.lease.is_none() {
            return Err(Ws2812Error::NotOperational);
        }
        match self.state {
            StripState::Idle | StripState::Quiesced => return Ok(()),
            StripState::Running => {}
            StripState::Faulted => return Err(Ws2812Error::NotOperational),
        }
        // SAFETY: `self` exclusively owns this live stream and retains `self.storage`
        // even when `quiesce` fails.
        if unsafe { stream.quiesce() } {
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
    ///   quiesced, or has failed.
    /// - [`RestartFailed`](Ws2812Error::RestartFailed) if DMA does not start. The
    ///   strip then counts as failed.
    pub fn restart(&mut self) -> Result<(), Ws2812Error> {
        self.restart_stream(&mut stream_for(self.pin))
    }

    fn restart_stream(&mut self, stream: &mut Stream) -> Result<(), Ws2812Error> {
        if self.lease.is_none() {
            return Err(Ws2812Error::NotOperational);
        }
        match self.state {
            StripState::Quiesced => {}
            StripState::Idle | StripState::Running | StripState::Faulted => {
                return Err(Ws2812Error::NotOperational);
            }
        }
        let Some(pulses) = self.storage.as_slice() else {
            self.state = StripState::Faulted;
            return Err(Ws2812Error::RestartFailed);
        };
        // SAFETY: `self` exclusively owns the quiesced stream and keeps `self.storage`
        // live and immutable until the next successful quiesce or teardown.
        if unsafe { stream.restart(pulses) } {
            self.state = StripState::Running;
            Ok(())
        } else {
            self.state = StripState::Faulted;
            Err(Ws2812Error::RestartFailed)
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn prepare_buffer(
        &mut self,
        pulse_count: usize,
        stream: &mut Stream,
    ) -> Result<&mut [u16], Ws2812Error> {
        if pulse_count < 2 || pulse_count > usize::from(u16::MAX) {
            return Err(Ws2812Error::InvalidPulseCount);
        }
        if self.lease.is_none() || matches!(self.state, StripState::Faulted) {
            return Err(Ws2812Error::NotOperational);
        }
        if matches!(self.state, StripState::Running) {
            self.quiesce_stream(stream)?;
        }
        if self.storage.capacity() < pulse_count {
            if matches!(self.state, StripState::Quiesced) {
                // Tear down before freeing/replacing the DMA buffer so hardware
                // never references the old address.
                // SAFETY: `self` exclusively owns this quiesced stream.
                if !unsafe { stream.stop_ws2812() } {
                    self.state = StripState::Faulted;
                    return Err(Ws2812Error::QuiesceFailed);
                }
                self.state = StripState::Idle;
            }
            if !self.storage.ensure_capacity(pulse_count) {
                return Err(Ws2812Error::AllocationFailed);
            }
        } else {
            self.storage.len = pulse_count;
        }
        // Neither encoder can touch the reset slot, even on rejection or a shorter frame.
        let (reset, data) = self
            .storage
            .as_mut_slice()
            .and_then(<[_]>::split_last_mut)
            .ok_or(Ws2812Error::AllocationFailed)?;
        *reset = RESET_PULSE;
        Ok(data)
    }

    fn transmit_prepared(&mut self, stream: &mut Stream) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Idle => {
                let Some(pulses) = self.storage.as_mut_slice() else {
                    return Err(Ws2812Error::AllocationFailed);
                };
                // SAFETY: `self.lease` grants exclusive ownership of the pad,
                // timer, and DMA stream; `self.storage` does not move its buffer
                // and `Drop` retains it if teardown ever fails.
                if unsafe { stream.start_ws2812(self.drive, pulses) } {
                    self.state = StripState::Running;
                    Ok(())
                } else {
                    self.storage.release();
                    Err(Ws2812Error::HardwareSetupFailed)
                }
            }
            StripState::Quiesced => self.restart_stream(stream),
            StripState::Running | StripState::Faulted => Err(Ws2812Error::NotOperational),
        }
    }

    /// Fill `pulse_count` timer pulses (including the trailing reset pulse)
    /// directly, then transmit them.
    ///
    /// Most code should call [`write`](Self::write), [`write_pattern`](Self::write_pattern),
    /// or [`draw`](Self::draw). `encode` receives `pulse_count - 1` data pulses
    /// and returns `true` to transmit.
    ///
    /// # Errors
    ///
    /// Returns [`InvalidPulseCount`](Ws2812Error::InvalidPulseCount),
    /// [`AllocationFailed`](Ws2812Error::AllocationFailed),
    /// [`EncodeFailed`](Ws2812Error::EncodeFailed),
    /// [`NotOperational`](Ws2812Error::NotOperational),
    /// [`QuiesceFailed`](Ws2812Error::QuiesceFailed),
    /// [`HardwareSetupFailed`](Ws2812Error::HardwareSetupFailed), or
    /// [`RestartFailed`](Ws2812Error::RestartFailed).
    pub fn paint(
        &mut self,
        pulse_count: usize,
        encode: impl FnOnce(&mut [u16]) -> bool,
    ) -> Result<(), Ws2812Error> {
        let mut stream = stream_for(self.pin);
        if !encode(self.prepare_buffer(pulse_count, &mut stream)?) {
            return Err(Ws2812Error::EncodeFailed);
        }
        self.transmit_prepared(&mut stream)
    }

    /// Stream `byte_count` wire bytes directly into DMA pulses via a
    /// [`FrameWriter`] (`impl` [`PixelSink`]), zero-padding any unwritten tail
    /// and transmitting on return.
    ///
    /// Does nothing and returns `Ok(())` when `byte_count == 0`.
    ///
    /// # Errors
    ///
    /// Returns any error from `f` (such as [`TooManyPixels`](Ws2812Error::TooManyPixels))
    /// or hardware/allocation errors from DMA preparation and transmission.
    pub fn draw(
        &mut self,
        byte_count: usize,
        f: impl FnOnce(&mut FrameWriter<'_>) -> Result<(), Ws2812Error>,
    ) -> Result<(), Ws2812Error> {
        Ws2812::draw(self, byte_count, f)
    }

    /// Transmit raw wire-order bytes and latch the frame.
    ///
    /// An empty slice does nothing (matching
    /// [`Ws2812Bitbang::write_bytes`](super::Ws2812Bitbang::write_bytes)).
    ///
    /// # Errors
    ///
    /// Returns hardware, allocation, or pulse-count errors if the frame cannot
    /// be sent.
    pub fn write_bytes(&mut self, wire_bytes: &[u8]) -> Result<(), Ws2812Error> {
        self.draw(wire_bytes.len(), |out| out.write_wire_bytes(wire_bytes))
    }

    /// Show `pixels` on the strip, starting with the LED nearest the controller.
    ///
    /// Matches [`Ws2812Bitbang::write`](super::Ws2812Bitbang::write) semantics:
    /// sends exactly `pixels` (an empty slice does nothing). To blank trailing
    /// LEDs, include [`Grb::OFF`](super::Grb::OFF) pixels or pass a tuple such
    /// as `(&lit, SolidPixels::new(Grb::OFF, rest))` to
    /// [`write_source`](Self::write_source).
    ///
    /// # Errors
    ///
    /// Returns hardware, allocation, or pulse-count errors if the frame cannot
    /// be sent.
    pub fn write<P: Pixel>(&mut self, pixels: &[P]) -> Result<(), Ws2812Error> {
        self.write_bytes(P::slice_as_bytes(pixels))
    }

    /// Evaluate a declarative [`Pattern`] across `0..len` and stream each pixel
    /// straight into DMA memory with zero intermediate pixel buffer.
    ///
    /// # Errors
    ///
    /// Returns hardware, allocation, or pulse-count errors if the frame cannot
    /// be sent.
    pub fn write_pattern<P: Pixel>(
        &mut self,
        pattern: &impl Pattern,
        len: u8,
        phase: u8,
    ) -> Result<(), Ws2812Error> {
        Ws2812::write_pattern::<P>(self, pattern, len, phase)
    }

    /// Stream any composable [`PixelSource`] (slice, array,
    /// [`SolidPixels`](super::SolidPixels),
    /// [`ReversedPixels`](super::ReversedPixels), or a tuple of sources)
    /// straight into DMA memory.
    ///
    /// # Errors
    ///
    /// Returns hardware, allocation, or pulse-count errors if the frame cannot
    /// be sent.
    pub fn write_source(&mut self, source: &impl PixelSource) -> Result<(), Ws2812Error> {
        Ws2812::write_source(self, source)
    }

    /// Stop the hardware and free the pin and buffer without consuming `self`.
    ///
    /// Idempotent: calling `try_stop` on an already-stopped strip returns
    /// `Ok(())`. If DMA was never started (`Idle`), releases the lease without
    /// touching hardware.
    ///
    /// # Errors
    ///
    /// Returns [`TeardownFailed`](Ws2812Error::TeardownFailed) if DMA could not
    /// be confirmed stopped. The strip stays non-operational and retains its
    /// buffer and pin lease so you can call `try_stop` again later.
    pub fn try_stop(&mut self) -> Result<(), Ws2812Error> {
        if self.lease.is_none() {
            return Ok(());
        }
        let was_idle = matches!(self.state, StripState::Idle);
        self.state = StripState::Faulted;
        if !was_idle {
            // SAFETY: `self.lease` grants exclusive ownership of the stream,
            // and the memory and lease are released only once DMA has stopped.
            if !unsafe { stream_for(self.pin).stop_ws2812() } {
                return Err(Ws2812Error::TeardownFailed);
            }
        }
        self.storage.release();
        self.lease = None;
        Ok(())
    }

    /// Consuming wrapper around [`try_stop`](Self::try_stop) that hands `self`
    /// back on teardown failure.
    ///
    /// # Errors
    ///
    /// Gives `self` back if DMA did not stop so you can retry later.
    pub fn close(mut self) -> Result<(), Self> {
        if self.try_stop().is_ok() {
            Ok(())
        } else {
            Err(self)
        }
    }

    /// Borrow host fixture pulses for package-driver characterization.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    #[must_use]
    pub fn pulses_for_test(&self) -> &[u16] {
        self.storage.as_slice().unwrap_or_default()
    }
}

impl Ws2812 for Ws2812Strip {
    type Writer<'a> = FrameWriter<'a>;

    fn draw(
        &mut self,
        byte_count: usize,
        f: impl FnOnce(&mut FrameWriter<'_>) -> Result<(), Ws2812Error>,
    ) -> Result<(), Ws2812Error> {
        if byte_count == 0 {
            return Ok(());
        }
        let mut stream = stream_for(self.pin);
        let data = self.prepare_bytes(byte_count, &mut stream)?;
        let mut writer = FrameWriter::new(data);
        f(&mut writer)?;
        writer.finish_zero_pad();
        self.transmit_prepared(&mut stream)
    }
}

impl LedStrip for Ws2812Strip {
    type Error = Ws2812Error;

    #[inline]
    fn write_bytes(&mut self, wire_bytes: &[u8]) -> Result<(), Self::Error> {
        Self::write_bytes(self, wire_bytes)
    }
}

impl Drop for Ws2812Strip {
    fn drop(&mut self) {
        if self.try_stop().is_err() {
            // DMA may still be reading the pulses and driving the pad, so leak
            // both claims rather than let anything reuse them.
            self.storage.retain();
            let _ = ManuallyDrop::new(self.lease.take());
            #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
            crate::stm32::ws2812::host_mock::record_retained_buffer();
        }
    }
}
