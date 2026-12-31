//! STM32F4 timer and DMA output at an 84 MHz timer clock.
//!
//! Implement [`Lease`] for board-specific pin and resource ownership.
//! [`Ws2812Strip::open_with_buffer`] accepts static DMA memory without `alloc`.
//! With `alloc`, [`Ws2812Strip::open`] uses a growable buffer from the global
//! allocator.

#[cfg(feature = "alloc")]
extern crate alloc;

#[cfg(feature = "alloc")]
mod buffer;
mod encoding;
#[cfg(not(target_arch = "arm"))]
pub mod host;
mod pwm;
mod routing;

#[cfg(feature = "alloc")]
pub use buffer::DmaHalfWordBuffer;
pub use encoding::{ONE_PULSE, RESET_PULSE, ZERO_PULSE, encode_byte, encode_bytes};
pub use pwm::{Stm32F4CircularDmaPwm, Stm32F4CircularDmaPwmConfig};
pub use routing::{CustomOutputPin, GpioPort, OutputDrive, OutputPin, TimerChannel};

use crate::{LedStrip, Pattern, Pixel, PixelSink, PixelSource, Ws2812};
use core::{mem::ManuallyDrop, ptr::NonNull};
use encoding::encode_bytes_exact;
#[cfg(not(target_arch = "arm"))]
use host::host_mock::{Stream, stream_for};
#[cfg(target_arch = "arm")]
use {pwm::Stm32F4CircularDmaPwm as Stream, routing::stream_for};

/// Board-owned guard for one pad, its timer and DMA1 stream.
///
/// # Safety
///
/// A successful claim must exclude conflicting use until the guard drops.
/// The board must provide the STM32F4 register map, clock the GPIO port,
/// and allocate buffers from DMA1-accessible RAM. Pad configuration must
/// not unwind or reenter the strip while DMA is being armed.
pub unsafe trait Lease: Sized {
    /// Claim the pad, whole timer and associated DMA stream without starting it.
    ///
    /// # Errors
    /// Return [`Ws2812Error::PeripheralBusy`] if any resource is in use.
    fn try_claim(pin: OutputPin) -> Result<Self, Ws2812Error>;

    /// Board-specific mode for a floating input after teardown.
    #[cfg(target_arch = "arm")]
    const INPUT_MODE: u32;

    /// Board-specific AF2 output mode.
    #[cfg(target_arch = "arm")]
    fn output_mode(drive: OutputDrive) -> u32;

    /// Apply the supplied GPIO mode.
    ///
    /// # Safety
    /// The caller must exclusively own the specified live port and pad and
    /// supply a mode valid for the board.
    #[cfg(target_arch = "arm")]
    unsafe fn set_pad_mode(gpio: usize, pin: u32, mode: u32);
}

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
    /// Fixed storage is missing or too small for the requested frame.
    BufferTooSmall,
    /// The heap has no room for the pulse buffer, which takes two bytes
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

impl core::fmt::Display for Ws2812Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidPulseCount => "WS2812 pulse count must be between 2 and u16::MAX",
            Self::PeripheralBusy => "WS2812 output pin or shared STM32 timer is already owned",
            Self::RuntimeUnavailable => {
                "package runtime is unavailable for WS2812 peripheral leasing"
            }
            Self::BufferTooSmall => "WS2812 frame exceeds fixed DMA storage",
            Self::AllocationFailed => "failed to allocate pinned WS2812 DMA pulse buffer",
            Self::HardwareSetupFailed => "STM32 WS2812 timer/DMA setup failed",
            Self::NotOperational => "WS2812 strip is not operational",
            Self::QuiesceFailed => "STM32 WS2812 DMA quiesce failed",
            Self::EncodeFailed => "WS2812 pulse encoder rejected the frame",
            Self::RestartFailed => "STM32 WS2812 DMA restart failed",
            Self::TeardownFailed => "STM32 WS2812 DMA teardown failed",
            Self::TooManyPixels => "pixel write exceeds the frame buffer capacity",
        })
    }
}

impl core::error::Error for Ws2812Error {}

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

/// Identifies whether [`DmaPulses::words`] points to caller-owned fixed memory
/// or a [`DmaHalfWordBuffer`] allocation owned by the strip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StorageKind {
    Fixed,
    #[cfg(feature = "alloc")]
    Heap,
}

/// Raw pointer and active pulse count for the strip's DMA storage.
///
/// The strip keeps [`StorageKind`] alongside its other single-byte fields so
/// this struct stays two pointers plus one length word (12 bytes on 32-bit ARM).
/// Keeping only the address while the peripheral is reading avoids creating a
/// Rust reference that conflicts with concurrent DMA reads.
#[derive(Default)]
struct DmaPulses {
    words: Option<NonNull<[u16]>>,
    len: usize,
}

// SAFETY: `Fixed` is an exclusively held slice of `u16` and `Heap` uniquely
// owns a `Box<[u16]>`. The strip also requires a `Send` lease to move.
unsafe impl Send for DmaPulses {}
// SAFETY: A shared borrow only permits reading pulses. Mutation requires
// exclusive strip access and a stopped stream.
unsafe impl Sync for DmaPulses {}

impl DmaPulses {
    fn capacity(&self) -> usize {
        self.words.map_or(0, NonNull::len)
    }

    fn as_slice(&self) -> Option<&[u16]> {
        // SAFETY: the lease, permanent slice, or heap allocation outlives this borrow.
        unsafe { self.words?.as_ref() }.get(..self.len)
    }

    fn as_mut_slice(&mut self) -> Option<&mut [u16]> {
        // SAFETY: only called after quiescing DMA, with exclusive access to the
        // live lease, permanent slice, or heap allocation.
        unsafe { self.words?.as_mut() }.get_mut(..self.len)
    }
}

impl PartialEq for DmaPulses {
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
/// See [`OutputPin`] for routing and [`Lease`] for board requirements.
///
/// A frame takes eight half-words per wire byte plus a final low pulse.
/// Moving the strip leaves its DMA storage at the same address.
///
/// # Closing
///
/// Dropping the strip stops the hardware and frees the pin. If the hardware
/// refuses to stop, dropping permanently retains the buffer and lease so
/// DMA can never read freed memory. Call
/// [`try_stop`](Self::try_stop) (or [`close`](Self::close)) when you want to
/// detect and retry teardown failures.
#[must_use = "dropping Ws2812Strip tears down DMA and releases its peripheral lease unless hardware stop fails; call try_stop to retry"]
pub struct Ws2812Strip<L: Lease> {
    pin: OutputPin,
    drive: OutputDrive,
    storage_kind: StorageKind,
    state: StripState,
    storage: DmaPulses,
    /// Present until the hardware has stopped.
    lease: Option<L>,
}

impl<L: Lease> core::fmt::Debug for Ws2812Strip<L> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ws2812Strip")
            .field("pin", &self.pin)
            .field("drive", &self.drive)
            .field("state", &self.state)
            .field("pulse_count", &self.storage.len)
            .finish_non_exhaustive()
    }
}

impl<L: Lease> PartialEq for Ws2812Strip<L> {
    fn eq(&self, other: &Self) -> bool {
        self.pin == other.pin
            && self.drive == other.drive
            && self.state == other.state
            && self.storage == other.storage
    }
}

impl<L: Lease> Ws2812Strip<L> {
    /// Claim `pin` and its STM32 timer without starting DMA yet.
    ///
    /// # Errors
    /// Returns a resource error if the route is busy. Without `alloc`, returns
    /// [`Ws2812Error::BufferTooSmall`]; use [`open_with_buffer`](Self::open_with_buffer)
    /// to supply fixed DMA storage.
    pub fn open(pin: OutputPin, drive: OutputDrive) -> Result<Self, Ws2812Error> {
        let lease = L::try_claim(pin)?;
        Self::from_buffer(pin, drive, lease, None)
    }

    /// Drive a strip from an exclusive static slice in DMA-accessible RAM.
    /// The driver never grows or replaces this slice, even with `alloc`.
    ///
    /// # Errors
    /// Returns a lease error or [`Ws2812Error::BufferTooSmall`] for fewer
    /// than two pulse slots.
    pub fn open_with_buffer(
        pin: OutputPin,
        drive: OutputDrive,
        words: &'static mut [u16],
    ) -> Result<Self, Ws2812Error> {
        Self::from_buffer(pin, drive, L::try_claim(pin)?, Some(NonNull::from(words)))
    }

    /// Drive a strip from package-owned fixed DMA memory using an already-claimed
    /// lease so dropping the lease releases the external buffer claim after clean
    /// teardown (and leaking it on failed teardown retains the claim permanently).
    ///
    /// # Errors
    /// Returns [`Ws2812Error::BufferTooSmall`] for fewer than two pulse slots.
    /// On error, `lease` is dropped immediately.
    ///
    /// # Safety
    /// `words` must point to a stable, exclusive slice of initialized DMA
    /// halfwords that remains alive until `lease` drops.
    pub unsafe fn open_with_lease_and_buffer(
        pin: OutputPin,
        drive: OutputDrive,
        lease: L,
        words: NonNull<[u16]>,
    ) -> Result<Self, Ws2812Error> {
        Self::from_buffer(pin, drive, lease, Some(words))
    }

    fn from_buffer(
        pin: OutputPin,
        drive: OutputDrive,
        lease: L,
        buffer: Option<NonNull<[u16]>>,
    ) -> Result<Self, Ws2812Error> {
        let storage_kind = match buffer {
            Some(ptr) if ptr.len() >= 2 => StorageKind::Fixed,
            #[cfg(feature = "alloc")]
            None => StorageKind::Heap,
            _ => return Err(Ws2812Error::BufferTooSmall),
        };
        Ok(Self {
            pin,
            drive,
            storage_kind,
            state: StripState::Idle,
            storage: DmaPulses {
                words: buffer,
                len: 0,
            },
            lease: Some(lease),
        })
    }

    fn release_storage(&mut self) {
        let words = self.storage.words.take();
        self.storage.len = 0;
        #[cfg(feature = "alloc")]
        if matches!(self.storage_kind, StorageKind::Heap)
            && let Some(ptr) = words
        {
            // SAFETY: `storage_kind == Heap` guarantees `ptr` came from
            // `DmaHalfWordBuffer::into_raw`, and `take` ensures it is freed once.
            unsafe { DmaHalfWordBuffer::from_raw(ptr) }.release();
        }
        #[cfg(not(feature = "alloc"))]
        let _ = words;
    }

    /// Check or reserve DMA pulse storage for `leds` pixels of layout `P` without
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

    /// Check or reserve DMA pulse storage for `byte_count` wire bytes (`byte_count * 8 + 1`
    /// pulses) without starting transmission.
    ///
    /// # Errors
    ///
    /// Returns [`InvalidPulseCount`](Ws2812Error::InvalidPulseCount),
    /// [`AllocationFailed`](Ws2812Error::AllocationFailed),
    /// [`NotOperational`](Ws2812Error::NotOperational), or
    /// [`QuiesceFailed`](Ws2812Error::QuiesceFailed).
    pub fn reserve_bytes(&mut self, byte_count: usize) -> Result<(), Ws2812Error> {
        self.prepare_bytes(byte_count, &mut stream_for::<L>(self.pin))
            .map(|_| ())
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn prepare_bytes(
        &mut self,
        byte_count: usize,
        stream: &mut Stream<L>,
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
        self.storage.len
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
        self.quiesce_stream(&mut stream_for::<L>(self.pin))
    }

    // Only pass the route resolved from this strip's leased pin. Keep it local
    // to the operation so quiesce and restart share one register map.
    fn quiesce_stream(&mut self, stream: &mut Stream<L>) -> Result<(), Ws2812Error> {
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
        self.restart_stream(&mut stream_for::<L>(self.pin))
    }

    fn restart_stream(&mut self, stream: &mut Stream<L>) -> Result<(), Ws2812Error> {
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
        stream: &mut Stream<L>,
    ) -> Result<&mut [u16], Ws2812Error> {
        if pulse_count < 2 || pulse_count > usize::from(u16::MAX) {
            return Err(Ws2812Error::InvalidPulseCount);
        }
        if self.lease.is_none() || matches!(self.state, StripState::Faulted) {
            return Err(Ws2812Error::NotOperational);
        }
        // Reject an oversized frame before disturbing an in-flight transfer.
        if matches!(self.storage_kind, StorageKind::Fixed) && self.storage.capacity() < pulse_count
        {
            return Err(Ws2812Error::BufferTooSmall);
        }
        if matches!(self.state, StripState::Running) {
            self.quiesce_stream(stream)?;
        }
        #[cfg(feature = "alloc")]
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
            let next = DmaHalfWordBuffer::new(pulse_count).ok_or(Ws2812Error::AllocationFailed)?;
            self.release_storage();
            self.storage.words = Some(next.into_raw());
        }
        self.storage.len = pulse_count;
        // Neither encoder can touch the reset slot, even on rejection or a shorter frame.
        let (reset, data) = self
            .storage
            .as_mut_slice()
            .and_then(<[_]>::split_last_mut)
            .ok_or(Ws2812Error::AllocationFailed)?;
        *reset = RESET_PULSE;
        Ok(data)
    }

    fn transmit_prepared(&mut self, stream: &mut Stream<L>) -> Result<(), Ws2812Error> {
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
                    self.storage.len = 0;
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
        let mut stream = stream_for::<L>(self.pin);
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

    /// Start sending raw wire-order bytes. An empty slice does nothing.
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
    /// Sends exactly `pixels` (an empty slice does nothing). To blank trailing
    /// LEDs, include [`Grb::OFF`](crate::Grb::OFF) pixels or pass a tuple such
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
    /// [`SolidPixels`](crate::SolidPixels),
    /// [`ReversedPixels`](crate::ReversedPixels), or a tuple of sources)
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
            if !unsafe { stream_for::<L>(self.pin).stop_ws2812() } {
                return Err(Ws2812Error::TeardownFailed);
            }
        }
        self.release_storage();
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

impl<L: Lease> Ws2812 for Ws2812Strip<L> {
    type Writer<'a> = FrameWriter<'a>;

    fn draw(
        &mut self,
        byte_count: usize,
        f: impl FnOnce(&mut FrameWriter<'_>) -> Result<(), Ws2812Error>,
    ) -> Result<(), Ws2812Error> {
        if byte_count == 0 {
            return Ok(());
        }
        let mut stream = stream_for::<L>(self.pin);
        let data = self.prepare_bytes(byte_count, &mut stream)?;
        let mut writer = FrameWriter::new(data);
        f(&mut writer)?;
        writer.finish_zero_pad();
        self.transmit_prepared(&mut stream)
    }
}

impl<L: Lease> LedStrip for Ws2812Strip<L> {
    type Error = Ws2812Error;

    #[inline]
    fn write_bytes(&mut self, wire_bytes: &[u8]) -> Result<(), Self::Error> {
        Self::write_bytes(self, wire_bytes)
    }
}

impl<L: Lease> Drop for Ws2812Strip<L> {
    fn drop(&mut self) {
        if self.try_stop().is_err() {
            // DMA may still be reading the pulses and driving the pad, so leak
            // both claims rather than let anything reuse them.
            self.storage = DmaPulses::default();
            let _ = ManuallyDrop::new(self.lease.take());
            #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
            host::host_mock::record_retained_buffer();
        }
    }
}

#[cfg(target_arch = "arm")]
impl<L: Lease> Stm32F4CircularDmaPwm<L> {
    /// # Safety
    /// Caller must own this WS2812 route and keep its pulse buffer live until stopped.
    pub unsafe fn start_ws2812(&mut self, drive: OutputDrive, pulses: &mut [u16]) -> bool {
        // SAFETY: the caller supplies an exclusive route and stable buffer.
        unsafe {
            self.setup(
                L::output_mode(drive),
                L::INPUT_MODE,
                routing::TIM_PERIOD,
                pulses,
            )
        }
    }

    /// # Safety
    /// Caller must retain the exclusive route and live buffer on failure.
    #[inline(never)]
    pub unsafe fn stop_ws2812(&mut self) -> bool {
        // SAFETY: the caller owns the live stream until shutdown succeeds.
        unsafe { self.teardown(L::INPUT_MODE) }
    }
}

#[cfg(test)]
mod tests;
