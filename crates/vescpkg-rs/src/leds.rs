//! STM32F4 output uses a [`DmaBuffer`] placed directly in package shared state
//! when `alloc` is disabled. With `alloc`, the driver grows its buffer on
//! demand using the global allocator.
#![doc = include_str!("leds/dma.md")]

pub mod dma;
pub(crate) mod pin;

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

/// Fixed, in-place DMA storage for a package's WS2812 output.
///
/// Place this in package shared state that is initialized in its final runtime
/// allocation. A package may claim the storage for one strip at a time.
pub struct DmaBuffer<const N: usize> {
    words: UnsafeCell<[u16; N]>,
    claimed: AtomicBool,
}

impl<const N: usize> core::fmt::Debug for DmaBuffer<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("DmaBuffer")
            .field("capacity", &N)
            .field("claimed", &self.is_claimed())
            .finish()
    }
}

impl<const N: usize> DmaBuffer<N> {
    /// Create a zeroed pulse buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            words: UnsafeCell::new([0; N]),
            claimed: AtomicBool::new(false),
        }
    }

    /// Return the fixed pulse capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Return whether a strip currently owns the buffer.
    #[must_use]
    pub fn is_claimed(&self) -> bool {
        self.claimed.load(Ordering::Acquire)
    }

    /// Claim this buffer and open a [`Ws2812Strip`] on `pin` without heap
    /// allocation.
    ///
    /// The claim is attached to the strip's peripheral lease:
    /// - If claiming the pin/timer fails, the claim is released immediately.
    /// - When [`Ws2812Strip::try_stop`] / [`Ws2812Strip::close`] / `Drop`
    ///   stops DMA cleanly, the claim is released automatically.
    /// - If DMA teardown fails on drop, the claim stays `true` permanently so
    ///   package stop can return [`crate::PackageStopDisposition::Retain`] and
    ///   keep the buffer alive.
    ///
    /// # Errors
    /// Returns [`Ws2812Error::BufferTooSmall`] when `N < 2`,
    /// [`Ws2812Error::PeripheralBusy`] if this buffer or the route is already
    /// in use, or [`Ws2812Error::RuntimeUnavailable`] outside a running package.
    ///
    /// # Safety
    /// The caller must keep this buffer at a stable address and must not move
    /// or drop it while [`Self::is_claimed`] returns `true` (for example, store
    /// it in package shared state and return
    /// [`crate::PackageStopDisposition::Retain`] from `VescPackage::stop`
    /// whenever `is_claimed()` is `true`).
    pub unsafe fn open_ws2812(
        &self,
        pin: OutputPin,
        drive: OutputDrive,
    ) -> Result<Ws2812Strip, Ws2812Error> {
        if N < 2 {
            return Err(Ws2812Error::BufferTooSmall);
        }
        if self
            .claimed
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(Ws2812Error::PeripheralBusy);
        }
        let claimed = core::ptr::NonNull::from(&self.claimed);
        // SAFETY: `claimed` was just transitioned false -> true above and the
        // caller guarantees `self` outlives the claim.
        let lease = unsafe { pin::HardwareLease::try_claim_with_buffer(pin, claimed) }?;
        // SAFETY: `self.words` contains N initialized halfwords at a stable
        // address protected by `lease`'s `BufferClaim`.
        let words = unsafe {
            core::ptr::NonNull::slice_from_raw_parts(
                core::ptr::NonNull::new_unchecked(self.words.get().cast::<u16>()),
                N,
            )
        };
        // SAFETY: `words` remains valid and exclusively owned until `lease` drops.
        unsafe { Ws2812Strip::open_with_lease_and_buffer(pin, drive, lease, words) }
    }

    /// Release a claim after a test resets the mock WS2812 backend.
    ///
    /// # Safety
    /// No DMA transfer may still be accessing this buffer.
    #[cfg(any(test, feature = "test-support"))]
    pub unsafe fn release_after_stop(&self) {
        self.claimed.store(false, Ordering::Release);
    }
}

impl<const N: usize> Default for DmaBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

// SAFETY: claims serialize all DMA mutation; unclaimed buffers are never read
// or written through the interior pointer.
unsafe impl<const N: usize> Send for DmaBuffer<N> {}
// SAFETY: shared access exposes only capacity and the atomic claim state.
unsafe impl<const N: usize> Sync for DmaBuffer<N> {}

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

#[cfg(test)]
mod tests;
