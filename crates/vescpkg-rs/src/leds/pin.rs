//! VESC GPIO and timer ownership for the STM32F4 transmitter.
use core::ptr::NonNull;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicU8;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::GpioError;
use crate::gpio::PadLease;

use super::{OutputPin, Ws2812Error};

#[cfg(not(target_arch = "arm"))]
static WS2812_LEASES: AtomicU8 = AtomicU8::new(0);

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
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
    fn try_claim(pin: OutputPin) -> Result<Self, Ws2812Error> {
        #[cfg(target_arch = "arm")]
        let bits =
            crate::runtime::current_callback_flags().ok_or(Ws2812Error::RuntimeUnavailable)?;
        #[cfg(not(target_arch = "arm"))]
        let bits = &WS2812_LEASES;

        // Setup and teardown reset the whole timer, so its channels share a bit.
        let mask = if pin.uses_tim4() { 1 << 0 } else { 1 << 1 };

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

/// Releases an external `DmaBuffer` claim when `HardwareLease` drops after
/// clean teardown. If DMA teardown fails on drop, `Ws2812Strip` leaks the
/// lease so the buffer claim stays set permanently.
struct BufferClaim(NonNull<AtomicBool>);

// SAFETY: The target `AtomicBool` lives in pinned package shared state and
// outlives this claim because package stop retains state while claimed.
unsafe impl Send for BufferClaim {}

impl Drop for BufferClaim {
    fn drop(&mut self) {
        // SAFETY: `self` exclusively owns the `true` state of the claim flag,
        // and `Ws2812Strip::drop` leaks `HardwareLease` on failed teardown.
        unsafe { self.0.as_ref() }.store(false, Ordering::Release);
    }
}

/// Exclusive claim on everything a DMA strip drives, released on drop.
pub struct HardwareLease {
    _timer: TimerLease,
    _pad: PadLease,
    buffer_claim: Option<BufferClaim>,
}

impl HardwareLease {
    /// Claim `pin`, its timer, and ownership of releasing `claimed` on clean drop.
    ///
    /// # Safety
    /// `claimed` must already have been transitioned from `false` to `true` by
    /// the caller, remain valid at a stable address until dropped after
    /// `*claimed == false`, and never be cleared externally while this guard
    /// exists.
    pub(crate) unsafe fn try_claim_with_buffer(
        pin: OutputPin,
        claimed: NonNull<AtomicBool>,
    ) -> Result<Self, Ws2812Error> {
        let guard = BufferClaim(claimed);
        let mut lease = <Self as vesc_leds::stm32f4::Lease>::try_claim(pin)?;
        lease.buffer_claim = Some(guard);
        Ok(lease)
    }
}

// SAFETY: The SDK claims the pad and the whole timer atomically against
// other SDK users. The supported timers have disjoint DMA1 streams. The
// board must leave these resources free in firmware, as documented.
unsafe impl vesc_leds::stm32f4::Lease for HardwareLease {
    #[cfg(target_arch = "arm")]
    const INPUT_MODE: u32 = 0;

    #[cfg(target_arch = "arm")]
    fn output_mode(drive: super::OutputDrive) -> u32 {
        crate::stm32::ws2812::output_mode(drive)
    }

    #[cfg(target_arch = "arm")]
    unsafe fn set_pad_mode(gpio: usize, pin: u32, mode: u32) {
        // SAFETY: The driver holds this validated route and supplies a PAL mode.
        unsafe { crate::ffi::set_pad_mode(core::ptr::without_provenance_mut(gpio), pin, mode) };
    }

    fn try_claim(pin: OutputPin) -> Result<Self, Ws2812Error> {
        let (gpio, pad) = pin.pad();
        Ok(Self {
            _timer: TimerLease::try_claim(pin)?,
            _pad: PadLease::try_claim(gpio, pad).map_err(|error| match error {
                GpioError::Unavailable => Ws2812Error::RuntimeUnavailable,
                _ => Ws2812Error::PeripheralBusy,
            })?,
            buffer_claim: None,
        })
    }
}
