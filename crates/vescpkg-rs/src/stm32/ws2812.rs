//! Low-level `unsafe` STM32F4 WS2812 timer/DMA hardware backend and PWM pulse
//! encoding.
//!
//! Most packages should use [`crate::leds::Ws2812Strip`]. Use this module directly
//! only when managing STM32F4 pads, timers, and DMA pulse buffers manually.

pub use crate::leds::dma::{
    CustomOutputPin, GpioPort, ONE_PULSE, OutputDrive, OutputPin, RESET_PULSE, TimerChannel,
    ZERO_PULSE, encode_byte, encode_bytes,
};
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub use vesc_leds::stm32f4::host::*;

/// Reset SDK ownership and DMA fixtures together.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub fn reset_host_state() {
    crate::leds::pin::reset_host_leases();
    vesc_leds::stm32f4::host::reset_host_state();
}
#[cfg(target_arch = "arm")]
fn stream_for(pin: OutputPin) -> super::Stm32F4CircularDmaPwm {
    super::Stm32F4CircularDmaPwm::for_pin(pin)
}
#[cfg(any(test, target_arch = "arm"))]
pub(crate) const PAL_MODE_ALTERNATE_2_MID_SPEED: u32 = 2 | (2 << 7) | (1 << 3);
#[cfg(any(test, target_arch = "arm"))]
pub(crate) const PAL_OPEN_DRAIN: u32 = 1 << 2;

#[cfg(any(test, target_arch = "arm"))]
pub(crate) const fn output_mode(drive: OutputDrive) -> u32 {
    match drive {
        OutputDrive::OpenDrain => PAL_MODE_ALTERNATE_2_MID_SPEED | PAL_OPEN_DRAIN,
        OutputDrive::PushPull => PAL_MODE_ALTERNATE_2_MID_SPEED,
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
    unsafe { stream_for(pin).start_ws2812(drive, pulses) }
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
    unsafe { stream_for(pin).quiesce() }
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
    unsafe { stream_for(pin).restart(pulses) }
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
    unsafe { stream_for(pin).stop_ws2812() }
}
