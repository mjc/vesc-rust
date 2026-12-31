//! Low-level `unsafe` STM32F4 WS2812 timer/DMA hardware backend and PWM pulse
//! encoding.
//!
//! Most packages should use the safe RAII drivers in [`crate::leds`]
//! ([`Ws2812Strip`](crate::leds::Ws2812Strip) and
//! [`Ws2812Bitbang`](crate::leds::Ws2812Bitbang)). Use this module directly
//! only when managing STM32F4 pads, timers, and DMA pulse buffers manually.

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
use core::sync::atomic::Ordering;

pub use crate::leds::{CustomOutputPin, GpioPort, OutputDrive, OutputPin, TimerChannel};

#[cfg(any(test, target_arch = "arm"))]
use crate::leds::pin::CompactPinHardware;

/// Timer value for a `0` bit: high for 31 of 105 ticks at 84 MHz, about 370 ns.
pub const ZERO_PULSE: u16 = 31;
/// Timer value for a `1` bit: high for 72 of 105 ticks at 84 MHz, about 860 ns.
pub const ONE_PULSE: u16 = 72;
/// Timer value that ends a frame by holding the wire low.
pub const RESET_PULSE: u16 = 0;

/// Convert one byte to its eight timer pulses, most significant bit first.
///
/// Only needed with [`Ws2812Strip::paint`](crate::leds::Ws2812Strip::paint) or
/// direct `setup` calls on ARM targets.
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

/// Encode `bytes` into consecutive 8-slot WS2812 PWM duty pulse chunks in `dst`
/// (MSB first per byte), returning the number of pulses written or `None` if
/// `dst` is too small.
#[must_use]
pub fn encode_bytes(dst: &mut [u16], bytes: &[u8]) -> Option<usize> {
    let written = bytes.len().checked_mul(8)?;
    let prefix = dst.get_mut(..written)?;
    encode_bytes_exact(prefix, bytes);
    Some(written)
}

/// Encode every byte in `bytes` into `dst` (caller ensures `dst.len() >= bytes.len() * 8`).
pub(crate) fn encode_bytes_exact(dst: &mut [u16], bytes: &[u8]) {
    for (chunk, &byte) in dst.as_chunks_mut::<8>().0.iter_mut().zip(bytes) {
        let mut bits = byte;
        for slot in chunk {
            *slot = if bits & 0x80 != 0 {
                ONE_PULSE
            } else {
                ZERO_PULSE
            };
            bits <<= 1;
        }
    }
}

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(
    not(any(test, feature = "test-support")),
    allow(dead_code, reason = "only tests read the recorded calls")
)]
pub(crate) mod host_mock {
    use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering};

    use crate::leds::pin::{CompactPinHardware, TimerDma};
    use crate::leds::{CustomOutputPin, OutputDrive, OutputPin};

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
        crate::leds::pin::reset_host_leases();
        #[cfg(test)]
        ROUTE_COUNT.store(0, Ordering::Relaxed);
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

    #[cfg(test)]
    pub(crate) static ROUTE_COUNT: AtomicUsize = AtomicUsize::new(0);

    pub(crate) struct Stream(OutputPin);

    pub(crate) fn stream_for(pin: OutputPin) -> Stream {
        #[cfg(test)]
        ROUTE_COUNT.fetch_add(1, Ordering::Relaxed);
        Stream(pin)
    }

    #[expect(
        clippy::unused_self,
        reason = "the mock implements the same stream operations as the leased ARM route"
    )]
    impl Stream {
        pub(crate) unsafe fn start_ws2812(
            &mut self,
            drive: OutputDrive,
            pulses: &mut [u16],
        ) -> bool {
            SETUP_COUNT.fetch_add(1, Ordering::AcqRel);
            LAST_PIN.store(encode_pin(self.0), Ordering::Release);
            LAST_DRIVE.store(encode_drive(drive), Ordering::Release);
            LAST_PULSE_COUNT.store(pulses.len(), Ordering::Release);
            !FAIL_SETUP.load(Ordering::Acquire)
        }

        pub(crate) unsafe fn quiesce(&mut self) -> bool {
            QUIESCE_COUNT.fetch_add(1, Ordering::AcqRel);
            !FAIL_QUIESCE.load(Ordering::Acquire)
        }

        pub(crate) unsafe fn restart(&mut self, _pulses: &[u16]) -> bool {
            RESTART_COUNT.fetch_add(1, Ordering::AcqRel);
            !FAIL_RESTART.load(Ordering::Acquire)
        }

        pub(crate) unsafe fn stop_ws2812(&mut self) -> bool {
            TEARDOWN_COUNT.fetch_add(1, Ordering::AcqRel);
            !FAIL_TEARDOWN.load(Ordering::Acquire)
        }
    }

    pub(crate) fn record_retained_buffer() {
        RETAINED_BUFFER_COUNT.fetch_add(1, Ordering::AcqRel);
    }

    pub(super) fn last_setup() -> Option<(OutputPin, OutputDrive, usize)> {
        let pin = decode_pin(LAST_PIN.load(Ordering::Acquire))?;
        let drive = decode_drive(LAST_DRIVE.load(Ordering::Acquire))?;
        let pulses = LAST_PULSE_COUNT.load(Ordering::Acquire);
        Some((pin, drive, pulses))
    }
}

/// Reset host WS2812 lease bits, failure flags, and call counters.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub fn reset_host_state() {
    host_mock::reset();
    crate::leds::bitbang::reset_host_state();
}

/// Configure whether the host WS2812 backend fails hardware setup.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub fn set_host_fail_setup(fail: bool) {
    host_mock::FAIL_SETUP.store(fail, Ordering::Release);
}

/// Configure whether the host WS2812 backend fails hardware quiesce.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub fn set_host_fail_quiesce(fail: bool) {
    host_mock::FAIL_QUIESCE.store(fail, Ordering::Release);
}

/// Configure whether the host WS2812 backend fails hardware restart.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub fn set_host_fail_restart(fail: bool) {
    host_mock::FAIL_RESTART.store(fail, Ordering::Release);
}

/// Configure whether the host WS2812 backend fails hardware teardown.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub fn set_host_fail_teardown(fail: bool) {
    host_mock::FAIL_TEARDOWN.store(fail, Ordering::Release);
}

/// Return the number of host WS2812 setup calls.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[must_use]
pub fn host_setup_count() -> usize {
    host_mock::SETUP_COUNT.load(Ordering::Acquire)
}

/// Return the number of host WS2812 quiesce calls.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[must_use]
pub fn host_quiesce_count() -> usize {
    host_mock::QUIESCE_COUNT.load(Ordering::Acquire)
}

/// Return the number of host WS2812 restart calls.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[must_use]
pub fn host_restart_count() -> usize {
    host_mock::RESTART_COUNT.load(Ordering::Acquire)
}

/// Return the number of host WS2812 teardown calls.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[must_use]
pub fn host_teardown_count() -> usize {
    host_mock::TEARDOWN_COUNT.load(Ordering::Acquire)
}

/// Return the number of WS2812 DMA buffers retained after failed teardown.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[must_use]
pub fn host_retained_buffer_count() -> usize {
    host_mock::RETAINED_BUFFER_COUNT.load(Ordering::Acquire)
}

/// Return the last host WS2812 setup parameters `(pin, drive, pulse_count)`.
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[must_use]
pub fn host_last_setup() -> Option<(OutputPin, OutputDrive, usize)> {
    host_mock::last_setup()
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
const TIM_PERIOD: u32 = 104;
#[cfg(target_arch = "arm")]
pub(crate) const PAL_MODE_INPUT: u32 = 0;
#[cfg(any(test, target_arch = "arm"))]
pub(crate) const PAL_MODE_ALTERNATE_2_MID_SPEED: u32 = 2 | (2 << 7) | (1 << 3);
#[cfg(any(test, target_arch = "arm"))]
pub(crate) const PAL_OPEN_DRAIN: u32 = 1 << 2;
#[cfg(target_arch = "arm")]
pub(crate) const PAL_MODE_OUTPUT_MID_SPEED: u32 = 1 | (1 << 3);

#[cfg(any(test, target_arch = "arm"))]
pub(crate) const fn open_drain_bit(drive: OutputDrive) -> u32 {
    match drive {
        OutputDrive::OpenDrain => PAL_OPEN_DRAIN,
        OutputDrive::PushPull => 0,
    }
}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) const fn output_mode(drive: OutputDrive) -> u32 {
    PAL_MODE_ALTERNATE_2_MID_SPEED | open_drain_bit(drive)
}

/// Expand a pin's compact route into the full register map.
#[cfg(any(test, target_arch = "arm"))]
#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn stream_for(pin: OutputPin) -> super::Stm32F4CircularDmaPwm {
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

#[cfg(target_arch = "arm")]
impl super::Stm32F4CircularDmaPwm {
    /// Caller must own this WS2812 route and keep its pulse buffer live until stopped.
    pub(crate) unsafe fn start_ws2812(&mut self, drive: OutputDrive, pulses: &mut [u16]) -> bool {
        // SAFETY: the caller supplies an exclusive route and stable buffer.
        unsafe { self.setup(output_mode(drive), PAL_MODE_INPUT, TIM_PERIOD, pulses) }
    }

    /// Caller must retain the exclusive route and live buffer on failure.
    #[inline(never)]
    pub(crate) unsafe fn stop_ws2812(&mut self) -> bool {
        // SAFETY: the caller owns the live stream until shutdown succeeds.
        unsafe { self.teardown(PAL_MODE_INPUT) }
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

#[cfg(test)]
mod encode_bytes_tests {
    use super::{ONE_PULSE, ZERO_PULSE, encode_byte, encode_bytes};

    #[test]
    fn encodes_consecutive_bytes_and_rejects_short_destination() {
        let bytes = [0x00, 0xa5, 0xff];
        let mut dst = [0_u16; 26];
        assert_eq!(encode_bytes(&mut dst, &bytes), Some(24));
        assert_eq!(&dst[..8], &[ZERO_PULSE; 8]);
        assert_eq!(&dst[8..16], &encode_byte(0xa5));
        assert_eq!(&dst[16..24], &[ONE_PULSE; 8]);
        assert_eq!(&dst[24..], &[0, 0]);

        let mut short = [0_u16; 23];
        assert_eq!(encode_bytes(&mut short, &bytes), None);
        assert_eq!(short, [0_u16; 23]);

        assert_eq!(encode_bytes(&mut [], &[]), Some(0));
    }
}
