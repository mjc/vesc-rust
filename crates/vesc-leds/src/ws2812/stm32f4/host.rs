//! Host fixtures for verifying DMA lifetime and rollback.
#[cfg(any(test, feature = "test-support"))]
use super::{OutputDrive, OutputPin};
#[cfg(any(test, feature = "test-support"))]
use core::sync::atomic::Ordering;
#[cfg(not(target_arch = "arm"))]
#[cfg_attr(
    not(any(test, feature = "test-support")),
    allow(dead_code, reason = "only tests read the recorded calls")
)]
pub(crate) mod host_mock {
    use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering};

    use super::super::routing::{CompactPinHardware, TimerDma};
    use super::super::{CustomOutputPin, OutputDrive, OutputPin};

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
        #[cfg(any(test, feature = "test-support"))]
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

    #[cfg(any(test, feature = "test-support"))]
    pub(crate) static ROUTE_COUNT: AtomicUsize = AtomicUsize::new(0);

    pub(crate) struct Stream<L>(OutputPin, core::marker::PhantomData<fn() -> L>);

    pub(crate) fn stream_for<L>(pin: OutputPin) -> Stream<L> {
        #[cfg(any(test, feature = "test-support"))]
        ROUTE_COUNT.fetch_add(1, Ordering::Relaxed);
        Stream(pin, core::marker::PhantomData)
    }

    #[expect(
        clippy::unused_self,
        reason = "the mock implements the same stream operations as the leased ARM route"
    )]
    impl<L> Stream<L> {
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

/// Number of route resolutions.
#[cfg(any(test, feature = "test-support"))]
pub fn host_route_count() -> usize {
    host_mock::ROUTE_COUNT.load(Ordering::Relaxed)
}
