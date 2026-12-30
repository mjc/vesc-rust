use core::cell::UnsafeCell;
#[cfg(any(test, feature = "runtime-probe"))]
use core::sync::atomic::Ordering;
#[cfg(any(test, feature = "runtime-probe"))]
use core::sync::atomic::{AtomicU8, AtomicU32};

#[cfg(any(test, feature = "runtime-probe"))]
pub(crate) const MAX_TERMINAL_PROBE_PREFIX: usize = 63;

#[cfg(any(test, feature = "runtime-probe"))]
pub(crate) struct ProbePatternSlot {
    pub(crate) len: AtomicU8,
    pub(crate) bytes: [AtomicU8; MAX_TERMINAL_PROBE_PREFIX],
}

#[cfg(any(test, feature = "runtime-probe"))]
impl ProbePatternSlot {
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn new() -> Self {
        Self {
            len: AtomicU8::new(0),
            bytes: [const { AtomicU8::new(0) }; MAX_TERMINAL_PROBE_PREFIX],
        }
    }

    pub(crate) fn clear(&self) {
        self.len.store(0, Ordering::Release);
    }

    pub(crate) fn active_len(&self) -> usize {
        usize::from(self.len.load(Ordering::Acquire)).min(self.bytes.len())
    }
}

#[cfg(any(test, feature = "runtime-probe"))]
pub(crate) struct RuntimeProbeState {
    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) fw_version_reply: AtomicU32,
    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) provisional_bulk_eeprom_state: AtomicU8,
    pub(crate) terminal_state: AtomicU32,
    pub(crate) deadline_started_timer: AtomicU32,
    pub(crate) deadline_budget_ms: AtomicU32,
    pub(crate) primary_prefix: ProbePatternSlot,
    pub(crate) primary_contains: ProbePatternSlot,
    pub(crate) secondary_prefix: ProbePatternSlot,
    pub(crate) reject_prefix: ProbePatternSlot,
}

#[cfg(any(test, feature = "runtime-probe"))]
impl RuntimeProbeState {
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn new() -> Self {
        Self {
            #[cfg(feature = "provisional-bulk-eeprom")]
            fw_version_reply: AtomicU32::new(0),
            #[cfg(feature = "provisional-bulk-eeprom")]
            provisional_bulk_eeprom_state: AtomicU8::new(0),
            terminal_state: AtomicU32::new(0),
            deadline_started_timer: AtomicU32::new(0),
            deadline_budget_ms: AtomicU32::new(0),
            primary_prefix: ProbePatternSlot::new(),
            primary_contains: ProbePatternSlot::new(),
            secondary_prefix: ProbePatternSlot::new(),
            reject_prefix: ProbePatternSlot::new(),
        }
    }

    #[cfg(target_arch = "arm")]
    /// Initialize `dst` directly in place so large pattern arrays are never staged on the init stack.
    ///
    /// # Safety
    /// `dst` must point to writable, aligned storage for `RuntimeProbeState`.
    pub(crate) unsafe fn init_in_place(dst: *mut Self) {
        // SAFETY: every field in `RuntimeProbeState` is an `AtomicU8`, `AtomicU32`,
        // or `[AtomicU8; N]` wrapper whose all-zero representation is `0`.
        unsafe { dst.write_bytes(0, 1) };
    }

    pub(crate) const fn as_state(&self) -> &Self {
        self
    }
}

/// Payload metadata with a zero mutex footprint.
///
/// Thread ownership is transferred only across the package lifecycle: startup
/// installs the group while it exclusively owns `Installing`, and stop takes
/// it after `begin_stop()` has granted exclusive `Stopping` ownership.
pub(crate) struct RuntimePayloadMeta {
    threads: UnsafeCell<Option<crate::thread::ThreadGroup>>,
    #[cfg(all(target_arch = "arm", any(test, feature = "runtime-probe")))]
    pub(crate) probe: RuntimeProbeState,
}

// SAFETY: `threads` is written exclusively during `LifecyclePhase::Installing`
// by single-threaded `package_lib_init` and taken exclusively during
// `LifecyclePhase::Stopping` after `begin_stop()` succeeds in single-threaded
// `stop()`. Lifecycle admission prevents concurrent callback access then.
unsafe impl Sync for RuntimePayloadMeta {}

impl RuntimePayloadMeta {
    /// Initialize metadata directly in payload storage.
    ///
    /// # Safety
    /// `dst` must point to writable, aligned, uninitialized storage for `Self`.
    pub(crate) unsafe fn init_in_place(dst: *mut Self) {
        // SAFETY: the caller guarantees writable aligned uninitialized storage.
        unsafe {
            (&raw mut (*dst).threads).write(UnsafeCell::new(None));
            #[cfg(all(target_arch = "arm", any(test, feature = "runtime-probe")))]
            RuntimeProbeState::init_in_place(&raw mut (*dst).probe);
        }
    }

    /// Install the package thread group while the caller owns `Installing`.
    ///
    /// # Safety
    /// The caller must hold exclusive lifecycle ownership of `Installing`.
    pub(crate) unsafe fn install_threads(&self, threads: crate::thread::ThreadGroup) {
        // SAFETY: exclusive Installing ownership excludes all other accesses.
        unsafe { *self.threads.get() = Some(threads) };
    }

    /// Take the package thread group while the caller owns `Stopping`.
    ///
    /// # Safety
    /// The caller must hold exclusive lifecycle ownership of `Stopping`.
    pub(crate) unsafe fn take_threads(&self) -> Option<crate::thread::ThreadGroup> {
        // SAFETY: exclusive Stopping ownership excludes all other accesses.
        unsafe { (&mut *self.threads.get()).take() }
    }
}

/// Disable every typed callback trampoline owned by the SDK before package
/// state is torn down. Raw callback registration remains an explicit unsafe
/// escape hatch and is not touched by this fail-closed gate.
#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) fn disable_callback_dispatch() {
    crate::can_bus::disable_callback_dispatch();
    crate::commands::disable_callback_dispatch();
    crate::encoder::disable_callback_dispatch();
    crate::imu::disable_callback_dispatch();
    crate::packet::disable_callback_dispatch();
    crate::pwm::disable_callback_dispatch();
    crate::terminal::disable_callback_dispatch();
}
