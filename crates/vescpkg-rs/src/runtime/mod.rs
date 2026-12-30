//! Package runtime admission, payload access, and stop coordination.

use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering, fence};

/// Maximum number of retained host reload tombstones per loader slot.
pub const MAX_RETAINED_TOMBSTONE_GENERATIONS: usize = 32;

#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[allow(
    dead_code,
    reason = "lifecycle states are shared with host and firmware installers"
)]
pub(crate) enum LifecyclePhase {
    Empty = 0,
    Installing = 1,
    Running = 2,
    Stopping = 3,
    Stopped = 4,
    Claiming = 5,
}

impl LifecyclePhase {
    const fn from_raw(raw: u8) -> Self {
        match raw {
            0 => Self::Empty,
            1 => Self::Installing,
            2 => Self::Running,
            3 => Self::Stopping,
            5 => Self::Claiming,
            _ => Self::Stopped,
        }
    }

    const fn as_raw(self) -> u8 {
        self as u8
    }
}

mod callbacks;
mod firmware;
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
mod host;
pub(crate) mod mutex;
#[cfg(test)]
mod tests;

#[allow(unused_imports)]
pub(crate) use callbacks::RuntimePayloadMeta;
#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) use callbacks::disable_callback_dispatch;
#[cfg(any(test, feature = "runtime-probe"))]
pub(crate) use callbacks::{ProbePatternSlot, RuntimeProbeState};

#[allow(unused_imports)]
pub(crate) use firmware::{
    CallbackFlags, FirmwareRuntimeHeader, FirmwareRuntimePayload, flag_bits,
};
#[cfg(any(test, target_arch = "arm"))]
#[allow(unused_imports)]
pub(crate) use firmware::{alloc_firmware_header_with, drop_and_free_aligned_with};
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[allow(unused_imports)]
pub(crate) use firmware::{
    alloc_payload_uninit, drop_and_free_partial_payload, drop_and_free_payload,
    init_payload_meta_and_reply, payload_domain_slots_mut,
};
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
#[allow(unused_imports)]
pub(crate) use host::{
    active_host_header, active_host_header_for, clear_active_host_header, host_header_for_stop,
    prepare_host_slot_install, register_host_runtime_header, release_host_app_data,
    reset_host_slot_registry_for_test, try_claim_host_app_data, unregister_host_loader_slot,
};

#[inline]
pub(crate) fn yield_wait() {
    #[cfg(target_arch = "arm")]
    // SAFETY: lifecycle drain callers run in ChibiOS thread context.
    unsafe {
        crate::ffi::sleep_us(1);
    }
    #[cfg(not(target_arch = "arm"))]
    core::hint::spin_loop();
}

/// Shared package lifecycle admission and drain state machine.
pub(crate) struct RuntimeLifecycle {
    phase: AtomicU8,
    active: AtomicUsize,
}

pub(crate) struct LifecycleEntry<'a> {
    lifecycle: &'a RuntimeLifecycle,
}

impl Drop for LifecycleEntry<'_> {
    fn drop(&mut self) {
        self.lifecycle.leave();
    }
}

#[cfg(target_arch = "arm")]
#[allow(
    dead_code,
    reason = "firmware startup keeps the lifecycle entry until initialization completes"
)]
type FirmwareLifecycleEntry = LifecycleEntry<'static>;

impl RuntimeLifecycle {
    #[cfg(test)]
    pub(crate) const fn new_empty() -> Self {
        Self {
            phase: AtomicU8::new(LifecyclePhase::Empty.as_raw()),
            active: AtomicUsize::new(0),
        }
    }

    pub(crate) const fn new_installing() -> Self {
        Self {
            phase: AtomicU8::new(LifecyclePhase::Installing.as_raw()),
            active: AtomicUsize::new(1),
        }
    }

    pub(crate) fn load_phase(&self) -> LifecyclePhase {
        LifecyclePhase::from_raw(self.phase.load(Ordering::Acquire))
    }

    fn is_admitting(&self) -> bool {
        matches!(
            self.load_phase(),
            LifecyclePhase::Installing | LifecyclePhase::Running
        )
    }

    fn is_running(&self) -> bool {
        self.load_phase() == LifecyclePhase::Running
    }

    fn try_enter(&self, running_only: bool) -> bool {
        if if running_only {
            !self.is_running()
        } else {
            !self.is_admitting()
        } {
            return false;
        }
        self.active.fetch_add(1, Ordering::AcqRel);
        fence(Ordering::SeqCst);
        if if running_only {
            self.is_running()
        } else {
            self.is_admitting()
        } {
            true
        } else {
            self.active.fetch_sub(1, Ordering::AcqRel);
            false
        }
    }

    pub(crate) fn enter(&self) -> Option<LifecycleEntry<'_>> {
        self.try_enter(false)
            .then(|| LifecycleEntry { lifecycle: self })
    }

    #[cfg(test)]
    pub(crate) fn enter_running(&self) -> Option<LifecycleEntry<'_>> {
        self.try_enter(true)
            .then(|| LifecycleEntry { lifecycle: self })
    }

    pub(crate) fn finish_start(&self, started: bool) -> bool {
        let running = started
            && self
                .phase
                .compare_exchange(
                    LifecyclePhase::Installing.as_raw(),
                    LifecyclePhase::Running.as_raw(),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok();
        self.active.fetch_sub(1, Ordering::AcqRel);
        running
    }

    pub(crate) fn begin_stop(&self) -> bool {
        loop {
            let phase = self.load_phase();
            if !matches!(phase, LifecyclePhase::Installing | LifecyclePhase::Running) {
                return false;
            }
            if self
                .phase
                .compare_exchange(
                    phase.as_raw(),
                    LifecyclePhase::Stopping.as_raw(),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok()
            {
                fence(Ordering::SeqCst);
                return true;
            }
        }
    }

    pub(crate) fn drain_active(&self) {
        while self.active.load(Ordering::Acquire) != 0 {
            yield_wait();
        }
    }

    pub(crate) fn mark_stopped(&self) {
        self.phase
            .store(LifecyclePhase::Stopped.as_raw(), Ordering::Release);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn leave(&self) {
        self.active.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Whether stopped package state can be destroyed safely.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PackageStopDisposition {
    /// Drop the state after package-owned resources stop.
    Drop,
    /// Keep the allocation alive because external hardware may still reference it.
    Retain,
}

/// An admitted header whose guard keeps its payload alive until drop.
pub(crate) struct HeaderEntry {
    header: &'static FirmwareRuntimeHeader,
    _lifecycle: LifecycleEntry<'static>,
}

impl HeaderEntry {
    #[allow(dead_code)]
    pub(crate) fn header(&self) -> &'static FirmwareRuntimeHeader {
        self.header
    }

    pub(crate) fn gpio_leases(&self) -> &'static crate::sync::AtomicBitmask {
        &self.header.gpio_leases
    }

    /// Borrow this header's typed payload while the entry keeps it alive.
    ///
    /// # Safety
    /// The caller must use the exact package type used to install this header.
    pub(crate) unsafe fn payload<P: crate::VescPackage>(
        &self,
    ) -> Option<&FirmwareRuntimePayload<P>> {
        let ptr = self.header.payload.load(Ordering::Acquire);
        let ptr = core::ptr::NonNull::new(ptr.cast::<FirmwareRuntimePayload<P>>())?;
        // SAFETY: caller guarantees the package type and this entry retains payload ownership.
        Some(unsafe { ptr.as_ref() })
    }
}

pub(crate) fn enter_header(header: &'static FirmwareRuntimeHeader) -> Option<HeaderEntry> {
    let lifecycle = header.lifecycle.enter()?;
    Some(HeaderEntry {
        header,
        _lifecycle: lifecycle,
    })
}

pub(crate) fn with_package_shared<P: crate::VescPackage, R>(
    header: &'static FirmwareRuntimeHeader,
    f: impl FnOnce(&P::Shared, &'static FirmwareRuntimeHeader) -> R,
) -> Option<R> {
    let entry = enter_header(header)?;
    // SAFETY: the caller resolves the header for this package type.
    let payload = unsafe { entry.payload::<P>() }?;
    entry
        .header
        .lifecycle
        .is_running()
        .then(|| f(&payload.shared, header))
}

pub(crate) fn with_package_imu<P: crate::VescPackage, R>(
    header: &'static FirmwareRuntimeHeader,
    f: impl FnOnce(&P::Shared, &mut P::Imu, &'static FirmwareRuntimeHeader) -> R,
) -> Option<R> {
    let entry = enter_header(header)?;
    // SAFETY: the caller resolves the header for this package type.
    let payload = unsafe { entry.payload::<P>() }?;
    entry.header.lifecycle.is_running().then_some(())?;
    payload.imu.with_mut(|imu| f(&payload.shared, imu, header))
}

pub(crate) fn with_package_app_data<P: crate::VescPackage, R>(
    header: &'static FirmwareRuntimeHeader,
    f: impl FnOnce(
        &P::Shared,
        &mut P::AppData,
        &mut P::AppDataReply,
        &'static FirmwareRuntimeHeader,
    ) -> R,
) -> Option<R> {
    let entry = enter_header(header)?;
    // SAFETY: the caller resolves the header for this package type.
    let payload = unsafe { entry.payload::<P>() }?;
    entry.header.lifecycle.is_running().then_some(())?;
    payload
        .app_data
        .with_mut(|app_data, reply| f(&payload.shared, app_data, reply, header))
}

#[allow(dead_code)]
pub(crate) fn current_callback_flags() -> Option<&'static CallbackFlags> {
    let header = header_from_program_address(current_package_program_address())?;
    header.lifecycle.is_admitting().then_some(&header.flags)
}

#[allow(dead_code)]
pub(crate) fn current_gpio_leases() -> Option<&'static crate::sync::AtomicBitmask> {
    let header = header_from_program_address(current_package_program_address())?;
    header
        .lifecycle
        .is_admitting()
        .then_some(&header.gpio_leases)
}

#[cfg(all(not(test), target_arch = "arm"))]
pub(crate) fn current_package_program_address() -> crate::PackageProgramAddress {
    unsafe extern "C" {
        fn __vescpkg_program_address() -> u32;
    }
    // SAFETY: `vesc_package!` emits this function in every ARM package image.
    crate::PackageProgramAddress::new(unsafe { __vescpkg_program_address() })
}

#[cfg(not(all(not(test), target_arch = "arm")))]
pub(crate) fn current_package_program_address() -> crate::PackageProgramAddress {
    crate::PackageProgramAddress::new(0)
}

#[allow(dead_code)]
pub(crate) fn current_native_image() -> crate::ffi::NativeImage {
    let program = current_package_program_address();
    let _header = header_from_program_address(program);
    crate::ffi::NativeImage::new(program.get())
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "runtime-probe")))]
static HOST_PROBE_STATE: RuntimeProbeState = RuntimeProbeState::new();

#[cfg(all(target_arch = "arm", any(test, feature = "runtime-probe")))]
pub(crate) struct RuntimeProbeGuard {
    _entry: HeaderEntry,
    state: &'static RuntimeProbeState,
}

#[cfg(all(target_arch = "arm", any(test, feature = "runtime-probe")))]
impl core::ops::Deref for RuntimeProbeGuard {
    type Target = RuntimeProbeState;

    fn deref(&self) -> &Self::Target {
        self.state
    }
}

#[cfg(all(target_arch = "arm", any(test, feature = "runtime-probe")))]
pub(crate) fn enter_runtime_probe() -> Option<RuntimeProbeGuard> {
    let header = header_from_program_address(current_package_program_address())?;
    let entry = enter_header(header)?;
    // SAFETY: `entry` keeps the payload live for the lifetime of `RuntimeProbeGuard`.
    let meta = unsafe { entry.header.payload_meta() }?;
    // SAFETY: `RuntimeProbeGuard` holds `_entry` preventing payload drop while borrowed.
    let state: &'static RuntimeProbeState = unsafe { &*core::ptr::from_ref(meta.probe.as_state()) };
    Some(RuntimeProbeGuard {
        _entry: entry,
        state,
    })
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "runtime-probe")))]
#[expect(
    clippy::unnecessary_wraps,
    reason = "the host probe is always available; the ARM variant can fail"
)]
pub(crate) fn enter_runtime_probe() -> Option<&'static RuntimeProbeState> {
    Some(&HOST_PROBE_STATE)
}

pub(crate) fn header_from_program_address(
    program: crate::PackageProgramAddress,
) -> Option<&'static FirmwareRuntimeHeader> {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: `program` identifies the currently loaded package image.
        let arg_slot = unsafe { crate::ffi::get_arg(program.get()) };
        let slot = core::ptr::NonNull::new(arg_slot)?;
        // SAFETY: VESC returns its argument pointer slot for this program address.
        let raw = unsafe { slot.as_ptr().read() };
        header_from_raw_arg(raw)
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = program;
        host::active_host_header()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = program;
        None
    }
}

pub(crate) fn header_from_program_address_for<P: 'static>(
    program: crate::PackageProgramAddress,
) -> Option<&'static FirmwareRuntimeHeader> {
    #[cfg(target_arch = "arm")]
    {
        let _ = core::marker::PhantomData::<P>;
        header_from_program_address(program)
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = program;
        host::active_host_header_for::<P>()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = (program, core::marker::PhantomData::<P>);
        None
    }
}

pub(crate) fn header_from_raw_arg(
    arg: *mut core::ffi::c_void,
) -> Option<&'static FirmwareRuntimeHeader> {
    let arg = core::ptr::NonNull::new(arg)?;
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: raw ARG is supplied by VESC for a live package slot.
        let header = unsafe { arg.cast::<FirmwareRuntimeHeader>().as_ref() };
        (header.magic == firmware::RUNTIME_MAGIC).then_some(header)
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        host::host_header_for_stop(arg).filter(|header| header.magic == firmware::RUNTIME_MAGIC)
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = arg;
        None
    }
}
