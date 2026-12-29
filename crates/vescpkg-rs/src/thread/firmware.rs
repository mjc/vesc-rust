#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::ffi::c_void;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::ptr::NonNull;
use core::time::Duration;

use super::{FirmwareThreads, RealThreadBindings, ThreadApi, ThreadError, private};
use crate::clock::FirmwareClock;
use crate::types::ThreadPriority;

/// Concrete `Copy` handle for live firmware thread scheduling operations.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareThreadControl {
    api: ThreadApi<RealThreadBindings>,
}

impl FirmwareThreadControl {
    pub(crate) const fn new() -> Self {
        Self {
            api: ThreadApi {
                bindings: RealThreadBindings,
            },
        }
    }
}

impl private::FirmwareThreads for FirmwareThreadControl {}

impl FirmwareThreads for FirmwareThreadControl {
    fn should_terminate(&self) -> bool {
        self.api.should_terminate()
    }

    fn sleep_for(&self, duration: Duration) {
        self.api.sleep_for(duration);
    }

    fn set_priority(&self, priority: ThreadPriority) -> Result<(), ThreadError> {
        self.api.set_priority(priority)
    }
}

#[cfg(feature = "embedded-hal")]
impl embedded_hal::delay::DelayNs for FirmwareThreadControl {
    fn delay_ns(&mut self, ns: u32) {
        self.api
            .delay_micros_at_least(u64::from(ns.div_ceil(1_000)));
    }

    fn delay_us(&mut self, us: u32) {
        self.api.delay_micros_at_least(u64::from(us));
    }

    fn delay_ms(&mut self, ms: u32) {
        self.api.delay_micros_at_least(u64::from(ms) * 1_000);
    }
}

/// Typed access to the firmware capabilities available to package threads.
#[derive(Clone, Copy)]
pub struct Firmware {
    #[cfg(target_arch = "arm")]
    gpio_leases: Option<&'static crate::sync::AtomicBitmask>,
}

impl Firmware {
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn new() -> Self {
        Self {}
    }

    /// Return the firmware CAN transport and status capability.
    #[must_use]
    pub fn can(&self) -> crate::CanBus {
        crate::CanBus::new()
    }

    /// Return the firmware thread control capability.
    #[must_use]
    pub fn threads(&self) -> FirmwareThreadControl {
        FirmwareThreadControl::new()
    }

    /// Return the firmware monotonic clock.
    #[must_use]
    pub fn clock(&self) -> FirmwareClock {
        FirmwareClock::new()
    }

    /// Return the firmware byte-addressed NVM capability.
    #[must_use]
    pub fn nvm(&self) -> crate::Nvm {
        crate::Nvm::new()
    }

    /// Return the package custom-EEPROM capability.
    #[must_use]
    pub fn eeprom(&self) -> crate::CustomEeprom {
        crate::CustomEeprom::new()
    }

    /// Return firmware GPIO capabilities without exposing the binding type.
    #[must_use]
    pub fn gpio(&self) -> crate::Gpio {
        #[cfg(target_arch = "arm")]
        {
            crate::Gpio::from_runtime_leases(self.gpio_leases)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            crate::Gpio::new()
        }
    }

    /// Return typed PPM and UART controller inputs.
    #[must_use]
    pub fn input(&self) -> crate::ControllerInput {
        crate::ControllerInput::new()
    }

    /// Return the firmware IMU capability handle.
    #[must_use]
    pub fn imu(&self) -> crate::FirmwareImu {
        crate::FirmwareImu::new()
    }

    /// Return the firmware motor telemetry capability handle.
    #[must_use]
    pub fn telemetry(&self) -> crate::FirmwareMotorTelemetry {
        crate::FirmwareMotorTelemetry::new()
    }

    /// Return the firmware motor-control capability handle.
    #[must_use]
    pub fn motor(&self) -> crate::FirmwareMotorOutput {
        crate::FirmwareMotorOutput::new()
    }

    /// Return typed controller input and output-safety state.
    #[must_use]
    pub fn inputs(&self) -> crate::FirmwareInputs {
        crate::FirmwareInputs::new()
    }

    /// Return the typed live firmware settings capability.
    #[must_use]
    pub fn settings(&self) -> crate::FirmwareSettings {
        crate::FirmwareSettings::new()
    }

    /// Inspect observed VESC firmware ABI capabilities.
    #[must_use]
    pub fn capabilities(&self) -> crate::FirmwareCapabilities {
        crate::FirmwareCapabilities::current()
    }

    /// Construct firmware capabilities backed by the live VESC package ABI.
    pub(crate) fn from_gpio_leases(
        #[cfg(target_arch = "arm")] gpio_leases: Option<&'static crate::sync::AtomicBitmask>,
        #[cfg(not(target_arch = "arm"))] _gpio_leases: Option<&'static crate::sync::AtomicBitmask>,
    ) -> Self {
        Self {
            #[cfg(target_arch = "arm")]
            gpio_leases,
        }
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
struct WorkerLaunchBox<S> {
    header: NonNull<crate::runtime::FirmwareRuntimeHeader>,
    seed: S,
}

#[cfg(target_arch = "arm")]
const fn worker_launch_alignment<S>() -> usize {
    let value = core::mem::align_of::<WorkerLaunchBox<S>>();
    let pointer = core::mem::align_of::<*mut c_void>();
    if value > pointer { value } else { pointer }
}

#[cfg(target_arch = "arm")]
fn worker_launch_allocation_size<S>() -> Option<usize> {
    core::mem::size_of::<*mut c_void>()
        .checked_add(worker_launch_alignment::<S>().saturating_sub(1))?
        .checked_add(core::mem::size_of::<WorkerLaunchBox<S>>().max(1))
}

#[cfg(target_arch = "arm")]
unsafe fn worker_launch_ptr<S>(raw: NonNull<c_void>) -> NonNull<WorkerLaunchBox<S>> {
    let after_backlink = raw
        .as_ptr()
        .cast::<u8>()
        .wrapping_add(core::mem::size_of::<*mut c_void>());
    let alignment = worker_launch_alignment::<S>();
    let mask = alignment.saturating_sub(1);
    let aligned = after_backlink
        .map_addr(|address| address.saturating_add(mask) & !mask)
        .cast::<WorkerLaunchBox<S>>();
    let backlink = aligned.cast::<*mut c_void>().wrapping_sub(1);
    // SAFETY: worker_launch_allocation_size reserves the backlink slot.
    unsafe { backlink.write(raw.as_ptr()) };
    // SAFETY: the aligned pointer remains within the non-null allocation.
    unsafe { NonNull::new_unchecked(aligned) }
}

#[cfg(target_arch = "arm")]
unsafe fn worker_launch_raw<S>(launch: NonNull<WorkerLaunchBox<S>>) -> *mut c_void {
    let backlink = launch.as_ptr().cast::<*mut c_void>().wrapping_sub(1);
    // SAFETY: launch was produced by worker_launch_ptr and retains its backlink.
    unsafe { backlink.read() }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[cfg_attr(
    not(target_arch = "arm"),
    expect(
        clippy::unnecessary_wraps,
        reason = "host allocation through Box cannot fail; ARM allocation can"
    )
)]
fn allocate_worker_launch<S>(
    header: NonNull<crate::runtime::FirmwareRuntimeHeader>,
    seed: S,
) -> Option<NonNull<WorkerLaunchBox<S>>> {
    let launch = WorkerLaunchBox { header, seed };
    #[cfg(target_arch = "arm")]
    {
        let bytes = worker_launch_allocation_size::<S>()?;
        // SAFETY: package startup runs while the VESC allocator is available.
        let raw = NonNull::new(unsafe { crate::ffi::malloc(bytes) })?;
        // SAFETY: the allocation includes alignment slack and the backlink.
        let pointer = unsafe { worker_launch_ptr::<S>(raw) };
        // SAFETY: pointer is aligned storage for one launch box.
        unsafe { pointer.as_ptr().write(launch) };
        Some(pointer)
    }
    #[cfg(not(target_arch = "arm"))]
    {
        let raw =
            crate::rust_alloc::boxed::Box::into_raw(crate::rust_alloc::boxed::Box::new(launch));
        // SAFETY: Box::into_raw returns a non-null aligned pointer.
        Some(unsafe { NonNull::new_unchecked(raw) })
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe fn take_worker_launch<S>(pointer: NonNull<WorkerLaunchBox<S>>) -> WorkerLaunchBox<S> {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the worker uniquely owns the launch box.
        let raw = unsafe { worker_launch_raw(pointer) };
        // SAFETY: the launch box was initialized by allocate_worker_launch.
        let launch = unsafe { pointer.as_ptr().read() };
        // SAFETY: raw is the pointer returned by VESC_IF->malloc.
        unsafe { crate::ffi::free(raw) };
        launch
    }
    #[cfg(not(target_arch = "arm"))]
    {
        // SAFETY: host startup allocated this with Box::into_raw.
        *unsafe { crate::rust_alloc::boxed::Box::from_raw(pointer.as_ptr()) }
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe fn free_worker_launch<S>(pointer: NonNull<WorkerLaunchBox<S>>) {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller uniquely owns the launch box after spawn failure.
        let raw = unsafe { worker_launch_raw(pointer) };
        // SAFETY: the launch box was initialized by allocate_worker_launch.
        unsafe { pointer.as_ptr().drop_in_place() };
        // SAFETY: raw is the pointer returned by VESC_IF->malloc.
        unsafe { crate::ffi::free(raw) };
    }
    #[cfg(not(target_arch = "arm"))]
    {
        // SAFETY: host startup allocated this with Box::into_raw.
        drop(unsafe { crate::rust_alloc::boxed::Box::from_raw(pointer.as_ptr()) });
    }
}

#[cfg(all(not(test), target_arch = "arm"))]
const fn worker_working_area_u32(bytes: usize) -> u32 {
    assert!(bytes <= 4_294_967_295);
    let bytes = bytes.to_le_bytes();
    u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
}

/// Firmware ABI trampoline for a package worker.
///
/// # Safety
///
/// `arg` must be the live package runtime header for a zero-sized seed, or a
/// pointer to the launch box allocated by `spawn_package_worker` otherwise.
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) unsafe extern "C" fn worker_thread_entry<
    P: crate::VescPackage,
    W: super::Worker<P::Shared>,
>(
    arg: *mut c_void,
) {
    let (header, seed) = if core::mem::size_of::<W::Seed>() == 0 {
        let Some(header) = NonNull::new(arg.cast::<crate::runtime::FirmwareRuntimeHeader>()) else {
            return;
        };
        #[expect(
            clippy::uninit_assumed_init,
            reason = "the branch is taken only for zero-sized seeds, which have no bytes to initialize"
        )]
        // SAFETY: zero-sized seed values have no initialized bytes, and spawn
        // transfers the seed's ownership to this entry after successful spawn.
        let seed = unsafe { core::mem::MaybeUninit::uninit().assume_init() };
        (header, seed)
    } else {
        let Some(launch) = NonNull::new(arg.cast::<WorkerLaunchBox<W::Seed>>()) else {
            return;
        };
        // SAFETY: spawn_package_worker transfers the unique launch pointer once.
        let launch = unsafe { take_worker_launch(launch) };
        let header = launch.header;
        let seed = launch.seed;
        (header, seed)
    };
    // SAFETY: `header` is a retained `'static` runtime header installed by startup.
    let Some(entry) = crate::runtime::enter_header(unsafe { header.as_ref() }) else {
        return;
    };
    // SAFETY: this trampoline is monomorphized for the exact package type
    // installed in the retained header.
    let Some(payload) = (unsafe { entry.payload::<P>() }) else {
        return;
    };
    let leases = Some(entry.gpio_leases());
    let fw = Firmware::from_gpio_leases(leases);
    let mut io = crate::FirmwareEffects::new_with_gpio_leases(leases);
    super::worker::run_worker::<P::Shared, W>(&payload.shared, seed, fw, &mut io);
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) fn spawn_package_worker<
    P: crate::VescPackage,
    W: super::Worker<P::Shared>,
    const WORKING_AREA_BYTES: usize,
>(
    header: &'static crate::runtime::FirmwareRuntimeHeader,
    name: super::ThreadName,
    seed: W::Seed,
    bindings: &impl super::ThreadBindings,
) -> Result<super::ThreadHandle, crate::PackageStartError> {
    let stack_size = super::ThreadWorkingAreaSize::try_from_bytes(WORKING_AREA_BYTES)
        .map_err(|_| crate::PackageStartError::ThreadSpawnFailed)?;
    #[cfg(all(not(test), target_arch = "arm"))]
    crate::__vescpkg_sym_image_offset!(worker_thread_entry::<P, W>);
    crate::__vescpkg_stack_audit_record!(
        crate::__macro_support::__STACK_AUDIT_THREAD_SPAWN,
        worker_working_area_u32(WORKING_AREA_BYTES),
        worker_thread_entry::<P, W>
    );

    let header = NonNull::from(header);
    let mut seed = Some(core::mem::ManuallyDrop::new(seed));
    let (arg, launch) = if core::mem::size_of::<W::Seed>() == 0 {
        (header.as_ptr().cast::<c_void>(), None)
    } else {
        let Some(seed) = seed.take() else {
            return Err(crate::PackageStartError::ThreadSpawnFailed);
        };
        let Some(launch) =
            allocate_worker_launch(header, core::mem::ManuallyDrop::into_inner(seed))
        else {
            return Err(crate::PackageStartError::AllocationFailed);
        };
        (launch.as_ptr().cast::<c_void>(), Some(launch))
    };
    // SAFETY: `worker_thread_entry` owns the seed launch value when non-ZST;
    // the runtime header is retained for the package runtime's lifetime.
    let Some(handle) = super::ThreadApi::new(bindings).spawn(
        worker_thread_entry::<P, W>,
        stack_size.bytes(),
        name,
        arg,
    ) else {
        if let Some(launch) = launch {
            // SAFETY: spawn failed, so the caller still uniquely owns launch.
            unsafe { free_worker_launch(launch) };
        }
        if let Some(seed) = seed.take() {
            drop(core::mem::ManuallyDrop::into_inner(seed));
        }
        return Err(crate::PackageStartError::ThreadSpawnFailed);
    };
    Ok(handle)
}
