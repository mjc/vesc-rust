use core::any::TypeId;
use core::cell::UnsafeCell;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, AtomicPtr, Ordering};

use super::firmware::FirmwareRuntimeHeader;
use super::mutex::RuntimeMutex;
use super::{LifecyclePhase, MAX_RETAINED_TOMBSTONE_GENERATIONS};

struct HostSlotRecord {
    generations: usize,
    active_header: Option<NonNull<FirmwareRuntimeHeader>>,
}

struct HostHeaderRecord {
    header: NonNull<FirmwareRuntimeHeader>,
    slot_addr: usize,
    package_type: TypeId,
}

struct HostSlotRegistry {
    slots: crate::rust_alloc::collections::BTreeMap<usize, HostSlotRecord>,
    headers: crate::rust_alloc::collections::BTreeMap<usize, HostHeaderRecord>,
    active_by_type:
        crate::rust_alloc::collections::BTreeMap<TypeId, NonNull<FirmwareRuntimeHeader>>,
}

impl HostSlotRegistry {
    const fn new() -> Self {
        Self {
            slots: crate::rust_alloc::collections::BTreeMap::new(),
            headers: crate::rust_alloc::collections::BTreeMap::new(),
            active_by_type: crate::rust_alloc::collections::BTreeMap::new(),
        }
    }
}

struct HostSlotRegistryCell {
    lock: RuntimeMutex,
    registry: UnsafeCell<HostSlotRegistry>,
}

// SAFETY: every access to `registry` holds `self.lock`.
unsafe impl Sync for HostSlotRegistryCell {}

static HOST_SLOTS: HostSlotRegistryCell = HostSlotRegistryCell {
    lock: RuntimeMutex::new_const(),
    registry: UnsafeCell::new(HostSlotRegistry::new()),
};

static ACTIVE_HOST_HEADER: AtomicPtr<FirmwareRuntimeHeader> = AtomicPtr::new(core::ptr::null_mut());
static HOST_APP_DATA_CLAIMED: AtomicBool = AtomicBool::new(false);

pub(crate) fn try_claim_host_app_data() -> bool {
    HOST_APP_DATA_CLAIMED
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
}

pub(crate) fn release_host_app_data() {
    HOST_APP_DATA_CLAIMED.store(false, Ordering::Release);
}

fn with_host_slot_registry<R>(f: impl FnOnce(&mut HostSlotRegistry) -> R) -> R {
    let _guard = HOST_SLOTS.lock.lock();
    // SAFETY: `_guard` provides exclusive access to `HOST_SLOTS.registry`.
    f(unsafe { &mut *HOST_SLOTS.registry.get() })
}

/// Verify a host loader slot can accept a runtime without dereferencing `arg`.
pub(crate) fn prepare_host_slot_install(
    info: &crate::ffi::LibInfo,
) -> Result<(), crate::PackageStartError> {
    let slot_addr = core::ptr::from_ref(info).addr();
    with_host_slot_registry(|registry| {
        let Some(slot) = registry.slots.get(&slot_addr) else {
            return Ok(());
        };
        if let Some(active) = slot.active_header
            && let Some(record) = registry.headers.get(&active.as_ptr().addr())
        {
            // SAFETY: registered headers remain allocated as host tombstones.
            let header = unsafe { record.header.as_ref() };
            if header.lifecycle.load_phase() != LifecyclePhase::Stopped {
                return Err(crate::PackageStartError::StateAlreadyInstalled);
            }
        }
        if slot.generations >= MAX_RETAINED_TOMBSTONE_GENERATIONS {
            return Err(crate::PackageStartError::ReloadTombstoneLimitReached);
        }
        Ok(())
    })
}

/// Register a firmware-shaped header as this host loader slot's active runtime.
pub(crate) fn register_host_runtime_header<P: 'static>(
    info: &crate::ffi::LibInfo,
    header: NonNull<FirmwareRuntimeHeader>,
) {
    let slot_addr = core::ptr::from_ref(info).addr();
    let package_type = TypeId::of::<P>();
    with_host_slot_registry(|registry| {
        registry.headers.insert(
            header.as_ptr().addr(),
            HostHeaderRecord {
                header,
                slot_addr,
                package_type,
            },
        );
        let slot = registry.slots.entry(slot_addr).or_insert(HostSlotRecord {
            generations: 0,
            active_header: None,
        });
        slot.generations = slot.generations.saturating_add(1);
        slot.active_header = Some(header);
        registry
            .active_by_type
            .entry(package_type)
            .or_insert(header);
    });
    let _ = ACTIVE_HOST_HEADER.compare_exchange(
        core::ptr::null_mut(),
        header.as_ptr(),
        Ordering::AcqRel,
        Ordering::Acquire,
    );
}

/// Resolve a stop argument only when it is a header retained in `HOST_SLOTS`.
pub(crate) fn host_header_for_stop(
    arg: NonNull<core::ffi::c_void>,
) -> Option<&'static FirmwareRuntimeHeader> {
    with_host_slot_registry(|registry| {
        let record = registry.headers.get(&arg.as_ptr().addr())?;
        // SAFETY: registered headers remain allocated as host tombstones.
        Some(unsafe { record.header.as_ref() })
    })
}

/// Return the header used by host callback and peripheral lookups.
pub(crate) fn active_host_header() -> Option<&'static FirmwareRuntimeHeader> {
    let ptr = NonNull::new(ACTIVE_HOST_HEADER.load(Ordering::Acquire))?;
    // SAFETY: ACTIVE_HOST_HEADER only receives registered, retained tombstones.
    let header = unsafe { ptr.as_ref() };
    (header.magic == super::firmware::RUNTIME_MAGIC).then_some(header)
}

/// Return the active host header registered specifically for package type `P`.
pub(crate) fn active_host_header_for<P: 'static>() -> Option<&'static FirmwareRuntimeHeader> {
    let package_type = TypeId::of::<P>();
    with_host_slot_registry(|registry| {
        let ptr = *registry.active_by_type.get(&package_type)?;
        // SAFETY: registered headers remain allocated as host tombstones.
        let header = unsafe { ptr.as_ref() };
        (header.magic == super::firmware::RUNTIME_MAGIC).then_some(header)
    })
}

/// Clear the active pointer after this header has completed stop.
pub(crate) fn clear_active_host_header(header: NonNull<FirmwareRuntimeHeader>) {
    let _ = ACTIVE_HOST_HEADER.compare_exchange(
        header.as_ptr(),
        core::ptr::null_mut(),
        Ordering::AcqRel,
        Ordering::Acquire,
    );
    let header_addr = header.as_ptr().addr();
    with_host_slot_registry(|registry| {
        if let Some(record) = registry.headers.get(&header_addr) {
            let slot_addr = record.slot_addr;
            let package_type = record.package_type;
            if let Some(slot) = registry.slots.get_mut(&slot_addr)
                && slot.active_header.map(|active| active.as_ptr().addr()) == Some(header_addr)
            {
                slot.active_header = None;
            }
            if registry
                .active_by_type
                .get(&package_type)
                .map(|active| active.as_ptr().addr())
                == Some(header_addr)
            {
                registry.active_by_type.remove(&package_type);
            }
        }
    });
}

/// Remove a dropped host `LoaderInfo` slot from the host registry.
pub(crate) fn unregister_host_loader_slot(info: &crate::ffi::LibInfo) {
    let slot_addr = core::ptr::from_ref(info).addr();
    with_host_slot_registry(|registry| {
        registry.slots.remove(&slot_addr);
    });
}

#[cfg(any(test, feature = "test-support"))]
pub(crate) fn reset_host_slot_registry_for_test() {
    with_host_slot_registry(|registry| {
        registry.slots.clear();
        registry.headers.clear();
        registry.active_by_type.clear();
    });
    ACTIVE_HOST_HEADER.store(core::ptr::null_mut(), Ordering::Release);
    HOST_APP_DATA_CLAIMED.store(false, Ordering::Release);
}
