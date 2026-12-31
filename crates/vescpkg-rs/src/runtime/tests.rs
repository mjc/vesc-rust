use super::firmware::{
    AppDataSlot, CallbackFlags, ExclusiveSlot, FirmwareRuntimeHeader, FirmwareRuntimePayload,
    RUNTIME_MAGIC, aligned_block_size, alloc_firmware_header_with, alloc_uninit_aligned_with,
    drop_and_free_aligned_with, flag_bits, free_uninit_aligned_with,
};
use super::{
    LifecyclePhase, MAX_RETAINED_TOMBSTONE_GENERATIONS, RuntimeLifecycle, RuntimePayloadMeta,
    active_host_header, clear_active_host_header, enter_header, host_header_for_stop,
    prepare_host_slot_install, register_host_runtime_header, reset_host_slot_registry_for_test,
    with_package_shared,
};
use crate::{AppDataReplyBuffer, AppDataReplyStorage, NoAppDataReply, PackageStartError};
use core::cell::{RefCell, UnsafeCell};
use core::ffi::c_void;
use core::mem::MaybeUninit;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::alloc::Layout;
use std::boxed::Box;
use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};
use vescpkg_rs_sys::LibInfo;

static HOST_REGISTRY_LOCK: Mutex<()> = Mutex::new(());

struct TrackedShared {
    value: u32,
    drops: &'static AtomicUsize,
}

impl Drop for TrackedShared {
    fn drop(&mut self) {
        self.drops.fetch_add(1, Ordering::AcqRel);
    }
}

struct FixturePackage;

impl crate::VescPackage for FixturePackage {
    type Shared = TrackedShared;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        _payload: &mut crate::PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        Ok(())
    }

    fn start(
        _ctx: &mut crate::PackageStartContext<'_, Self>,
        (): (),
    ) -> Result<(), PackageStartError> {
        Ok(())
    }
}

/// # Safety
/// `dst` must point to writable, aligned, uninitialized payload storage.
unsafe fn init_fixture_payload(
    dst: *mut FirmwareRuntimePayload<FixturePackage>,
    shared: TrackedShared,
) {
    // SAFETY: the caller provides exclusive, aligned, uninitialized payload storage.
    unsafe {
        RuntimePayloadMeta::init_in_place(&raw mut (*dst).meta);
        (&raw mut (*dst).shared).write(shared);
        ExclusiveSlot::init_in_place(&raw mut (*dst).imu, |slot| {
            slot.write(());
        });
        AppDataSlot::init_in_place(&raw mut (*dst).app_data, |slot| {
            slot.write(());
        });
    }
}

fn boxed_fixture_payload(
    drops: &'static AtomicUsize,
) -> *mut FirmwareRuntimePayload<FixturePackage> {
    let storage = Box::into_raw(Box::new(MaybeUninit::<
        FirmwareRuntimePayload<FixturePackage>,
    >::uninit()));
    let payload = storage.cast::<FirmwareRuntimePayload<FixturePackage>>();
    // SAFETY: `storage` is freshly boxed, aligned, writable, and uninitialized.
    unsafe { init_fixture_payload(payload, TrackedShared { value: 42, drops }) };
    payload
}

fn leaked_header(payload: *mut c_void) -> &'static FirmwareRuntimeHeader {
    Box::leak(Box::new(FirmwareRuntimeHeader::new_installing(payload)))
}

fn exclusive_slot<T>(value: T) -> ExclusiveSlot<T> {
    let mut storage = MaybeUninit::<ExclusiveSlot<T>>::uninit();
    // SAFETY: `storage` is aligned, writable, and uninitialized.
    unsafe {
        ExclusiveSlot::init_in_place(storage.as_mut_ptr(), |slot| {
            slot.write(value);
        });
        storage.assume_init()
    }
}

fn app_data_slot(handler: u32) -> AppDataSlot<u32, AppDataReplyBuffer<16>> {
    let mut storage = MaybeUninit::<AppDataSlot<u32, AppDataReplyBuffer<16>>>::uninit();
    // SAFETY: `storage` is aligned, writable, and uninitialized.
    unsafe {
        AppDataSlot::init_in_place(storage.as_mut_ptr(), |slot| {
            slot.write(handler);
        });
        storage.assume_init()
    }
}

fn register_stopped_generation(info: &LibInfo) {
    let header = NonNull::from(leaked_header(core::ptr::null_mut()));
    register_host_runtime_header::<FixturePackage>(info, header);
    // SAFETY: the host registry retains every registered header as a tombstone.
    let header = unsafe { header.as_ref() };
    let _ = header.lifecycle.finish_start(false);
    assert!(
        header
            .finish_stop_and_take_payload::<FixturePackage>()
            .is_none()
    );
}

struct TrackingAllocatorState {
    live: BTreeMap<usize, Layout>,
    alloc_count: usize,
    free_count: usize,
    fail_after: Option<usize>,
}

std::thread_local! {
    static TRACKING_ALLOC: RefCell<Option<TrackingAllocatorState>> = const { RefCell::new(None) };
}

struct TrackingAllocatorGuard;

#[allow(
    clippy::unused_self,
    reason = "methods require a live TrackingAllocatorGuard witness for thread-local allocator state"
)]
impl TrackingAllocatorGuard {
    fn new() -> Self {
        TRACKING_ALLOC.with(|cell| {
            assert!(cell.borrow().is_none(), "nested tracking allocator");
            *cell.borrow_mut() = Some(TrackingAllocatorState {
                live: BTreeMap::new(),
                alloc_count: 0,
                free_count: 0,
                fail_after: None,
            });
        });
        Self
    }

    fn fail_after(&self, successes: usize) {
        TRACKING_ALLOC.with(|cell| {
            cell.borrow_mut()
                .as_mut()
                .expect("tracking allocator active")
                .fail_after = Some(successes);
        });
    }

    fn alloc_count(&self) -> usize {
        TRACKING_ALLOC.with(|cell| {
            cell.borrow()
                .as_ref()
                .expect("tracking allocator active")
                .alloc_count
        })
    }

    fn free_count(&self) -> usize {
        TRACKING_ALLOC.with(|cell| {
            cell.borrow()
                .as_ref()
                .expect("tracking allocator active")
                .free_count
        })
    }

    fn live_count(&self) -> usize {
        TRACKING_ALLOC.with(|cell| {
            cell.borrow()
                .as_ref()
                .expect("tracking allocator active")
                .live
                .len()
        })
    }

    fn live_bytes(&self) -> usize {
        TRACKING_ALLOC.with(|cell| {
            cell.borrow()
                .as_ref()
                .expect("tracking allocator active")
                .live
                .values()
                .map(Layout::size)
                .sum()
        })
    }
}

impl Drop for TrackingAllocatorGuard {
    fn drop(&mut self) {
        let state = TRACKING_ALLOC.with(|cell| cell.borrow_mut().take());
        if let Some(state) = state {
            for (addr, layout) in state.live {
                let ptr = core::ptr::with_exposed_provenance_mut::<u8>(addr);
                // SAFETY: each live entry came from `std::alloc::alloc(layout)`.
                unsafe { std::alloc::dealloc(ptr, layout) };
            }
        }
    }
}

unsafe fn tracking_malloc(bytes: usize) -> *mut c_void {
    TRACKING_ALLOC.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let state = borrow.as_mut().expect("tracking allocator active");
        if let Some(limit) = state.fail_after
            && state.alloc_count >= limit
        {
            return core::ptr::null_mut();
        }
        state.alloc_count += 1;
        let layout = Layout::from_size_align(bytes.max(1), 1).expect("valid layout");
        // SAFETY: the layout is non-zero sized.
        let ptr = unsafe { std::alloc::alloc(layout) };
        if ptr.is_null() {
            return core::ptr::null_mut();
        }
        state.live.insert(ptr.expose_provenance(), layout);
        ptr.cast()
    })
}

unsafe fn tracking_free(ptr: *mut c_void) {
    if ptr.is_null() {
        return;
    }
    TRACKING_ALLOC.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let state = borrow.as_mut().expect("tracking allocator active");
        state.free_count += 1;
        let layout = state
            .live
            .remove(&ptr.addr())
            .expect("free called on unknown or already-freed pointer");
        // SAFETY: `ptr` matches the layout recorded when it was allocated.
        unsafe { std::alloc::dealloc(ptr.cast::<u8>(), layout) };
    });
}

#[test]
fn installing_header_starts_with_runtime_magic_payload_and_clear_callback_state() {
    let marker = NonNull::<u8>::dangling().as_ptr().cast::<c_void>();
    let header = FirmwareRuntimeHeader::new_installing(marker);

    assert_eq!(header.magic, RUNTIME_MAGIC);
    assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Installing);
    assert_eq!(header.payload.load(Ordering::Acquire), marker);
    assert_eq!(header.gpio_leases.bits(), 0);
    assert_eq!(header.flags.command_reply_state(), 0);
    assert!(!header.flags.is_set(flag_bits::CAN_SID_ACTIVE));
}

#[test]
fn callback_flags_are_a_single_four_byte_atomic_word() {
    assert_eq!(
        core::mem::size_of::<CallbackFlags>(),
        core::mem::size_of::<AtomicU32>()
    );
    assert_eq!(
        core::mem::align_of::<CallbackFlags>(),
        core::mem::align_of::<AtomicU32>()
    );
}

#[test]
fn callback_flags_claim_set_and_clear_individual_bits() {
    let flags = CallbackFlags::new();

    assert!(!flags.is_set(flag_bits::CAN_SID_ACTIVE));
    assert!(flags.try_claim(flag_bits::CAN_SID_REGISTERED));
    assert!(!flags.try_claim(flag_bits::CAN_SID_REGISTERED));
    assert!(flags.is_set(flag_bits::CAN_SID_REGISTERED));

    flags.set(flag_bits::CAN_SID_ACTIVE);
    assert!(!flags.is_set(flag_bits::CAN_EID_ACTIVE));

    flags.clear(flag_bits::CAN_SID_REGISTERED);
    assert!(!flags.is_set(flag_bits::CAN_SID_REGISTERED));
    assert!(flags.is_set(flag_bits::CAN_SID_ACTIVE));
    assert!(flags.try_claim(flag_bits::CAN_SID_REGISTERED));
}

#[test]
fn callback_flags_disable_all_clears_active_bits_without_dropping_ownership() {
    let flags = CallbackFlags::new();
    flags.set(flag_bits::CAN_SID_REGISTERED | flag_bits::CAN_SID_ACTIVE);
    flags.set(flag_bits::TERMINAL_OWNED | flag_bits::TERMINAL_ACTIVE);
    flags.set(flag_bits::UART_OWNED | flag_bits::SHUTDOWN_INHIBIT_LIVE);

    flags.disable_all();

    assert!(!flags.is_set(flag_bits::CAN_SID_ACTIVE));
    assert!(!flags.is_set(flag_bits::TERMINAL_ACTIVE));
    assert!(flags.is_set(flag_bits::CAN_SID_REGISTERED));
    assert!(flags.is_set(flag_bits::TERMINAL_OWNED));
    assert!(flags.is_set(flag_bits::UART_OWNED));
    assert!(flags.is_set(flag_bits::SHUTDOWN_INHIBIT_LIVE));
}

#[test]
#[cfg(feature = "alloc")]
fn ws2812_leases_are_per_channel_and_survive_callback_disable() {
    let flags = CallbackFlags::new();

    assert!(flags.try_claim_ws2812(0b0001));
    assert!(!flags.try_claim_ws2812(0b0001));
    assert!(flags.try_claim_ws2812(0b0010));
    assert!(!flags.try_claim_ws2812(0));
    assert!(!flags.try_claim_ws2812(0b1_0000));

    flags.release_ws2812(0b0001);
    assert!(flags.try_claim_ws2812(0b0001));

    flags.set(flag_bits::CAN_SID_ACTIVE);
    flags.disable_all();
    assert!(!flags.try_claim_ws2812(0b0010));
}

#[test]
fn command_reply_state_round_trips_generation_and_status() {
    let flags = CallbackFlags::new();
    assert_eq!(flags.command_reply_state(), 0);

    flags.store_command_reply_state((5_u16 << 2) | 3, Ordering::Release);
    assert_eq!(flags.command_reply_state(), 23);

    flags.store_command_reply_state((255_u16 << 2) | 1, Ordering::Release);
    assert_eq!(flags.command_reply_state(), 1021);
}

#[test]
fn command_reply_state_compare_exchange_only_swaps_matching_state() {
    let flags = CallbackFlags::new();
    flags.set(flag_bits::CAN_SID_ACTIVE);
    flags.store_command_reply_state(4, Ordering::Release);

    assert_eq!(
        flags.compare_exchange_command_reply_state(0, 5, Ordering::AcqRel, Ordering::Acquire),
        Err(4)
    );
    assert_eq!(
        flags.compare_exchange_command_reply_state(4, 5, Ordering::AcqRel, Ordering::Acquire),
        Ok(4)
    );
    assert_eq!(flags.command_reply_state(), 5);
    assert!(flags.is_set(flag_bits::CAN_SID_ACTIVE));
}

#[test]
fn exclusive_slot_grants_one_borrow_at_a_time_and_returns_none_on_reentry() {
    let mut slot = exclusive_slot(7_u32);
    assert_eq!(slot.with_mut(|value| *value), Some(7));

    let nested = slot.with_mut(|value| {
        *value += 1;
        slot.with_mut(|_| ()).is_none()
    });
    assert_eq!(nested, Some(true));
    assert_eq!(slot.with_mut(|value| *value), Some(8));

    *slot.get_mut() = 9;
    assert_eq!(slot.with_mut(|value| *value), Some(9));
}

#[test]
fn app_data_slot_stages_reply_and_rejects_reentry() {
    let slot = app_data_slot(7);

    let handled = slot.with_mut(|handler, reply| {
        *handler += 1;
        reply.as_mut_slice()[..3].copy_from_slice(b"abc");
        reply.set_staged_len(3);
        *handler
    });
    assert_eq!(handled, Some(8));
    assert_eq!(
        slot.with_mut(|_, reply| reply.staged_bytes().map(|bytes| bytes == b"abc")),
        Some(Some(true))
    );
    assert_eq!(
        slot.with_mut(|_, _| slot.with_mut(|_, _| ()).is_none()),
        Some(true)
    );
}

#[test]
fn runtime_payload_meta_has_no_mutex_and_moves_thread_group_once() {
    assert_eq!(
        core::mem::size_of::<RuntimePayloadMeta>(),
        core::mem::size_of::<UnsafeCell<Option<crate::thread::ThreadGroup>>>()
    );

    let mut storage = MaybeUninit::<RuntimePayloadMeta>::uninit();
    // SAFETY: `storage` is aligned, writable, and uninitialized.
    unsafe { RuntimePayloadMeta::init_in_place(storage.as_mut_ptr()) };
    // SAFETY: `init_in_place` initialized the metadata above.
    let meta = unsafe { storage.assume_init_ref() };

    // SAFETY: this single-threaded test holds exclusive lifecycle ownership.
    assert!(unsafe { meta.take_threads() }.is_none());
    // SAFETY: this single-threaded test holds exclusive lifecycle ownership.
    unsafe { meta.install_threads(crate::thread::ThreadGroup::new()) };
    // SAFETY: this single-threaded test holds exclusive lifecycle ownership.
    let group = unsafe { meta.take_threads() }.expect("installed thread group");
    assert!(group.is_empty());
    // SAFETY: this single-threaded test holds exclusive lifecycle ownership.
    assert!(unsafe { meta.take_threads() }.is_none());
}

#[test]
fn unified_payload_places_meta_first_and_header_exposes_it() {
    static DROPS: AtomicUsize = AtomicUsize::new(0);
    let payload = boxed_fixture_payload(&DROPS);

    assert_eq!(
        core::mem::offset_of!(FirmwareRuntimePayload<FixturePackage>, meta),
        0
    );

    let header = FirmwareRuntimeHeader::new_installing(payload.cast());
    // SAFETY: the header points at the live fixture payload created above.
    let meta = unsafe { header.payload_meta() }.expect("installed metadata");
    assert_eq!(core::ptr::from_ref(meta).addr(), payload.addr());

    // SAFETY: the payload is exclusively owned here and was boxed by the fixture.
    drop(unsafe { Box::from_raw(payload) });
    assert_eq!(DROPS.load(Ordering::Acquire), 1);
}

#[repr(align(64))]
struct OverAligned([u8; 64]);

#[test]
fn aligned_block_allocation_honors_alignment_and_frees_its_backlink() {
    assert_eq!(OverAligned([0; 64]).0.len(), 64);

    let alloc = TrackingAllocatorGuard::new();
    // SAFETY: the tracking allocator is active for this test.
    let value = unsafe { alloc_uninit_aligned_with::<OverAligned>(tracking_malloc) }
        .expect("aligned block");

    assert_eq!(value.as_ptr().addr() % 64, 0);
    assert_eq!(
        alloc.live_bytes(),
        aligned_block_size::<OverAligned>().expect("block size")
    );

    // SAFETY: `value` came from the matching allocator and remains uninitialized.
    unsafe { free_uninit_aligned_with(value, tracking_free) };
    assert_eq!(alloc.live_count(), 0);
}

#[test]
fn header_block_is_reclaimed_through_the_matching_allocator() {
    let alloc = TrackingAllocatorGuard::new();
    // SAFETY: the tracking allocator is active for this test.
    let header = unsafe { alloc_firmware_header_with(tracking_malloc, core::ptr::null_mut()) }
        .expect("header block");

    assert_eq!(alloc.alloc_count(), 1);
    assert_eq!(
        alloc.live_bytes(),
        aligned_block_size::<FirmwareRuntimeHeader>().expect("header size")
    );

    // SAFETY: `header` is initialized and exclusively owned by this test.
    unsafe { drop_and_free_aligned_with(header, tracking_free) };
    assert_eq!(alloc.free_count(), 1);
    assert_eq!(alloc.live_count(), 0);
}

#[test]
fn header_allocation_rolls_back_when_the_allocator_fails() {
    let alloc = TrackingAllocatorGuard::new();
    alloc.fail_after(0);

    // SAFETY: the tracking allocator is active and rejects every allocation.
    let header = unsafe { alloc_firmware_header_with(tracking_malloc, core::ptr::null_mut()) };

    assert!(header.is_none());
    assert_eq!(alloc.live_count(), 0);
}

#[test]
fn running_payload_is_admitted_until_stop_then_taken_exactly_once() {
    static DROPS: AtomicUsize = AtomicUsize::new(0);
    DROPS.store(0, Ordering::Release);
    let payload = boxed_fixture_payload(&DROPS);
    let header = leaked_header(payload.cast());

    assert!(header.lifecycle.finish_start(true));
    assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Running);
    assert_eq!(
        with_package_shared::<FixturePackage, _>(header, |shared, _| shared.value),
        Some(42)
    );

    let entry = enter_header(header).expect("running header admits callers");
    // SAFETY: the fixture stored a `FixturePackage` payload in this header.
    let shared_value =
        unsafe { entry.payload::<FixturePackage>() }.map(|payload| payload.shared.value);
    assert_eq!(shared_value, Some(42));
    drop(entry);

    assert!(header.lifecycle.begin_stop());
    assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Stopping);
    assert!(enter_header(header).is_none());
    assert!(with_package_shared::<FixturePackage, _>(header, |_, _| ()).is_none());

    let taken = header
        .finish_stop_and_take_payload::<FixturePackage>()
        .expect("stopped payload");
    assert_eq!(taken.as_ptr(), payload);
    assert_eq!(DROPS.load(Ordering::Acquire), 0);
    // SAFETY: stop drained every admitted caller and transferred exclusive ownership.
    drop(unsafe { Box::from_raw(taken.as_ptr()) });
    assert_eq!(DROPS.load(Ordering::Acquire), 1);

    assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Stopped);
    // SAFETY: the stopped tombstone no longer owns a payload.
    assert!(unsafe { header.payload_ref::<FixturePackage>() }.is_none());
    assert!(
        header
            .finish_stop_and_take_payload::<FixturePackage>()
            .is_none()
    );
}

#[test]
fn runtime_lifecycle_moves_installing_running_stopping_stopped() {
    let lifecycle = RuntimeLifecycle::new_installing();
    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Installing);
    assert!(lifecycle.enter().is_some());
    assert!(lifecycle.enter_running().is_none());

    assert!(lifecycle.finish_start(true));
    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Running);
    assert!(lifecycle.enter_running().is_some());

    assert!(lifecycle.begin_stop());
    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Stopping);
    assert!(lifecycle.enter().is_none());
    assert!(!lifecycle.begin_stop());

    lifecycle.drain_active();
    lifecycle.mark_stopped();
    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Stopped);
    assert!(lifecycle.enter().is_none());
}

#[test]
fn failed_start_never_reaches_running_and_still_stops() {
    let lifecycle = RuntimeLifecycle::new_installing();

    assert!(!lifecycle.finish_start(false));
    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Installing);
    assert!(lifecycle.enter_running().is_none());

    assert!(lifecycle.begin_stop());
    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Stopping);
}

#[test]
fn empty_lifecycle_rejects_admission_and_stop() {
    let lifecycle = RuntimeLifecycle::new_empty();

    assert_eq!(lifecycle.load_phase(), LifecyclePhase::Empty);
    assert!(lifecycle.enter().is_none());
    assert!(lifecycle.enter_running().is_none());
    assert!(!lifecycle.begin_stop());
}

#[test]
fn host_slot_reload_budget_fails_closed_at_the_tombstone_generation_limit() {
    let _lock = HOST_REGISTRY_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    reset_host_slot_registry_for_test();
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0,
    };

    for _ in 0..MAX_RETAINED_TOMBSTONE_GENERATIONS {
        assert_eq!(prepare_host_slot_install(&info), Ok(()));
        register_stopped_generation(&info);
    }

    assert_eq!(
        prepare_host_slot_install(&info),
        Err(PackageStartError::ReloadTombstoneLimitReached)
    );
    reset_host_slot_registry_for_test();
}

#[test]
fn host_slot_rejects_reinstall_while_the_active_header_is_live() {
    let _lock = HOST_REGISTRY_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    reset_host_slot_registry_for_test();
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0,
    };

    register_host_runtime_header::<FixturePackage>(
        &info,
        NonNull::from(leaked_header(core::ptr::null_mut())),
    );

    assert_eq!(
        prepare_host_slot_install(&info),
        Err(PackageStartError::StateAlreadyInstalled)
    );
    reset_host_slot_registry_for_test();
}

#[test]
fn host_header_lookup_resolves_only_registered_tombstones_and_active_pointer() {
    let _lock = HOST_REGISTRY_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    reset_host_slot_registry_for_test();
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0,
    };
    let header = NonNull::from(leaked_header(core::ptr::null_mut()));
    register_host_runtime_header::<FixturePackage>(&info, header);

    let foreign = 0_u32;
    assert!(host_header_for_stop(NonNull::from(&foreign).cast::<c_void>()).is_none());
    assert!(host_header_for_stop(header.cast::<c_void>()).is_some());
    assert!(active_host_header().is_some());

    clear_active_host_header(header);
    assert!(active_host_header().is_none());
    reset_host_slot_registry_for_test();
}
