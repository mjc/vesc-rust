use core::cell::UnsafeCell;
use core::mem::MaybeUninit;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering};

use super::{RuntimeLifecycle, callbacks::RuntimePayloadMeta};

pub(super) const RUNTIME_MAGIC: u32 = 0x5652_5354;

pub(crate) mod flag_bits {
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const CAN_SID_REGISTERED: u32 = 1 << 0;
    pub(crate) const CAN_SID_ACTIVE: u32 = 1 << 1;
    #[cfg(target_arch = "arm")]
    pub(crate) const CAN_EID_REGISTERED: u32 = 1 << 2;
    pub(crate) const CAN_EID_ACTIVE: u32 = 1 << 3;
    #[cfg(target_arch = "arm")]
    pub(crate) const ENCODER_OWNED: u32 = 1 << 4;
    pub(crate) const ENCODER_ACTIVE: u32 = 1 << 5;
    #[cfg(target_arch = "arm")]
    pub(crate) const IMU_LEASE_REGISTERED: u32 = 1 << 6;
    pub(crate) const IMU_LEASE_ACTIVE: u32 = 1 << 7;
    #[cfg(target_arch = "arm")]
    pub(crate) const PACKET_CODEC_REGISTERED: u32 = 1 << 8;
    pub(crate) const PACKET_CODEC_ACTIVE: u32 = 1 << 9;
    #[cfg(target_arch = "arm")]
    pub(crate) const PWM_CALLBACK_REGISTERED: u32 = 1 << 10;
    pub(crate) const PWM_CALLBACK_ACTIVE: u32 = 1 << 11;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const TERMINAL_OWNED: u32 = 1 << 12;
    pub(crate) const TERMINAL_ACTIVE: u32 = 1 << 13;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const SHUTDOWN_INHIBIT_LIVE: u32 = 1 << 14;
    #[cfg(target_arch = "arm")]
    pub(crate) const AUDIO_SAMPLE_TABLE_LEASE: u32 = 1 << 15;
    #[cfg(target_arch = "arm")]
    pub(crate) const DATA_RECORDER_CLAIMED: u32 = 1 << 16;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const UART_OWNED: u32 = 1 << 17;
    pub(crate) const COMMAND_REPLY_ACTIVE: u32 = 1 << 18;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const COMMAND_REPLY_OWNED: u32 = 1 << 19;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const COMMAND_REPLY_GENERATION_SHIFT: u32 = 20;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const COMMAND_REPLY_GENERATION_MASK: u32 = 0xFF << COMMAND_REPLY_GENERATION_SHIFT;
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const COMMAND_REPLY_STATE_MASK: u32 =
        COMMAND_REPLY_ACTIVE | COMMAND_REPLY_OWNED | COMMAND_REPLY_GENERATION_MASK;
    #[cfg(all(feature = "alloc", any(test, target_arch = "arm")))]
    pub(crate) const WS2812_LEASES_SHIFT: u32 = 28;
    #[cfg(all(feature = "alloc", any(test, target_arch = "arm")))]
    pub(crate) const WS2812_LEASES_MASK: u32 = 0xF << WS2812_LEASES_SHIFT;
    pub(crate) const ALL_ACTIVE_BITS: u32 = CAN_SID_ACTIVE
        | CAN_EID_ACTIVE
        | ENCODER_ACTIVE
        | IMU_LEASE_ACTIVE
        | PACKET_CODEC_ACTIVE
        | PWM_CALLBACK_ACTIVE
        | TERMINAL_ACTIVE
        | COMMAND_REPLY_ACTIVE;
}

#[repr(transparent)]
pub(crate) struct CallbackFlags(AtomicU32);

impl CallbackFlags {
    pub(crate) const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn is_set(&self, bit: u32) -> bool {
        self.0.load(Ordering::Acquire) & bit != 0
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn set(&self, bit: u32) {
        self.0.fetch_or(bit, Ordering::AcqRel);
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn clear(&self, bit: u32) {
        self.0.fetch_and(!bit, Ordering::Release);
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn try_claim(&self, bit: u32) -> bool {
        let mut state = self.0.load(Ordering::Acquire);
        loop {
            if state & bit != 0 {
                return false;
            }
            match self.0.compare_exchange_weak(
                state,
                state | bit,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return true,
                Err(actual) => state = actual,
            }
        }
    }

    pub(crate) fn disable_all(&self) {
        self.0
            .fetch_and(!flag_bits::ALL_ACTIVE_BITS, Ordering::Release);
    }

    #[cfg(all(feature = "alloc", any(test, target_arch = "arm")))]
    pub(crate) fn try_claim_ws2812(&self, mask: u8) -> bool {
        let lease_mask =
            (u32::from(mask) << flag_bits::WS2812_LEASES_SHIFT) & flag_bits::WS2812_LEASES_MASK;
        let mut state = self.0.load(Ordering::Acquire);
        loop {
            if state & lease_mask != 0 || lease_mask == 0 {
                return false;
            }
            match self.0.compare_exchange_weak(
                state,
                state | lease_mask,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return true,
                Err(actual) => state = actual,
            }
        }
    }

    #[cfg(all(feature = "alloc", any(test, target_arch = "arm")))]
    pub(crate) fn release_ws2812(&self, mask: u8) {
        let lease_mask =
            (u32::from(mask) << flag_bits::WS2812_LEASES_SHIFT) & flag_bits::WS2812_LEASES_MASK;
        self.clear(lease_mask);
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn command_reply_state(&self) -> u16 {
        let state = self.0.load(Ordering::Acquire);
        let generation = (state & flag_bits::COMMAND_REPLY_GENERATION_MASK)
            >> flag_bits::COMMAND_REPLY_GENERATION_SHIFT;
        let status = u32::from(state & flag_bits::COMMAND_REPLY_ACTIVE != 0)
            | (u32::from(state & flag_bits::COMMAND_REPLY_OWNED != 0) << 1);
        u16::try_from((generation << 2) | status).unwrap_or(0)
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn compare_exchange_command_reply_state(
        &self,
        current: u16,
        new: u16,
        success: Ordering,
        failure: Ordering,
    ) -> Result<u16, u16> {
        let current_bits = Self::encode_command_state(current);
        let new_bits = Self::encode_command_state(new);
        let mut whole = self.0.load(failure);
        loop {
            let command = whole & flag_bits::COMMAND_REPLY_STATE_MASK;
            if command != current_bits {
                return Err(Self::decode_command_state(command));
            }
            let next = (whole & !flag_bits::COMMAND_REPLY_STATE_MASK) | new_bits;
            match self.0.compare_exchange_weak(whole, next, success, failure) {
                Ok(_) => return Ok(current),
                Err(actual) => whole = actual,
            }
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn store_command_reply_state(&self, value: u16, ordering: Ordering) {
        let value = Self::encode_command_state(value);
        let mut whole = self.0.load(Ordering::Acquire);
        loop {
            let next = (whole & !flag_bits::COMMAND_REPLY_STATE_MASK) | value;
            match self
                .0
                .compare_exchange_weak(whole, next, ordering, Ordering::Acquire)
            {
                Ok(_) => return,
                Err(actual) => whole = actual,
            }
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn encode_command_state(value: u16) -> u32 {
        let generation = (u32::from(value) >> 2) & 0xFF;
        let status = u32::from(value & 3);
        (generation << flag_bits::COMMAND_REPLY_GENERATION_SHIFT)
            | (if status & 1 != 0 {
                flag_bits::COMMAND_REPLY_ACTIVE
            } else {
                0
            })
            | (if status & 2 != 0 {
                flag_bits::COMMAND_REPLY_OWNED
            } else {
                0
            })
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn decode_command_state(value: u32) -> u16 {
        let generation = (value & flag_bits::COMMAND_REPLY_GENERATION_MASK)
            >> flag_bits::COMMAND_REPLY_GENERATION_SHIFT;
        let status = u32::from(value & flag_bits::COMMAND_REPLY_ACTIVE != 0)
            | (u32::from(value & flag_bits::COMMAND_REPLY_OWNED != 0) << 1);
        u16::try_from((generation << 2) | status).unwrap_or(0)
    }
}

#[repr(C)]
pub(crate) struct FirmwareRuntimeHeader {
    pub(crate) magic: u32,
    pub(crate) lifecycle: RuntimeLifecycle,
    pub(crate) payload: AtomicPtr<core::ffi::c_void>,
    pub(crate) gpio_leases: crate::sync::AtomicBitmask,
    pub(crate) flags: CallbackFlags,
}

// SAFETY: the header's raw payload pointer is published and retired only
// through lifecycle admission, and every interior mutable field is atomic.
unsafe impl Sync for FirmwareRuntimeHeader {}

#[cfg(target_arch = "arm")]
const _: () = {
    assert!(core::mem::size_of::<FirmwareRuntimeHeader>() <= 32);
    assert!(core::mem::align_of::<FirmwareRuntimeHeader>() >= 4);
};

impl FirmwareRuntimeHeader {
    pub(crate) fn new_installing(payload: *mut core::ffi::c_void) -> Self {
        Self {
            magic: RUNTIME_MAGIC,
            lifecycle: RuntimeLifecycle::new_installing(),
            payload: AtomicPtr::new(payload),
            gpio_leases: crate::sync::AtomicBitmask::new(0),
            flags: CallbackFlags::new(),
        }
    }

    pub(crate) unsafe fn payload_ref<P: crate::VescPackage>(
        &self,
    ) -> Option<&FirmwareRuntimePayload<P>> {
        let payload = NonNull::new(self.payload.load(Ordering::Acquire))?;
        // SAFETY: the caller holds a lifecycle entry and `P` matches the installed package.
        Some(unsafe { payload.cast::<FirmwareRuntimePayload<P>>().as_ref() })
    }

    #[cfg(any(test, all(target_arch = "arm", feature = "runtime-probe")))]
    pub(crate) unsafe fn payload_meta(&self) -> Option<&RuntimePayloadMeta> {
        let payload = NonNull::new(self.payload.load(Ordering::Acquire))?;
        // SAFETY: `meta` is the first field of every runtime payload.
        Some(unsafe { payload.cast::<RuntimePayloadMeta>().as_ref() })
    }

    pub(crate) fn finish_stop_and_take_payload<P: crate::VescPackage>(
        &self,
    ) -> Option<NonNull<FirmwareRuntimePayload<P>>> {
        self.lifecycle.drain_active();
        let payload = NonNull::new(self.payload.swap(core::ptr::null_mut(), Ordering::AcqRel))
            .map(NonNull::cast);
        self.lifecycle.mark_stopped();
        payload
    }
}

struct BusyGuard<'a>(&'a AtomicBool);

impl Drop for BusyGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

pub(crate) struct ExclusiveSlot<T> {
    busy: AtomicBool,
    value: UnsafeCell<T>,
}

impl<T> ExclusiveSlot<T> {
    #[cfg(test)]
    pub(crate) unsafe fn init_in_place(slot: *mut Self, init: impl FnOnce(&mut MaybeUninit<T>)) {
        // SAFETY: the caller provides exclusive, aligned, uninitialized slot storage.
        unsafe {
            (&raw mut (*slot).busy).write(AtomicBool::new(false));
            init(&mut *(&raw mut (*slot).value).cast::<MaybeUninit<T>>());
        }
    }

    pub(crate) fn with_mut<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        self.busy
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok()?;
        let _guard = BusyGuard(&self.busy);
        // SAFETY: the busy flag grants this call exclusive access to the value.
        Some(f(unsafe { &mut *self.value.get() }))
    }

    pub(crate) fn get_mut(&mut self) -> &mut T {
        self.value.get_mut()
    }
}

pub(crate) struct AppDataSlot<T, R> {
    busy: AtomicBool,
    handler: UnsafeCell<T>,
    reply: UnsafeCell<R>,
}

impl<T, R: crate::firmware::AppDataReplyStorage> AppDataSlot<T, R> {
    #[cfg(test)]
    pub(crate) unsafe fn init_in_place(
        slot: *mut Self,
        init_handler: impl FnOnce(&mut MaybeUninit<T>),
    ) {
        // SAFETY: the caller provides exclusive, aligned, uninitialized slot storage.
        unsafe {
            (&raw mut (*slot).busy).write(AtomicBool::new(false));
            init_handler(&mut *(&raw mut (*slot).handler).cast::<MaybeUninit<T>>());
            R::init_in_place((&raw mut (*slot).reply).cast());
        }
    }

    pub(crate) fn with_mut<Out>(&self, f: impl FnOnce(&mut T, &mut R) -> Out) -> Option<Out> {
        self.busy
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok()?;
        let _guard = BusyGuard(&self.busy);
        // SAFETY: the busy flag grants this call exclusive access to both fields.
        Some(unsafe { f(&mut *self.handler.get(), &mut *self.reply.get()) })
    }

    pub(crate) fn handler_mut(&mut self) -> &mut T {
        self.handler.get_mut()
    }
}

#[repr(C)]
pub(crate) struct FirmwareRuntimePayload<P: crate::VescPackage> {
    pub(crate) meta: RuntimePayloadMeta,
    pub(crate) shared: P::Shared,
    pub(crate) imu: ExclusiveSlot<P::Imu>,
    pub(crate) app_data: AppDataSlot<P::AppData, P::AppDataReply>,
}

// SAFETY: payload fields are shared only through lifecycle admission and the
// lock-free or busy-flag gated slots that each domain type enforces.
unsafe impl<P: crate::VescPackage> Sync for FirmwareRuntimePayload<P> {}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) fn aligned_block_size<U>() -> Option<usize> {
    let align = core::mem::align_of::<U>().max(core::mem::align_of::<*mut core::ffi::c_void>());
    core::mem::size_of::<*mut core::ffi::c_void>()
        .checked_add(align.saturating_sub(1))?
        .checked_add(core::mem::size_of::<U>().max(1))
}

/// # Safety
/// `raw` points to at least `aligned_block_size::<U>()` writable bytes.
#[cfg(any(test, target_arch = "arm"))]
pub(crate) unsafe fn aligned_block_ptr<U>(raw: NonNull<core::ffi::c_void>) -> NonNull<U> {
    let align = core::mem::align_of::<U>().max(core::mem::align_of::<*mut core::ffi::c_void>());
    let mask = align.saturating_sub(1);
    let aligned = raw
        .as_ptr()
        .cast::<u8>()
        .wrapping_add(core::mem::size_of::<*mut core::ffi::c_void>())
        .map_addr(|addr| addr.saturating_add(mask) & !mask)
        .cast::<U>();
    let backlink = aligned.cast::<*mut core::ffi::c_void>().wrapping_sub(1);
    // SAFETY: block sizing reserves space for the backlink and alignment padding.
    unsafe { backlink.write(raw.as_ptr()) };
    // SAFETY: aligned points within the non-null allocation.
    unsafe { NonNull::new_unchecked(aligned) }
}

/// # Safety
/// `aligned` was returned by `aligned_block_ptr`.
#[cfg(any(test, target_arch = "arm"))]
pub(crate) unsafe fn aligned_block_raw<U>(aligned: NonNull<U>) -> *mut core::ffi::c_void {
    let backlink = aligned
        .as_ptr()
        .cast::<*mut core::ffi::c_void>()
        .wrapping_sub(1);
    // SAFETY: aligned_block_ptr initialized the backlink.
    unsafe { backlink.read() }
}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) unsafe fn alloc_uninit_aligned_with<U>(
    malloc: unsafe fn(usize) -> *mut core::ffi::c_void,
) -> Option<NonNull<U>> {
    let bytes = aligned_block_size::<U>()?;
    // SAFETY: the caller supplies a valid allocator for the returned block.
    let raw = NonNull::new(unsafe { malloc(bytes) })?;
    // SAFETY: `bytes` includes backlink and alignment padding for `U`.
    Some(unsafe { aligned_block_ptr(raw) })
}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) unsafe fn free_uninit_aligned_with<U>(
    value: NonNull<U>,
    free: unsafe fn(*mut core::ffi::c_void),
) {
    // SAFETY: caller guarantees the value came from the matching aligned allocator.
    let raw = unsafe { aligned_block_raw(value) };
    // SAFETY: raw came from the matching allocator and no value was initialized.
    unsafe { free(raw) };
}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) unsafe fn alloc_firmware_header_with(
    malloc: unsafe fn(usize) -> *mut core::ffi::c_void,
    payload: *mut core::ffi::c_void,
) -> Option<NonNull<FirmwareRuntimeHeader>> {
    // SAFETY: caller supplies the allocator used for this header block.
    let header = unsafe { alloc_uninit_aligned_with::<FirmwareRuntimeHeader>(malloc) }?;
    // SAFETY: this aligned block is uninitialized and exclusively owned here.
    unsafe {
        header
            .as_ptr()
            .write(FirmwareRuntimeHeader::new_installing(payload));
    };
    Some(header)
}

/// # Safety
/// `payload` is an initialized aligned allocation from the matching allocator.
#[cfg(any(test, target_arch = "arm"))]
pub(crate) unsafe fn drop_and_free_aligned_with<U>(
    payload: NonNull<U>,
    free: unsafe fn(*mut core::ffi::c_void),
) {
    // SAFETY: caller guarantees exclusive ownership and matching allocator.
    let raw = unsafe { aligned_block_raw(payload) };
    // SAFETY: caller guarantees the value was initialized and is exclusively owned.
    unsafe { payload.as_ptr().drop_in_place() };
    // SAFETY: raw came from the matching allocator.
    unsafe { free(raw) };
}

/// Allocate uninitialized storage for a `FirmwareRuntimePayload<P>` using
/// `VESC_IF->malloc` on ARM or `Box::new_uninit` on host.
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[cfg_attr(
    not(target_arch = "arm"),
    expect(
        clippy::unnecessary_wraps,
        reason = "host allocation through Box cannot fail; ARM allocation can"
    )
)]
pub(crate) fn alloc_payload_uninit<P: crate::VescPackage>()
-> Option<NonNull<FirmwareRuntimePayload<P>>> {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: `VESC_IF->malloc` is valid during package startup.
        unsafe { alloc_uninit_aligned_with::<FirmwareRuntimePayload<P>>(crate::ffi::malloc) }
    }
    #[cfg(not(target_arch = "arm"))]
    {
        let raw = crate::rust_alloc::boxed::Box::into_raw(crate::rust_alloc::boxed::Box::<
            FirmwareRuntimePayload<P>,
        >::new_uninit())
        .cast::<FirmwareRuntimePayload<P>>();
        // SAFETY: `Box::into_raw` returns a non-null, properly aligned pointer.
        Some(unsafe { NonNull::new_unchecked(raw) })
    }
}

/// Initialize `meta`, slot busy flags, and `P::AppDataReply` directly in
/// uninitialized payload storage without staging on the init stack.
///
/// # Safety
///
/// `payload` must point to aligned, writable, exclusively owned uninitialized
/// storage for `FirmwareRuntimePayload<P>`.
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) unsafe fn init_payload_meta_and_reply<P: crate::VescPackage>(
    payload: *mut FirmwareRuntimePayload<P>,
) {
    use crate::firmware::AppDataReplyStorage;
    // SAFETY: caller guarantees exclusive aligned uninitialized storage.
    unsafe {
        RuntimePayloadMeta::init_in_place(&raw mut (*payload).meta);
        (&raw mut (*payload).imu.busy).write(AtomicBool::new(false));
        (&raw mut (*payload).app_data.busy).write(AtomicBool::new(false));
        <P::AppDataReply as AppDataReplyStorage>::init_in_place(
            (&raw mut (*payload).app_data.reply).cast(),
        );
    }
}

/// Borrow the uninitialized `(Shared, Imu, AppData)` slots inside an allocated
/// payload during `VescPackage::init_payload`.
///
/// # Safety
///
/// `payload` must point to exclusively owned payload storage whose `meta` and
/// reply slots were initialized by `init_payload_meta_and_reply`.
type PayloadDomainSlots<'a, P> = (
    &'a mut MaybeUninit<<P as crate::VescPackage>::Shared>,
    &'a mut MaybeUninit<<P as crate::VescPackage>::Imu>,
    &'a mut MaybeUninit<<P as crate::VescPackage>::AppData>,
);

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) unsafe fn payload_domain_slots_mut<'a, P: crate::VescPackage>(
    payload: *mut FirmwareRuntimePayload<P>,
) -> PayloadDomainSlots<'a, P> {
    // SAFETY: caller holds exclusive ownership of the three disjoint fields,
    // and `UnsafeCell<T>` / `MaybeUninit<T>` share layout with `T`.
    unsafe {
        let shared = &mut *(&raw mut (*payload).shared).cast::<MaybeUninit<P::Shared>>();
        let imu = &mut *(&raw mut (*payload).imu.value).cast::<MaybeUninit<P::Imu>>();
        let app_data =
            &mut *(&raw mut (*payload).app_data.handler).cast::<MaybeUninit<P::AppData>>();
        (shared, imu, app_data)
    }
}

/// Drop `meta` and `app_data.reply` after a failed `init_payload` (whose
/// domain slots were already dropped by `PayloadInit`) and free the storage.
///
/// # Safety
///
/// `payload` must come from `alloc_payload_uninit` + `init_payload_meta_and_reply`,
/// with no live values remaining in `shared`, `imu.value`, or `app_data.handler`.
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) unsafe fn drop_and_free_partial_payload<P: crate::VescPackage>(
    payload: NonNull<FirmwareRuntimePayload<P>>,
) {
    let ptr = payload.as_ptr();
    // SAFETY: `meta` and `app_data.reply` were initialized by `init_payload_meta_and_reply`.
    unsafe {
        (&raw mut (*ptr).app_data.reply).drop_in_place();
        (&raw mut (*ptr).meta).drop_in_place();
    }
    #[cfg(target_arch = "arm")]
    // SAFETY: `payload` came from `alloc_uninit_aligned_with(ffi::malloc)`.
    unsafe {
        free_uninit_aligned_with(payload, crate::ffi::free);
    }
    #[cfg(not(target_arch = "arm"))]
    // SAFETY: host allocated `payload` via `Box::new_uninit()`.
    drop(unsafe {
        crate::rust_alloc::boxed::Box::from_raw(
            ptr.cast::<MaybeUninit<FirmwareRuntimePayload<P>>>(),
        )
    });
}

/// Drop an initialized `FirmwareRuntimePayload<P>` in place and free its memory.
///
/// # Safety
///
/// `payload` must come from `alloc_payload_uninit`, be fully initialized, and
/// be exclusively owned after active guards drain to zero.
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) unsafe fn drop_and_free_payload<P: crate::VescPackage>(
    payload: NonNull<FirmwareRuntimePayload<P>>,
) {
    #[cfg(target_arch = "arm")]
    // SAFETY: ARM allocated `payload` with `alloc_uninit_aligned_with(ffi::malloc)`.
    unsafe {
        drop_and_free_aligned_with(payload, crate::ffi::free);
    }
    #[cfg(not(target_arch = "arm"))]
    // SAFETY: host allocated `payload` with `Box::new_uninit()`.
    drop(unsafe { crate::rust_alloc::boxed::Box::from_raw(payload.as_ptr()) });
}
