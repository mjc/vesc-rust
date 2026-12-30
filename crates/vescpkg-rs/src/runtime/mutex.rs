#[cfg(any(test, target_arch = "arm"))]
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, Ordering};

use super::yield_wait;

/// Exclusive lock serializing runtime and package synchronization access.
///
/// # Firmware context contract
///
/// All callers execute in `ChibiOS` thread context (`init`/`stop` on the
/// `LispBM` loader thread, spawned `FirmwareThread`s, `AppDataHandler` and
/// `StatefulCustomConfigCallback` on VESC comm threads, `ImuReadHandler` on
/// VESC's `imu_read` thread, and `StatefulLbmExtension` on the `LispBM`
/// evaluator thread) and release locks in strict closure-scoped LIFO order.
/// ISR-context callbacks such as `PwmCallbackHandler` are stateless and only
/// read lock-free atomics in `CallbackFlags`.
///
/// On ARM firmware this acquires a priority-inheriting `ChibiOS` mutex via
/// `VESC_IF->mutex_create` / `mutex_lock` / `mutex_unlock` (preventing priority
/// inversion between the IMU, main, aux, and comm threads) and falls back to an
/// atomic spin-sleep (`vesc_sleep_us(1)`) if `mutex_create` is absent or OOM.
/// On host builds it uses an atomic spinlock so cross-thread host tests get
/// real mutual exclusion without perturbing `FirmwareTest`'s user-mutex counters.
pub(crate) struct RuntimeMutex {
    #[cfg(any(test, target_arch = "arm"))]
    os_mutex: Option<NonNull<core::ffi::c_void>>,
    #[cfg(all(test, not(target_arch = "arm")))]
    os_mutex_free: Option<unsafe fn(*mut core::ffi::c_void)>,
    #[cfg(target_arch = "arm")]
    held: AtomicBool,
    pub(super) fallback_lock: AtomicBool,
}

// SAFETY: `RuntimeMutex` serializes access via either a ChibiOS `mutex_t*`
// (designed for cross-thread priority-inheriting locking) or `fallback_lock`.
unsafe impl Send for RuntimeMutex {}

// SAFETY: concurrent threads may safely lock and unlock `&RuntimeMutex`;
// `Drop` runs only after exclusive ownership is reclaimed.
unsafe impl Sync for RuntimeMutex {}

pub(crate) struct RuntimeMutexGuard<'a> {
    mutex: &'a RuntimeMutex,
}

impl Drop for RuntimeMutexGuard<'_> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        // SAFETY: this guard locked `self.mutex` and releases it in LIFO order.
        unsafe {
            self.mutex.unlock_raw();
        }
        #[cfg(not(target_arch = "arm"))]
        self.mutex.fallback_lock.store(false, Ordering::Release);
    }
}

#[cfg(any(test, target_arch = "arm"))]
impl Drop for RuntimeMutex {
    fn drop(&mut self) {
        if let Some(handle) = self.os_mutex {
            #[cfg(target_arch = "arm")]
            // SAFETY: `handle` was allocated by `mutex_create`, no guard
            // can outlive `self`, and it is freed exactly once here.
            unsafe {
                crate::ffi::free(handle.as_ptr());
            }
            #[cfg(all(test, not(target_arch = "arm")))]
            if let Some(free) = self.os_mutex_free {
                // SAFETY: `handle` was allocated by the test mutex hook paired
                // with `free`, no guard can outlive `self`, and it is freed once.
                unsafe { free(handle.as_ptr()) };
            }
        }
    }
}

impl RuntimeMutex {
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn new_const() -> Self {
        Self {
            #[cfg(test)]
            os_mutex: None,
            #[cfg(test)]
            os_mutex_free: None,
            fallback_lock: AtomicBool::new(false),
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn new() -> Self {
        #[cfg(target_arch = "arm")]
        // SAFETY: `mutex_create` takes no pointers and returns `None` or null when
        // unavailable or OOM, in which case `fallback_lock` is used instead.
        let os_mutex = unsafe { crate::ffi::mutex_create() }.and_then(NonNull::new);
        #[cfg(all(test, not(target_arch = "arm")))]
        let (os_mutex, os_mutex_free) = test_mutex_hooks::create();
        Self {
            #[cfg(any(test, target_arch = "arm"))]
            os_mutex,
            #[cfg(all(test, not(target_arch = "arm")))]
            os_mutex_free,
            #[cfg(target_arch = "arm")]
            held: AtomicBool::new(false),
            fallback_lock: AtomicBool::new(false),
        }
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    pub(super) fn lock_raw(&self) {
        if let Some(handle) = self.os_mutex {
            // SAFETY: `handle` is a live ChibiOS mutex owned by `self` and
            // every caller executes in ChibiOS thread context.
            unsafe { crate::ffi::mutex_lock(handle.as_ptr()) };
            self.held.store(true, Ordering::Release);
            return;
        }
        while self
            .fallback_lock
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            yield_wait();
        }
    }

    /// Release a lock previously acquired with [`Self::lock_raw`].
    ///
    /// # Safety
    ///
    /// The caller must currently hold this mutex and release locks in LIFO order.
    #[cfg(target_arch = "arm")]
    #[inline(never)]
    pub(super) unsafe fn unlock_raw(&self) {
        if let Some(handle) = self.os_mutex {
            self.held.store(false, Ordering::Release);
            // SAFETY: `handle` was created by `mutex_create` and locked
            // by the caller; `os_mutex` is immutable for the lifetime of
            // `RuntimeMutex`, and unlocks occur in LIFO order.
            unsafe { crate::ffi::mutex_unlock(handle.as_ptr()) };
            return;
        }
        self.fallback_lock.store(false, Ordering::Release);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn lock(&self) -> RuntimeMutexGuard<'_> {
        #[cfg(target_arch = "arm")]
        {
            self.lock_raw();
            RuntimeMutexGuard { mutex: self }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            while self
                .fallback_lock
                .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
            {
                yield_wait();
            }
            RuntimeMutexGuard { mutex: self }
        }
    }

    /// Attempt to acquire the mutex without spinning on `fallback_lock`.
    ///
    /// On ARM with an active `ChibiOS` OS mutex, this fast-rejects with `None`
    /// when `held` is observed `true`; mutual exclusion still rests 100% on
    /// `os_mutex` if two threads race past the advisory load.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn try_lock(&self) -> Option<RuntimeMutexGuard<'_>> {
        #[cfg(target_arch = "arm")]
        {
            if self.os_mutex.is_some() {
                if self.held.load(Ordering::Acquire) {
                    return None;
                }
                self.lock_raw();
                return Some(RuntimeMutexGuard { mutex: self });
            }
        }
        self.fallback_lock
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok()
            .map(|_| RuntimeMutexGuard { mutex: self })
    }
}

#[cfg(all(test, not(target_arch = "arm")))]
pub(super) mod test_mutex_hooks {
    use core::cell::Cell;
    use core::ffi::c_void;
    use core::ptr::NonNull;

    type CreateFn = unsafe fn() -> *mut c_void;
    type FreeFn = unsafe fn(*mut c_void);

    std::thread_local! {
        static HOOKS: Cell<Option<(CreateFn, FreeFn)>> = const { Cell::new(None) };
    }

    pub(in crate::runtime) fn create() -> (Option<NonNull<c_void>>, Option<FreeFn>) {
        HOOKS.with(|cell| match cell.get() {
            Some((create_fn, free_fn)) => {
                // SAFETY: caller installed a paired `create_fn`/`free_fn` via `install`.
                let ptr = NonNull::new(unsafe { create_fn() });
                (ptr, ptr.map(|_| free_fn))
            }
            None => (None, None),
        })
    }
}
