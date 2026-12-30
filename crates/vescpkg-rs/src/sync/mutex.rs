//! Token-gated mutual exclusion backed by [`RuntimeMutex`].

use core::cell::UnsafeCell;

use crate::firmware::FirmwareEffects;
use crate::runtime::mutex::RuntimeMutex;

mod sealed {
    pub trait Sealed {}
}

/// Sealed capability token proving the caller may enter a
/// [`PackageMutex::with_lock`] critical section without performing slow I/O.
///
/// Because [`PackageMutex::with_lock`] takes `&mut impl LockToken`, Rust's
/// exclusive borrow rules statically prevent:
/// - Calling slow blocking I/O on [`FirmwareEffects`] (such as `eeprom`,
///   `nvm`, or `settings`) while a mutex is held, and
/// - Nesting a second [`PackageMutex::with_lock`] call inside the closure.
pub trait LockToken: sealed::Sealed {}

/// Zero-sized non-copyable token permitting [`PackageMutex::with_lock`] without
/// granting access to slow blocking firmware I/O.
///
/// Production package code cannot construct or retain this value; runtime
/// callbacks lend `&mut NoSlowIo` only for non-blocking critical sections.
pub struct NoSlowIo {
    _private: (),
}

impl NoSlowIo {
    /// Create a token for crate-internal callback entrypoints.
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Create a token for unit and integration tests.
    #[cfg(any(test, feature = "test-support"))]
    #[must_use]
    pub const fn new_for_test() -> Self {
        Self { _private: () }
    }
}

impl sealed::Sealed for NoSlowIo {}
impl LockToken for NoSlowIo {}

impl sealed::Sealed for FirmwareEffects {}
impl LockToken for FirmwareEffects {}

/// A mutual exclusion primitive backed by the VESC runtime mutex.
///
/// On ARM firmware this uses a priority-inheriting `ChibiOS` mutex via
/// `VESC_IF->mutex_create` (falling back to an atomic spin-sleep if unavailable
/// or OOM). On host builds it uses an atomic spinlock for real cross-thread
/// mutual exclusion.
///
/// Callers must pass `&mut impl LockToken` to [`Self::with_lock`], statically
/// preventing both slow blocking I/O (`FirmwareEffects::eeprom`, `nvm`,
/// `settings`) and nested `PackageMutex::with_lock` calls inside the closure.
pub struct PackageMutex<T> {
    lock: RuntimeMutex,
    data: UnsafeCell<T>,
}

// SAFETY: `PackageMutex` owns `T` and only transfers `&mut T` across threads
// while holding `self.lock`, matching `std::sync::Mutex`'s `Send` contract.
unsafe impl<T: Send> Send for PackageMutex<T> {}

// SAFETY: `self.lock` serializes all access to `self.data` so at most one
// thread at a time can obtain `&mut T`; `T: Send` therefore suffices.
unsafe impl<T: Send> Sync for PackageMutex<T> {}

impl<T> PackageMutex<T> {
    /// Wrap `value` in a new unlocked mutex.
    ///
    /// Infallible: on ARM firmware this creates a `ChibiOS` mutex and falls
    /// back to an atomic spin-sleep if allocation fails.
    #[must_use]
    pub fn new(value: T) -> Self {
        #[cfg(any(test, target_arch = "arm"))]
        let lock = RuntimeMutex::new();
        #[cfg(not(any(test, target_arch = "arm")))]
        let lock = RuntimeMutex::new_const();
        Self {
            lock,
            data: UnsafeCell::new(value),
        }
    }

    /// Initialize a new unlocked mutex directly in place without staging `T` on the stack.
    ///
    /// Requires `T: Unpin` because [`Self::with_lock`] hands out unpinned
    /// `&mut T`:
    ///
    /// ```compile_fail
    /// use core::marker::PhantomPinned;
    /// use vescpkg_rs::sync::PackageMutex;
    ///
    /// struct NotUnpin(PhantomPinned);
    ///
    /// let _ = PackageMutex::<NotUnpin>::init_in_place(NotUnpin(PhantomPinned));
    /// ```
    #[cfg(feature = "in-place-init")]
    #[must_use]
    pub fn init_in_place<I>(init: I) -> impl pin_init::Init<Self, core::convert::Infallible>
    where
        T: Unpin,
        I: pin_init::Init<T, core::convert::Infallible>,
    {
        pin_init::init_from_closure(move |mut slot: pin_init::PinUninit<'_, Self>| {
            let ptr = slot.get_mut().as_mut_ptr();
            // SAFETY: `ptr` points to exclusively owned uninitialized `PackageMutex<T>`.
            // Initialize `data` before creating the OS mutex so an unwinding
            // initializer on host cannot leak a freshly allocated `RuntimeMutex`.
            unsafe {
                let data_slot = pin_init::PinUninit::new(
                    &mut *(&raw mut (*ptr).data).cast::<core::mem::MaybeUninit<T>>(),
                );
                let _ = init.__init(data_slot);
                #[cfg(any(test, target_arch = "arm"))]
                let lock = RuntimeMutex::new();
                #[cfg(not(any(test, target_arch = "arm")))]
                let lock = RuntimeMutex::new_const();
                (&raw mut (*ptr).lock).write(lock);
                Ok(slot.init_ok())
            }
        })
    }

    /// Lock the mutex, run `f` with exclusive access to the inner value, and
    /// release the lock before returning.
    ///
    /// Taking `&mut impl LockToken` statically prevents both slow blocking I/O
    /// (`FirmwareEffects::eeprom`, `nvm`, `settings`) and nesting a second
    /// `PackageMutex::with_lock` call inside `f`.
    pub fn with_lock<R>(&self, _token: &mut impl LockToken, f: impl FnOnce(&mut T) -> R) -> R {
        let _guard = self.lock.lock();
        // SAFETY: `_guard` holds exclusive access via `self.lock`, and the
        // exclusive `&mut impl LockToken` borrow prevents re-entering
        // `with_lock` on the same token inside `f`.
        f(unsafe { &mut *self.data.get() })
    }

    /// Attempt to lock the mutex without spinning on the fallback flag, running
    /// `f` with exclusive access when acquired.
    ///
    /// Returns `None` if the mutex is currently held. On ARM with an active
    /// `ChibiOS` OS mutex, this fast-rejects when the mutex is observed as held
    /// while mutual exclusion remains guaranteed by the underlying mutex.
    pub fn try_with_lock<R>(
        &self,
        _token: &mut impl LockToken,
        f: impl FnOnce(&mut T) -> R,
    ) -> Option<R> {
        let _guard = self.lock.try_lock()?;
        // SAFETY: `_guard` holds exclusive access via `self.lock`, and the
        // exclusive `&mut impl LockToken` borrow prevents re-entering
        // `with_lock` or `try_with_lock` on the same token inside `f`.
        Some(f(unsafe { &mut *self.data.get() }))
    }

    /// Return a mutable reference to the inner value without locking.
    ///
    /// Safe because exclusive ownership (`&mut self`) guarantees no other thread
    /// can access the mutex concurrently.
    #[must_use]
    pub fn get_mut(&mut self) -> &mut T {
        self.data.get_mut()
    }

    /// Consume the mutex and return the wrapped value.
    #[must_use]
    pub fn into_inner(self) -> T {
        self.data.into_inner()
    }
}

impl<T: Default> Default for PackageMutex<T> {
    fn default() -> Self {
        Self::new(T::default())
    }
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;
    use core::mem::size_of;
    use std::sync::{Arc, Barrier};
    use std::thread;
    use std::vec::Vec;

    use crate::firmware::FirmwareEffects;

    use super::{LockToken, NoSlowIo, PackageMutex};

    fn assert_send_sync<T: Send + Sync>() {}
    fn assert_lock_token<T: LockToken>() {}

    #[test]
    fn no_slow_io_is_zero_sized_and_tokens_are_sealed() {
        assert_eq!(size_of::<NoSlowIo>(), 0);
        assert_lock_token::<NoSlowIo>();
        assert_lock_token::<FirmwareEffects>();

        let mut internal = NoSlowIo::new();
        let mut for_test = NoSlowIo::new_for_test();
        let mutex = PackageMutex::new(1_u32);
        assert_eq!(mutex.with_lock(&mut internal, |v| *v), 1);
        assert_eq!(mutex.with_lock(&mut for_test, |v| *v), 1);
    }

    #[test]
    fn send_and_sync_bounds_follow_t_send() {
        assert_send_sync::<PackageMutex<u32>>();
        assert_send_sync::<PackageMutex<Cell<u32>>>();
    }

    #[test]
    fn single_thread_with_lock_default_get_mut_and_into_inner() {
        let mut token = NoSlowIo::new_for_test();
        let mut mutex = PackageMutex::<u32>::default();

        assert_eq!(mutex.with_lock(&mut token, |v| *v), 0);
        let previous = mutex.with_lock(&mut token, |v| {
            let prev = *v;
            *v = 42;
            prev
        });
        assert_eq!(previous, 0);
        assert_eq!(*mutex.get_mut(), 42);

        *mutex.get_mut() = 99;
        assert_eq!(mutex.with_lock(&mut token, |v| *v), 99);
        assert_eq!(mutex.into_inner(), 99);
    }

    #[test]
    fn try_with_lock_returns_none_when_contended_and_runs_when_free() {
        let mutex = Arc::new(PackageMutex::new(10_u32));
        let mut token = NoSlowIo::new_for_test();
        assert_eq!(
            mutex.try_with_lock(&mut token, |v| {
                *v += 5;
                *v
            }),
            Some(15)
        );

        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let holder_mutex = Arc::clone(&mutex);
        let holder_entered = Arc::clone(&entered);
        let holder_release = Arc::clone(&release);
        let holder = thread::spawn(move || {
            let mut holder_token = NoSlowIo::new_for_test();
            holder_mutex.with_lock(&mut holder_token, |v| {
                *v += 1;
                holder_entered.wait();
                holder_release.wait();
            });
        });

        entered.wait();
        assert_eq!(mutex.try_with_lock(&mut token, |v| *v), None);
        release.wait();
        holder.join().expect("holder thread finished");

        assert_eq!(mutex.try_with_lock(&mut token, |v| *v), Some(16));
    }

    #[test]
    fn firmware_effects_satisfies_lock_token() {
        let mutex = PackageMutex::new(10_u32);
        let mut effects = FirmwareEffects::new();
        let updated = mutex.with_lock(&mut effects, |v| {
            *v += 5;
            *v
        });
        assert_eq!(updated, 15);
        assert_eq!(mutex.into_inner(), 15);
    }

    #[test]
    fn multi_thread_contention_preserves_invariants() {
        #[derive(Default)]
        struct Pair {
            left: usize,
            right: usize,
        }

        const THREADS: usize = 8;
        const ITERATIONS: usize = 500;

        let mutex = Arc::new(PackageMutex::new(Pair::default()));
        let barrier = Arc::new(Barrier::new(THREADS));

        let handles: Vec<_> = (0..THREADS)
            .map(|_| {
                let mutex = Arc::clone(&mutex);
                let barrier = Arc::clone(&barrier);
                thread::spawn(move || {
                    let mut token = NoSlowIo::new_for_test();
                    barrier.wait();
                    for _ in 0..ITERATIONS {
                        mutex.with_lock(&mut token, |pair| {
                            let next = pair.left + 1;
                            assert_eq!(pair.left, pair.right);
                            pair.left = next;
                            core::hint::spin_loop();
                            pair.right = next;
                        });
                    }
                })
            })
            .collect();

        for handle in handles {
            handle.join().expect("contention thread finished");
        }

        let mut token = NoSlowIo::new_for_test();
        let (left, right) = mutex.with_lock(&mut token, |pair| (pair.left, pair.right));
        assert_eq!(left, THREADS * ITERATIONS);
        assert_eq!(right, THREADS * ITERATIONS);
    }
}
