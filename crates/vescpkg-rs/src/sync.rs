//! RAII wrappers for firmware-owned synchronization primitives.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::units::TickDuration;

/// A zero-cost atomic boolean flag with fixed acquire/release orderings.
///
/// Wraps [`AtomicBool`] for common VESC signaling, readiness, and single-owner
/// claim patterns without requiring callers to pick raw memory orderings.
///
/// - [`Self::is_set`] loads with `Ordering::Acquire`.
/// - [`Self::set`] and [`Self::clear`] store with `Ordering::Release`.
/// - [`Self::swap`] uses `Ordering::AcqRel`.
/// - [`Self::try_claim`] transitions `false` to `true` using
///   `Ordering::Acquire` on success and `Ordering::Relaxed` on failure.
///
/// ```
/// use vescpkg_rs::AtomicFlag;
///
/// const READY: AtomicFlag = AtomicFlag::new(false);
/// fn requires_send_sync<T: Send + Sync>() {}
/// requires_send_sync::<AtomicFlag>();
///
/// assert!(!READY.is_set());
/// ```
#[derive(Default)]
#[repr(transparent)]
pub struct AtomicFlag(AtomicBool);

impl AtomicFlag {
    /// Construct a new flag initialized to `value`.
    #[must_use]
    pub const fn new(value: bool) -> Self {
        Self(AtomicBool::new(value))
    }

    /// Return whether the flag is currently set (`Ordering::Acquire`).
    #[must_use]
    pub fn is_set(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }

    /// Set the flag to `true` (`Ordering::Release`).
    pub fn set(&self) {
        self.0.store(true, Ordering::Release);
    }

    /// Clear the flag to `false` (`Ordering::Release`).
    pub fn clear(&self) {
        self.0.store(false, Ordering::Release);
    }

    /// Replace the flag with `value` and return its previous state (`Ordering::AcqRel`).
    #[must_use]
    pub fn swap(&self, value: bool) -> bool {
        self.0.swap(value, Ordering::AcqRel)
    }

    /// Atomically transition the flag from `false` to `true`.
    ///
    /// Returns `true` if this call claimed the flag, or `false` if it was
    /// already set. Uses `Ordering::Acquire` on success and `Ordering::Relaxed`
    /// on failure.
    #[must_use]
    pub fn try_claim(&self) -> bool {
        self.0
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_ok()
    }
}

impl core::fmt::Debug for AtomicFlag {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_tuple("AtomicFlag")
            .field(&self.is_set())
            .finish()
    }
}

/// A zero-cost 32-bit atomic lease bitmask with fixed acquire/release orderings.
///
/// Wraps [`AtomicU32`] for claiming and releasing disjoint sets of resource bits
/// (such as leased GPIO pins) without requiring callers to manage raw CAS loops
/// or memory orderings.
///
/// - [`Self::bits`] loads with `Ordering::Acquire`.
/// - [`Self::try_claim`] claims all bits in `mask` atomically if none are set,
///   using `Ordering::Acquire` on success and `Ordering::Relaxed` on failure.
/// - [`Self::release`] clears `mask` with `Ordering::Release`.
/// - [`Self::clear`] stores `0` with `Ordering::Release`.
///
/// ```
/// use vescpkg_rs::AtomicBitmask;
///
/// const LEASES: AtomicBitmask = AtomicBitmask::new(0);
/// fn requires_send_sync<T: Send + Sync>() {}
/// requires_send_sync::<AtomicBitmask>();
///
/// assert_eq!(LEASES.bits(), 0);
/// ```
#[derive(Default)]
#[repr(transparent)]
pub struct AtomicBitmask(AtomicU32);

impl AtomicBitmask {
    /// Construct a new bitmask initialized to `bits`.
    #[must_use]
    pub const fn new(bits: u32) -> Self {
        Self(AtomicU32::new(bits))
    }

    /// Return the current bitmask value (`Ordering::Acquire`).
    #[must_use]
    pub fn bits(&self) -> u32 {
        self.0.load(Ordering::Acquire)
    }

    /// Atomically set every bit in `mask` if none of them are currently set.
    ///
    /// Returns `false` if `mask == 0` or if any bit in `mask` is already set.
    /// Uses `Ordering::Acquire` on success and `Ordering::Relaxed` on failure.
    #[must_use]
    pub fn try_claim(&self, mask: u32) -> bool {
        if mask == 0 {
            return false;
        }
        let mut current = self.0.load(Ordering::Acquire);
        loop {
            if current & mask != 0 {
                return false;
            }
            match self.0.compare_exchange_weak(
                current,
                current | mask,
                Ordering::Acquire,
                Ordering::Relaxed,
            ) {
                Ok(_) => return true,
                Err(actual) => current = actual,
            }
        }
    }

    /// Clear every bit in `mask` (`Ordering::Release`).
    ///
    /// Clearing unset bits is a harmless no-op. When `mask == 0`, this returns
    /// immediately without issuing an atomic read-modify-write.
    pub fn release(&self, mask: u32) {
        if mask != 0 {
            self.0.fetch_and(!mask, Ordering::Release);
        }
    }

    /// Clear all bits to `0` (`Ordering::Release`).
    pub fn clear(&self) {
        self.0.store(0, Ordering::Release);
    }
}

impl core::fmt::Debug for AtomicBitmask {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_tuple("AtomicBitmask")
            .field(&format_args!("{:#x}", self.bits()))
            .finish()
    }
}

/// Outcome of a bounded firmware semaphore wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemaphoreWaitOutcome {
    /// The semaphore was signaled before the timeout elapsed.
    Signaled,
    /// The timeout elapsed before the semaphore was signaled.
    TimedOut,
}

impl SemaphoreWaitOutcome {
    /// Return whether the wait acquired a signal.
    #[must_use]
    pub const fn is_signaled(self) -> bool {
        match self {
            Self::Signaled => true,
            Self::TimedOut => false,
        }
    }

    /// Return whether the wait elapsed without acquiring a signal.
    #[must_use]
    pub const fn is_timed_out(self) -> bool {
        match self {
            Self::Signaled => false,
            Self::TimedOut => true,
        }
    }
}

/// Owned `ChibiOS` mutex handle freed on drop.
struct RawFirmwareMutex(NonNull<c_void>);

impl Drop for RawFirmwareMutex {
    fn drop(&mut self) {
        // SAFETY: `self.0` was allocated by `mutex_create`, is no longer
        // locked (every `with_lock` scope exits before `FirmwareMutex` can
        // drop or consumed), and is freed exactly once here.
        unsafe { crate::ffi::free(self.0.as_ptr()) };
    }
}

/// An owned, closure-scoped firmware mutex protecting a value `T`.
///
/// The underlying `ChibiOS` mutex handle is allocated from the VESC package heap
/// and freed automatically on drop. Locking is strictly closure-scoped via
/// [`Self::with_lock`] so safe code cannot `mem::forget` a lock guard (leaving
/// a freed mutex linked on `ChibiOS`'s `mtxlist`) or unlock two mutexes out of
/// `ChibiOS`'s required LIFO order.
///
/// Re-entering [`Self::with_lock`] on the same `FirmwareMutex` from the thread
/// that already holds it is unsupported and deadlocks (`ChibiOS` mutexes are
/// non-recursive).
///
/// ```
/// use vescpkg_rs::FirmwareMutex;
/// fn requires_send_sync<T: Send + Sync>() {}
/// requires_send_sync::<FirmwareMutex<u32>>();
/// ```
pub struct FirmwareMutex<T> {
    data: UnsafeCell<T>,
    locked: AtomicFlag,
    handle: RawFirmwareMutex,
}

// SAFETY: moving `FirmwareMutex<T>` to another thread transfers exclusive
// ownership of `T` (which requires `T: Send`) and the unlocked ChibiOS
// heap-allocated `mutex_t*` handle (no `with_lock` borrow can exist while
// moving `self`).
unsafe impl<T: Send> Send for FirmwareMutex<T> {}

// SAFETY: `&FirmwareMutex<T>` only grants `&mut T` to one thread at a time
// inside `with_lock`, serialized by `vesc_mutex_lock`/`vesc_mutex_unlock` on
// firmware and by the atomic `locked` guard on host mocks. Transferring
// exclusive access to `T` across threads requires `T: Send`.
unsafe impl<T: Send> Sync for FirmwareMutex<T> {}

impl<T> FirmwareMutex<T> {
    /// Create a firmware mutex wrapping `value`, returning `None` when firmware
    /// mutex support is unavailable or heap allocation fails.
    #[must_use]
    pub fn try_new(value: T) -> Option<Self> {
        // SAFETY: `mutex_create` takes no pointers and allocates a fresh
        // firmware mutex handle (or returns null on failure).
        let handle = NonNull::new(unsafe { crate::ffi::mutex_create() }?)?;
        Some(Self {
            data: UnsafeCell::new(value),
            locked: AtomicFlag::new(false),
            handle: RawFirmwareMutex(handle),
        })
    }

    /// Lock this mutex for the duration of `f` and provide exclusive access to
    /// the protected value.
    ///
    /// Unlocks reliably on scope exit (including unwind on host) so `ChibiOS`
    /// mutexes are always released in strict LIFO order before the mutex can
    /// be dropped.
    ///
    /// # Non-reentrancy
    ///
    /// `ChibiOS` mutexes are non-recursive. Calling `with_lock` again on the same
    /// `FirmwareMutex` from inside `f` on the same thread will deadlock.
    pub fn with_lock<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        struct UnlockGuard<'a> {
            handle: &'a RawFirmwareMutex,
            locked: &'a AtomicFlag,
        }

        impl Drop for UnlockGuard<'_> {
            fn drop(&mut self) {
                self.locked.clear();
                // SAFETY: `self.handle.0` is a live firmware mutex locked when
                // this guard was created.
                unsafe { crate::ffi::mutex_unlock(self.handle.0.as_ptr()) };
            }
        }

        // SAFETY: `self.handle.0` is a live firmware mutex owned by `self`.
        unsafe { crate::ffi::mutex_lock(self.handle.0.as_ptr()) };
        while !self.locked.try_claim() {
            core::hint::spin_loop();
        }
        let guard = UnlockGuard {
            handle: &self.handle,
            locked: &self.locked,
        };
        // SAFETY: `self.handle` (ChibiOS mutex) and `self.locked` (atomic
        // mutual-exclusion guard) ensure exclusive access to `self.data`, and
        // the `&mut T` borrow ends when `f` returns before `guard` unlocks.
        let result = f(unsafe { &mut *self.data.get() });
        drop(guard);
        result
    }

    /// Return a mutable reference to the protected value without locking.
    ///
    /// Because this requires `&mut self`, Rust's borrow checker statically
    /// guarantees no other thread holds a reference to the mutex.
    #[must_use]
    pub fn get_mut(&mut self) -> &mut T {
        self.data.get_mut()
    }

    /// Consume this mutex, freeing its firmware mutex handle and returning the
    /// protected value.
    #[must_use]
    pub fn into_inner(self) -> T {
        // `self.handle` drops at scope exit, freeing the firmware mutex handle.
        self.data.into_inner()
    }
}

/// An owned firmware binary semaphore allocated from the VESC package heap.
///
/// `ChibiOS` `binary_semaphore_t` (`vesc_sem_*`) is designed for cross-thread
/// wait and signal synchronization, so `FirmwareSemaphore` is `Send + Sync`.
///
/// ```
/// use vescpkg_rs::FirmwareSemaphore;
/// fn requires_send_sync<T: Send + Sync>() {}
/// requires_send_sync::<FirmwareSemaphore>();
/// ```
pub struct FirmwareSemaphore {
    handle: NonNull<c_void>,
}

// SAFETY: `vesc_sem_create` allocates a ChibiOS `binary_semaphore_t` on the
// firmware heap for cross-thread synchronization; transferring ownership of the
// handle across threads does not alias or invalidate firmware state.
unsafe impl Send for FirmwareSemaphore {}

// SAFETY: ChibiOS binary semaphore wait/signal/reset operations are thread-safe
// by kernel contract, and `Drop` requires exclusive ownership (`&mut self`)
// after all shared borrows end.
unsafe impl Sync for FirmwareSemaphore {}

impl FirmwareSemaphore {
    /// Create a firmware semaphore, returning `None` when unavailable or allocation fails.
    #[must_use]
    pub fn new() -> Option<Self> {
        // SAFETY: `sem_create` takes no pointers and allocates a fresh
        // firmware semaphore handle (or returns null on failure).
        NonNull::new(unsafe { crate::ffi::sem_create() }?).map(|handle| Self { handle })
    }

    /// Block until the semaphore is signaled.
    pub fn wait(&self) {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        unsafe { crate::ffi::sem_wait(self.handle.as_ptr()) };
    }

    /// Wait for at most `timeout` system ticks and report the outcome.
    #[must_use]
    pub fn wait_timeout(&self, timeout: TickDuration) -> SemaphoreWaitOutcome {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        semaphore_wait_outcome(unsafe {
            crate::ffi::sem_wait_to(self.handle.as_ptr(), timeout.as_ticks())
        })
    }

    /// Signal the semaphore.
    pub fn signal(&self) {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        unsafe { crate::ffi::sem_signal(self.handle.as_ptr()) };
    }

    /// Reset the semaphore to its unsignaled state.
    pub fn reset(&self) {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        unsafe { crate::ffi::sem_reset(self.handle.as_ptr()) };
    }
}

fn semaphore_wait_outcome(signaled: bool) -> SemaphoreWaitOutcome {
    if signaled {
        SemaphoreWaitOutcome::Signaled
    } else {
        SemaphoreWaitOutcome::TimedOut
    }
}

impl Drop for FirmwareSemaphore {
    fn drop(&mut self) {
        // SAFETY: `self.handle` was allocated by `sem_create` and is
        // freed exactly once here.
        unsafe { crate::ffi::free(self.handle.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    use core::mem::{align_of, size_of};
    use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
    use std::format;
    use std::sync::{Arc, Barrier};
    use std::thread;
    use std::vec::Vec;

    use super::{AtomicBitmask, AtomicFlag};

    #[test]
    fn atomic_flag_layout_default_debug_and_transitions() {
        assert_eq!(size_of::<AtomicFlag>(), size_of::<AtomicBool>());
        assert_eq!(align_of::<AtomicFlag>(), align_of::<AtomicBool>());

        let flag = AtomicFlag::default();
        assert!(!flag.is_set());
        assert_eq!(format!("{flag:?}"), "AtomicFlag(false)");

        flag.set();
        assert!(flag.is_set());
        assert_eq!(format!("{flag:?}"), "AtomicFlag(true)");

        assert!(!flag.try_claim());
        assert!(flag.is_set());

        flag.clear();
        assert!(!flag.is_set());

        assert!(flag.try_claim());
        assert!(!flag.try_claim());
        assert!(flag.is_set());

        assert!(flag.swap(false));
        assert!(!flag.is_set());
        assert!(!flag.swap(true));
        assert!(flag.is_set());
        assert!(flag.swap(true));

        let initialized = AtomicFlag::new(true);
        assert!(initialized.is_set());
    }

    #[test]
    fn atomic_flag_try_claim_allows_one_winner_per_round() {
        const THREADS: usize = 8;
        const ROUNDS: usize = 200;

        let flag = Arc::new(AtomicFlag::new(false));
        let start = Arc::new(Barrier::new(THREADS));
        let end = Arc::new(Barrier::new(THREADS));
        let winners = Arc::new(AtomicUsize::new(0));

        let handles: Vec<_> = (0..THREADS)
            .map(|_| {
                let flag = Arc::clone(&flag);
                let start = Arc::clone(&start);
                let end = Arc::clone(&end);
                let winners = Arc::clone(&winners);
                thread::spawn(move || {
                    for _ in 0..ROUNDS {
                        start.wait();
                        let won = flag.try_claim();
                        if won {
                            winners.fetch_add(1, Ordering::Relaxed);
                        }
                        end.wait();
                        if won {
                            flag.clear();
                        }
                    }
                })
            })
            .collect();

        for handle in handles {
            handle.join().expect("contention thread finished");
        }

        assert_eq!(winners.load(Ordering::Relaxed), ROUNDS);
        assert!(!flag.is_set());
    }

    #[test]
    fn atomic_flag_set_and_clear_synchronize_relaxed_payload() {
        let ready = Arc::new(AtomicFlag::new(false));
        let payload = Arc::new(AtomicU32::new(0));

        let ready_tx = Arc::clone(&ready);
        let payload_tx = Arc::clone(&payload);
        let producer = thread::spawn(move || {
            payload_tx.store(0x5eed_c0de, Ordering::Relaxed);
            ready_tx.set();
        });

        while !ready.is_set() {
            core::hint::spin_loop();
        }
        assert_eq!(payload.load(Ordering::Relaxed), 0x5eed_c0de);
        producer.join().expect("producer finished");
    }

    #[test]
    fn atomic_bitmask_layout_default_debug_and_edge_cases() {
        assert_eq!(size_of::<AtomicBitmask>(), size_of::<AtomicU32>());
        assert_eq!(align_of::<AtomicBitmask>(), align_of::<AtomicU32>());

        let mask = AtomicBitmask::default();
        assert_eq!(mask.bits(), 0);
        assert_eq!(format!("{mask:?}"), "AtomicBitmask(0x0)");

        assert!(!mask.try_claim(0));
        assert_eq!(mask.bits(), 0);

        let seeded = AtomicBitmask::new(0b0101);
        assert_eq!(seeded.bits(), 0b0101);
        assert_eq!(format!("{seeded:?}"), "AtomicBitmask(0x5)");

        assert!(seeded.try_claim(0b0010));
        assert_eq!(seeded.bits(), 0b0111);

        // Overlapping claim must fail atomically without setting bit 3.
        assert!(!seeded.try_claim(0b1100));
        assert_eq!(seeded.bits(), 0b0111);

        seeded.release(0);
        assert_eq!(seeded.bits(), 0b0111);

        seeded.release(0b0010);
        assert_eq!(seeded.bits(), 0b0101);

        seeded.release(0b1000);
        assert_eq!(seeded.bits(), 0b0101);

        seeded.clear();
        assert_eq!(seeded.bits(), 0);

        assert!(seeded.try_claim(u32::MAX));
        assert_eq!(seeded.bits(), u32::MAX);
        assert!(!seeded.try_claim(1));
        seeded.release(u32::MAX);
        assert_eq!(seeded.bits(), 0);
    }

    #[test]
    fn atomic_bitmask_try_claim_preserves_exclusivity_under_contention() {
        const THREADS: usize = 8;
        const ROUNDS: usize = 200;

        let mask = Arc::new(AtomicBitmask::new(0));
        let start = Arc::new(Barrier::new(THREADS));
        let mid = Arc::new(Barrier::new(THREADS));
        let checked = Arc::new(Barrier::new(THREADS));
        let end = Arc::new(Barrier::new(THREADS));
        let single_bit_winners = Arc::new(AtomicUsize::new(0));
        let disjoint_winners = Arc::new(AtomicUsize::new(0));

        let handles: Vec<_> = (0..THREADS)
            .map(|id| {
                let mask = Arc::clone(&mask);
                let start = Arc::clone(&start);
                let mid = Arc::clone(&mid);
                let checked = Arc::clone(&checked);
                let end = Arc::clone(&end);
                let single_bit_winners = Arc::clone(&single_bit_winners);
                let disjoint_winners = Arc::clone(&disjoint_winners);
                let own_bit = 1_u32 << id;
                thread::spawn(move || {
                    for _ in 0..ROUNDS {
                        // Phase 1: all threads contend on the same bit.
                        start.wait();
                        let won_shared = mask.try_claim(1);
                        if won_shared {
                            single_bit_winners.fetch_add(1, Ordering::Relaxed);
                        }
                        mid.wait();
                        if won_shared {
                            mask.release(1);
                        }
                        end.wait();
                        assert_eq!(mask.bits(), 0);

                        // Phase 2: all threads claim disjoint bits concurrently.
                        start.wait();
                        assert!(mask.try_claim(own_bit));
                        disjoint_winners.fetch_add(1, Ordering::Relaxed);
                        mid.wait();
                        assert_eq!(mask.bits(), (1_u32 << THREADS) - 1);
                        checked.wait();
                        mask.release(own_bit);
                        end.wait();
                        assert_eq!(mask.bits(), 0);
                    }
                })
            })
            .collect();

        for handle in handles {
            handle.join().expect("bitmask contention thread finished");
        }

        assert_eq!(single_bit_winners.load(Ordering::Relaxed), ROUNDS);
        assert_eq!(disjoint_winners.load(Ordering::Relaxed), THREADS * ROUNDS);
        assert_eq!(mask.bits(), 0);
    }

    #[test]
    fn atomic_bitmask_try_claim_rejects_overlapping_multi_bit_masks() {
        const ROUNDS: usize = 200;

        let mask = Arc::new(AtomicBitmask::new(0));
        let start = Arc::new(Barrier::new(3));
        let mid = Arc::new(Barrier::new(3));
        let end = Arc::new(Barrier::new(3));
        let active_bits_masks = [0b0011_u32, 0b0110_u32, 0b1100_u32];

        let handles: Vec<_> = active_bits_masks
            .into_iter()
            .map(|claim_mask| {
                let mask = Arc::clone(&mask);
                let start = Arc::clone(&start);
                let mid = Arc::clone(&mid);
                let end = Arc::clone(&end);
                thread::spawn(move || {
                    for _ in 0..ROUNDS {
                        start.wait();
                        let won = mask.try_claim(claim_mask);
                        mid.wait();
                        if won {
                            assert_eq!(mask.bits() & claim_mask, claim_mask);
                            mask.release(claim_mask);
                        }
                        end.wait();
                        assert_eq!(mask.bits(), 0);
                    }
                })
            })
            .collect();

        for handle in handles {
            handle
                .join()
                .expect("overlapping bitmask contention thread finished");
        }
        assert_eq!(mask.bits(), 0);
    }
}
