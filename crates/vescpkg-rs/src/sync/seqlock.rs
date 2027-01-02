//! Allocation-free single-writer, multi-reader sequence lock.

use core::marker::PhantomData;
use core::mem::MaybeUninit;
use core::sync::atomic::{
    AtomicI8, AtomicI16, AtomicI32, AtomicIsize, AtomicU8, AtomicU16, AtomicU32, AtomicUsize,
    Ordering, fence,
};

use super::AtomicFlag;
use crate::pin_init;

/// Every attempt to read a stable seqlock snapshot overlapped a write.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReadContended;

/// Safe field-atomic representation for values stored inside a [`Seqlock`].
///
/// Every leaf field is stored in a real Rust atomic (`AtomicU8`, `AtomicU16`,
/// `AtomicU32`, etc.) and read/written with `Ordering::Relaxed` inside the
/// seqlock's Release/Acquire sequence window. Padding bytes are never touched,
/// and torn values on constrained types (such as `bool`, `NonZero*`, or C-like
/// enums) decode to a valid fallback value that `Seqlock` discards when
/// `seq1 != seq2`.
pub trait SeqlockField: Copy {
    /// Atomic backing storage for this value.
    type Storage: Send + Sync;

    /// Construct freshly initialized atomic storage from `initial`.
    fn new_storage(initial: &Self) -> Self::Storage;

    /// Store every leaf field into `storage` with `Ordering::Relaxed`.
    fn store_relaxed(storage: &Self::Storage, value: &Self);

    /// Load every leaf field from `storage` with `Ordering::Relaxed`.
    fn load_relaxed(storage: &Self::Storage) -> Self;

    /// Load every leaf field from `storage` directly into `slot` with
    /// `Ordering::Relaxed`.
    ///
    /// Large array-backed types can override this to avoid staging an
    /// intermediate copy on the stack.
    #[inline]
    fn load_relaxed_into<'a>(
        storage: &Self::Storage,
        slot: pin_init::PinUninit<'a, Self>,
    ) -> pin_init::InitOk<'a, Self> {
        slot.init_with_value(Self::load_relaxed(storage))
    }
}

/// Monotonic version token paired with a [`Seqlock<T, Tag>`].
///
/// Parameterized by the lock's zero-sized `Tag` so versions from one
/// seqlock cannot be compared against or passed to a differently tagged
/// seqlock at compile time.
#[repr(transparent)]
pub struct SeqlockVersion<Tag = ()>(u32, PhantomData<fn() -> Tag>);

impl<Tag> Clone for SeqlockVersion<Tag> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<Tag> Copy for SeqlockVersion<Tag> {}

impl<Tag> PartialEq for SeqlockVersion<Tag> {
    fn eq(&self, other: &Self) -> bool {
        self.0 == other.0
    }
}

impl<Tag> Eq for SeqlockVersion<Tag> {}

impl<Tag> Default for SeqlockVersion<Tag> {
    fn default() -> Self {
        Self(0, PhantomData)
    }
}

impl<Tag> core::fmt::Debug for SeqlockVersion<Tag> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_tuple("SeqlockVersion").field(&self.0).finish()
    }
}

// SAFETY: `#[repr(transparent)]` over `u32`; all-zero bytes initialize
// `SeqlockVersion(0, PhantomData)`.
unsafe impl<Tag> pin_init::ZeroInit for SeqlockVersion<Tag> {}

impl<Tag> SeqlockVersion<Tag> {
    /// Version of a newly zero-initialized seqlock.
    pub const INITIAL: Self = Self(0, PhantomData);

    /// Odd sequence value that cannot match a committed snapshot.
    pub const UNINITIALIZED: Self = Self(1, PhantomData);

    /// Whether this token names a committed, even snapshot.
    #[must_use]
    pub const fn is_committed(self) -> bool {
        self.0 & 1 == 0
    }

    /// Return the underlying sequence number.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }
}

impl<Tag> SeqlockField for SeqlockVersion<Tag> {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        AtomicU32::new(initial.0)
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        storage.store(value.0, Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self(storage.load(Ordering::Relaxed), PhantomData)
    }
}

/// Marker trait for [`SeqlockField::Storage`] representations whose all-zero
/// bit pattern is a valid initialized value.
///
/// # Safety
///
/// An all-zero byte pattern of length `core::mem::size_of::<Self>()` must be a
/// valid, initialized instance of `Self`.
pub unsafe trait ZeroableSeqlockStorage: Send + Sync {}

// SAFETY: The unit type has size 0 and is validly initialized by zero bytes.
unsafe impl ZeroableSeqlockStorage for () {}

// SAFETY: An all-zero bit pattern is a valid `AtomicU8` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicU8 {}

// SAFETY: An all-zero bit pattern is a valid `AtomicU16` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicU16 {}

// SAFETY: An all-zero bit pattern is a valid `AtomicU32` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicU32 {}

// SAFETY: An all-zero bit pattern is a valid `AtomicI8` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicI8 {}

// SAFETY: An all-zero bit pattern is a valid `AtomicI16` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicI16 {}

// SAFETY: An all-zero bit pattern is a valid `AtomicI32` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicI32 {}

// SAFETY: An all-zero bit pattern is a valid `AtomicUsize` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicUsize {}

// SAFETY: An all-zero bit pattern is a valid `AtomicIsize` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicIsize {}

// SAFETY: Every element of `[S; N]` is `ZeroableSeqlockStorage`, so an all-zero
// bit pattern validly initializes every element.
unsafe impl<S: ZeroableSeqlockStorage, const N: usize> ZeroableSeqlockStorage for [S; N] {}

// SAFETY: `AtomicU8(0)` represents `None` and `S: ZeroableSeqlockStorage` is
// valid when zero-initialized.
unsafe impl<S: ZeroableSeqlockStorage> ZeroableSeqlockStorage for OptionSeqlockStorage<S> {}

// SAFETY: Both `first` and `second` are `ZeroableSeqlockStorage`, so an
// all-zero bit pattern validly initializes `SeqlockPair<A, B>`.
unsafe impl<A: ZeroableSeqlockStorage, B: ZeroableSeqlockStorage> ZeroableSeqlockStorage
    for SeqlockPair<A, B>
{
}

/// Backing storage used by `impl<T: SeqlockField + Default> SeqlockField for Option<T>`.
pub struct OptionSeqlockStorage<S> {
    pub(crate) is_some: AtomicU8,
    pub(crate) value: S,
}

/// Pair of atomic storage values used to compose derived [`SeqlockField`]
/// structs without emitting extra namespace structs or `unsafe` code.
#[doc(hidden)]
pub struct SeqlockPair<A, B> {
    /// Left child storage.
    pub first: A,
    /// Right child storage.
    pub second: B,
}

/// Maximum number of attempts performed by [`Seqlock::read`].
const MAX_READ_ATTEMPTS: usize = 8;

/// Zero-sized tag type for [`Seqlock`] instances written through shared `&self`
/// references without a [`WriterPerm`] token.
///
/// Intended for stateless callbacks such as `CustomConfig::set_config` and
/// `LbmExtension::call`. Concurrent calls to [`Seqlock::write_shared`] and
/// [`Seqlock::write_ref_shared`] are serialized by the lock's internal 1-byte
/// [`AtomicFlag`].
pub struct SharedWriter;

/// Zero-sized write capability paired with a [`Seqlock`].
///
/// Only constructible via [`Seqlock::new_pair`] (or the `init_in_place*`
/// constructors). It is neither `Copy` nor `Clone`, ensuring a single writer
/// handle is handed out per lock at the type level.
pub struct WriterPerm<Tag = ()>(PhantomData<fn(Tag) -> Tag>);

struct WriteGuard<'a>(&'a AtomicFlag);

impl Drop for WriteGuard<'_> {
    fn drop(&mut self) {
        self.0.clear();
    }
}

struct SeqlockCore {
    seq: AtomicU32,
    writing: AtomicFlag,
}

impl SeqlockCore {
    const fn new_with_seq(initial_seq: u32) -> Self {
        Self {
            seq: AtomicU32::new(initial_seq),
            writing: AtomicFlag::new(false),
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn sequence(&self) -> u32 {
        self.seq.load(Ordering::Acquire)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn begin_publish(&self) -> u32 {
        let seq = self.seq.load(Ordering::Relaxed);
        // If a custom `SeqlockField::store_relaxed` ever unwinds leaving `seq`
        // odd, advancing by `(seq & 1) + 1` ensures the next write still enters
        // on an odd sequence number and restores even parity on completion.
        let odd = seq.wrapping_add(seq & 1).wrapping_add(1);
        // Reserve 1 for an unwritten lock, including after the counter wraps.
        // Readers only use the parity of an in-progress write. The original
        // odd value still determines the next committed generation.
        self.seq.store(odd | 2, Ordering::Relaxed);
        fence(Ordering::Release);
        odd
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn end_publish(&self, odd: u32) -> u32 {
        let next = odd.wrapping_add(1);
        self.seq.store(next, Ordering::Release);
        next
    }

    #[cfg(target_arch = "arm")]
    fn begin_single_write(&self) -> Option<(WriteGuard<'_>, u32)> {
        // Single-writer locks must never yield or spin on ARM so real-time
        // contexts such as `imu_read` remain structurally wait-free. If a
        // duplicate-tag token unexpectedly overlaps this write on ARM, fail
        // closed without touching sequence parity.
        if !self.writing.try_claim() {
            return None;
        }
        let guard = WriteGuard(&self.writing);
        let odd = self.begin_publish();
        Some((guard, odd))
    }

    #[cfg(not(target_arch = "arm"))]
    fn begin_single_write(&self) -> (WriteGuard<'_>, u32) {
        // On host tests, spin so concurrent crossed-token tests preserve every write.
        while !self.writing.try_claim() {
            core::hint::spin_loop();
        }
        let guard = WriteGuard(&self.writing);
        let odd = self.begin_publish();
        (guard, odd)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn claim_shared_write(&self) -> WriteGuard<'_> {
        // Shared writers may preempt each other on single-core Cortex-M4
        // ChibiOS; yielding prevents a busy-wait spinlock deadlock.
        while !self.writing.try_claim() {
            crate::runtime::yield_wait();
        }
        WriteGuard(&self.writing)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn begin_read(&self) -> Option<u32> {
        let seq1 = self.seq.load(Ordering::Acquire);
        (seq1 & 1 == 0).then_some(seq1)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn commit_read(&self, seq1: u32) -> bool {
        fence(Ordering::Acquire);
        self.seq.load(Ordering::Relaxed) == seq1
    }

    #[inline]
    fn write_single(&self, store: impl FnOnce()) -> u32 {
        #[cfg(target_arch = "arm")]
        let Some((_guard, odd)) = self.begin_single_write() else {
            return 1;
        };
        #[cfg(not(target_arch = "arm"))]
        let (_guard, odd) = self.begin_single_write();
        store();
        self.end_publish(odd)
    }

    /// Attempt up to `MAX_READ_ATTEMPTS` consistent reads into `dst` when the
    /// observed even sequence differs from `known_seq`.
    ///
    /// Only `Ok(Some(seq))` proves that `load` initialized `dst` under a stable
    /// even sequence. `Ok(None)` means the cursor is current. Exhausting the
    /// retry budget leaves the caller unable to tell whether it is current.
    ///
    /// # Safety
    ///
    /// `load(storage, dst)` must be safe to call up to `MAX_READ_ATTEMPTS`
    /// times (including overwriting any prior attempt written to `dst`) with
    /// `storage` and `dst` valid for the duration of this call.
    #[cfg_attr(target_arch = "arm", inline(never))]
    unsafe fn read_retry_raw(
        &self,
        known_seq: u32,
        storage: *const (),
        dst: *mut (),
        load: unsafe fn(*const (), *mut ()),
    ) -> Result<Option<u32>, ReadContended> {
        for _ in 0..MAX_READ_ATTEMPTS {
            let seq1 = self.sequence();
            if seq1 == known_seq {
                return Ok(None);
            }
            if seq1 & 1 == 0 {
                // SAFETY: Caller guarantees `load(storage, dst)` is valid to
                // invoke repeatedly with `storage` and `dst` live for this call.
                unsafe { load(storage, dst) };
                if self.commit_read(seq1) {
                    return Ok(Some(seq1));
                }
            }
            core::hint::spin_loop();
        }
        Err(ReadContended)
    }
}

/// Monomorphized `load_relaxed` adapter passed to `SeqlockCore::read*_raw`.
///
/// # Safety
///
/// `storage` must point to a validly initialized `T::Storage` readable for the
/// duration of this call without conflicting mutable references. `dst` must be
/// properly aligned and exclusively writable for `MaybeUninit<T>`.
unsafe fn load_raw<T: SeqlockField>(storage: *const (), dst: *mut ()) {
    // SAFETY: Caller guarantees `storage` points to a live, shared
    // `T::Storage` and `dst` is properly aligned, exclusively writable storage
    // for `MaybeUninit<T>`. `T: Copy` (hence `Unpin`), so pinning imposes no
    // extra obligation and overwriting a previous attempt on retry cannot leak
    // or drop anything. `InitOk<'_, T>` proves `load_relaxed_into` initialized
    // `*dst`.
    unsafe {
        let slot = pin_init::PinUninit::new(&mut *dst.cast::<MaybeUninit<T>>());
        let _ = T::load_relaxed_into(&*storage.cast::<T::Storage>(), slot);
    }
}

/// Exclusive write handle handed to [`Seqlock::with_shared_writer`].
///
/// Holds the lock's internal [`AtomicFlag`] for the duration of the closure so
/// callers can allocate monotonic generation counters or derive dependent fields
/// inside the serialized write critical section before publishing.
pub struct SharedSeqlockWriter<'a, T: SeqlockField> {
    lock: &'a Seqlock<T, SharedWriter>,
    _guard: WriteGuard<'a>,
}

impl<T: SeqlockField> SharedSeqlockWriter<'_, T> {
    /// Publish a new snapshot by reference while holding the shared write guard.
    pub fn write_ref(&mut self, value: &T) {
        let _ = self.lock.publish_snapshot(value);
    }

    pub(super) fn write_ref_seq(&mut self, value: &T) -> u32 {
        self.lock.publish_snapshot(value)
    }
}

/// An allocation-free sequence lock for publishing [`SeqlockField`] snapshots
/// using only safe field-level atomics.
///
/// Readers never block and never return torn values: each leaf field is loaded
/// from its own atomic storage with `Ordering::Relaxed`, and the snapshot is
/// returned only after verifying an unchanged, even sequence number across an
/// `Ordering::Acquire` fence. Padding bytes are never read or written.
///
/// An internal [`AtomicFlag`] serializes [`Self::write`] so sequence parity
/// remains sound even if safe code swaps [`WriterPerm`] tokens between two
/// distinct `Seqlock<T, Tag>` instances sharing the same `Tag`.
pub struct Seqlock<T: SeqlockField, Tag = ()> {
    core: SeqlockCore,
    storage: T::Storage,
    _tag: PhantomData<fn(Tag) -> Tag>,
}

impl<A: SeqlockField, B: SeqlockField, Tag> Seqlock<(A, B), Tag> {
    /// Publish two borrowed fields in one sequence window without building a tuple.
    #[inline]
    pub fn write_pair_ref(&self, _perm: &mut WriterPerm<Tag>, first: &A, second: &B) {
        self.core.write_single(|| {
            A::store_relaxed(&self.storage.first, first);
            B::store_relaxed(&self.storage.second, second);
        });
    }
}

impl<T: SeqlockField, Tag> Seqlock<T, Tag> {
    /// Create a new `Seqlock` initialized to `initial` alongside its unique
    /// [`WriterPerm`].
    #[must_use]
    pub fn new_pair(initial: T) -> (Self, WriterPerm<Tag>) {
        (
            Self {
                core: SeqlockCore::new_with_seq(0),
                storage: T::new_storage(&initial),
                _tag: PhantomData,
            },
            WriterPerm(PhantomData),
        )
    }

    /// Create a new `Seqlock` in its initial unwritten state (`seq = 1`)
    /// alongside its unique [`WriterPerm`].
    ///
    /// Until the first write commits, [`Self::read_into_uninit_checked`]
    /// returns `Ok(None)` and other read methods return `None`.
    #[must_use]
    pub fn new_unwritten() -> (Self, WriterPerm<Tag>)
    where
        T: Default,
    {
        (
            Self {
                core: SeqlockCore::new_with_seq(1),
                storage: T::new_storage(&T::default()),
                _tag: PhantomData,
            },
            WriterPerm(PhantomData),
        )
    }

    #[inline]
    fn publish_snapshot(&self, value: &T) -> u32 {
        let odd = self.core.begin_publish();
        T::store_relaxed(&self.storage, value);
        self.core.end_publish(odd)
    }

    /// Publish a new snapshot by reference without staging an extra value copy
    /// on the caller's stack.
    ///
    /// On ARM this single-writer path never calls `yield_wait` or `sleep_us`:
    /// if the internal [`AtomicFlag`] is unexpectedly already claimed, it
    /// returns immediately without spinning so real-time contexts such as
    /// `imu_read` cannot block.
    #[inline]
    pub fn write_ref(&self, perm: &mut WriterPerm<Tag>, value: &T) {
        let _ = self.write_ref_version(perm, value);
    }

    /// Publish a snapshot and return the committed sequence version.
    #[inline]
    pub fn write_ref_version(&self, _perm: &mut WriterPerm<Tag>, value: &T) -> SeqlockVersion<Tag> {
        let seq = self
            .core
            .write_single(|| T::store_relaxed(&self.storage, value));
        SeqlockVersion(seq, PhantomData)
    }

    /// Publish a snapshot and return the committed sequence version.
    #[inline]
    pub fn write_version(&self, perm: &mut WriterPerm<Tag>, value: T) -> SeqlockVersion<Tag> {
        self.write_ref_version(perm, &value)
    }

    /// Return the current sequence version.
    #[inline]
    #[must_use]
    pub fn version(&self) -> SeqlockVersion<Tag> {
        SeqlockVersion(self.core.sequence(), PhantomData)
    }

    /// Publish a new snapshot, synchronizing with concurrent readers.
    #[inline]
    pub fn write(&self, perm: &mut WriterPerm<Tag>, value: T) {
        let _ = self.write_ref_version(perm, &value);
    }

    /// Try once to borrow a validated snapshot different from `known`.
    ///
    /// Unchanged or contended reads return `None` without calling `accept`.
    /// The caller can commit the supplied version after accepting related inputs
    /// or keep `known` to retry on a later call.
    #[inline]
    pub fn try_with_update<R>(
        &self,
        known: SeqlockVersion<Tag>,
        accept: impl FnOnce(SeqlockVersion<Tag>, &T) -> R,
    ) -> Option<R> {
        let seq = self.core.begin_read()?;
        if seq == known.0 {
            return None;
        }
        let value = T::load_relaxed(&self.storage);
        self.core
            .commit_read(seq)
            .then(|| accept(SeqlockVersion(seq, PhantomData), &value))
    }

    /// Attempt a single wait-free read when the snapshot version changed.
    #[inline]
    #[must_use]
    pub fn try_read_if_updated(&self, cursor: &mut SeqlockVersion<Tag>) -> Option<T> {
        self.try_with_update(*cursor, |version, value| {
            *cursor = version;
            *value
        })
    }

    /// Attempt a single wait-free read into `dst` when the snapshot changed.
    #[inline]
    #[must_use]
    pub fn try_read_into_if_updated(&self, cursor: &mut SeqlockVersion<Tag>, dst: &mut T) -> bool {
        self.try_with_update(*cursor, |version, value| {
            *dst = *value;
            *cursor = version;
        })
        .is_some()
    }

    /// Borrow the expected committed snapshot in one wait-free attempt.
    /// A mismatch or overlapping write skips `accept` entirely.
    #[inline]
    pub fn try_with_at_version<R>(
        &self,
        expected: SeqlockVersion<Tag>,
        accept: impl FnOnce(&T) -> R,
    ) -> Option<R> {
        let seq = self.core.begin_read()?;
        if seq != expected.0 {
            return None;
        }
        let value = T::load_relaxed(&self.storage);
        self.core.commit_read(seq).then(|| accept(&value))
    }

    /// Attempt a single wait-free read of the expected committed version.
    #[inline]
    #[must_use]
    pub fn try_read_at_version(&self, expected: SeqlockVersion<Tag>) -> Option<T> {
        self.try_with_at_version(expected, |value| *value)
    }

    /// Attempt a single wait-free read of the expected committed version into `dst`.
    #[inline]
    #[must_use]
    pub fn try_read_into_at_version(&self, expected: SeqlockVersion<Tag>, dst: &mut T) -> bool {
        self.try_with_at_version(expected, |value| *dst = *value)
            .is_some()
    }

    /// Read a changed snapshot, retrying up to 8 times on overlapping writes.
    #[inline]
    #[must_use]
    pub fn read_if_updated(&self, cursor: &mut SeqlockVersion<Tag>) -> Option<T> {
        self.read_with_if_updated(cursor, |value| *value)
    }

    /// Read a changed snapshot by reference, retrying up to 8 times on
    /// overlapping writes before calling `f`.
    ///
    /// Passing a closure avoids copying large snapshots through an
    /// intermediate `Option<T>` return slot.
    #[inline]
    #[must_use]
    pub fn read_with_if_updated<R>(
        &self,
        cursor: &mut SeqlockVersion<Tag>,
        f: impl FnOnce(&T) -> R,
    ) -> Option<R> {
        let mut out = MaybeUninit::uninit();
        let (seq, value) = self.read_snapshot(cursor.0, &mut out).ok().flatten()?;
        cursor.0 = seq;
        Some(f(value))
    }

    /// Read a changed snapshot into `dst`, retrying up to 8 times.
    #[inline]
    #[must_use]
    pub fn read_into_if_updated(&self, cursor: &mut SeqlockVersion<Tag>, dst: &mut T) -> bool {
        self.read_with_if_updated(cursor, |value| *dst = *value)
            .is_some()
    }

    /// Attempt a single wait-free read of the current snapshot into `dst`,
    /// leaving `dst` untouched if a write is in progress or overlaps this read.
    ///
    /// Returns `true` when `dst` was updated with a consistent snapshot.
    #[must_use]
    pub fn try_read_into(&self, dst: &mut T) -> bool {
        let Some(seq1) = self.core.begin_read() else {
            return false;
        };
        let value = T::load_relaxed(&self.storage);
        if self.core.commit_read(seq1) {
            *dst = value;
            true
        } else {
            false
        }
    }

    /// Read the current snapshot into `dst`, retrying up to 8 times on
    /// overlapping writes.
    ///
    /// Returns `true` when `dst` was updated with a consistent snapshot.
    #[must_use]
    pub fn read_into(&self, dst: &mut T) -> bool {
        let mut scratch = MaybeUninit::uninit();
        let Some(value) = self.read_into_uninit(&mut scratch) else {
            return false;
        };
        *dst = *value;
        true
    }

    /// Read into caller-owned scratch, retrying up to eight times on
    /// overlapping writes.
    ///
    /// Returns `Ok(None)` until the first publication. Only `Ok(Some(value))`
    /// guarantees initialized scratch contents.
    ///
    /// # Errors
    ///
    /// Returns [`ReadContended`] if every attempt overlaps a write.
    #[inline]
    pub fn read_into_uninit_checked<'a>(
        &self,
        out: &'a mut MaybeUninit<T>,
    ) -> Result<Option<&'a mut T>, ReadContended> {
        // Only even sequences commit, so the initial cursor only yields `Ok(None)`
        // when the lock is still in its initial unwritten state.
        self.read_snapshot(SeqlockVersion::<Tag>::UNINITIALIZED.raw(), out)
            .map(|snapshot| snapshot.map(|(_, value)| value))
    }

    /// Read into caller-owned scratch, retrying up to eight times.
    ///
    /// Returns a private, mutable snapshot only on success. On failure the
    /// scratch contents are unspecified. Use [`Self::read_into`] to preserve
    /// an existing value when the read fails.
    #[must_use]
    #[inline]
    pub fn read_into_uninit<'a>(&self, out: &'a mut MaybeUninit<T>) -> Option<&'a mut T> {
        self.read_into_uninit_checked(out).ok()?
    }

    // Keep the retry loop shared, but let each caller discard the version or
    // the contention distinction without returning a nested Result on the stack.
    #[cfg_attr(
        target_arch = "arm",
        allow(
            clippy::inline_always,
            reason = "inlining the result adapter removes a 52-byte out-of-line IMU snapshot wrapper on Cortex-M4"
        ),
        inline(always)
    )]
    #[cfg_attr(not(target_arch = "arm"), inline)]
    pub(super) fn read_snapshot<'a>(
        &self,
        known_seq: u32,
        out: &'a mut MaybeUninit<T>,
    ) -> Result<Option<(u32, &'a mut T)>, ReadContended> {
        // SAFETY: `storage` is live and `out` is aligned and exclusively
        // borrowed for the entire retry loop. Both pointers match load_raw<T>.
        let seq = unsafe {
            self.core.read_retry_raw(
                known_seq,
                core::ptr::from_ref(&self.storage).cast(),
                out.as_mut_ptr().cast(),
                load_raw::<T>,
            )
        }?;
        Ok(seq.map(|seq| {
            // SAFETY: Only a committed load_raw returns a sequence and initializes the slot.
            (seq, unsafe { out.assume_init_mut() })
        }))
    }

    /// Attempt a single wait-free read of the current snapshot.
    ///
    /// Returns `None` if a write is in progress or overlapped this read.
    #[must_use]
    pub fn try_read(&self) -> Option<T> {
        let seq1 = self.core.begin_read()?;
        let value = T::load_relaxed(&self.storage);
        self.core.commit_read(seq1).then_some(value)
    }

    /// Read the current snapshot, retrying up to 8 times on overlapping writes.
    ///
    /// Returns `None` if all attempts observe an in-progress or overlapping
    /// write.
    #[must_use]
    pub fn read(&self) -> Option<T> {
        Some(*self.read_into_uninit(&mut MaybeUninit::uninit())?)
    }

    /// Attempt a single wait-free read, passing a consistent snapshot by
    /// reference to `f`.
    ///
    /// Returns `None` without calling `f` if a write is in progress or
    /// overlapped this read.
    #[must_use]
    pub fn try_read_with<R>(&self, f: impl FnOnce(&T) -> R) -> Option<R> {
        let seq1 = self.core.begin_read()?;
        let value = T::load_relaxed(&self.storage);
        if self.core.commit_read(seq1) {
            Some(f(&value))
        } else {
            None
        }
    }

    /// Read the current snapshot by reference, retrying up to 8 times on
    /// overlapping writes before calling `f`.
    ///
    /// Returns `None` without calling `f` if all attempts observe an
    /// in-progress or overlapping write.
    #[must_use]
    pub fn read_with<R>(&self, f: impl FnOnce(&T) -> R) -> Option<R> {
        Some(f(self.read_into_uninit(&mut MaybeUninit::uninit())?))
    }

    /// Borrow a snapshot and its matching version, retrying up to eight times.
    /// Returns `None` on contention. A separate `version()` call could observe
    /// a newer publication than the one passed to the reader.
    #[must_use]
    pub fn read_with_version<R>(&self, f: impl FnOnce(SeqlockVersion<Tag>, &T) -> R) -> Option<R> {
        let mut scratch = MaybeUninit::uninit();
        let (seq, value) = self
            .read_snapshot(SeqlockVersion::<Tag>::UNINITIALIZED.raw(), &mut scratch)
            .ok()??;
        Some(f(SeqlockVersion(seq, PhantomData), value))
    }

    /// Read the stored value through exclusive mutable access without touching
    /// the sequence counter.
    #[must_use]
    pub fn read_mut(&mut self) -> T {
        T::load_relaxed(&self.storage)
    }

    /// Replace the stored value through exclusive mutable access without
    /// touching the sequence counter.
    pub fn write_mut(&mut self, value: T) {
        T::store_relaxed(&self.storage, &value);
    }

    /// Return the current sequence number (`Ordering::Acquire`).
    ///
    /// Even values indicate a quiescent snapshot, 1 means unwritten, and
    /// other odd values indicate a write in progress.
    #[must_use]
    pub fn sequence(&self) -> u32 {
        self.core.sequence()
    }
}

impl<T: SeqlockField> Seqlock<T, SharedWriter> {
    #[cfg(any(test, feature = "test-support"))]
    pub(super) fn with_write_in_progress_for_test<R>(&self, f: impl FnOnce() -> R) -> R {
        self.with_shared_writer(|_| {
            let odd = self.core.begin_publish();
            let result = f();
            self.core.end_publish(odd);
            result
        })
    }
    /// Create a new shared-writer `Seqlock` initialized to `initial`.
    ///
    /// Writers publish updates via [`Self::write_shared`] or
    /// [`Self::write_ref_shared`] without a [`WriterPerm`] token; concurrent
    /// writers are serialized by the lock's internal 1-byte [`AtomicFlag`].
    #[must_use]
    pub fn new_shared(initial: T) -> Self {
        Self::new_pair(initial).0
    }

    /// Acquire the shared write guard (yielding on contention) and pass an
    /// exclusive [`SharedSeqlockWriter`] to `f`.
    ///
    /// Callers that need a monotonic generation counter or dependent metadata
    /// synchronized with snapshot publication can compute it inside `f` so
    /// concurrent shared writers cannot publish generations out of order.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn with_shared_writer<R>(&self, f: impl FnOnce(&mut SharedSeqlockWriter<'_, T>) -> R) -> R {
        let guard = self.core.claim_shared_write();
        let mut writer = SharedSeqlockWriter {
            lock: self,
            _guard: guard,
        };
        f(&mut writer)
    }

    /// Publish a new snapshot by reference without a [`WriterPerm`],
    /// serializing concurrent writers with the internal [`AtomicFlag`] and
    /// yielding on contention.
    #[inline]
    pub fn write_ref_shared(&self, value: &T) {
        let _guard = self.core.claim_shared_write();
        let _ = self.publish_snapshot(value);
    }

    /// Publish a new snapshot without a [`WriterPerm`], serializing concurrent
    /// writers with the internal [`AtomicFlag`] and yielding on contention.
    pub fn write_shared(&self, value: T) {
        self.write_ref_shared(&value);
    }
}

struct UnwrittenSeqlockInit<T, Tag>(PhantomData<fn(Tag) -> (T, Tag)>);

impl<T: SeqlockField, Tag> pin_init::Init<Seqlock<T, Tag>, core::convert::Infallible>
    for UnwrittenSeqlockInit<T, Tag>
where
    T::Storage: ZeroableSeqlockStorage,
{
    #[inline]
    fn __init(
        self,
        mut slot: pin_init::PinUninit<'_, Seqlock<T, Tag>>,
    ) -> pin_init::InitResult<'_, Seqlock<T, Tag>, core::convert::Infallible> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: `ptr` points to exclusively owned, uninitialized
        // `Seqlock<T, Tag>` storage. `T::Storage: ZeroableSeqlockStorage`
        // guarantees all-zero bytes are a valid `T::Storage`, and each
        // remaining field is initialized exactly once via `&raw mut`.
        unsafe {
            (&raw mut (*ptr).storage).write_bytes(0, 1);
            (&raw mut (*ptr).core).write(SeqlockCore::new_with_seq(1));
            (&raw mut (*ptr)._tag).write(PhantomData);
            Ok(slot.init_ok())
        }
    }
}

// SAFETY: When `slot` has already been zero-filled, `storage` is a valid
// all-zero `T::Storage` (`ZeroableSeqlockStorage`), `core.writing` is `false`
// (all-zero `AtomicFlag`), and `_tag` is zero-sized `PhantomData`. Writing
// `core.seq = 1` produces the exact same state as `Init::__init`.
unsafe impl<T: SeqlockField, Tag> pin_init::AlreadyZeroedInit<Seqlock<T, Tag>>
    for UnwrittenSeqlockInit<T, Tag>
where
    T::Storage: ZeroableSeqlockStorage,
{
    #[inline]
    unsafe fn __init_on_zeroed(
        self,
        mut slot: pin_init::PinUninit<'_, Seqlock<T, Tag>>,
    ) -> pin_init::InitOk<'_, Seqlock<T, Tag>> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: Caller guarantees `*ptr` contains all-zero bytes, so
        // `storage` (`ZeroableSeqlockStorage`), `core.writing` (`false`), and
        // `_tag` (ZST) are already validly initialized. Only `core.seq` must be
        // updated to `1`.
        unsafe {
            (&raw mut (*ptr).core.seq).write(AtomicU32::new(1));
            slot.init_ok()
        }
    }
}

/// Sealed trait for `[u32; N]`-backed seqlock payloads that can be
/// initialized in place via [`Seqlock::init_in_place`].
///
/// # Safety
///
/// `Self` and `Self::Storage` must have identical size and alignment, all-zero
/// bytes must validly initialize both, and `Self` must be safe to mutate
/// directly in `Self::Storage` before publication (i.e. `[u32; N]` or a
/// `#[repr(transparent)]` wrapper over `[u32; N]` backed by `[AtomicU32; N]`).
pub unsafe trait WordBackedSeqlock: SeqlockField {}

// SAFETY: `[u32; N]` and `[AtomicU32; N]` have identical size and alignment
// (checked by const assert in `Seqlock::init_in_place`) and all-zero bytes
// validly initialize both.
unsafe impl<const N: usize> WordBackedSeqlock for [u32; N] {}

// SAFETY: `PackedWords<N>` is `#[repr(transparent)]` over `[u32; N]`, matching
// its `[AtomicU32; N]` storage in size, alignment, and zero-validity.
unsafe impl<const N: usize> WordBackedSeqlock for super::PackedWords<N> {}

struct WordArraySeqlockInit<T, Tag, F> {
    fill: F,
    _marker: PhantomData<fn(Tag) -> (T, Tag)>,
}

impl<T, Tag, F> pin_init::Init<Seqlock<T, Tag>, core::convert::Infallible>
    for WordArraySeqlockInit<T, Tag, F>
where
    T: WordBackedSeqlock,
    F: FnOnce(&mut T),
{
    #[inline]
    fn __init(
        self,
        mut slot: pin_init::PinUninit<'_, Seqlock<T, Tag>>,
    ) -> pin_init::InitResult<'_, Seqlock<T, Tag>, core::convert::Infallible> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: `ptr` points to exclusively owned, uninitialized
        // `Seqlock<T, Tag>` storage. `T: WordBackedSeqlock` guarantees `T` and
        // `T::Storage` share identical size, alignment, and zero-validity;
        // exclusive access holds before `slot.init_ok()`, and `Seqlock` has no `Drop`.
        unsafe {
            let storage_ptr = &raw mut (*ptr).storage;
            storage_ptr.write_bytes(0, 1);
            (self.fill)(&mut *storage_ptr.cast::<T>());
            (&raw mut (*ptr).core).write(SeqlockCore::new_with_seq(0));
            (&raw mut (*ptr)._tag).write(PhantomData);
            Ok(slot.init_ok())
        }
    }
}

// SAFETY: When `slot` has already been zero-filled, `storage` is a valid
// all-zero `T::Storage` / `T`, `core` is validly initialized with `seq = 0`
// and `writing = false`, and `_tag` is zero-sized `PhantomData`. Running
// `self.fill` on `storage` produces the exact same state as `Init::__init`.
unsafe impl<T, Tag, F> pin_init::AlreadyZeroedInit<Seqlock<T, Tag>>
    for WordArraySeqlockInit<T, Tag, F>
where
    T: WordBackedSeqlock,
    F: FnOnce(&mut T),
{
    #[inline]
    unsafe fn __init_on_zeroed(
        self,
        mut slot: pin_init::PinUninit<'_, Seqlock<T, Tag>>,
    ) -> pin_init::InitOk<'_, Seqlock<T, Tag>> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: Caller guarantees `*ptr` contains all-zero bytes, so `core`
        // (`seq = 0`, `writing = false`), `_tag` (ZST), and `storage` are
        // already validly initialized. `T: WordBackedSeqlock` guarantees `T`
        // and `T::Storage` share identical size and alignment, exclusive
        // access holds before `slot.init_ok()`, and `Seqlock` has no `Drop`.
        unsafe {
            let storage_ptr = &raw mut (*ptr).storage;
            (self.fill)(&mut *storage_ptr.cast::<T>());
            slot.init_ok()
        }
    }
}

impl<T: SeqlockField, Tag> Seqlock<T, Tag>
where
    T::Storage: ZeroableSeqlockStorage,
{
    /// Initialize a `Seqlock` directly in place with all-zero atomic storage
    /// and sequence number `0`, returning its paired [`WriterPerm`].
    ///
    /// Intended for types where all-zero atomic storage represents a valid
    /// initial snapshot (such as zero-default structs). Returns
    /// [`pin_init::ZeroedInit`] so enclosing [`crate::init_zeroed_in_place!`]
    /// blocks emit zero per-field initialization writes.
    #[must_use]
    pub fn init_in_place_zeroed() -> (impl pin_init::AlreadyZeroedInit<Self>, WriterPerm<Tag>) {
        (pin_init::ZeroedInit::new(), WriterPerm(PhantomData))
    }

    /// Initialize a `Seqlock` directly in place with all-zero atomic storage
    /// and an odd initial sequence number (`1`), returning its paired
    /// [`WriterPerm`].
    ///
    /// Implements [`pin_init::AlreadyZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks skip re-zeroing `storage` and
    /// only write `seq = 1`.
    ///
    /// Readers return `None` until the first [`Self::write`] or
    /// [`Self::write_ref`] publishes a real snapshot, which advances `seq`
    /// from `1` to `3` to `4`.
    #[must_use]
    pub fn init_in_place_unwritten() -> (impl pin_init::AlreadyZeroedInit<Self>, WriterPerm<Tag>) {
        (UnwrittenSeqlockInit(PhantomData), WriterPerm(PhantomData))
    }
}

impl<T: SeqlockField> Seqlock<T, SharedWriter>
where
    T::Storage: ZeroableSeqlockStorage,
{
    /// Initialize a shared-writer `Seqlock` directly in place with all-zero
    /// atomic storage and sequence number `0`.
    ///
    /// Intended for types where all-zero atomic storage represents a valid
    /// initial snapshot (such as zero-default structs). Returns
    /// [`pin_init::ZeroedInit`] so enclosing [`crate::init_zeroed_in_place!`]
    /// blocks emit zero per-field initialization writes.
    #[must_use]
    pub fn init_in_place_zeroed_shared() -> impl pin_init::AlreadyZeroedInit<Self> {
        Self::init_in_place_zeroed().0
    }

    /// Initialize a shared-writer `Seqlock` directly in place with all-zero
    /// atomic storage and an odd initial sequence number (`1`).
    ///
    /// Implements [`pin_init::AlreadyZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks skip re-zeroing `storage` and
    /// only write `seq = 1`.
    ///
    /// Readers return `None` until the first [`Self::write_shared`] or
    /// [`Self::write_ref_shared`] publishes a real snapshot.
    #[must_use]
    pub fn init_in_place_unwritten_shared() -> impl pin_init::AlreadyZeroedInit<Self> {
        Self::init_in_place_unwritten().0
    }
}

impl<T: WordBackedSeqlock, Tag> Seqlock<T, Tag> {
    /// Initialize a word-backed `Seqlock` (`[u32; N]` or [`super::PackedWords<N>`])
    /// directly in place without staging the array on the stack, zeroing the
    /// payload before invoking `fill`, and returning its paired [`WriterPerm`].
    ///
    /// Implements [`pin_init::AlreadyZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks skip re-zeroing `storage` and
    /// writing `core` and only invoke `fill`.
    #[must_use]
    pub fn init_in_place(
        fill: impl FnOnce(&mut T),
    ) -> (impl pin_init::AlreadyZeroedInit<Self>, WriterPerm<Tag>) {
        const {
            assert!(core::mem::size_of::<T>() == core::mem::size_of::<T::Storage>());
            assert!(core::mem::align_of::<T>() == core::mem::align_of::<T::Storage>());
        }
        (
            WordArraySeqlockInit {
                fill,
                _marker: PhantomData,
            },
            WriterPerm(PhantomData),
        )
    }
}

impl<T: WordBackedSeqlock> Seqlock<T, SharedWriter> {
    /// Initialize a word-backed shared-writer `Seqlock` directly in place
    /// without staging the array on the stack, zeroing the payload before
    /// invoking `fill`.
    ///
    /// Implements [`pin_init::AlreadyZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks skip re-zeroing `storage` and
    /// writing `core` and only invoke `fill`.
    #[must_use]
    pub fn init_in_place_shared(
        fill: impl FnOnce(&mut T),
    ) -> impl pin_init::AlreadyZeroedInit<Self> {
        Self::init_in_place(fill).0
    }
}

#[cfg(test)]
mod tests {
    use crate::pin_init;
    use core::mem::{align_of, size_of};
    use core::sync::atomic::{AtomicU32, Ordering};
    use std::sync::Arc;
    use std::thread;
    use std::vec::Vec;

    use super::{
        AtomicFlag, Seqlock, SeqlockField, SeqlockPair, SeqlockVersion, SharedWriter, WriterPerm,
    };

    struct VersionTag;
    struct OtherTag;

    #[test]
    fn borrowed_update_exposes_only_committed_changes_and_allows_retry() {
        let (lock, mut writer) = Seqlock::<u32, VersionTag>::new_pair(7);
        let known = SeqlockVersion::INITIAL;
        assert_eq!(
            lock.try_with_update(known, |_, _| panic!("unchanged")),
            None::<()>
        );
        let version = lock.write_version(&mut writer, 9);
        for _ in 0..2 {
            assert_eq!(
                lock.try_with_update(known, |v, n| (v, *n)),
                Some((version, 9))
            );
        }
        lock.core.seq.store(3, Ordering::Release);
        assert_eq!(
            lock.try_with_update(version, |_, _| panic!("writer active")),
            None::<()>
        );
    }

    #[test]
    fn uninitialized_cursor_observes_initial_and_later_snapshots_once() {
        let (lock, mut perm) = Seqlock::<u32, VersionTag>::new_pair(7);
        let mut cursor = SeqlockVersion::UNINITIALIZED;
        assert_eq!(lock.try_read_if_updated(&mut cursor), Some(7));
        assert_eq!(cursor, SeqlockVersion::INITIAL);
        assert_eq!(lock.try_read_if_updated(&mut cursor), None);
        assert_eq!(lock.read_if_updated(&mut cursor), None);

        let mut into_cursor = SeqlockVersion::UNINITIALIZED;
        let mut dst = 88;
        assert!(lock.try_read_into_if_updated(&mut into_cursor, &mut dst));
        assert_eq!(dst, 7);
        assert!(!lock.try_read_into_if_updated(&mut into_cursor, &mut dst));
        assert_eq!(dst, 7);

        let version = lock.write_ref_version(&mut perm, &9);
        assert_eq!(version.raw(), 2);
        assert_eq!(lock.try_read_if_updated(&mut cursor), Some(9));
        assert_eq!(cursor, version);
        assert_eq!(lock.try_read_if_updated(&mut cursor), None);
        assert!(lock.try_read_into_if_updated(&mut into_cursor, &mut dst));
        assert_eq!(dst, 9);
        assert_eq!(into_cursor, version);
        assert!(!lock.try_read_into_if_updated(&mut into_cursor, &mut dst));
    }

    #[test]
    fn version_pinned_reads_require_matching_version_and_preserve_dst() {
        let (lock, mut perm) = Seqlock::<u32, VersionTag>::new_pair(11);
        let initial = lock.version();
        let committed = lock.write_version(&mut perm, 22);
        let mut observed = None;
        assert_eq!(
            lock.try_with_at_version(initial, |v| observed = Some(*v)),
            None
        );
        assert_eq!(observed, None);
        assert_eq!(lock.try_with_at_version(committed, |v| *v + 1), Some(23));
        assert_eq!(lock.try_read_at_version(initial), None);
        let mut dst = 99;
        assert!(!lock.try_read_into_at_version(initial, &mut dst));
        assert_eq!(dst, 99);
        assert_eq!(lock.try_read_at_version(committed), Some(22));
        assert!(lock.try_read_into_at_version(committed, &mut dst));
        assert_eq!(dst, 22);
    }

    #[test]
    fn version_round_trips_as_seqlock_field_and_is_zero_initialized() {
        fn assert_zero_init<T: pin_init::ZeroInit>() {}
        assert_zero_init::<SeqlockVersion<OtherTag>>();

        let (lock, mut perm) =
            Seqlock::<SeqlockVersion<OtherTag>>::new_pair(SeqlockVersion::<OtherTag>::INITIAL);
        let next = SeqlockVersion::<OtherTag>::UNINITIALIZED;
        lock.write(&mut perm, next);
        assert_eq!(lock.read(), Some(next));
    }

    #[test]
    fn retrying_change_detecting_reads_update_value_and_cursor_together() {
        let (lock, mut perm) = Seqlock::<u32, VersionTag>::new_pair(3);
        let mut cursor = SeqlockVersion::UNINITIALIZED;
        assert_eq!(lock.read_if_updated(&mut cursor), Some(3));
        assert_eq!(cursor, lock.version());
        assert_eq!(lock.read_if_updated(&mut cursor), None);

        let mut dst = 70;
        assert!(!lock.read_into_if_updated(&mut cursor, &mut dst));
        assert_eq!(dst, 70);
        lock.write(&mut perm, 4);
        assert!(lock.read_into_if_updated(&mut cursor, &mut dst));
        assert_eq!(dst, 4);
        assert_eq!(cursor, lock.version());
        assert!(!lock.read_into_if_updated(&mut cursor, &mut dst));
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    #[repr(u8)]
    enum Mode {
        Idle = 0,
        Active = 1,
        Fault = 2,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct Snapshot {
        seq_id: u32,
        complement: u32,
        mode: Mode,
        valid: bool,
        tail: u8,
    }

    impl Snapshot {
        const fn from_id(id: u32) -> Self {
            let mode = match id % 3 {
                0 => Mode::Idle,
                1 => Mode::Active,
                _ => Mode::Fault,
            };
            let [tail, ..] = id.to_le_bytes();
            Self {
                seq_id: id,
                complement: !id,
                mode,
                valid: id % 2 == 0,
                tail,
            }
        }

        const fn pack(self) -> [u32; 3] {
            let mode_byte = match self.mode {
                Mode::Idle => 0_u8,
                Mode::Active => 1_u8,
                Mode::Fault => 2_u8,
            };
            let valid_byte = if self.valid { 1_u8 } else { 0_u8 };
            let flags = u32::from_le_bytes([mode_byte, valid_byte, self.tail, 0]);
            [self.seq_id, self.complement, flags]
        }

        const fn unpack(words: [u32; 3]) -> Self {
            let [seq_id, complement, flags] = words;
            let [mode_byte, valid_byte, tail, _] = flags.to_le_bytes();
            let mode = match mode_byte {
                1 => Mode::Active,
                2 => Mode::Fault,
                _ => Mode::Idle,
            };
            Self {
                seq_id,
                complement,
                mode,
                valid: valid_byte != 0,
                tail,
            }
        }

        fn check_invariants(self) {
            assert_eq!(self.complement, !self.seq_id);
            let expected_mode = match self.seq_id % 3 {
                0 => Mode::Idle,
                1 => Mode::Active,
                _ => Mode::Fault,
            };
            assert_eq!(self.mode, expected_mode);
            assert_eq!(self.valid, self.seq_id % 2 == 0);
            assert_eq!(u32::from(self.tail), self.seq_id & 0xff);
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct Wide {
        low: u64,
        high: u64,
    }

    impl SeqlockField for Wide {
        type Storage = SeqlockPair<[AtomicU32; 2], [AtomicU32; 2]>;

        fn new_storage(initial: &Self) -> Self::Storage {
            SeqlockPair {
                first: u64::new_storage(&initial.low),
                second: u64::new_storage(&initial.high),
            }
        }

        fn store_relaxed(storage: &Self::Storage, value: &Self) {
            u64::store_relaxed(&storage.first, &value.low);
            u64::store_relaxed(&storage.second, &value.high);
        }

        fn load_relaxed(storage: &Self::Storage) -> Self {
            Self {
                low: u64::load_relaxed(&storage.first),
                high: u64::load_relaxed(&storage.second),
            }
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct PaddedSample {
        tag: u8,
        value: u32,
        valid: bool,
    }

    impl SeqlockField for PaddedSample {
        type Storage = SeqlockPair<
            core::sync::atomic::AtomicU8,
            SeqlockPair<AtomicU32, core::sync::atomic::AtomicU8>,
        >;

        fn new_storage(initial: &Self) -> Self::Storage {
            SeqlockPair {
                first: u8::new_storage(&initial.tag),
                second: SeqlockPair {
                    first: u32::new_storage(&initial.value),
                    second: bool::new_storage(&initial.valid),
                },
            }
        }

        fn store_relaxed(storage: &Self::Storage, value: &Self) {
            u8::store_relaxed(&storage.first, &value.tag);
            u32::store_relaxed(&storage.second.first, &value.value);
            bool::store_relaxed(&storage.second.second, &value.valid);
        }

        fn load_relaxed(storage: &Self::Storage) -> Self {
            Self {
                tag: u8::load_relaxed(&storage.first),
                value: u32::load_relaxed(&storage.second.first),
                valid: bool::load_relaxed(&storage.second.second),
            }
        }
    }

    #[test]
    fn writer_perm_is_zero_sized_and_types_are_send_sync() {
        fn assert_send_sync<T: Send + Sync>() {}

        assert_eq!(size_of::<WriterPerm<()>>(), 0);
        assert_eq!(size_of::<WriterPerm<u64>>(), 0);
        assert_send_sync::<WriterPerm<()>>();
        assert_send_sync::<Seqlock<u32, ()>>();
        assert_send_sync::<Seqlock<[u32; 3], ()>>();
        assert_send_sync::<Seqlock<PaddedSample, ()>>();
        assert_send_sync::<Seqlock<Option<u64>, ()>>();
    }

    #[test]
    fn primitives_padded_structs_option_and_arrays_round_trip() {
        let initial = PaddedSample {
            tag: 7,
            value: 42,
            valid: true,
        };
        let (named_lock, mut named_perm) = Seqlock::<_, ()>::new_pair(initial);
        assert_eq!(named_lock.sequence(), 0);
        assert_eq!(named_lock.try_read(), Some(initial));
        let next = PaddedSample {
            tag: 9,
            value: 99,
            valid: false,
        };
        named_lock.write(&mut named_perm, next);
        assert_eq!(named_lock.read(), Some(next));
        assert_eq!(named_lock.sequence(), 2);

        let (opt_lock, mut opt_perm) = Seqlock::<Option<u64>, ()>::new_pair(None);
        assert_eq!(opt_lock.try_read(), Some(None));
        opt_lock.write(&mut opt_perm, Some(0x1234_5678_9abc_def0));
        assert_eq!(opt_lock.read(), Some(Some(0x1234_5678_9abc_def0)));
        opt_lock.write(&mut opt_perm, None);
        assert_eq!(opt_lock.read(), Some(None));

        let (bool_lock, mut bool_perm) = Seqlock::<bool, ()>::new_pair(false);
        assert_eq!(bool_lock.try_read(), Some(false));
        bool_lock.write(&mut bool_perm, true);
        assert_eq!(bool_lock.read(), Some(true));

        let (float_lock, mut float_perm) = Seqlock::<[f32; 2], ()>::new_pair([1.5, -2.25]);
        float_lock.write(&mut float_perm, [3.75, 0.0]);
        assert_eq!(float_lock.read(), Some([3.75, 0.0]));

        let (double_lock, mut double_perm) = Seqlock::<f64, ()>::new_pair(-12.5);
        double_lock.write(&mut double_perm, 99.125);
        assert_eq!(double_lock.read(), Some(99.125));

        let (wide_int_lock, mut wide_int_perm) =
            Seqlock::<i128, ()>::new_pair(-0x0102_0304_0506_0708_090a_0b0c_0d0e_0f10);
        assert_eq!(
            wide_int_lock.read(),
            Some(-0x0102_0304_0506_0708_090a_0b0c_0d0e_0f10)
        );
        wide_int_lock.write(&mut wide_int_perm, i128::MAX);
        assert_eq!(wide_int_lock.read(), Some(i128::MAX));

        let (packed_lock, mut packed_perm) =
            Seqlock::<[u32; 3], ()>::new_pair(Snapshot::from_id(5).pack());
        packed_lock.write(&mut packed_perm, Snapshot::from_id(12).pack());
        assert_eq!(
            packed_lock.read().map(Snapshot::unpack),
            Some(Snapshot::from_id(12))
        );
    }

    #[test]
    fn odd_sized_single_byte_and_zst_round_trip() {
        let (odd5, mut perm5) = Seqlock::<[u8; 5], ()>::new_pair([1, 2, 3, 4, 5]);
        assert_eq!(odd5.try_read(), Some([1, 2, 3, 4, 5]));
        odd5.write(&mut perm5, [9, 8, 7, 6, 5]);
        assert_eq!(odd5.read(), Some([9, 8, 7, 6, 5]));

        let (odd6, mut perm6) = Seqlock::<[u8; 6], ()>::new_pair([1, 2, 3, 4, 5, 6]);
        odd6.write(&mut perm6, [6, 5, 4, 3, 2, 1]);
        assert_eq!(odd6.try_read(), Some([6, 5, 4, 3, 2, 1]));

        let (odd7, mut perm7) = Seqlock::<[u8; 7], ()>::new_pair([1, 2, 3, 4, 5, 6, 7]);
        odd7.write(&mut perm7, [7, 6, 5, 4, 3, 2, 1]);
        assert_eq!(odd7.read(), Some([7, 6, 5, 4, 3, 2, 1]));

        let (byte_lock, mut byte_perm) = Seqlock::<u8, ()>::new_pair(0x5a);
        assert_eq!(byte_lock.try_read(), Some(0x5a));
        byte_lock.write(&mut byte_perm, 0xa5);
        assert_eq!(byte_lock.read(), Some(0xa5));
        assert_eq!(byte_lock.sequence(), 2);

        let (zst_lock, mut zst_perm) = Seqlock::<(), ()>::new_pair(());
        assert_eq!(zst_lock.try_read(), Some(()));
        zst_lock.write(&mut zst_perm, ());
        assert_eq!(zst_lock.read(), Some(()));
        assert_eq!(zst_lock.sequence(), 2);
    }

    #[test]
    fn read_mut_write_mut_and_sequence() {
        let (mut lock, mut perm) = Seqlock::<Wide, ()>::new_pair(Wide { low: 1, high: 2 });
        assert!(align_of::<Seqlock<Wide, ()>>() >= align_of::<AtomicU32>());
        assert_eq!(lock.sequence(), 0);
        assert_eq!(lock.read_mut(), Wide { low: 1, high: 2 });

        lock.write_mut(Wide { low: 10, high: 20 });
        assert_eq!(lock.sequence(), 0);
        assert_eq!(lock.read(), Some(Wide { low: 10, high: 20 }));

        lock.write(&mut perm, Wide { low: 30, high: 40 });
        assert_eq!(lock.sequence(), 2);
        assert_eq!(lock.try_read(), Some(Wide { low: 30, high: 40 }));
    }

    #[test]
    fn write_after_odd_sequence_restores_even_parity() {
        let (lock, mut perm) = Seqlock::<u32, ()>::new_pair(10);
        lock.core.seq.store(1, Ordering::Release);
        assert_eq!(lock.try_read(), None);

        lock.write(&mut perm, 99);
        assert_eq!(lock.sequence(), 4);
        assert_eq!(lock.sequence() & 1, 0);
        assert_eq!(lock.read(), Some(99));

        lock.core.seq.store(u32::MAX, Ordering::Release);
        lock.write(&mut perm, 123);
        assert_eq!(lock.sequence(), 2);
        assert_eq!(lock.read(), Some(123));
    }

    #[test]
    fn odd_sequence_returns_none_without_spinning_forever() {
        let (lock, _perm) = Seqlock::<u32, ()>::new_pair(77);
        lock.core.seq.store(1, Ordering::Release);
        assert_eq!(lock.try_read(), None);
        assert_eq!(lock.read(), None);
        assert_eq!(lock.try_read_with(|&v| v), None);
        assert_eq!(lock.read_with(|&v| v), None);

        lock.core.seq.store(2, Ordering::Release);
        assert_eq!(lock.try_read(), Some(77));
        assert_eq!(lock.read(), Some(77));
        assert_eq!(lock.try_read_with(|&v| v), Some(77));
        assert_eq!(lock.read_with(|&v| v), Some(77));
    }

    #[test]
    fn multithreaded_writer_and_four_readers_preserve_invariants() {
        struct TelemetryTag;

        const WRITES: u32 = 20_000;
        const READERS: usize = 4;

        let (lock, mut perm) =
            Seqlock::<[u32; 3], TelemetryTag>::new_pair(Snapshot::from_id(0).pack());
        let lock = Arc::new(lock);
        let done = Arc::new(AtomicFlag::new(false));

        let readers: Vec<_> = (0..READERS)
            .map(|_| {
                let lock = Arc::clone(&lock);
                let done = Arc::clone(&done);
                thread::spawn(move || {
                    let mut last_id = 0_u32;
                    while !done.is_set() {
                        if let Some(words) = lock.try_read() {
                            let snap = Snapshot::unpack(words);
                            snap.check_invariants();
                            assert!(snap.seq_id >= last_id);
                            last_id = snap.seq_id;
                        }
                    }
                    let final_snap =
                        Snapshot::unpack(lock.read().expect("final snapshot readable"));
                    final_snap.check_invariants();
                    assert_eq!(final_snap.seq_id, WRITES);
                })
            })
            .collect();

        for id in 1..=WRITES {
            lock.write(&mut perm, Snapshot::from_id(id).pack());
        }
        done.set();

        for handle in readers {
            handle.join().expect("reader thread finished");
        }
        assert_eq!(lock.sequence(), WRITES * 2);
    }

    #[test]
    fn with_shared_writer_serializes_monotonic_generation_allocation() {
        const WRITERS: u32 = 4;
        const WRITES_PER_WRITER: u32 = 2_000;

        let lock = Arc::new(Seqlock::<[u32; 3], SharedWriter>::new_shared(
            Snapshot::from_id(0).pack(),
        ));
        let next_gen = Arc::new(AtomicU32::new(1));
        let done = Arc::new(AtomicFlag::new(false));

        let reader_lock = Arc::clone(&lock);
        let reader_done = Arc::clone(&done);
        let reader = thread::spawn(move || {
            let mut last_gen = 0_u32;
            while !reader_done.is_set() {
                if let Some(words) = reader_lock.try_read() {
                    let snap = Snapshot::unpack(words);
                    snap.check_invariants();
                    assert!(snap.seq_id >= last_gen);
                    last_gen = snap.seq_id;
                }
            }
            let final_snap = Snapshot::unpack(reader_lock.read().expect("final snapshot readable"));
            final_snap.check_invariants();
            assert_eq!(final_snap.seq_id, WRITERS * WRITES_PER_WRITER);
        });

        let writers: Vec<_> = (0..WRITERS)
            .map(|_| {
                let lock = Arc::clone(&lock);
                let next_gen = Arc::clone(&next_gen);
                thread::spawn(move || {
                    for _ in 0..WRITES_PER_WRITER {
                        let published = lock.with_shared_writer(|writer| {
                            let id = next_gen.fetch_add(1, Ordering::Relaxed);
                            let packed = Snapshot::from_id(id).pack();
                            writer.write_ref(&packed);
                            id
                        });
                        assert!(published > 0);
                    }
                })
            })
            .collect();

        for writer in writers {
            writer.join().expect("shared writer thread finished");
        }
        done.set();
        reader.join().expect("reader thread finished");

        assert_eq!(lock.sequence(), WRITERS * WRITES_PER_WRITER * 2);
    }

    #[test]
    fn swapped_same_tag_writer_tokens_preserve_sequence_parity() {
        struct SharedTag;

        const WRITES_PER_THREAD: u32 = 5_000;

        let (lock_a, mut perm_a) =
            Seqlock::<[u32; 3], SharedTag>::new_pair(Snapshot::from_id(0).pack());
        let (_lock_b, mut perm_b) =
            Seqlock::<[u32; 3], SharedTag>::new_pair(Snapshot::from_id(0).pack());
        let lock = Arc::new(lock_a);
        let done = Arc::new(AtomicFlag::new(false));

        let reader_lock = Arc::clone(&lock);
        let reader_done = Arc::clone(&done);
        let reader = thread::spawn(move || {
            while !reader_done.is_set() {
                if let Some(words) = reader_lock.try_read() {
                    Snapshot::unpack(words).check_invariants();
                }
            }
        });

        let writer_lock_1 = Arc::clone(&lock);
        let writer_1 = thread::spawn(move || {
            for id in 1..=WRITES_PER_THREAD {
                writer_lock_1.write(&mut perm_a, Snapshot::from_id(id).pack());
            }
        });

        let writer_lock_2 = Arc::clone(&lock);
        let writer_2 = thread::spawn(move || {
            for id in 1..=WRITES_PER_THREAD {
                writer_lock_2.write(
                    &mut perm_b,
                    Snapshot::from_id(id + WRITES_PER_THREAD).pack(),
                );
            }
        });

        writer_1.join().expect("writer 1 finished");
        writer_2.join().expect("writer 2 finished");
        done.set();
        reader.join().expect("reader finished");

        assert_eq!(lock.sequence(), WRITES_PER_THREAD * 4);
        assert_eq!(lock.sequence() & 1, 0);
        Snapshot::unpack(lock.read().expect("final snapshot readable")).check_invariants();
    }

    #[test]
    fn borrowed_pair_commits_once_and_scratch_is_private_to_the_reader() {
        let (lock, mut perm) = Seqlock::<([u32; 26], u32)>::new_pair(([0; 26], 0));
        let mut slot = core::mem::MaybeUninit::uninit();
        let before = lock.sequence();
        lock.write_pair_ref(&mut perm, &[7; 26], &42);
        assert_eq!(lock.sequence(), before.wrapping_add(2));
        let (data, tag) = lock.read_into_uninit(&mut slot).expect("published pair");
        assert_eq!((*data, *tag), ([7; 26], 42));
        data.fill(0);
        *tag = 0;
        assert_eq!(lock.read(), Some(([7; 26], 42)));
        lock.core.seq.store(3, Ordering::Release);
        assert!(lock.read_into_uninit(&mut slot).is_none());
    }

    #[test]
    fn try_read_into_read_into_read_with_and_write_ref_round_trip() {
        let (lock, mut perm) = Seqlock::<[u32; 3]>::new_pair(Snapshot::from_id(1).pack());
        let mut dst = Snapshot::from_id(0).pack();
        assert!(lock.try_read_into(&mut dst));
        assert_eq!(Snapshot::unpack(dst), Snapshot::from_id(1));

        let next = Snapshot::from_id(42).pack();
        lock.write_ref(&mut perm, &next);
        assert!(lock.read_into(&mut dst));
        assert_eq!(Snapshot::unpack(dst), Snapshot::from_id(42));
        assert_eq!(
            lock.try_read_with(|&words| Snapshot::unpack(words)),
            Some(Snapshot::from_id(42))
        );
        assert_eq!(
            lock.read_with(|&words| Snapshot::unpack(words)),
            Some(Snapshot::from_id(42))
        );

        // Simulate an in-progress write (odd sequence): destination must remain untouched
        // and read_with closures must not be invoked.
        lock.core
            .seq
            .store(lock.sequence().wrapping_add(1), Ordering::Release);
        assert!(!lock.try_read_into(&mut dst));
        assert!(!lock.read_into(&mut dst));
        assert_eq!(lock.try_read_with(|_| panic!("must not run")), None);
        assert_eq!(lock.read_with(|_| panic!("must not run")), None);
        assert_eq!(dst, next);
    }

    #[test]
    fn init_in_place_initializes_words_and_delivers_writer_perm() {
        use pin_init::Init as _;

        let (init, mut perm) = Seqlock::<[u32; 3], ()>::init_in_place(|words| {
            assert_eq!(*words, [0, 0, 0]);
            words[0] = 11;
            words[2] = 33;
        });
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for `Seqlock<[u32; 3], ()>`,
        // and `__init` is infallible so `storage` is initialized on return.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.read(), Some([11, 0, 33]));
        lock.write(&mut perm, [44, 55, 66]);
        assert_eq!(lock.read(), Some([44, 55, 66]));
    }

    #[test]
    fn shared_writer_round_trip_and_send_sync() {
        fn assert_send_sync<T: Send + Sync>() {}

        assert_eq!(size_of::<SharedWriter>(), 0);
        assert_send_sync::<SharedWriter>();
        assert_send_sync::<Seqlock<[u32; 3], SharedWriter>>();
        assert_send_sync::<Seqlock<u8, SharedWriter>>();

        let lock = Seqlock::new_shared(Snapshot::from_id(3).pack());
        assert_eq!(lock.sequence(), 0);
        assert_eq!(
            lock.read().map(Snapshot::unpack),
            Some(Snapshot::from_id(3))
        );

        let next = Snapshot::from_id(19).pack();
        lock.write_ref_shared(&next);
        assert_eq!(lock.sequence(), 2);
        assert_eq!(
            lock.read().map(Snapshot::unpack),
            Some(Snapshot::from_id(19))
        );

        lock.write_shared(Snapshot::from_id(27).pack());
        assert_eq!(lock.sequence(), 4);
        assert_eq!(
            lock.try_read().map(Snapshot::unpack),
            Some(Snapshot::from_id(27))
        );

        let byte_lock = Seqlock::new_shared(0x12_u8);
        byte_lock.write_ref_shared(&0x34);
        assert_eq!(byte_lock.read(), Some(0x34));
        byte_lock.write_shared(0x56);
        assert_eq!(byte_lock.read(), Some(0x56));
    }

    #[test]
    fn concurrent_shared_writers_and_readers_preserve_invariants() {
        const WRITERS: u32 = 4;
        const WRITES_PER_WRITER: u32 = 5_000;
        const READERS: usize = 2;

        let lock = Arc::new(Seqlock::<[u32; 3], SharedWriter>::new_shared(
            Snapshot::from_id(0).pack(),
        ));
        let done = Arc::new(AtomicFlag::new(false));

        let readers: Vec<_> = (0..READERS)
            .map(|_| {
                let lock = Arc::clone(&lock);
                let done = Arc::clone(&done);
                thread::spawn(move || {
                    while !done.is_set() {
                        if let Some(words) = lock.try_read() {
                            Snapshot::unpack(words).check_invariants();
                        }
                        if let Some(snap) = lock.try_read_with(|&words| Snapshot::unpack(words)) {
                            snap.check_invariants();
                        }
                    }
                })
            })
            .collect();

        let writers: Vec<_> = (0..WRITERS)
            .map(|worker| {
                let lock = Arc::clone(&lock);
                thread::spawn(move || {
                    let base = worker * WRITES_PER_WRITER;
                    for i in 1..=WRITES_PER_WRITER {
                        let packed = Snapshot::from_id(base + i).pack();
                        if i % 2 == 0 {
                            lock.write_ref_shared(&packed);
                        } else {
                            lock.write_shared(packed);
                        }
                    }
                })
            })
            .collect();

        for writer in writers {
            writer.join().expect("shared writer thread finished");
        }
        done.set();
        for reader in readers {
            reader.join().expect("reader thread finished");
        }

        assert_eq!(lock.sequence(), WRITERS * WRITES_PER_WRITER * 2);
        assert_eq!(lock.sequence() & 1, 0);
        Snapshot::unpack(lock.read().expect("final snapshot readable")).check_invariants();
    }

    #[test]
    fn init_in_place_shared_initializes_words() {
        use pin_init::Init as _;

        let init = Seqlock::<[u32; 3], SharedWriter>::init_in_place_shared(|words| {
            assert_eq!(*words, [0, 0, 0]);
            words[0] = 7;
            words[1] = 8;
        });
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for `Seqlock<[u32; 3], SharedWriter>`,
        // and `__init` is infallible so `storage` is initialized on return.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.sequence(), 0);
        assert_eq!(lock.read(), Some([7, 8, 0]));
        lock.write_shared([10, 20, 30]);
        assert_eq!(lock.read(), Some([10, 20, 30]));
    }

    #[test]
    fn init_in_place_zeroed_and_unwritten_work() {
        use pin_init::Init as _;

        let (zero_init, mut zero_perm) = Seqlock::<Option<u64>, ()>::init_in_place_zeroed();
        let mut zero_storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `zero_storage` is exclusively owned and `__init` is infallible.
        let zero_lock = unsafe {
            let _ok = zero_init.__init(pin_init::PinUninit::new(&mut zero_storage));
            zero_storage.assume_init_ref()
        };
        assert_eq!(zero_lock.sequence(), 0);
        assert_eq!(zero_lock.read(), Some(None));
        zero_lock.write(&mut zero_perm, Some(55));
        assert_eq!(zero_lock.read(), Some(Some(55)));
        assert_eq!(zero_lock.sequence(), 2);

        let (init, mut perm) = Seqlock::<u32, ()>::init_in_place_unwritten();
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned and `__init` is infallible.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.sequence(), 1);
        assert_eq!(lock.try_read(), None);
        assert_eq!(lock.read(), None);

        lock.write(&mut perm, 42);
        assert_eq!(lock.read(), Some(42));
        assert_eq!(lock.sequence(), 4);

        let zero_shared_init = Seqlock::<[u32; 2], SharedWriter>::init_in_place_zeroed_shared();
        let mut zero_shared_storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `zero_shared_storage` is exclusively owned and `__init` is infallible.
        let zero_shared = unsafe {
            let _ok = zero_shared_init.__init(pin_init::PinUninit::new(&mut zero_shared_storage));
            zero_shared_storage.assume_init_ref()
        };
        assert_eq!(zero_shared.sequence(), 0);
        assert_eq!(zero_shared.read(), Some([0, 0]));

        let unwritten_shared_init =
            Seqlock::<[u32; 2], SharedWriter>::init_in_place_unwritten_shared();
        let mut unwritten_shared_storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `unwritten_shared_storage` is exclusively owned and `__init` is infallible.
        let unwritten_shared = unsafe {
            let _ok = unwritten_shared_init
                .__init(pin_init::PinUninit::new(&mut unwritten_shared_storage));
            unwritten_shared_storage.assume_init_ref()
        };
        assert_eq!(unwritten_shared.sequence(), 1);
        assert_eq!(unwritten_shared.try_read(), None);
        assert_eq!(unwritten_shared.read(), None);
        unwritten_shared.write_shared([3, 4]);
        assert_eq!(unwritten_shared.read(), Some([3, 4]));
        assert_eq!(unwritten_shared.sequence(), 4);
    }

    #[test]
    fn init_zeroed_in_place_patches_unwritten_and_word_array_seqlocks() {
        use pin_init::PtrPinWith as _;

        struct PatchedHolder {
            unwritten: Seqlock<u32, ()>,
            unwritten_shared: Seqlock<[u32; 2], SharedWriter>,
            words: Seqlock<[u32; 3], ()>,
            words_shared: Seqlock<[u32; 3], SharedWriter>,
            zeroed_word: AtomicU32,
        }

        let (unwritten, mut unwritten_perm) = Seqlock::<u32, ()>::init_in_place_unwritten();
        let unwritten_shared = Seqlock::<[u32; 2], SharedWriter>::init_in_place_unwritten_shared();
        let (words, mut words_perm) = Seqlock::<[u32; 3], ()>::init_in_place(|buf| {
            assert_eq!(*buf, [0, 0, 0]);
            buf[0] = 11;
            buf[2] = 33;
        });
        let words_shared = Seqlock::<[u32; 3], SharedWriter>::init_in_place_shared(|buf| {
            assert_eq!(*buf, [0, 0, 0]);
            buf[1] = 88;
        });

        let holder = match crate::rust_alloc::boxed::Box::pin_with::<_, core::convert::Infallible>(
            crate::init_zeroed_in_place!(PatchedHolder {
                    zeroed {
                        unwritten: unwritten,
                        unwritten_shared: unwritten_shared,
                        words: words,
                        words_shared: words_shared,
                        zeroed_word: pin_init::zeroed(),
                    },
                }
            ),
        ) {
            Ok(value) => value,
            Err(never) => match never {},
        };

        assert_eq!(holder.zeroed_word.load(Ordering::Relaxed), 0);

        assert_eq!(holder.unwritten.sequence(), 1);
        assert_eq!(holder.unwritten.try_read(), None);
        assert_eq!(holder.unwritten.read(), None);
        holder.unwritten.write_ref(&mut unwritten_perm, &42);
        assert_eq!(holder.unwritten.read(), Some(42));
        assert_eq!(holder.unwritten.sequence(), 4);

        assert_eq!(holder.unwritten_shared.sequence(), 1);
        assert_eq!(holder.unwritten_shared.try_read(), None);
        assert_eq!(holder.unwritten_shared.read(), None);
        holder.unwritten_shared.write_ref_shared(&[3, 4]);
        assert_eq!(holder.unwritten_shared.read(), Some([3, 4]));
        assert_eq!(holder.unwritten_shared.sequence(), 4);

        assert_eq!(holder.words.sequence(), 0);
        assert_eq!(holder.words.read(), Some([11, 0, 33]));
        holder.words.write_ref(&mut words_perm, &[44, 55, 66]);
        assert_eq!(holder.words.read(), Some([44, 55, 66]));
        assert_eq!(holder.words.sequence(), 2);

        assert_eq!(holder.words_shared.sequence(), 0);
        assert_eq!(holder.words_shared.read(), Some([0, 88, 0]));
        holder.words_shared.write_ref_shared(&[7, 8, 9]);
        assert_eq!(holder.words_shared.read(), Some([7, 8, 9]));
        assert_eq!(holder.words_shared.sequence(), 2);
    }

    #[test]
    fn versioned_borrow_tracks_the_snapshot_across_contention_and_wrap() {
        let (lock, mut perm) = Seqlock::<u32, VersionTag>::new_pair(10);
        lock.core.seq.store(u32::MAX - 1, Ordering::Release);
        let prior = lock.version();
        assert_eq!(lock.read_with_version(|v, n| (v, *n)), Some((prior, 10)));
        lock.core.seq.store(u32::MAX, Ordering::Release);
        assert_eq!(
            lock.read_with_version(|_, _| panic!("writer active")),
            None::<()>
        );
        lock.core.seq.store(u32::MAX - 1, Ordering::Release);
        lock.write(&mut perm, 25);
        assert_eq!(
            lock.read_with_version(|v, n| (v, *n)),
            Some((SeqlockVersion::INITIAL, 25))
        );
    }

    #[test]
    fn read_with_if_updated_advances_cursor_and_skips_unchanged() {
        struct Tag;
        let (lock, mut perm) = Seqlock::<u32, Tag>::new_pair(10);
        let mut cursor = SeqlockVersion::<Tag>::UNINITIALIZED;
        assert_eq!(lock.read_with_if_updated(&mut cursor, |v| *v + 1), Some(11));
        assert_eq!(cursor, SeqlockVersion::<Tag>::INITIAL);
        assert_eq!(lock.read_with_if_updated(&mut cursor, |v| *v + 1), None);

        let v2 = lock.write_version(&mut perm, 25);
        assert_eq!(lock.read_with_if_updated(&mut cursor, |v| *v * 2), Some(50));
        assert_eq!(cursor, v2);
        assert_eq!(lock.read_with_if_updated(&mut cursor, |v| *v * 2), None);
    }

    #[test]
    fn unwritten_is_distinct_from_a_write_even_after_wrap() {
        let (lock, mut writer) = Seqlock::<u32, VersionTag>::new_unwritten();
        let mut slot = core::mem::MaybeUninit::uninit();
        assert_eq!(lock.read_into_uninit_checked(&mut slot), Ok(None));
        lock.write(&mut writer, 7);
        assert_eq!(
            lock.read_into_uninit_checked(&mut slot).unwrap().copied(),
            Some(7)
        );

        lock.core.seq.store(u32::MAX - 1, Ordering::Release);
        lock.write(&mut writer, 8);
        assert_eq!(lock.sequence(), 0);
        assert_eq!(
            lock.read_into_uninit_checked(&mut slot).unwrap().copied(),
            Some(8)
        );

        let odd = lock.core.begin_publish();
        assert_eq!(
            lock.read_into_uninit_checked(&mut slot),
            Err(super::ReadContended)
        );
        assert_eq!(lock.core.end_publish(odd), 2);
    }
}
