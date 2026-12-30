//! Allocation-free single-writer, multi-reader sequence lock.

use core::marker::PhantomData;
#[cfg(feature = "in-place-init")]
use core::sync::atomic::{AtomicI8, AtomicI16, AtomicI32, AtomicIsize, AtomicU16, AtomicUsize};
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering, fence};

use super::AtomicFlag;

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
}

/// Optional extension of [`SeqlockField`] for zero-stack-staging in-place
/// default initialization via `pin_init::Init`.
#[cfg(feature = "in-place-init")]
pub trait SeqlockDefaultInit: SeqlockField {
    /// Return an infallible initializer that populates `Self::Storage` directly
    /// in destination memory without staging `Self` on the stack.
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible>;
}

/// Marker trait for [`SeqlockField::Storage`] representations whose all-zero
/// bit pattern is a valid initialized value.
///
/// # Safety
///
/// An all-zero byte pattern of length `core::mem::size_of::<Self>()` must be a
/// valid, initialized instance of `Self`.
#[cfg(feature = "in-place-init")]
pub unsafe trait ZeroableSeqlockStorage: Send + Sync {}

#[cfg(feature = "in-place-init")]
// SAFETY: The unit type has size 0 and is validly initialized by zero bytes.
unsafe impl ZeroableSeqlockStorage for () {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicU8` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicU8 {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicU16` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicU16 {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicU32` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicU32 {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicI8` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicI8 {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicI16` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicI16 {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicI32` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicI32 {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicUsize` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicUsize {}

#[cfg(feature = "in-place-init")]
// SAFETY: An all-zero bit pattern is a valid `AtomicIsize` with value `0`.
unsafe impl ZeroableSeqlockStorage for AtomicIsize {}

#[cfg(feature = "in-place-init")]
// SAFETY: Every element of `[S; N]` is `ZeroableSeqlockStorage`, so an all-zero
// bit pattern validly initializes every element.
unsafe impl<S: ZeroableSeqlockStorage, const N: usize> ZeroableSeqlockStorage for [S; N] {}

#[cfg(feature = "in-place-init")]
// SAFETY: `AtomicU8(0)` represents `None` and `S: ZeroableSeqlockStorage` is
// valid when zero-initialized.
unsafe impl<S: ZeroableSeqlockStorage> ZeroableSeqlockStorage for OptionSeqlockStorage<S> {}

#[cfg(feature = "in-place-init")]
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

/// Initialize a [`SeqlockPair`] directly in place without staging either child
/// on the stack.
#[cfg(feature = "in-place-init")]
#[doc(hidden)]
#[must_use]
pub fn init_seqlock_pair<A, B>(
    first: impl pin_init::Init<A, core::convert::Infallible>,
    second: impl pin_init::Init<B, core::convert::Infallible>,
) -> impl pin_init::Init<SeqlockPair<A, B>, core::convert::Infallible> {
    pin_init::init_from_closure(
        move |mut slot: pin_init::PinUninit<'_, SeqlockPair<A, B>>| {
            let ptr = slot.get_mut().as_mut_ptr();
            // SAFETY: `ptr` points to exclusively owned, uninitialized
            // `SeqlockPair<A, B>`. Each field is initialized exactly once and
            // both initializers are infallible.
            unsafe {
                let first_slot = pin_init::PinUninit::new(
                    &mut *(&raw mut (*ptr).first).cast::<core::mem::MaybeUninit<A>>(),
                );
                let _ = first.__init(first_slot);
                let second_slot = pin_init::PinUninit::new(
                    &mut *(&raw mut (*ptr).second).cast::<core::mem::MaybeUninit<B>>(),
                );
                let _ = second.__init(second_slot);
                Ok(slot.init_ok())
            }
        },
    )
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
/// Only constructible via [`Seqlock::new_pair`] (or the `in-place-init`
/// constructors). It is neither `Copy` nor `Clone`, ensuring a single writer
/// handle is handed out per lock at the type level.
pub struct WriterPerm<Tag = ()>(PhantomData<fn(Tag) -> Tag>);

struct WriteGuard<'a>(&'a AtomicFlag);

impl Drop for WriteGuard<'_> {
    fn drop(&mut self) {
        self.0.clear();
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
        self.lock.publish_snapshot(value);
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
    seq: AtomicU32,
    writing: AtomicFlag,
    storage: T::Storage,
    _tag: PhantomData<fn(Tag) -> Tag>,
}

impl<T: SeqlockField, Tag> Seqlock<T, Tag> {
    /// Create a new `Seqlock` initialized to `initial` alongside its unique
    /// [`WriterPerm`].
    #[must_use]
    pub fn new_pair(initial: T) -> (Self, WriterPerm<Tag>) {
        (
            Self {
                seq: AtomicU32::new(0),
                writing: AtomicFlag::new(false),
                storage: T::new_storage(&initial),
                _tag: PhantomData,
            },
            WriterPerm(PhantomData),
        )
    }

    #[inline]
    fn publish_snapshot(&self, value: &T) {
        let seq = self.seq.load(Ordering::Relaxed);
        // If a custom `SeqlockField::store_relaxed` ever unwinds leaving `seq`
        // odd, advancing by `(seq & 1) + 1` ensures the next write still enters
        // on an odd sequence number and restores even parity on completion.
        let odd = seq.wrapping_add(seq & 1).wrapping_add(1);
        self.seq.store(odd, Ordering::Relaxed);
        fence(Ordering::Release);

        T::store_relaxed(&self.storage, value);

        self.seq.store(odd.wrapping_add(1), Ordering::Release);
    }

    /// Publish a new snapshot by reference without staging an extra value copy
    /// on the caller's stack.
    ///
    /// On ARM this single-writer path never calls `yield_wait` or `sleep_us`:
    /// if the internal [`AtomicFlag`] is unexpectedly already claimed, it
    /// returns immediately without spinning so real-time contexts such as
    /// `imu_read` cannot block.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn write_ref(&self, _perm: &mut WriterPerm<Tag>, value: &T) {
        // Single-writer locks must never yield or spin on ARM so real-time
        // contexts such as `imu_read` remain structurally wait-free. If a
        // duplicate-tag token unexpectedly overlaps this write on ARM, fail
        // closed without touching sequence parity; on host tests, spin so
        // concurrent crossed-token tests preserve every write.
        #[cfg(target_arch = "arm")]
        if !self.writing.try_claim() {
            return;
        }
        #[cfg(not(target_arch = "arm"))]
        while !self.writing.try_claim() {
            core::hint::spin_loop();
        }
        let _guard = WriteGuard(&self.writing);
        self.publish_snapshot(value);
    }

    /// Publish a new snapshot, synchronizing with concurrent readers.
    pub fn write(&self, perm: &mut WriterPerm<Tag>, value: T) {
        self.write_ref(perm, &value);
    }

    /// Attempt a single wait-free read of the current snapshot into `dst`,
    /// leaving `dst` untouched if a write is in progress or overlaps this read.
    ///
    /// Returns `true` when `dst` was updated with a consistent snapshot.
    #[must_use]
    pub fn try_read_into(&self, dst: &mut T) -> bool {
        let seq1 = self.seq.load(Ordering::Acquire);
        if seq1 & 1 != 0 {
            return false;
        }

        let value = T::load_relaxed(&self.storage);
        fence(Ordering::Acquire);
        let seq2 = self.seq.load(Ordering::Relaxed);
        if seq1 == seq2 {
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
        for _ in 0..MAX_READ_ATTEMPTS {
            let seq1 = self.seq.load(Ordering::Acquire);
            if seq1 & 1 == 0 {
                let value = T::load_relaxed(&self.storage);
                fence(Ordering::Acquire);
                let seq2 = self.seq.load(Ordering::Relaxed);
                if seq1 == seq2 {
                    *dst = value;
                    return true;
                }
            }
            core::hint::spin_loop();
        }
        false
    }

    /// Attempt a single wait-free read of the current snapshot.
    ///
    /// Returns `None` if a write is in progress or overlapped this read.
    #[must_use]
    pub fn try_read(&self) -> Option<T> {
        let seq1 = self.seq.load(Ordering::Acquire);
        if seq1 & 1 != 0 {
            return None;
        }

        let value = T::load_relaxed(&self.storage);
        fence(Ordering::Acquire);
        let seq2 = self.seq.load(Ordering::Relaxed);
        (seq1 == seq2).then_some(value)
    }

    /// Read the current snapshot, retrying up to 8 times on overlapping writes.
    ///
    /// Returns `None` if all attempts observe an in-progress or overlapping
    /// write.
    #[must_use]
    pub fn read(&self) -> Option<T> {
        for _ in 0..MAX_READ_ATTEMPTS {
            let seq1 = self.seq.load(Ordering::Acquire);
            if seq1 & 1 == 0 {
                let value = T::load_relaxed(&self.storage);
                fence(Ordering::Acquire);
                let seq2 = self.seq.load(Ordering::Relaxed);
                if seq1 == seq2 {
                    return Some(value);
                }
            }
            core::hint::spin_loop();
        }
        None
    }

    /// Attempt a single wait-free read, passing a consistent snapshot by
    /// reference to `f`.
    ///
    /// Returns `None` without calling `f` if a write is in progress or
    /// overlapped this read.
    #[must_use]
    pub fn try_read_with<R>(&self, f: impl FnOnce(&T) -> R) -> Option<R> {
        let seq1 = self.seq.load(Ordering::Acquire);
        if seq1 & 1 != 0 {
            return None;
        }

        let value = T::load_relaxed(&self.storage);
        fence(Ordering::Acquire);
        let seq2 = self.seq.load(Ordering::Relaxed);
        if seq1 == seq2 { Some(f(&value)) } else { None }
    }

    /// Read the current snapshot by reference, retrying up to 8 times on
    /// overlapping writes before calling `f`.
    ///
    /// Returns `None` without calling `f` if all attempts observe an
    /// in-progress or overlapping write.
    #[must_use]
    pub fn read_with<R>(&self, f: impl FnOnce(&T) -> R) -> Option<R> {
        for _ in 0..MAX_READ_ATTEMPTS {
            let seq1 = self.seq.load(Ordering::Acquire);
            if seq1 & 1 == 0 {
                let value = T::load_relaxed(&self.storage);
                fence(Ordering::Acquire);
                let seq2 = self.seq.load(Ordering::Relaxed);
                if seq1 == seq2 {
                    return Some(f(&value));
                }
            }
            core::hint::spin_loop();
        }
        None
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
    /// Even values indicate a quiescent snapshot; odd values indicate an active
    /// write.
    #[must_use]
    pub fn sequence(&self) -> u32 {
        self.seq.load(Ordering::Acquire)
    }
}

impl<T: SeqlockField> Seqlock<T, SharedWriter> {
    /// Create a new shared-writer `Seqlock` initialized to `initial`.
    ///
    /// Writers publish updates via [`Self::write_shared`] or
    /// [`Self::write_ref_shared`] without a [`WriterPerm`] token; concurrent
    /// writers are serialized by the lock's internal 1-byte [`AtomicFlag`].
    #[must_use]
    pub fn new_shared(initial: T) -> Self {
        Self::new_pair(initial).0
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn acquire_shared_guard(&self) -> WriteGuard<'_> {
        // Shared writers may preempt each other on single-core Cortex-M4
        // ChibiOS; yielding prevents a busy-wait spinlock deadlock.
        while !self.writing.try_claim() {
            crate::runtime::yield_wait();
        }
        WriteGuard(&self.writing)
    }

    /// Acquire the shared write guard (yielding on contention) and pass an
    /// exclusive [`SharedSeqlockWriter`] to `f`.
    ///
    /// Callers that need a monotonic generation counter or dependent metadata
    /// synchronized with snapshot publication can compute it inside `f` so
    /// concurrent shared writers cannot publish generations out of order.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn with_shared_writer<R>(&self, f: impl FnOnce(&mut SharedSeqlockWriter<'_, T>) -> R) -> R {
        let guard = self.acquire_shared_guard();
        let mut writer = SharedSeqlockWriter {
            lock: self,
            _guard: guard,
        };
        f(&mut writer)
    }

    /// Publish a new snapshot by reference without a [`WriterPerm`],
    /// serializing concurrent writers with the internal [`AtomicFlag`] and
    /// yielding on contention.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn write_ref_shared(&self, value: &T) {
        let _guard = self.acquire_shared_guard();
        self.publish_snapshot(value);
    }

    /// Publish a new snapshot without a [`WriterPerm`], serializing concurrent
    /// writers with the internal [`AtomicFlag`] and yielding on contention.
    pub fn write_shared(&self, value: T) {
        self.write_ref_shared(&value);
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockField, Tag> Seqlock<T, Tag> {
    /// Initialize a `Seqlock` directly in place using a [`pin_init::Init`]
    /// initializer for `T::Storage`, returning its paired [`WriterPerm`].
    #[must_use]
    pub fn init_in_place_with<I>(
        storage_init: I,
    ) -> (
        impl pin_init::Init<Self, core::convert::Infallible>,
        WriterPerm<Tag>,
    )
    where
        I: pin_init::Init<T::Storage, core::convert::Infallible>,
    {
        let init = pin_init::init_from_closure(move |mut slot: pin_init::PinUninit<'_, Self>| {
            let ptr = slot.get_mut().as_mut_ptr();
            // SAFETY: `ptr` points to exclusively owned, uninitialized
            // `Seqlock<T, Tag>` storage. Each field is initialized exactly once
            // via `&raw mut`, and `storage_init` is infallible.
            unsafe {
                let storage_slot = pin_init::PinUninit::new(
                    &mut *(&raw mut (*ptr).storage).cast::<core::mem::MaybeUninit<T::Storage>>(),
                );
                let _ = storage_init.__init(storage_slot);
                (&raw mut (*ptr).seq).write(AtomicU32::new(0));
                (&raw mut (*ptr).writing).write(AtomicFlag::new(false));
                (&raw mut (*ptr)._tag).write(PhantomData);
                Ok(slot.init_ok())
            }
        });
        (init, WriterPerm(PhantomData))
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockField, Tag> Seqlock<T, Tag>
where
    T::Storage: ZeroableSeqlockStorage,
{
    fn init_in_place_zeroed_with_seq(
        initial_seq: u32,
    ) -> (
        impl pin_init::Init<Self, core::convert::Infallible>,
        WriterPerm<Tag>,
    ) {
        let init = pin_init::init_from_closure(move |mut slot: pin_init::PinUninit<'_, Self>| {
            let ptr = slot.get_mut().as_mut_ptr();
            // SAFETY: `ptr` points to exclusively owned, uninitialized
            // `Seqlock<T, Tag>` storage. `T::Storage: ZeroableSeqlockStorage`
            // guarantees all-zero bytes are a valid `T::Storage`, and each
            // remaining field is initialized exactly once via `&raw mut`.
            unsafe {
                (&raw mut (*ptr).storage).write_bytes(0, 1);
                (&raw mut (*ptr).seq).write(AtomicU32::new(initial_seq));
                (&raw mut (*ptr).writing).write(AtomicFlag::new(false));
                (&raw mut (*ptr)._tag).write(PhantomData);
                Ok(slot.init_ok())
            }
        });
        (init, WriterPerm(PhantomData))
    }

    /// Initialize a `Seqlock` directly in place with all-zero atomic storage
    /// and sequence number `0`, returning its paired [`WriterPerm`].
    ///
    /// Intended for types where all-zero atomic storage represents a valid
    /// initial snapshot (such as zero-default structs).
    #[must_use]
    pub fn init_in_place_zeroed() -> (
        impl pin_init::Init<Self, core::convert::Infallible>,
        WriterPerm<Tag>,
    ) {
        Self::init_in_place_zeroed_with_seq(0)
    }

    /// Initialize a `Seqlock` directly in place with all-zero atomic storage
    /// and an odd initial sequence number (`1`), returning its paired
    /// [`WriterPerm`].
    ///
    /// Readers return `None` until the first [`Self::write`] or
    /// [`Self::write_ref`] publishes a real snapshot, which advances `seq`
    /// from `1` to `3` to `4`.
    #[must_use]
    pub fn init_in_place_unwritten() -> (
        impl pin_init::Init<Self, core::convert::Infallible>,
        WriterPerm<Tag>,
    ) {
        Self::init_in_place_zeroed_with_seq(1)
    }

    /// Initialize a `Seqlock` directly in place with all-zero atomic storage
    /// and sequence number `0`, delivering its paired [`WriterPerm`] through
    /// `on_perm` before returning the initializer.
    #[must_use]
    pub fn init_in_place_zeroed_on_perm(
        on_perm: impl FnOnce(WriterPerm<Tag>),
    ) -> impl pin_init::Init<Self, core::convert::Infallible> {
        let (init, perm) = Self::init_in_place_zeroed();
        on_perm(perm);
        init
    }

    /// Initialize a `Seqlock` directly in place with all-zero atomic storage
    /// and an odd initial sequence number (`1`), delivering its paired
    /// [`WriterPerm`] through `on_perm` before returning the initializer.
    #[must_use]
    pub fn init_in_place_unwritten_on_perm(
        on_perm: impl FnOnce(WriterPerm<Tag>),
    ) -> impl pin_init::Init<Self, core::convert::Infallible> {
        let (init, perm) = Self::init_in_place_unwritten();
        on_perm(perm);
        init
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockField> Seqlock<T, SharedWriter>
where
    T::Storage: ZeroableSeqlockStorage,
{
    /// Initialize a shared-writer `Seqlock` directly in place with all-zero
    /// atomic storage and sequence number `0`.
    ///
    /// Intended for types where all-zero atomic storage represents a valid
    /// initial snapshot (such as zero-default structs).
    #[must_use]
    pub fn init_in_place_zeroed_shared() -> impl pin_init::Init<Self, core::convert::Infallible> {
        Self::init_in_place_zeroed().0
    }

    /// Initialize a shared-writer `Seqlock` directly in place with all-zero
    /// atomic storage and an odd initial sequence number (`1`).
    ///
    /// Readers return `None` until the first [`Self::write_shared`] or
    /// [`Self::write_ref_shared`] publishes a real snapshot.
    #[must_use]
    pub fn init_in_place_unwritten_shared() -> impl pin_init::Init<Self, core::convert::Infallible>
    {
        Self::init_in_place_unwritten().0
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockDefaultInit, Tag> Seqlock<T, Tag> {
    /// Initialize a `Seqlock` directly in place from `T`'s field-wise default
    /// initializer without staging `T` on the stack, returning its paired
    /// [`WriterPerm`].
    #[must_use]
    pub fn init_in_place_default() -> (
        impl pin_init::Init<Self, core::convert::Infallible>,
        WriterPerm<Tag>,
    ) {
        Self::init_in_place_with(T::init_storage_default())
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockDefaultInit> Seqlock<T, SharedWriter> {
    /// Initialize a shared-writer `Seqlock` directly in place from `T`'s
    /// field-wise default initializer without staging `T` on the stack.
    #[must_use]
    pub fn init_in_place_default_shared() -> impl pin_init::Init<Self, core::convert::Infallible> {
        Self::init_in_place_default().0
    }
}

#[cfg(feature = "in-place-init")]
impl<const N: usize, Tag> Seqlock<[u32; N], Tag> {
    /// Initialize a word-array `Seqlock` directly in place without staging
    /// `[u32; N]` on the stack, zeroing the payload before invoking `fill` and
    /// delivering its paired [`WriterPerm`] through `on_perm`.
    #[must_use]
    pub fn init_in_place(
        fill: impl FnOnce(&mut [u32; N]),
        on_perm: impl FnOnce(WriterPerm<Tag>),
    ) -> impl pin_init::Init<Self, core::convert::Infallible> {
        const {
            assert!(core::mem::size_of::<AtomicU32>() == core::mem::size_of::<u32>());
            assert!(core::mem::align_of::<AtomicU32>() == core::mem::align_of::<u32>());
        }
        pin_init::init_from_closure(move |mut slot: pin_init::PinUninit<'_, Self>| {
            let ptr = slot.get_mut().as_mut_ptr();
            // SAFETY: `ptr` points to exclusively owned, uninitialized
            // `Seqlock<[u32; N], Tag>` storage. `AtomicU32` has the exact same
            // size and alignment as `u32`, all-zeros is a valid `[AtomicU32; N]`
            // and `[u32; N]`, exclusive access holds before `slot.init_ok()`,
            // and `Seqlock` has no `Drop` implementation.
            unsafe {
                let storage_ptr = &raw mut (*ptr).storage;
                storage_ptr.write_bytes(0, 1);
                fill(&mut *storage_ptr.cast::<[u32; N]>());
                (&raw mut (*ptr).seq).write(AtomicU32::new(0));
                (&raw mut (*ptr).writing).write(AtomicFlag::new(false));
                (&raw mut (*ptr)._tag).write(PhantomData);
                on_perm(WriterPerm(PhantomData));
                Ok(slot.init_ok())
            }
        })
    }
}

#[cfg(feature = "in-place-init")]
impl<const N: usize> Seqlock<[u32; N], SharedWriter> {
    /// Initialize a word-array shared-writer `Seqlock` directly in place
    /// without staging `[u32; N]` on the stack, zeroing the payload before
    /// invoking `fill`.
    #[must_use]
    pub fn init_in_place_shared(
        fill: impl FnOnce(&mut [u32; N]),
    ) -> impl pin_init::Init<Self, core::convert::Infallible> {
        Self::init_in_place(fill, |_| ())
    }
}

#[cfg(test)]
mod tests {
    use core::mem::{align_of, size_of};
    use core::sync::atomic::{AtomicU32, Ordering};
    use std::sync::Arc;
    use std::thread;
    use std::vec::Vec;

    use super::{AtomicFlag, Seqlock, SeqlockField, SeqlockPair, SharedWriter, WriterPerm};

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
        lock.seq.store(1, Ordering::Release);
        assert_eq!(lock.try_read(), None);

        lock.write(&mut perm, 99);
        assert_eq!(lock.sequence(), 4);
        assert_eq!(lock.sequence() & 1, 0);
        assert_eq!(lock.read(), Some(99));

        lock.seq.store(u32::MAX, Ordering::Release);
        lock.write(&mut perm, 123);
        assert_eq!(lock.sequence(), 2);
        assert_eq!(lock.read(), Some(123));
    }

    #[test]
    fn odd_sequence_returns_none_without_spinning_forever() {
        let (lock, _perm) = Seqlock::<u32, ()>::new_pair(77);
        lock.seq.store(1, Ordering::Release);
        assert_eq!(lock.try_read(), None);
        assert_eq!(lock.read(), None);
        assert_eq!(lock.try_read_with(|&v| v), None);
        assert_eq!(lock.read_with(|&v| v), None);

        lock.seq.store(2, Ordering::Release);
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
        lock.seq
            .store(lock.sequence().wrapping_add(1), Ordering::Release);
        assert!(!lock.try_read_into(&mut dst));
        assert!(!lock.read_into(&mut dst));
        assert_eq!(lock.try_read_with(|_| panic!("must not run")), None);
        assert_eq!(lock.read_with(|_| panic!("must not run")), None);
        assert_eq!(dst, next);
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn init_in_place_initializes_words_and_delivers_writer_perm() {
        use core::cell::Cell;
        use pin_init::Init as _;

        let perm_slot = Cell::new(None);
        let init = Seqlock::<[u32; 3], ()>::init_in_place(
            |words| {
                assert_eq!(*words, [0, 0, 0]);
                words[0] = 11;
                words[2] = 33;
            },
            |perm| perm_slot.set(Some(perm)),
        );
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for `Seqlock<[u32; 3], ()>`,
        // and `__init` is infallible so `storage` is initialized on return.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.read(), Some([11, 0, 33]));
        let mut perm = perm_slot.take().expect("writer perm delivered");
        lock.write(&mut perm, [44, 55, 66]);
        assert_eq!(lock.read(), Some([44, 55, 66]));
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn init_in_place_default_and_shared_work() {
        use pin_init::Init as _;

        let (init, mut perm) = Seqlock::<Option<u64>, ()>::init_in_place_default();
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned and `__init` is infallible.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.read(), Some(None));
        lock.write(&mut perm, Some(77));
        assert_eq!(lock.read(), Some(Some(77)));

        let shared_init = Seqlock::<[u32; 4], SharedWriter>::init_in_place_default_shared();
        let mut shared_storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `shared_storage` is exclusively owned and `__init` is infallible.
        let shared = unsafe {
            let _ok = shared_init.__init(pin_init::PinUninit::new(&mut shared_storage));
            shared_storage.assume_init_ref()
        };
        assert_eq!(shared.read(), Some([0, 0, 0, 0]));
        shared.write_shared([1, 2, 3, 4]);
        assert_eq!(shared.read(), Some([1, 2, 3, 4]));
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

    #[cfg(feature = "in-place-init")]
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

    #[cfg(feature = "in-place-init")]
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

        let zero_perm_slot = core::cell::Cell::new(None);
        let zero_on_perm_init = Seqlock::<u32, ()>::init_in_place_zeroed_on_perm(|perm| {
            zero_perm_slot.set(Some(perm));
        });
        let mut zero_on_perm_storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `zero_on_perm_storage` is exclusively owned and `__init` is infallible.
        let zero_on_perm_lock = unsafe {
            let _ok = zero_on_perm_init.__init(pin_init::PinUninit::new(&mut zero_on_perm_storage));
            zero_on_perm_storage.assume_init_ref()
        };
        assert_eq!(zero_on_perm_lock.sequence(), 0);
        assert_eq!(zero_on_perm_lock.read(), Some(0));
        let mut zero_on_perm = zero_perm_slot.take().expect("zeroed writer perm delivered");
        zero_on_perm_lock.write(&mut zero_on_perm, 9);
        assert_eq!(zero_on_perm_lock.read(), Some(9));

        let unwritten_perm_slot = core::cell::Cell::new(None);
        let unwritten_on_perm_init = Seqlock::<u32, ()>::init_in_place_unwritten_on_perm(|perm| {
            unwritten_perm_slot.set(Some(perm));
        });
        let mut unwritten_on_perm_storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `unwritten_on_perm_storage` is exclusively owned and `__init` is infallible.
        let unwritten_on_perm_lock = unsafe {
            let _ok = unwritten_on_perm_init
                .__init(pin_init::PinUninit::new(&mut unwritten_on_perm_storage));
            unwritten_on_perm_storage.assume_init_ref()
        };
        assert_eq!(unwritten_on_perm_lock.sequence(), 1);
        assert_eq!(unwritten_on_perm_lock.try_read(), None);
        let mut unwritten_on_perm = unwritten_perm_slot
            .take()
            .expect("unwritten writer perm delivered");
        unwritten_on_perm_lock.write(&mut unwritten_on_perm, 12);
        assert_eq!(unwritten_on_perm_lock.read(), Some(12));
        assert_eq!(unwritten_on_perm_lock.sequence(), 4);
    }
}
