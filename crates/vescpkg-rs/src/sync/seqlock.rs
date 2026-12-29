//! Allocation-free single-writer, multi-reader sequence lock.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::mem::{MaybeUninit, size_of};
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering, fence};

use super::AtomicFlag;

/// Maximum number of attempts performed by [`Seqlock::read`].
const MAX_READ_ATTEMPTS: usize = 8;

/// Zero-sized write capability paired with a [`Seqlock`].
///
/// Only constructible via [`Seqlock::new_pair`]. It is neither `Copy` nor
/// `Clone`, ensuring a single writer handle is handed out per lock at the type
/// level.
pub struct WriterPerm<Tag = ()>(PhantomData<*const Tag>);

// SAFETY: `WriterPerm<Tag>` is a zero-sized capability token that owns no
// `Tag` value; transferring ownership between threads cannot alias data.
unsafe impl<Tag> Send for WriterPerm<Tag> {}

// SAFETY: `WriterPerm<Tag>` has no interior mutability and `Seqlock::write`
// requires `&mut WriterPerm<Tag>`, so sharing `&WriterPerm<Tag>` is inert.
unsafe impl<Tag> Sync for WriterPerm<Tag> {}

#[repr(C, align(4))]
struct AlignedStorage<T>(UnsafeCell<MaybeUninit<T>>);

#[repr(C, align(4))]
struct AlignedBuf<T>(MaybeUninit<T>);

struct WriteGuard<'a>(&'a AtomicFlag);

impl Drop for WriteGuard<'_> {
    fn drop(&mut self) {
        self.0.clear();
    }
}

/// Number of full 4-byte words in `T`.
const fn word_count<T>() -> usize {
    size_of::<T>() / size_of::<u32>()
}

/// Number of trailing bytes in `T` after full 4-byte words.
const fn tail_count<T>() -> usize {
    size_of::<T>() % size_of::<u32>()
}

/// Atomically copy `size_of::<T>()` bytes from `src` into `dst`.
///
/// # Safety
/// - `src` must be valid for reads of `size_of::<T>()` bytes, aligned to at
///   least 4 bytes, and any concurrent writes must use matching `AtomicU32`
///   word and `AtomicU8` tail operations at the same offsets.
/// - `dst` must be valid for exclusive writes of `size_of::<T>()` bytes and
///   aligned to at least 4 bytes.
/// - `src` and `dst` must not overlap.
#[inline]
unsafe fn read_storage<T>(src: *mut MaybeUninit<T>, dst: *mut T) {
    let words = word_count::<T>();
    let tail = tail_count::<T>();
    let src_words = src.cast::<u32>();
    let dst_words = dst.cast::<u32>();

    for i in 0..words {
        // SAFETY: Caller guarantees `src` and `dst` are 4-byte aligned,
        // non-overlapping, and cover `size_of::<T>()` bytes, with
        // `i * 4 + 4 <= size_of::<T>()`.
        unsafe {
            let word = AtomicU32::from_ptr(src_words.add(i)).load(Ordering::Relaxed);
            dst_words.add(i).write(word);
        }
    }

    let tail_offset = words * size_of::<u32>();
    let src_bytes = src.cast::<u8>();
    let dst_bytes = dst.cast::<u8>();

    for j in 0..tail {
        // SAFETY: Caller guarantees `src` and `dst` are non-overlapping and
        // cover `size_of::<T>()` bytes, with `tail_offset + j < size_of::<T>()`.
        unsafe {
            let byte = AtomicU8::from_ptr(src_bytes.add(tail_offset + j)).load(Ordering::Relaxed);
            dst_bytes.add(tail_offset + j).write(byte);
        }
    }
}

/// Atomically copy `size_of::<T>()` bytes from `src` into `dst`.
///
/// # Safety
/// - `src` must be valid for reads of `size_of::<T>()` bytes and aligned to at
///   least 4 bytes.
/// - `dst` must be valid for writes of `size_of::<T>()` bytes, aligned to at
///   least 4 bytes, and any concurrent accesses must use matching `AtomicU32`
///   word and `AtomicU8` tail operations at the same offsets.
/// - `src` and `dst` must not overlap.
#[inline]
unsafe fn write_storage<T>(src: *const T, dst: *mut MaybeUninit<T>) {
    let words = word_count::<T>();
    let tail = tail_count::<T>();
    let src_words = src.cast::<u32>();
    let dst_words = dst.cast::<u32>();

    for i in 0..words {
        // SAFETY: Caller guarantees `src` and `dst` are 4-byte aligned,
        // non-overlapping, and cover `size_of::<T>()` bytes, with
        // `i * 4 + 4 <= size_of::<T>()`.
        unsafe {
            let word = src_words.add(i).read();
            AtomicU32::from_ptr(dst_words.add(i)).store(word, Ordering::Relaxed);
        }
    }

    let tail_offset = words * size_of::<u32>();
    let src_bytes = src.cast::<u8>();
    let dst_bytes = dst.cast::<u8>();

    for j in 0..tail {
        // SAFETY: Caller guarantees `src` and `dst` are non-overlapping and
        // cover `size_of::<T>()` bytes, with `tail_offset + j < size_of::<T>()`.
        unsafe {
            let byte = src_bytes.add(tail_offset + j).read();
            AtomicU8::from_ptr(dst_bytes.add(tail_offset + j)).store(byte, Ordering::Relaxed);
        }
    }
}

/// An allocation-free sequence lock for publishing `Copy` snapshots.
///
/// Readers never block and never materialize torn values: `storage` is copied
/// via aligned `AtomicU32` word operations plus trailing `AtomicU8` byte
/// operations into a stack buffer, and `assume_init` is called only after
/// verifying an unchanged, even sequence number across an `Ordering::Acquire`
/// fence.
///
/// An internal [`AtomicFlag`] serializes [`Self::write`] so sequence parity
/// remains sound even if safe code swaps [`WriterPerm`] tokens between two
/// distinct `Seqlock<T, Tag>` instances sharing the same `Tag`.
pub struct Seqlock<T: Copy, Tag = ()> {
    seq: AtomicU32,
    writing: AtomicFlag,
    storage: AlignedStorage<T>,
    _tag: PhantomData<Tag>,
}

// SAFETY: `Seqlock` owns a `T` and transfers `T` values across threads;
// `T: Send` guarantees that transfer is sound.
unsafe impl<T: Copy + Send, Tag> Send for Seqlock<T, Tag> {}

// SAFETY: Readers only copy `T` values out by value (never borrowing `&T`),
// all concurrent payload accesses use matching atomic word/byte operations,
// and `writing` serializes concurrent writers.
unsafe impl<T: Copy + Send, Tag> Sync for Seqlock<T, Tag> {}

impl<T: Copy, Tag> Seqlock<T, Tag> {
    /// Create a new `Seqlock` initialized to `initial` alongside its unique
    /// [`WriterPerm`].
    #[must_use]
    pub fn new_pair(initial: T) -> (Self, WriterPerm<Tag>) {
        let mut storage = AlignedStorage(UnsafeCell::new(MaybeUninit::zeroed()));
        storage.0.get_mut().write(initial);
        (
            Self {
                seq: AtomicU32::new(0),
                writing: AtomicFlag::new(false),
                storage,
                _tag: PhantomData,
            },
            WriterPerm(PhantomData),
        )
    }

    /// Publish a new snapshot by reference without staging an extra value copy
    /// on the caller's stack.
    pub fn write_ref(&self, _perm: &mut WriterPerm<Tag>, value: &T) {
        let mut buf = AlignedBuf(MaybeUninit::<T>::zeroed());
        buf.0.write(*value);

        while !self.writing.try_claim() {
            core::hint::spin_loop();
        }
        let _guard = WriteGuard(&self.writing);

        let seq = self.seq.load(Ordering::Relaxed);
        let odd = seq.wrapping_add(1);
        self.seq.store(odd, Ordering::Relaxed);
        fence(Ordering::Release);

        // SAFETY: `self.storage` and `buf` are 4-byte aligned, non-overlapping,
        // and cover `size_of::<T>()` bytes. `WriteGuard` excludes other writers,
        // and readers use matching `AtomicU32`/`AtomicU8` loads.
        unsafe {
            write_storage(buf.0.as_ptr(), self.storage.0.get());
        }

        self.seq.store(odd.wrapping_add(1), Ordering::Release);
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

        let mut buf = AlignedBuf(MaybeUninit::<T>::zeroed());
        // SAFETY: `self.storage` and `buf` are 4-byte aligned, non-overlapping,
        // and cover `size_of::<T>()` bytes. Writers use matching
        // `AtomicU32`/`AtomicU8` stores.
        unsafe {
            read_storage(self.storage.0.get(), buf.0.as_mut_ptr());
        }

        fence(Ordering::Acquire);
        let seq2 = self.seq.load(Ordering::Relaxed);
        if seq1 != seq2 {
            return false;
        }

        // SAFETY: `seq1` was even and unchanged after the `Acquire` fence, so
        // no writer overlapped the copy and `buf` holds a complete, valid `T`.
        *dst = unsafe { buf.0.assume_init() };
        true
    }

    /// Read the current snapshot into `dst`, retrying up to 8 times on
    /// overlapping writes.
    ///
    /// Returns `true` when `dst` was updated with a consistent snapshot.
    #[must_use]
    pub fn read_into(&self, dst: &mut T) -> bool {
        for _ in 0..MAX_READ_ATTEMPTS {
            if self.try_read_into(dst) {
                return true;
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

        let mut buf = AlignedBuf(MaybeUninit::<T>::zeroed());
        // SAFETY: `self.storage` and `buf` are 4-byte aligned, non-overlapping,
        // and cover `size_of::<T>()` bytes. Writers use matching
        // `AtomicU32`/`AtomicU8` stores.
        unsafe {
            read_storage(self.storage.0.get(), buf.0.as_mut_ptr());
        }

        fence(Ordering::Acquire);
        let seq2 = self.seq.load(Ordering::Relaxed);
        if seq1 != seq2 {
            return None;
        }

        // SAFETY: `seq1` was even and unchanged after the `Acquire` fence, so
        // no writer overlapped the copy and `buf` holds a complete, valid `T`.
        Some(unsafe { buf.0.assume_init() })
    }

    /// Read the current snapshot, retrying up to 8 times on overlapping writes.
    ///
    /// Returns `None` if all attempts observe an in-progress or overlapping
    /// write.
    #[must_use]
    pub fn read(&self) -> Option<T> {
        for _ in 0..MAX_READ_ATTEMPTS {
            if let Some(value) = self.try_read() {
                return Some(value);
            }
            core::hint::spin_loop();
        }
        None
    }

    /// Return an exclusive mutable reference to the stored value.
    #[must_use]
    pub fn get_mut(&mut self) -> &mut T {
        // SAFETY: `new_pair` initializes `storage`, `write` only stores
        // complete valid `T` values, and `&mut self` guarantees exclusive access.
        unsafe { self.storage.0.get_mut().assume_init_mut() }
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

#[cfg(test)]
mod tests {
    use core::mem::{align_of, size_of};
    use core::sync::atomic::Ordering;
    use std::sync::Arc;
    use std::thread;
    use std::vec::Vec;

    use super::{AtomicFlag, Seqlock, WriterPerm};

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct PaddedSample {
        tag: u8,
        value: u32,
        active: bool,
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
    #[repr(C, align(16))]
    struct Wide {
        low: u64,
        high: u64,
    }

    #[test]
    fn writer_perm_is_zero_sized_and_types_are_send_sync() {
        fn assert_send_sync<T: Send + Sync>() {}

        assert_eq!(size_of::<WriterPerm<()>>(), 0);
        assert_eq!(size_of::<WriterPerm<u64>>(), 0);
        assert_send_sync::<WriterPerm<()>>();
        assert_send_sync::<Seqlock<u32, ()>>();
        assert_send_sync::<Seqlock<PaddedSample, ()>>();
    }

    #[test]
    fn padded_struct_round_trip() {
        let initial = (1_u8, 0x1234_5678_u32, true);
        let (lock, mut perm) = Seqlock::<_, ()>::new_pair(initial);
        assert_eq!(lock.sequence(), 0);
        assert_eq!(lock.try_read(), Some(initial));
        assert_eq!(lock.read(), Some(initial));

        let next = (0xfe_u8, 0xdead_beef_u32, false);
        lock.write(&mut perm, next);
        assert_eq!(lock.sequence(), 2);
        assert_eq!(lock.try_read(), Some(next));
        assert_eq!(lock.read(), Some(next));

        let (named_lock, mut named_perm) = Seqlock::<_, ()>::new_pair(PaddedSample {
            tag: 7,
            value: 42,
            active: true,
        });
        named_lock.write(
            &mut named_perm,
            PaddedSample {
                tag: 9,
                value: 99,
                active: false,
            },
        );
        assert_eq!(
            named_lock.read(),
            Some(PaddedSample {
                tag: 9,
                value: 99,
                active: false,
            })
        );
        assert_eq!(named_lock.sequence(), 2);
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
    fn get_mut_and_sequence_and_high_alignment() {
        let (mut lock, mut perm) = Seqlock::<Wide, ()>::new_pair(Wide { low: 1, high: 2 });
        assert!(align_of::<Seqlock<Wide, ()>>() >= align_of::<Wide>());
        assert_eq!(lock.sequence(), 0);

        let slot = lock.get_mut();
        slot.low = 10;
        slot.high = 20;
        assert_eq!(lock.sequence(), 0);
        assert_eq!(lock.read(), Some(Wide { low: 10, high: 20 }));

        lock.write(&mut perm, Wide { low: 30, high: 40 });
        assert_eq!(lock.sequence(), 2);
        assert_eq!(lock.try_read(), Some(Wide { low: 30, high: 40 }));
    }

    #[test]
    fn odd_sequence_returns_none_without_spinning_forever() {
        let (lock, _perm) = Seqlock::<u32, ()>::new_pair(77);
        lock.seq.store(1, Ordering::Release);
        assert_eq!(lock.try_read(), None);
        assert_eq!(lock.read(), None);

        lock.seq.store(2, Ordering::Release);
        assert_eq!(lock.try_read(), Some(77));
        assert_eq!(lock.read(), Some(77));
    }

    #[test]
    fn multithreaded_writer_and_four_readers_preserve_invariants() {
        struct TelemetryTag;

        const WRITES: u32 = 20_000;
        const READERS: usize = 4;

        let (lock, mut perm) = Seqlock::<Snapshot, TelemetryTag>::new_pair(Snapshot::from_id(0));
        let lock = Arc::new(lock);
        let done = Arc::new(AtomicFlag::new(false));

        let readers: Vec<_> = (0..READERS)
            .map(|_| {
                let lock = Arc::clone(&lock);
                let done = Arc::clone(&done);
                thread::spawn(move || {
                    let mut last_id = 0_u32;
                    while !done.is_set() {
                        if let Some(snap) = lock.try_read() {
                            snap.check_invariants();
                            assert!(snap.seq_id >= last_id);
                            last_id = snap.seq_id;
                        }
                    }
                    let final_snap = lock.read().expect("final snapshot readable");
                    final_snap.check_invariants();
                    assert_eq!(final_snap.seq_id, WRITES);
                })
            })
            .collect();

        for id in 1..=WRITES {
            lock.write(&mut perm, Snapshot::from_id(id));
        }
        done.set();

        for handle in readers {
            handle.join().expect("reader thread finished");
        }
        assert_eq!(lock.sequence(), WRITES * 2);
    }

    #[test]
    fn swapped_same_tag_writer_tokens_preserve_sequence_parity() {
        struct SharedTag;

        const WRITES_PER_THREAD: u32 = 5_000;

        let (lock_a, mut perm_a) = Seqlock::<Snapshot, SharedTag>::new_pair(Snapshot::from_id(0));
        let (_lock_b, mut perm_b) = Seqlock::<Snapshot, SharedTag>::new_pair(Snapshot::from_id(0));
        let lock = Arc::new(lock_a);
        let done = Arc::new(AtomicFlag::new(false));

        let reader_lock = Arc::clone(&lock);
        let reader_done = Arc::clone(&done);
        let reader = thread::spawn(move || {
            while !reader_done.is_set() {
                if let Some(snap) = reader_lock.try_read() {
                    snap.check_invariants();
                }
            }
        });

        let writer_lock_1 = Arc::clone(&lock);
        let writer_1 = thread::spawn(move || {
            for id in 1..=WRITES_PER_THREAD {
                writer_lock_1.write(&mut perm_a, Snapshot::from_id(id));
            }
        });

        let writer_lock_2 = Arc::clone(&lock);
        let writer_2 = thread::spawn(move || {
            for id in 1..=WRITES_PER_THREAD {
                writer_lock_2.write(&mut perm_b, Snapshot::from_id(id + WRITES_PER_THREAD));
            }
        });

        writer_1.join().expect("writer 1 finished");
        writer_2.join().expect("writer 2 finished");
        done.set();
        reader.join().expect("reader finished");

        assert_eq!(lock.sequence(), WRITES_PER_THREAD * 4);
        assert_eq!(lock.sequence() & 1, 0);
        lock.read()
            .expect("final snapshot readable")
            .check_invariants();
    }

    #[test]
    fn try_read_into_read_into_and_write_ref_round_trip() {
        let (lock, mut perm) = Seqlock::<Snapshot>::new_pair(Snapshot::from_id(1));
        let mut dst = Snapshot::from_id(0);
        assert!(lock.try_read_into(&mut dst));
        assert_eq!(dst, Snapshot::from_id(1));

        let next = Snapshot::from_id(42);
        lock.write_ref(&mut perm, &next);
        assert!(lock.read_into(&mut dst));
        assert_eq!(dst, next);

        // Simulate an in-progress write (odd sequence): destination must remain untouched.
        lock.seq
            .store(lock.sequence().wrapping_add(1), Ordering::Release);
        assert!(!lock.try_read_into(&mut dst));
        assert!(!lock.read_into(&mut dst));
        assert_eq!(dst, next);
    }
}
