//! Wait-free single-producer single-consumer (SPSC) ring buffer.

use core::cell::UnsafeCell;
use core::fmt;
use core::marker::PhantomData;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicUsize, Ordering};

use super::AtomicFlag;
use crate::pin_init;

/// Zero-sized capability token granting producer access to an [`SpscQueue`].
///
/// This token is intentionally neither `Copy` nor `Clone` so that a single
/// token enforces single-producer discipline in the type system.
pub struct ProducerPerm<P = ()>(PhantomData<fn(P) -> P>);

/// Zero-sized capability token granting consumer access to an [`SpscQueue`].
///
/// This token is intentionally neither `Copy` nor `Clone` so that a single
/// token enforces single-consumer discipline in the type system.
pub struct ConsumerPerm<C = ()>(PhantomData<fn(C) -> C>);

/// Error returned when [`SpscQueue::push`] cannot enqueue an item.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpscPushError<T> {
    /// The queue already holds all `N` elements.
    Full(T),
    /// Another producer call is currently active on this queue instance.
    Contended(T),
}

impl<T> SpscPushError<T> {
    /// Consume the error and return the rejected item.
    #[must_use]
    pub fn into_inner(self) -> T {
        match self {
            Self::Full(item) | Self::Contended(item) => item,
        }
    }
}

impl<T> fmt::Display for SpscPushError<T> {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Full(_) => formatter.write_str("SPSC queue is full"),
            Self::Contended(_) => formatter.write_str("SPSC queue producer is already active"),
        }
    }
}

impl<T: fmt::Debug> core::error::Error for SpscPushError<T> {}

/// RAII guard that releases an [`AtomicFlag`] claim on drop.
struct FlagGuard<'a>(&'a AtomicFlag);

impl Drop for FlagGuard<'_> {
    fn drop(&mut self) {
        self.0.clear();
    }
}

type RoleMarkers<P, C> = PhantomData<(fn(P) -> P, fn(C) -> C)>;

/// Fixed-capacity wait-free SPSC ring buffer with inline storage.
///
/// Capacity `N` is fully usable (all `N` slots can be occupied simultaneously)
/// using wrapping `head` and `tail` indices constrained to
/// `1 <= N <= usize::MAX / 2`.
///
/// Type parameters `P` and `C` act as compile-time tags tying
/// [`ProducerPerm<P>`] and [`ConsumerPerm<C>`] tokens to a queue role. At
/// runtime, 1-byte [`AtomicFlag`] guards guarantee wait-free soundness even if
/// safe code creates two queues with the same tags and crosses their tokens:
/// a concurrent duplicate push returns [`SpscPushError::Contended`], and a
/// concurrent duplicate pop returns `None`, without spinning.
pub struct SpscQueue<T, const N: usize, P = (), C = ()> {
    buf: UnsafeCell<[MaybeUninit<T>; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
    producing: AtomicFlag,
    consuming: AtomicFlag,
    _markers: RoleMarkers<P, C>,
}

// SAFETY: `SpscQueue` owns its queued `T` items and moves them across threads
// by value in `push`/`pop` (or drops them under `&mut self` in `Drop`). No
// reference to a `T` is ever shared across threads, and `P`/`C` are phantom
// tags with no stored values.
unsafe impl<T: Send, const N: usize, P, C> Send for SpscQueue<T, N, P, C> {}

// SAFETY: `push` and `pop` serialize same-role access via `producing` and
// `consuming` `AtomicFlag`s, synchronize slot ownership via `Acquire`/`Release`
// operations on `head` and `tail`, and only move `T: Send` values between
// disjoint slots. `P` and `C` are phantom tags with no stored values.
unsafe impl<T: Send, const N: usize, P, C> Sync for SpscQueue<T, N, P, C> {}

impl<T, const N: usize, P, C> SpscQueue<T, N, P, C> {
    /// Construct a new empty queue along with its unique producer and consumer
    /// permission tokens.
    ///
    /// Fails to compile if `N` is not a power of two or exceeds `usize::MAX / 2`.
    #[must_use]
    pub fn new_parts() -> (Self, ProducerPerm<P>, ConsumerPerm<C>) {
        const {
            assert!(N.is_power_of_two() && N <= (usize::MAX / 2));
        }
        let queue = Self {
            buf: UnsafeCell::new([const { MaybeUninit::uninit() }; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            producing: AtomicFlag::new(false),
            consuming: AtomicFlag::new(false),
            _markers: PhantomData,
        };
        (queue, ProducerPerm(PhantomData), ConsumerPerm(PhantomData))
    }

    /// Construct an in-place initializer for an empty queue alongside its unique
    /// producer and consumer permission tokens without staging
    /// `[MaybeUninit<T>; N]` on the caller's stack.
    ///
    /// Returns [`pin_init::ZeroedInit`] so enclosing
    /// [`crate::init_zeroed_in_place!`] blocks cover the queue in a single
    /// zero-fill with zero per-field initialization writes; standalone callers
    /// zero-fill the queue slot through `Init::__init`.
    ///
    /// Fails to compile if `N` is not a power of two or exceeds `usize::MAX / 2`.
    #[must_use]
    pub fn init_in_place() -> (
        impl pin_init::AlreadyZeroedInit<Self>,
        ProducerPerm<P>,
        ConsumerPerm<C>,
    ) {
        const {
            assert!(N.is_power_of_two() && N <= (usize::MAX / 2));
        }
        (
            pin_init::ZeroedInit::new(),
            ProducerPerm(PhantomData),
            ConsumerPerm(PhantomData),
        )
    }

    /// Push `item` into the back of the queue without blocking or spinning.
    ///
    /// # Errors
    ///
    /// Returns [`SpscPushError::Contended`] if another producer operation is
    /// already active on this queue (for example, from crossed tokens sharing
    /// the same tag `P`), or [`SpscPushError::Full`] if all `N` slots are
    /// occupied.
    pub fn push(&self, tx: &mut ProducerPerm<P>, item: T) -> Result<(), SpscPushError<T>> {
        self.push_using(tx, item, core::convert::identity)
    }

    /// Build and publish an item only after claiming a free slot. Returns
    /// false without calling the factory on contention or a full queue.
    #[must_use]
    pub fn push_with(&self, tx: &mut ProducerPerm<P>, make: impl FnOnce() -> T) -> bool {
        self.push_using(tx, make, |factory| factory()).is_ok()
    }

    fn push_using<I>(
        &self,
        _tx: &mut ProducerPerm<P>,
        item: I,
        build: impl FnOnce(I) -> T,
    ) -> Result<(), SpscPushError<I>> {
        if !self.producing.try_claim() {
            return Err(SpscPushError::Contended(item));
        }
        let _guard = FlagGuard(&self.producing);

        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail.wrapping_sub(head) >= N {
            return Err(SpscPushError::Full(item));
        }

        let item = build(item);
        let slot = tail & (N - 1);
        // SAFETY: `new_parts` guarantees `N` is a power of two `<= usize::MAX / 2`,
        // so `slot < N` and wrapping `usize` counters preserve disjointness mod `N`.
        // Holding `self.producing` excludes all other producers, and
        // `tail.wrapping_sub(head) < N` guarantees `slot` is outside the
        // consumer's active range `[head, tail)`, so no other thread aliases
        // this element. Using pointer arithmetic avoids forming a slice
        // reference that would alias slots accessed concurrently by `pop`.
        unsafe {
            self.buf
                .get()
                .cast::<MaybeUninit<T>>()
                .add(slot)
                .write(MaybeUninit::new(item));
        }
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Ok(())
    }

    /// Pop the oldest item from the front of the queue without blocking or
    /// spinning.
    ///
    /// Returns `None` if another consumer operation is already active on this
    /// queue or if the queue is currently empty.
    #[must_use]
    pub fn pop(&self, _rx: &mut ConsumerPerm<C>) -> Option<T> {
        if !self.consuming.try_claim() {
            return None;
        }
        let _guard = FlagGuard(&self.consuming);

        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head == tail {
            return None;
        }

        let slot = head & (N - 1);
        // SAFETY: `new_parts` guarantees `N` is a power of two `<= usize::MAX / 2`,
        // so `slot < N` and wrapping `usize` counters preserve disjointness mod `N`.
        // Holding `self.consuming` excludes all other consumers, and the `Acquire`
        // load of `tail` saw `head != tail`, so this slot holds an initialized `T`
        // published by the producer. `self.head` is not advanced until after the
        // read completes, so no producer can overwrite this slot concurrently.
        // Using pointer arithmetic avoids forming a slice reference that would
        // alias slots accessed by `push`.
        let item = unsafe {
            self.buf
                .get()
                .cast::<MaybeUninit<T>>()
                .add(slot)
                .read()
                .assume_init()
        };
        self.head.store(head.wrapping_add(1), Ordering::Release);
        Some(item)
    }

    /// Discard the published prefix in constant time. A concurrent push
    /// published after the tail snapshot remains available. Returns false if
    /// another consumer holds the queue. Items must need no drop glue.
    #[must_use]
    pub fn discard_pending(&self, _rx: &mut ConsumerPerm<C>) -> bool {
        const { assert!(!core::mem::needs_drop::<T>()) }
        if !self.consuming.try_claim() {
            return false;
        }
        let _guard = FlagGuard(&self.consuming);
        self.head
            .store(self.tail.load(Ordering::Acquire), Ordering::Release);
        true
    }

    /// Return whether the queue appears empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Return an approximate snapshot of the number of queued elements,
    /// clamped to `self.capacity()`.
    #[must_use]
    pub fn len(&self) -> usize {
        let head = self.head.load(Ordering::Acquire);
        let tail = self.tail.load(Ordering::Acquire);
        tail.wrapping_sub(head).min(N)
    }

    /// Return the fixed capacity `N` of the queue.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }
}

impl<T, const N: usize, P, C> Drop for SpscQueue<T, N, P, C> {
    fn drop(&mut self) {
        let mut head = *self.head.get_mut();
        let tail = *self.tail.get_mut();
        let base = self.buf.get_mut().as_mut_ptr();
        while head != tail {
            let slot = head & (N - 1);
            head = head.wrapping_add(1);
            *self.head.get_mut() = head;
            // SAFETY: `&mut self` guarantees exclusive access with no active
            // producer or consumer. `new_parts` guarantees `N` is a power of
            // two `<= usize::MAX / 2`, so `slot < N` and every index in the
            // wrapping range `head..tail` maps to a distinct initialized `T`.
            // `self.head` is advanced before dropping so the slot is no longer
            // marked live.
            unsafe {
                (*base.add(slot)).assume_init_drop();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::pin_init;
    use core::cell::Cell;
    use core::marker::PhantomData;
    use core::mem::size_of;
    use core::sync::atomic::{AtomicUsize, Ordering};
    use std::format;
    use std::sync::Arc;
    use std::thread;

    use super::{ConsumerPerm, ProducerPerm, SpscPushError, SpscQueue};

    struct TagA;
    #[allow(dead_code)]
    struct NonSendTag(PhantomData<*const ()>);
    #[allow(dead_code)]
    struct SendOnlyItem(Cell<u32>);

    #[derive(Debug)]
    struct DropTracker {
        drops: Arc<AtomicUsize>,
        dropped_mask: Arc<AtomicUsize>,
        id: usize,
    }

    impl DropTracker {
        fn new(drops: &Arc<AtomicUsize>, dropped_mask: &Arc<AtomicUsize>, id: usize) -> Self {
            Self {
                drops: Arc::clone(drops),
                dropped_mask: Arc::clone(dropped_mask),
                id,
            }
        }
    }

    impl Drop for DropTracker {
        fn drop(&mut self) {
            self.drops.fetch_add(1, Ordering::Relaxed);
            let prev = self
                .dropped_mask
                .fetch_or(1_usize << self.id, Ordering::Relaxed);
            let id = self.id;
            assert_eq!(prev & (1_usize << id), 0, "item {id} dropped twice");
        }
    }

    #[derive(Debug)]
    struct ZstDrop;

    static ZST_DROPS: AtomicUsize = AtomicUsize::new(0);

    impl Drop for ZstDrop {
        fn drop(&mut self) {
            ZST_DROPS.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn perm_tokens_are_zst_and_send_sync() {
        assert_eq!(size_of::<ProducerPerm>(), 0);
        assert_eq!(size_of::<ConsumerPerm>(), 0);
        assert_eq!(size_of::<ProducerPerm<TagA>>(), 0);
        assert_eq!(size_of::<ConsumerPerm<TagA>>(), 0);
        assert_eq!(size_of::<ProducerPerm<NonSendTag>>(), 0);
        assert_eq!(size_of::<ConsumerPerm<NonSendTag>>(), 0);

        assert_send_sync::<ProducerPerm>();
        assert_send_sync::<ConsumerPerm>();
        assert_send_sync::<ProducerPerm<NonSendTag>>();
        assert_send_sync::<ConsumerPerm<NonSendTag>>();
        assert_send_sync::<SpscQueue<u32, 4>>();
        assert_send_sync::<SpscQueue<SendOnlyItem, 4, NonSendTag, NonSendTag>>();
    }

    #[test]
    fn discard_keeps_a_push_that_is_still_being_built() {
        let (queue, mut tx, mut rx) = SpscQueue::<u32, 4>::new_parts();
        queue.push(&mut tx, 1).unwrap();
        assert!(queue.push_with(&mut tx, || {
            assert!(queue.discard_pending(&mut rx));
            2
        }));
        assert_eq!(queue.pop(&mut rx), Some(2));
        assert!(queue.is_empty());
    }

    #[test]
    fn fifo_ordering_and_full_empty_boundaries() {
        let (queue, mut tx, mut rx) = SpscQueue::<u32, 4>::new_parts();
        assert_eq!(queue.capacity(), 4);
        assert!(queue.is_empty());
        assert_eq!(queue.len(), 0);
        assert_eq!(queue.pop(&mut rx), None);

        for value in 1_u32..=4 {
            assert_eq!(queue.push(&mut tx, value), Ok(()));
            assert_eq!(queue.len(), usize::try_from(value).expect("fits in usize"));
            assert!(!queue.is_empty());
        }

        let err = queue.push(&mut tx, 5).expect_err("queue should be full");
        assert_eq!(err, SpscPushError::Full(5));
        assert_eq!(format!("{err}"), "SPSC queue is full");
        let _: &dyn core::error::Error = &err;
        assert_eq!(err.into_inner(), 5);
        assert_eq!(queue.len(), 4);

        for expected in 1_u32..=4 {
            assert_eq!(queue.pop(&mut rx), Some(expected));
        }
        assert!(queue.is_empty());
        assert_eq!(queue.len(), 0);
        assert_eq!(queue.pop(&mut rx), None);
    }

    #[test]
    fn wraparound_across_more_than_four_times_capacity() {
        const CAP: usize = 8;
        const TOTAL: u32 = 53;

        let (queue, mut tx, mut rx) = SpscQueue::<u32, CAP>::new_parts();
        // Start right before `usize::MAX` to verify wrapping counter transitions preserve slot disjointness.
        let near_wrap = usize::MAX - 3;
        queue.head.store(near_wrap, Ordering::Relaxed);
        queue.tail.store(near_wrap, Ordering::Relaxed);
        let mut next_push = 0_u32;
        let mut next_pop = 0_u32;

        while next_pop < TOTAL {
            while next_push < TOTAL && queue.len() < CAP {
                assert_eq!(queue.push(&mut tx, next_push), Ok(()));
                next_push += 1;
            }
            let burst = if next_pop % 2 == 0 { 2 } else { 3 };
            for _ in 0..burst {
                if next_pop >= TOTAL {
                    break;
                }
                assert_eq!(queue.pop(&mut rx), Some(next_pop));
                next_pop += 1;
            }
        }

        assert!(queue.is_empty());
        assert_eq!(queue.pop(&mut rx), None);
    }

    #[test]
    fn single_slot_queue_handles_repeated_cycles() {
        let (queue, mut tx, mut rx) = SpscQueue::<u32, 1>::new_parts();
        assert_eq!(queue.capacity(), 1);
        assert_eq!(queue.pop(&mut rx), None);

        for value in 0_u32..16 {
            assert_eq!(queue.push(&mut tx, value), Ok(()));
            assert_eq!(queue.len(), 1);
            assert!(!queue.is_empty());
            assert_eq!(
                queue.push(&mut tx, value + 100),
                Err(SpscPushError::Full(value + 100))
            );
            assert_eq!(queue.pop(&mut rx), Some(value));
            assert!(queue.is_empty());
            assert_eq!(queue.pop(&mut rx), None);
        }
    }

    #[test]
    fn drop_counts_remaining_non_copy_items_across_wraparound() {
        let drops = Arc::new(AtomicUsize::new(0));
        let dropped_mask = Arc::new(AtomicUsize::new(0));
        let (queue, mut tx, mut rx) = SpscQueue::<DropTracker, 8>::new_parts();

        for id in 0_usize..6 {
            assert!(
                queue
                    .push(&mut tx, DropTracker::new(&drops, &dropped_mask, id))
                    .is_ok()
            );
        }
        assert_eq!(drops.load(Ordering::Relaxed), 0);

        let first = queue.pop(&mut rx).expect("item 0");
        assert_eq!(first.id, 0);
        drop(first);
        let second = queue.pop(&mut rx).expect("item 1");
        assert_eq!(second.id, 1);
        drop(second);
        assert_eq!(drops.load(Ordering::Relaxed), 2);

        for id in 6_usize..10 {
            assert!(
                queue
                    .push(&mut tx, DropTracker::new(&drops, &dropped_mask, id))
                    .is_ok()
            );
        }
        assert_eq!(queue.len(), 8);
        assert_eq!(drops.load(Ordering::Relaxed), 2);

        drop(queue);
        assert_eq!(drops.load(Ordering::Relaxed), 10);
        assert_eq!(dropped_mask.load(Ordering::Relaxed), (1_usize << 10) - 1);
    }

    #[test]
    fn zst_items_track_count_and_drop() {
        let (unit_queue, mut tx, mut rx) = SpscQueue::<(), 4>::new_parts();
        assert_eq!(unit_queue.push(&mut tx, ()), Ok(()));
        assert_eq!(unit_queue.push(&mut tx, ()), Ok(()));
        assert_eq!(unit_queue.push(&mut tx, ()), Ok(()));
        assert_eq!(unit_queue.push(&mut tx, ()), Ok(()));
        assert_eq!(unit_queue.push(&mut tx, ()), Err(SpscPushError::Full(())));
        assert_eq!(unit_queue.len(), 4);
        assert_eq!(unit_queue.pop(&mut rx), Some(()));
        assert_eq!(unit_queue.pop(&mut rx), Some(()));
        assert_eq!(unit_queue.pop(&mut rx), Some(()));
        assert_eq!(unit_queue.pop(&mut rx), Some(()));
        assert_eq!(unit_queue.pop(&mut rx), None);

        ZST_DROPS.store(0, Ordering::Relaxed);
        let (drop_queue, mut dtx, mut drx) = SpscQueue::<ZstDrop, 4>::new_parts();
        assert!(drop_queue.push(&mut dtx, ZstDrop).is_ok());
        assert!(drop_queue.push(&mut dtx, ZstDrop).is_ok());
        assert!(drop_queue.push(&mut dtx, ZstDrop).is_ok());
        drop(drop_queue.pop(&mut drx));
        assert_eq!(ZST_DROPS.load(Ordering::Relaxed), 1);
        assert!(drop_queue.push(&mut dtx, ZstDrop).is_ok());
        drop(drop_queue);
        assert_eq!(ZST_DROPS.load(Ordering::Relaxed), 4);
    }

    #[test]
    fn lazy_push_constructs_only_for_a_free_claimed_slot() {
        let (queue, mut tx, mut rx) = SpscQueue::<u32, 1>::new_parts();
        queue.producing.set();
        assert!(!queue.push_with(&mut tx, || panic!("busy")));
        queue.producing.clear();
        assert!(queue.push_with(&mut tx, || 7));
        assert!(!queue.push_with(&mut tx, || panic!("full")));
        assert_eq!(queue.pop(&mut rx), Some(7));
        assert!(queue.push_with(&mut tx, || 9));
        assert_eq!(queue.pop(&mut rx), Some(9));
    }

    #[test]
    fn contended_guards_return_immediately_without_mutating_state() {
        let (queue, mut tx, mut rx) = SpscQueue::<u32, 4, TagA, TagA>::new_parts();
        assert_eq!(queue.push(&mut tx, 42), Ok(()));

        queue.producing.set();
        let err = queue
            .push(&mut tx, 99)
            .expect_err("producer should be contended");
        assert_eq!(err, SpscPushError::Contended(99));
        assert_eq!(format!("{err}"), "SPSC queue producer is already active");
        let _: &dyn core::error::Error = &err;
        assert_eq!(err.into_inner(), 99);
        assert_eq!(queue.len(), 1);
        queue.producing.clear();

        queue.consuming.set();
        assert_eq!(queue.pop(&mut rx), None);
        assert_eq!(queue.len(), 1);
        queue.consuming.clear();

        assert_eq!(queue.pop(&mut rx), Some(42));
        assert!(queue.is_empty());
    }

    #[test]
    fn multithreaded_spsc_stress_transfers_100k_sequential_items() {
        const COUNT: u64 = 100_000;

        let (queue, mut tx, mut rx) = SpscQueue::<u64, 16>::new_parts();
        let queue = Arc::new(queue);
        let producer_queue = Arc::clone(&queue);

        let producer = thread::spawn(move || {
            for value in 0..COUNT {
                let mut item = value;
                loop {
                    match producer_queue.push(&mut tx, item) {
                        Ok(()) => break,
                        Err(SpscPushError::Full(returned)) => {
                            item = returned;
                            core::hint::spin_loop();
                        }
                        Err(SpscPushError::Contended(_)) => {
                            panic!("single producer must never contend");
                        }
                    }
                }
            }
        });

        for expected in 0..COUNT {
            loop {
                if let Some(actual) = queue.pop(&mut rx) {
                    assert_eq!(actual, expected);
                    break;
                }
                core::hint::spin_loop();
            }
        }

        producer.join().expect("producer thread finished");
        assert!(queue.is_empty());
        assert_eq!(queue.len(), 0);
    }

    #[test]
    fn init_in_place_large_element_push_pop_round_trip() {
        use pin_init::Init as _;
        use std::boxed::Box;

        let (init, mut tx, mut rx) = SpscQueue::<[u8; 256], 8>::init_in_place();
        let mut storage = Box::<SpscQueue<[u8; 256], 8>>::new_uninit();
        // SAFETY: `storage` is exclusively owned, valid for
        // `SpscQueue<[u8; 256], 8>`, and `__init` is infallible so `storage`
        // is initialized on return.
        let queue = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init()
        };

        assert_eq!(queue.capacity(), 8);
        assert!(queue.is_empty());
        assert_eq!(queue.len(), 0);
        assert_eq!(queue.pop(&mut rx), None);

        for tag in 0_u8..8 {
            assert_eq!(queue.push(&mut tx, [tag; 256]), Ok(()));
        }
        assert_eq!(queue.len(), 8);
        assert_eq!(
            queue.push(&mut tx, [9; 256]),
            Err(SpscPushError::Full([9; 256]))
        );

        for expected in 0_u8..8 {
            assert_eq!(queue.pop(&mut rx), Some([expected; 256]));
        }
        assert!(queue.is_empty());
        assert_eq!(queue.pop(&mut rx), None);
    }

    #[test]
    fn init_in_place_empty_drop_never_drops_uninit_slots() {
        use pin_init::Init as _;
        use std::boxed::Box;

        let drops = Arc::new(AtomicUsize::new(0));
        let dropped_mask = Arc::new(AtomicUsize::new(0));
        let (init, _tx, _rx) = SpscQueue::<DropTracker, 8>::init_in_place();
        let mut storage = Box::<SpscQueue<DropTracker, 8>>::new_uninit();
        // SAFETY: `storage` is exclusively owned, valid for
        // `SpscQueue<DropTracker, 8>`, and `__init` is infallible so `storage`
        // is initialized on return.
        let queue = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init()
        };

        assert!(queue.is_empty());
        assert_eq!(queue.len(), 0);
        drop(queue);
        assert_eq!(drops.load(Ordering::Relaxed), 0);
        assert_eq!(dropped_mask.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn init_in_place_partial_drop_drops_only_queued_items() {
        use pin_init::Init as _;
        use std::boxed::Box;

        let drops = Arc::new(AtomicUsize::new(0));
        let dropped_mask = Arc::new(AtomicUsize::new(0));
        let (init, mut tx, mut rx) = SpscQueue::<DropTracker, 8>::init_in_place();
        let mut storage = Box::<SpscQueue<DropTracker, 8>>::new_uninit();
        // SAFETY: `storage` is exclusively owned, valid for
        // `SpscQueue<DropTracker, 8>`, and `__init` is infallible so `storage`
        // is initialized on return.
        let queue = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init()
        };

        for id in 0_usize..5 {
            assert!(
                queue
                    .push(&mut tx, DropTracker::new(&drops, &dropped_mask, id))
                    .is_ok()
            );
        }
        assert_eq!(drops.load(Ordering::Relaxed), 0);

        let first = queue.pop(&mut rx).expect("item 0");
        assert_eq!(first.id, 0);
        drop(first);
        let second = queue.pop(&mut rx).expect("item 1");
        assert_eq!(second.id, 1);
        drop(second);
        assert_eq!(drops.load(Ordering::Relaxed), 2);
        assert_eq!(dropped_mask.load(Ordering::Relaxed), 0b0_0011);

        drop(queue);
        assert_eq!(drops.load(Ordering::Relaxed), 5);
        assert_eq!(dropped_mask.load(Ordering::Relaxed), (1_usize << 5) - 1);
    }
}
