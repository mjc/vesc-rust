//! Single-owner heap-friendly interior mutability cell guarded by a zero-sized
//! capability token and a 1-byte reentrancy flag.

use core::cell::UnsafeCell;
use core::marker::PhantomData;

use super::{AtomicFlag, ConsumerPerm, ProducerPerm};
use crate::pin_init;

/// Zero-sized capability token paired with an [`OwnerCell`].
///
/// Only constructible via [`OwnerCell::new_pair`] or
/// [`OwnerCell::init_in_place`]. It is neither `Copy` nor `Clone`, enforcing
/// single-owner discipline at the type level while keeping worker state inside
/// shared heap storage instead of on the worker thread's stack.
pub struct OwnerPerm<Tag = ()>(PhantomData<fn(Tag) -> Tag>);

struct BorrowGuard<'a>(&'a AtomicFlag);

impl<'a> BorrowGuard<'a> {
    fn claim(flag: &'a AtomicFlag) -> Option<Self> {
        flag.try_claim().then(|| Self(flag))
    }
}

impl Drop for BorrowGuard<'_> {
    fn drop(&mut self) {
        self.0.clear();
    }
}

/// A single-owner interior-mutability cell for storing large worker state in
/// shared runtime payloads without an OS mutex or worker-stack allocation.
///
/// Type parameter `Tag` pairs each cell with its [`OwnerPerm<Tag>`] token at
/// compile time. At runtime, a 1-byte [`AtomicFlag`] rejects overlapping or
/// reentrant borrows (for example, if safe code swaps tokens between two
/// distinct `OwnerCell<T, Tag>` instances sharing the same `Tag`) by returning
/// `None` without panicking or aliasing.
pub struct OwnerCell<T, Tag = ()> {
    borrowed: AtomicFlag,
    data: UnsafeCell<T>,
    _tag: PhantomData<fn(Tag) -> Tag>,
}

// SAFETY: `OwnerCell` owns a `T` and transfers `T` values across threads;
// `T: Send` guarantees that transfer is sound.
unsafe impl<T: Send, Tag> Send for OwnerCell<T, Tag> {}

// SAFETY: All shared access goes through `try_borrow`, which requires an
// exclusive `Acquire`/`Release` claim on `borrowed` before forming `&mut T`,
// so at most one thread can access `T` at a time. `T: Send` guarantees moving
// exclusive access between threads is sound.
unsafe impl<T: Send, Tag> Sync for OwnerCell<T, Tag> {}

impl<T, Tag> OwnerCell<T, Tag> {
    /// Construct a new `OwnerCell` containing `value` alongside its unique
    /// [`OwnerPerm`].
    #[must_use]
    pub fn new_pair(value: T) -> (Self, OwnerPerm<Tag>) {
        (
            Self {
                borrowed: AtomicFlag::new(false),
                data: UnsafeCell::new(value),
                _tag: PhantomData,
            },
            OwnerPerm(PhantomData),
        )
    }

    /// Initialize a new `OwnerCell` directly in place without staging `T` on
    /// the stack, returning the initializer alongside its unique [`OwnerPerm`].
    ///
    /// `data` is initialized before `borrowed` and `_tag` are written so an
    /// unwinding initializer leaves the remaining fields untouched.
    ///
    /// Requires `T: Unpin` because [`Self::with_mut`] hands out unpinned
    /// `&mut T`:
    ///
    /// ```compile_fail
    /// use core::marker::PhantomPinned;
    /// use vescpkg_rs::sync::OwnerCell;
    ///
    /// struct NotUnpin(PhantomPinned);
    ///
    /// let _ = OwnerCell::<NotUnpin>::init_in_place(NotUnpin(PhantomPinned));
    /// ```
    #[must_use]
    pub fn init_in_place<I>(
        init: I,
    ) -> (
        impl pin_init::Init<Self, core::convert::Infallible>,
        OwnerPerm<Tag>,
    )
    where
        T: Unpin,
        I: pin_init::Init<T, core::convert::Infallible>,
    {
        (
            OwnerCellInit {
                inner: init,
                _marker: PhantomData,
            },
            OwnerPerm(PhantomData),
        )
    }

    /// Initialize a new `OwnerCell` in place from an [`pin_init::AlreadyZeroedInit`]
    /// initializer, preserving [`pin_init::AlreadyZeroedInit`] for enclosing
    /// [`crate::init_zeroed_in_place!`] blocks.
    #[must_use]
    pub fn init_in_place_zeroed<I>(
        init: I,
    ) -> (impl pin_init::AlreadyZeroedInit<Self>, OwnerPerm<Tag>)
    where
        T: Unpin,
        I: pin_init::AlreadyZeroedInit<T>,
    {
        (
            OwnerCellInit {
                inner: init,
                _marker: PhantomData,
            },
            OwnerPerm(PhantomData),
        )
    }

    /// Run `f` with exclusive mutable access to the inner value if the cell is
    /// not already borrowed.
    ///
    /// Returns `None` without calling `f` or panicking if another borrow is
    /// currently active (for example, via crossed tokens sharing the same
    /// `Tag`).
    pub fn with_mut<R>(
        &self,
        _perm: &mut OwnerPerm<Tag>,
        f: impl FnOnce(&mut T) -> R,
    ) -> Option<R> {
        self.try_borrow(f)
    }

    fn try_borrow<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        let _guard = BorrowGuard::claim(&self.borrowed)?;
        // SAFETY: `try_claim` transitioned `borrowed` from `false` to `true`
        // with `Ordering::Acquire`, excluding all other borrows until
        // `_guard` drops with `Ordering::Release`. `get_mut` and `into_inner`
        // require exclusive access to `self`, so no aliasing reference exists.
        Some(f(unsafe { &mut *self.data.get() }))
    }

    /// Return an exclusive mutable reference to the inner value.
    #[must_use]
    pub fn get_mut(&mut self) -> &mut T {
        self.data.get_mut()
    }

    /// Consume the cell and return its inner value.
    #[must_use]
    pub fn into_inner(self) -> T {
        self.data.into_inner()
    }
}

/// A single pending sample shared by an existing producer and consumer.
/// Publishing replaces any unread sample. Neither endpoint waits for the other.
pub struct LatestValue<T, P, C> {
    pending: AtomicFlag,
    slot: OwnerCell<T, (P, C)>,
}

impl<T: Default, P, C> Default for LatestValue<T, P, C> {
    fn default() -> Self {
        Self {
            pending: AtomicFlag::new(false),
            slot: OwnerCell::new_pair(T::default()).0,
        }
    }
}

impl<T: Copy, P, C> LatestValue<T, P, C> {
    /// Return false on contention, leaving the prior sample intact.
    #[must_use]
    pub fn try_publish(&self, _tx: &mut ProducerPerm<P>, value: T) -> bool {
        self.slot
            .try_borrow(|slot| {
                *slot = value;
                self.pending.set();
            })
            .is_some()
    }

    /// Check for an unread sample without taking the slot.
    #[must_use]
    pub fn has_pending(&self) -> bool {
        self.pending.is_set()
    }

    /// Consume the latest pending value in place. A busy slot stays pending.
    pub fn consume(&self, _rx: &mut ConsumerPerm<C>, f: impl FnOnce(&T)) {
        let _ = self.slot.try_borrow(|slot| {
            if self.has_pending() {
                self.pending.clear();
                f(slot);
            }
        });
    }
}

/// In-place initializer for an [`OwnerCell`] and its inner value.
struct OwnerCellInit<T, Tag, I> {
    inner: I,
    _marker: PhantomData<fn(Tag) -> (T, Tag)>,
}

impl<T: Unpin, Tag, I: pin_init::Init<T, core::convert::Infallible>>
    pin_init::Init<OwnerCell<T, Tag>, core::convert::Infallible> for OwnerCellInit<T, Tag, I>
{
    #[inline]
    fn __init(
        self,
        mut slot: pin_init::PinUninit<'_, OwnerCell<T, Tag>>,
    ) -> pin_init::InitResult<'_, OwnerCell<T, Tag>, core::convert::Infallible> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: `ptr` points to exclusively owned, uninitialized
        // `OwnerCell<T, Tag>` storage. Initializing `data` first ensures that
        // unwinding leaves `borrowed` and `_tag` untouched.
        unsafe {
            let data_slot = pin_init::PinUninit::new(
                &mut *(&raw mut (*ptr).data).cast::<core::mem::MaybeUninit<T>>(),
            );
            let _ = pin_init::unwrap_infallible(self.inner.__init(data_slot));
            (&raw mut (*ptr).borrowed).write(AtomicFlag::new(false));
            (&raw mut (*ptr)._tag).write(PhantomData);
            Ok(slot.init_ok())
        }
    }
}

// SAFETY: zeroed `borrowed` is `AtomicFlag::new(false)`, `_tag` is a zero-sized
// marker, and the inner initializer completes `data` from its zeroed bytes.
unsafe impl<T: Unpin, Tag, I: pin_init::AlreadyZeroedInit<T>>
    pin_init::AlreadyZeroedInit<OwnerCell<T, Tag>> for OwnerCellInit<T, Tag, I>
{
    #[inline]
    unsafe fn __init_on_zeroed(
        self,
        mut slot: pin_init::PinUninit<'_, OwnerCell<T, Tag>>,
    ) -> pin_init::InitOk<'_, OwnerCell<T, Tag>> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: the caller promises the complete OwnerCell slot is zeroed;
        // the `data` field is therefore a zeroed slot for `T`.
        let data_slot = unsafe {
            pin_init::PinUninit::new(
                &mut *(&raw mut (*ptr).data).cast::<core::mem::MaybeUninit<T>>(),
            )
        };
        // SAFETY: forwarded from this implementation's caller contract.
        let _ = unsafe { self.inner.__init_on_zeroed(data_slot) };
        // SAFETY: zero represents a valid false AtomicFlag, `data` is initialized,
        // and `_tag` is zero-sized.
        unsafe { slot.init_ok() }
    }
}

#[cfg(test)]
mod tests {
    use core::mem::size_of;
    use core::sync::atomic::{AtomicUsize, Ordering};
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use std::sync::{Arc, Barrier};
    use std::thread;

    use super::{OwnerCell, OwnerPerm};

    struct DropCounter(Arc<AtomicUsize>);

    impl Drop for DropCounter {
        fn drop(&mut self) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn latest_value_excludes_overlapping_access_and_consumes_once() {
        let slot = super::LatestValue::<u32, (), ()>::default();
        let (_, mut tx, mut rx) = crate::sync::SpscQueue::<(), 1>::new_parts();
        assert!(!slot.has_pending());
        slot.consume(&mut rx, |_| panic!("no publication yet"));
        assert!(slot.try_publish(&mut tx, 7));
        assert!(slot.try_publish(&mut tx, 9));
        slot.slot
            .try_borrow(|_| {
                slot.consume(&mut rx, |_| panic!("producer still holds the slot"));
                assert!(!slot.try_publish(&mut tx, 11));
            })
            .unwrap();
        assert!(slot.has_pending());
        let mut received = None;
        slot.consume(&mut rx, |value| {
            assert!(!slot.try_publish(&mut tx, 13));
            received = Some(*value);
        });
        assert_eq!(received, Some(9));
        assert!(!slot.has_pending());
        slot.consume(&mut rx, |_| panic!("already consumed"));
        assert!(slot.try_publish(&mut tx, 15));
        slot.consume(&mut rx, |value| received = Some(*value));
        assert_eq!(received, Some(15));
    }

    #[test]
    fn owner_perm_is_zero_sized_and_types_are_send_sync() {
        fn assert_send_sync<T: Send + Sync>() {}

        assert_eq!(size_of::<OwnerPerm<()>>(), 0);
        assert_eq!(size_of::<OwnerPerm<[u8; 256]>>(), 0);
        assert_send_sync::<OwnerPerm<()>>();
        assert_send_sync::<OwnerPerm<u64>>();
        assert_send_sync::<OwnerCell<u64, ()>>();
        assert_send_sync::<OwnerCell<[u32; 8], u64>>();
    }

    #[test]
    fn with_mut_get_mut_and_into_inner_round_trip() {
        struct StateTag;

        let (mut cell, mut perm) = OwnerCell::<u32, StateTag>::new_pair(10);
        assert_eq!(
            cell.with_mut(&mut perm, |value| {
                *value += 5;
                *value * 2
            }),
            Some(30)
        );
        *cell.get_mut() += 7;
        assert_eq!(cell.with_mut(&mut perm, |value| *value), Some(22));
        assert_eq!(cell.into_inner(), 22);
    }

    #[test]
    fn with_mut_exclusive_mutation_across_threads() {
        struct WorkerTag;

        let (cell, mut perm) = OwnerCell::<[u32; 4], WorkerTag>::new_pair([0; 4]);
        let cell = Arc::new(cell);

        for round in 1..=4_u32 {
            let worker_cell = Arc::clone(&cell);
            let handle = thread::spawn(move || {
                let updated = worker_cell.with_mut(&mut perm, |data| {
                    for (idx, word) in data.iter_mut().enumerate() {
                        *word += round + u32::try_from(idx).expect("index fits in u32");
                    }
                    *data
                });
                assert!(updated.is_some());
                perm
            });
            perm = handle.join().expect("worker thread finished");
        }

        assert_eq!(
            cell.with_mut(&mut perm, |data| *data),
            Some([10, 14, 18, 22])
        );
    }

    #[test]
    fn crossed_same_tag_tokens_return_none_without_aliasing() {
        struct SharedTag;

        let (cell_a, mut perm_a) = OwnerCell::<u32, SharedTag>::new_pair(1);
        let (_cell_b, mut perm_b) = OwnerCell::<u32, SharedTag>::new_pair(2);
        let cell = Arc::new(cell_a);
        let entered = Arc::new(Barrier::new(2));
        let checked = Arc::new(Barrier::new(2));

        let holder_cell = Arc::clone(&cell);
        let holder_entered = Arc::clone(&entered);
        let holder_checked = Arc::clone(&checked);
        let holder = thread::spawn(move || {
            let result = holder_cell.with_mut(&mut perm_a, |value| {
                *value = 42;
                holder_entered.wait();
                holder_checked.wait();
                *value
            });
            assert_eq!(result, Some(42));
            perm_a
        });

        entered.wait();
        assert_eq!(
            cell.with_mut(&mut perm_b, |_| panic!("must not alias active borrow")),
            None
        );
        checked.wait();

        let _perm_a = holder.join().expect("holder thread finished");
        assert_eq!(
            cell.with_mut(&mut perm_b, |value| {
                *value += 1;
                *value
            }),
            Some(43)
        );
    }

    #[test]
    fn unwind_inside_with_mut_clears_borrowed_flag() {
        let (cell, mut perm) = OwnerCell::<u32, ()>::new_pair(5);
        let result = catch_unwind(AssertUnwindSafe(|| {
            let _ = cell.with_mut(&mut perm, |value| {
                *value = 99;
                panic!("simulated unwind");
            });
        }));
        assert!(result.is_err());
        assert_eq!(cell.with_mut(&mut perm, |value| *value), Some(99));
    }

    #[test]
    fn drop_runs_exactly_once() {
        let drops = Arc::new(AtomicUsize::new(0));
        {
            let (cell, mut perm) =
                OwnerCell::<DropCounter, ()>::new_pair(DropCounter(Arc::clone(&drops)));
            assert_eq!(cell.with_mut(&mut perm, |_| 1), Some(1));
            assert_eq!(drops.load(Ordering::Relaxed), 0);
        }
        assert_eq!(drops.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn init_in_place_initializes_without_stack_staging() {
        use crate::pin_init::{self, Init as _};

        let drops = Arc::new(AtomicUsize::new(0));
        let drops_for_init = Arc::clone(&drops);
        let value_init =
            pin_init::init_from_closure(move |mut slot: pin_init::PinUninit<'_, DropCounter>| {
                slot.get_mut().write(DropCounter(drops_for_init));
                // SAFETY: `slot` was just written with a valid `DropCounter`.
                Ok(unsafe { slot.init_ok() })
            });

        let (init, mut perm) = OwnerCell::<DropCounter, ()>::init_in_place(value_init);
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for `OwnerCell<DropCounter, ()>`,
        // and `__init` is infallible so `storage` is initialized on return.
        unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            {
                let cell = storage.assume_init_ref();
                assert_eq!(cell.with_mut(&mut perm, |_| 7), Some(7));
                assert_eq!(drops.load(Ordering::Relaxed), 0);
            }
            storage.assume_init_drop();
        }
        assert_eq!(drops.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn init_in_place_unwind_does_not_drop_uninitialized_value() {
        use super::AtomicFlag;
        use crate::pin_init::{self, Init as _};

        let drops = Arc::new(AtomicUsize::new(0));
        let drops_for_init = Arc::clone(&drops);
        let should_panic = Arc::new(AtomicFlag::new(true));
        let should_panic_for_init = Arc::clone(&should_panic);
        let panicking_init =
            pin_init::init_from_closure(move |mut slot: pin_init::PinUninit<'_, DropCounter>| {
                let guard = DropCounter(drops_for_init);
                assert!(!should_panic_for_init.is_set(), "init boom");
                slot.get_mut().write(guard);
                // SAFETY: `slot` was just written with a valid `DropCounter`.
                Ok(unsafe { slot.init_ok() })
            });

        let (init, _perm) = OwnerCell::<DropCounter, ()>::init_in_place(panicking_init);
        let mut storage = core::mem::MaybeUninit::uninit();
        let outcome = catch_unwind(AssertUnwindSafe(|| {
            // SAFETY: `storage` is exclusively owned, valid for
            // `OwnerCell<DropCounter, ()>`, and is never read after the unwind.
            let _ok = init.__init(unsafe { pin_init::PinUninit::new(&mut storage) });
        }));
        assert!(outcome.is_err());
        assert_eq!(drops.load(Ordering::Relaxed), 1);
    }
}
