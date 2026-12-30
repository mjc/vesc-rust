//! Minimal `no_std`, zero-allocation in-place initialization primitives.
//!
//! Provides the core [`Init`], [`PinUninit`], and [`init_from_closure`] types
//! without depending on `extern crate alloc`, so `no_std` packages without a
//! global allocator can use [`crate::init_in_place!`] and in-place sync
//! constructors unconditionally.

use core::convert::Infallible;
use core::marker::PhantomData;
use core::mem::MaybeUninit;

/// Handle to an uninitialized, exclusively owned slot for `T`.
pub struct PinUninit<'a, T> {
    slot: &'a mut MaybeUninit<T>,
}

/// Witness proving that the [`PinUninit`] slot with matching lifetime `'a` has
/// been fully initialized.
///
/// The lifetime `'a` is invariant so a witness from one slot cannot be returned
/// for another.
pub struct InitOk<'a, T> {
    ptr: *mut T,
    _marker: PhantomData<fn(&'a mut T) -> &'a mut T>,
}

impl<'a, T> InitOk<'a, T> {
    /// Convert the initialization witness into a pinned mutable reference to
    /// the newly initialized value.
    #[inline]
    #[must_use]
    pub fn into_inner(self) -> core::pin::Pin<&'a mut T> {
        // SAFETY: `InitOk` can only be constructed from a valid, exclusively
        // owned `PinUninit<'a, T>` whose target has been fully initialized and
        // whose `PinUninit::new` caller guaranteed pinning for `'a`.
        unsafe { core::pin::Pin::new_unchecked(&mut *self.ptr) }
    }
}

/// Witness proving that initialization of the [`PinUninit`] slot failed with
/// `E` and left no partially initialized value behind.
pub struct InitErr<'a, T, E> {
    err: E,
    _marker: PhantomData<fn(&'a mut T) -> &'a mut T>,
}

impl<T, E> InitErr<'_, T, E> {
    /// Extract the underlying initialization error.
    #[must_use]
    pub fn into_inner(self) -> E {
        self.err
    }
}

/// Result returned by [`Init::__init`].
pub type InitResult<'a, T, E> = Result<InitOk<'a, T>, InitErr<'a, T, E>>;

impl<'a, T> PinUninit<'a, T> {
    /// Wrap an uninitialized slot for in-place initialization.
    ///
    /// # Safety
    ///
    /// Once initialized into a valid `T`, the slot must remain pinned for the
    /// lifetime of the value if `T` is `!Unpin`.
    #[inline]
    #[must_use]
    pub unsafe fn new(slot: &'a mut MaybeUninit<T>) -> Self {
        Self { slot }
    }

    /// Borrow the underlying [`MaybeUninit`] storage.
    #[inline]
    #[must_use]
    pub fn get_mut(&mut self) -> &mut MaybeUninit<T> {
        self.slot
    }

    /// Complete initialization using an [`Init`] initializer.
    ///
    /// # Errors
    ///
    /// Returns [`InitErr`] if `init` fails before completing initialization.
    #[inline]
    pub fn init<E>(self, init: impl Init<T, E>) -> InitResult<'a, T, E> {
        init.__init(self)
    }

    /// Initialize the slot by writing `value` directly.
    #[inline]
    #[must_use]
    pub fn init_with_value(self, value: T) -> InitOk<'a, T> {
        let ptr = self.slot.as_mut_ptr();
        self.slot.write(value);
        InitOk {
            ptr,
            _marker: PhantomData,
        }
    }

    /// Assert that the slot has been fully initialized.
    ///
    /// # Safety
    ///
    /// The caller must have fully initialized `*self.get_mut()` as a valid `T`.
    #[inline]
    #[must_use]
    pub unsafe fn init_ok(self) -> InitOk<'a, T> {
        InitOk {
            ptr: self.slot.as_mut_ptr(),
            _marker: PhantomData,
        }
    }

    /// Record that initialization failed without leaving initialized fields in
    /// the slot.
    #[inline]
    #[must_use]
    pub fn init_err<E>(self, err: E) -> InitErr<'a, T, E> {
        InitErr {
            err,
            _marker: PhantomData,
        }
    }
}

/// In-place initializer that constructs `T` directly into a caller-provided
/// [`PinUninit`] slot.
///
/// Because [`InitOk`] has an invariant lifetime `'a` and can only be constructed
/// through [`PinUninit::init_with_value`] or the `unsafe` [`PinUninit::init_ok`],
/// any `Ok(_)` return proves the supplied slot was initialized.
pub trait Init<T, E = Infallible>: Sized {
    /// Initialize `slot` in place.
    ///
    /// # Errors
    ///
    /// Returns [`InitErr`] if initialization fails before completing.
    fn __init(self, slot: PinUninit<'_, T>) -> InitResult<'_, T, E>;
}

impl<T, E> Init<T, E> for T {
    #[inline]
    fn __init(self, slot: PinUninit<'_, T>) -> InitResult<'_, T, E> {
        Ok(slot.init_with_value(self))
    }
}

/// Create an [`Init`] value from an initialization closure.
#[inline]
#[must_use]
pub fn init_from_closure<T, E, F>(f: F) -> impl Init<T, E>
where
    F: for<'a> FnOnce(PinUninit<'a, T>) -> InitResult<'a, T, E>,
{
    struct ClosureInit<T, E, F>(F, PhantomData<fn(T) -> E>);

    impl<T, E, F> Init<T, E> for ClosureInit<T, E, F>
    where
        F: for<'a> FnOnce(PinUninit<'a, T>) -> InitResult<'a, T, E>,
    {
        #[inline]
        fn __init(self, slot: PinUninit<'_, T>) -> InitResult<'_, T, E> {
            (self.0)(slot)
        }
    }

    ClosureInit(f, PhantomData)
}

/// Extension trait for constructing heap-allocated pinned values in place via
/// [`Init`].
#[cfg(any(
    feature = "alloc",
    test,
    all(not(target_arch = "arm"), feature = "test-support")
))]
pub trait PtrPinWith<T>: Sized {
    /// Allocate storage and initialize `T` in place using `init`.
    ///
    /// # Errors
    ///
    /// Returns `Err(E)` if `init` fails before completing initialization.
    fn pin_with<I, E>(init: I) -> Result<core::pin::Pin<Self>, E>
    where
        I: Init<T, E>;
}

#[cfg(any(
    feature = "alloc",
    test,
    all(not(target_arch = "arm"), feature = "test-support")
))]
impl<T> PtrPinWith<T> for crate::rust_alloc::boxed::Box<T> {
    fn pin_with<I, E>(init: I) -> Result<core::pin::Pin<Self>, E>
    where
        I: Init<T, E>,
    {
        let mut boxed = Self::new_uninit();
        // SAFETY: `boxed` is owned exclusively on the heap and immediately
        // converted into `Pin<Box<T>>` upon `Ok` without moving `T`.
        let slot = unsafe { PinUninit::new(&mut boxed) };
        match init.__init(slot) {
            Ok(_ok) => {
                // SAFETY: `Init::__init` returned `Ok`, guaranteeing `boxed` is
                // fully initialized as `T`.
                Ok(Self::into_pin(unsafe { boxed.assume_init() }))
            }
            Err(err) => Err(err.into_inner()),
        }
    }
}
