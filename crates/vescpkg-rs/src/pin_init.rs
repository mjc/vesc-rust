//! Minimal `no_std`, zero-allocation in-place initialization primitives.
//!
//! Provides the core [`Init`], [`PinUninit`], and [`init_from_closure`] types
//! without depending on `extern crate alloc`, so `no_std` packages without a
//! global allocator can use [`crate::init_in_place!`] and in-place sync
//! constructors unconditionally.

use core::convert::Infallible;
use core::marker::PhantomData;
use core::mem::MaybeUninit;
use core::sync::atomic::{
    AtomicBool, AtomicI8, AtomicI16, AtomicI32, AtomicIsize, AtomicU8, AtomicU16, AtomicU32,
    AtomicUsize,
};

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
        let ptr = core::ptr::from_mut(self.slot.write(value));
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

/// Marker trait for types whose all-zero byte pattern is a valid initialized
/// value.
///
/// # Safety
///
/// An all-zero byte pattern of length `core::mem::size_of::<Self>()` must be a
/// valid, initialized instance of `Self`.
pub unsafe trait ZeroInit {}

// SAFETY: The unit type is zero-sized and trivially valid under zero bytes.
unsafe impl ZeroInit for () {}

// SAFETY: All-zero bytes represent `false`, which is a valid `bool`.
unsafe impl ZeroInit for bool {}

// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for u8 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for u16 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for u32 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for u64 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for usize {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for i8 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for i16 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for i32 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for i64 {}
// SAFETY: All-zero bytes represent `0`, which is a valid integer value.
unsafe impl ZeroInit for isize {}

// SAFETY: All-zero bytes represent `+0.0_f32`, which is a valid `f32`.
unsafe impl ZeroInit for f32 {}

// SAFETY: Every element of `[T; N]` is `ZeroInit`, and arrays have no padding,
// so all-zero bytes validly initialize every element.
unsafe impl<T: ZeroInit, const N: usize> ZeroInit for [T; N] {}

// SAFETY: All-zero bytes represent `AtomicBool::new(false)`.
unsafe impl ZeroInit for AtomicBool {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicU8 {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicU16 {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicU32 {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicUsize {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicI8 {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicI16 {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicI32 {}
// SAFETY: All-zero bytes represent `0` for this atomic integer type.
unsafe impl ZeroInit for AtomicIsize {}

// SAFETY: `SystemInstant` is `#[repr(transparent)]` over `u32` and `Default`
// returns `SystemInstant(0)` with no invariants or padding.
unsafe impl ZeroInit for crate::SystemInstant {}
// SAFETY: `VescSeconds` is `#[repr(transparent)]` over `f32` via
// `scalar_unit!` and `Default` returns `VescSeconds(+0.0)` with no invariants
// or padding.
unsafe impl ZeroInit for crate::VescSeconds {}
// SAFETY: `Rpm` is `#[repr(transparent)]` over `f32` via `scalar_unit!` and
// `Default` returns `Rpm(+0.0)` with no invariants or padding.
unsafe impl ZeroInit for crate::Rpm {}
// SAFETY: `Angle` is `#[repr(transparent)]` over `f32` via `scalar_unit!` and
// `Default` returns `Angle(+0.0)` with no invariants or padding.
unsafe impl ZeroInit for crate::Angle {}
// SAFETY: `Ratio` is `#[repr(transparent)]` over `f32` bounded to `0.0..=1.0`;
// all-zero bytes represent `+0.0`, which is in bounds and equals
// `Ratio::default()` with no padding.
unsafe impl ZeroInit for crate::Ratio {}
// SAFETY: `Current` is `#[repr(transparent)]` over `f32` via `scalar_unit!`
// and `Default` returns `Current(+0.0)` with no invariants or padding.
unsafe impl ZeroInit for crate::Current {}
// SAFETY: `MotorCurrent` is `#[repr(transparent)]` over `Current` (`f32`) and
// `Default` returns `MotorCurrent(Current(+0.0))` with no invariants or
// padding.
unsafe impl ZeroInit for crate::MotorCurrent {}
// SAFETY: `BatteryVoltage` is `#[repr(transparent)]` over `Voltage` (`f32` via
// `scalar_unit!`) and `Default` returns `BatteryVoltage(Voltage(+0.0))` with
// no invariants or padding.
unsafe impl ZeroInit for crate::BatteryVoltage {}

/// Marker trait certifying that an initializer can complete on a slot whose
/// bytes have already been zero-filled, so [`crate::init_zeroed_in_place!`] can
/// skip redundant zeroing of the field.
///
/// Implementors relying on the default [`AlreadyZeroedInit::__init_on_zeroed`]
/// emit zero per-field initialization writes because all-zero bytes already
/// form a valid initialized `T` matching `Self::__init`. Patching initializers
/// override [`AlreadyZeroedInit::__init_on_zeroed`] to apply only their
/// non-zero writes on top of the zero-filled bytes.
///
/// # Safety
///
/// Calling [`AlreadyZeroedInit::__init_on_zeroed`] on a slot containing
/// all-zero bytes must leave a valid, fully initialized `T` matching the state
/// produced by `Self::__init`. Implementors relying on the default
/// implementation must ensure an all-zero byte pattern of length
/// `core::mem::size_of::<T>()` is already a valid, initialized instance of `T`
/// matching `Self::__init` (no non-zero fields and no required side effects).
pub unsafe trait AlreadyZeroedInit<T>: Init<T, Infallible> {
    /// Complete initialization of `slot` whose bytes have already been
    /// zero-filled (`write_bytes(0, 1)`) by the caller.
    ///
    /// # Safety
    ///
    /// `*slot.get_mut()` must already contain all-zero bytes.
    #[inline]
    unsafe fn __init_on_zeroed(self, slot: PinUninit<'_, T>) -> InitOk<'_, T> {
        // SAFETY: implementors relying on this default certify that all-zero
        // bytes already form a valid initialized `T`.
        unsafe { slot.init_ok() }
    }
}

/// Zero-sized in-place initializer that leaves `T` all-zero.
///
/// When used standalone via [`Init::__init`], writes all-zero bytes to the
/// slot. When used inside [`crate::init_zeroed_in_place!`] under `zeroed { }`,
/// the enclosing struct's single `write_bytes(0, 1)` satisfies initialization
/// with zero per-field instructions.
pub struct ZeroedInit<T>(PhantomData<fn() -> T>);

impl<T> ZeroedInit<T> {
    /// Construct a `ZeroedInit<T>` for a crate-verified zero-valid type `T`.
    #[inline]
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self(PhantomData)
    }
}

impl<T> Init<T, Infallible> for ZeroedInit<T> {
    #[inline]
    fn __init(self, mut slot: PinUninit<'_, T>) -> InitResult<'_, T, Infallible> {
        let ptr = slot.get_mut().as_mut_ptr();
        // SAFETY: `ZeroedInit::new` is crate-private and only constructed for
        // types whose all-zero byte pattern is a valid initialized `T`, and `ptr`
        // points to exclusively owned, uninitialized `T` storage.
        unsafe {
            ptr.write_bytes(0, 1);
            Ok(slot.init_ok())
        }
    }
}

// SAFETY: `ZeroedInit::new` is crate-private and only minted for types whose
// all-zero byte pattern is a valid initialized `T` matching `Init::__init`.
unsafe impl<T> AlreadyZeroedInit<T> for ZeroedInit<T> {}

/// Return an [`AlreadyZeroedInit`] initializer for any [`ZeroInit`] field type.
#[inline]
#[must_use]
pub fn zeroed<T: ZeroInit>() -> impl AlreadyZeroedInit<T> {
    ZeroedInit::new()
}

/// Initialize `slot` in place using `init`, then run `post` on the newly
/// initialized value without staging `T` on the stack.
#[inline]
#[must_use]
pub fn init_then<T: Unpin, E, I, F>(init: I, post: F) -> impl Init<T, E>
where
    I: Init<T, E>,
    F: FnOnce(&mut T),
{
    struct InitThen<T, E, I, F>(I, F, PhantomData<fn(T) -> E>);

    impl<T: Unpin, E, I, F> Init<T, E> for InitThen<T, E, I, F>
    where
        I: Init<T, E>,
        F: FnOnce(&mut T),
    {
        #[inline]
        fn __init(self, slot: PinUninit<'_, T>) -> InitResult<'_, T, E> {
            let ok = self.0.__init(slot)?;
            // SAFETY: `ok` proves `*ok.ptr` is an exclusively owned, initialized
            // `T` for the lifetime of `slot`, and `T: Unpin` allows mutable access.
            (self.1)(unsafe { &mut *ok.ptr });
            Ok(ok)
        }
    }

    InitThen(init, post, PhantomData)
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

#[cfg(test)]
mod tests {
    use core::cell::Cell;
    use core::convert::Infallible;
    use core::mem::size_of;
    use core::pin::Pin;
    use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicUsize, Ordering};

    use super::{Init, PtrPinWith, ZeroInit, ZeroedInit, init_from_closure, zeroed};
    use crate::rust_alloc::boxed::Box;
    use crate::sync::{AtomicBitmask, AtomicFlag};

    fn pin_infallible<T>(init: impl Init<T, Infallible>) -> Pin<Box<T>> {
        match Box::pin_with(init) {
            Ok(value) => value,
            Err(never) => match never {},
        }
    }

    #[test]
    fn zeroed_init_is_zero_sized_and_initializes_standalone() {
        assert_eq!(size_of::<ZeroedInit<[u8; 4096]>>(), 0);
        assert_eq!(size_of::<ZeroedInit<AtomicU32>>(), 0);

        assert!(!*pin_infallible(zeroed::<bool>()));
        assert_eq!(*pin_infallible(zeroed::<u32>()), 0);
        assert_eq!(pin_infallible(zeroed::<f32>()).to_bits(), 0);
        assert_eq!(*pin_infallible(zeroed::<[u32; 4]>()), [0; 4]);
        assert!(!pin_infallible(zeroed::<AtomicBool>()).load(Ordering::Relaxed));
        assert_eq!(
            pin_infallible(zeroed::<AtomicU32>()).load(Ordering::Relaxed),
            0
        );
        assert_eq!(
            pin_infallible(zeroed::<AtomicI32>()).load(Ordering::Relaxed),
            0
        );
        assert_eq!(
            pin_infallible(zeroed::<AtomicUsize>()).load(Ordering::Relaxed),
            0
        );
        assert!(!pin_infallible(zeroed::<AtomicFlag>()).is_set());
        assert_eq!(pin_infallible(zeroed::<AtomicBitmask>()).bits(), 0);
    }

    #[test]
    fn zeroed_unit_types_match_default() {
        let instant = *pin_infallible(zeroed::<crate::SystemInstant>());
        assert_eq!(instant, crate::SystemInstant::default());
        assert_eq!(instant.as_ticks(), 0);

        let seconds = *pin_infallible(zeroed::<crate::VescSeconds>());
        assert_eq!(
            seconds.as_seconds().to_bits(),
            crate::VescSeconds::default().as_seconds().to_bits()
        );
        assert_eq!(seconds.as_seconds().to_bits(), 0);

        let rpm = *pin_infallible(zeroed::<crate::Rpm>());
        assert_eq!(
            rpm.as_revolutions_per_minute().to_bits(),
            crate::Rpm::default().as_revolutions_per_minute().to_bits()
        );
        assert_eq!(rpm.as_revolutions_per_minute().to_bits(), 0);

        let angle = *pin_infallible(zeroed::<crate::Angle>());
        assert_eq!(
            angle.as_degrees().to_bits(),
            crate::Angle::default().as_degrees().to_bits()
        );
        assert_eq!(angle.as_degrees().to_bits(), 0);

        let ratio = *pin_infallible(zeroed::<crate::Ratio>());
        assert_eq!(
            ratio.as_ratio().to_bits(),
            crate::Ratio::default().as_ratio().to_bits()
        );
        assert_eq!(ratio.as_ratio().to_bits(), 0);

        let current = *pin_infallible(zeroed::<crate::Current>());
        assert_eq!(
            current.as_amps().to_bits(),
            crate::Current::default().as_amps().to_bits()
        );
        assert_eq!(current.as_amps().to_bits(), 0);

        let motor_current = *pin_infallible(zeroed::<crate::MotorCurrent>());
        assert_eq!(
            motor_current.as_amps().to_bits(),
            crate::MotorCurrent::default().as_amps().to_bits()
        );
        assert_eq!(motor_current.as_amps().to_bits(), 0);

        let battery_voltage = *pin_infallible(zeroed::<crate::BatteryVoltage>());
        assert_eq!(
            battery_voltage.as_volts().to_bits(),
            crate::BatteryVoltage::default().as_volts().to_bits()
        );
        assert_eq!(battery_voltage.as_volts().to_bits(), 0);
    }

    std::thread_local! {
        static DROP_EVENTS: Cell<[u8; 4]> = const { Cell::new([0; 4]) };
        static DROP_LEN: Cell<usize> = const { Cell::new(0) };
    }

    fn reset_drops() {
        DROP_EVENTS.set([0; 4]);
        DROP_LEN.set(0);
    }

    fn record_drop(tag: u8) {
        let idx = DROP_LEN.get();
        let mut events = DROP_EVENTS.get();
        if let Some(slot) = events.get_mut(idx) {
            *slot = tag;
        }
        DROP_EVENTS.set(events);
        DROP_LEN.set(idx + 1);
    }

    fn recorded_drops() -> ([u8; 4], usize) {
        (DROP_EVENTS.get(), DROP_LEN.get())
    }

    struct ZeroDropTracker(u8);

    // SAFETY: All-zero bytes represent `ZeroDropTracker(0)`, which is valid.
    unsafe impl ZeroInit for ZeroDropTracker {}

    impl Drop for ZeroDropTracker {
        fn drop(&mut self) {
            assert_eq!(self.0, 0);
            record_drop(1);
        }
    }

    struct RegularDropTracker(u32);

    impl Drop for RegularDropTracker {
        fn drop(&mut self) {
            assert_eq!(self.0, 0x55aa);
            record_drop(2);
        }
    }

    struct Mixed {
        z_tracker: ZeroDropTracker,
        z_word: AtomicU32,
        z_flag: AtomicFlag,
        z_bytes: [u8; 3],
        r_tracker: RegularDropTracker,
        r_value: u32,
    }

    #[test]
    fn init_zeroed_in_place_initializes_mixed_and_drops_once() {
        reset_drops();
        let val = pin_infallible(crate::init_zeroed_in_place!(Mixed {
            zeroed {
                z_tracker: zeroed(),
                z_word: zeroed(),
                z_flag: zeroed(),
                z_bytes: zeroed(),
            },
            r_tracker: RegularDropTracker(0x55aa),
            r_value: 42,
        }));
        assert_eq!(val.z_tracker.0, 0);
        assert_eq!(val.z_word.load(Ordering::Relaxed), 0);
        assert!(!val.z_flag.is_set());
        assert_eq!(val.z_bytes, [0; 3]);
        assert_eq!(val.r_tracker.0, 0x55aa);
        assert_eq!(val.r_value, 42);
        assert_eq!(recorded_drops().1, 0);

        drop(val);
        assert_eq!(recorded_drops(), ([1, 2, 0, 0], 2));
    }

    #[test]
    fn init_zeroed_in_place_drops_zeroed_and_prior_regular_fields_on_error() {
        reset_drops();
        let failing = init_from_closure::<u32, &'static str, _>(|slot| Err(slot.init_err("boom")));
        let res = Box::pin_with(crate::init_zeroed_in_place!(Mixed {
            zeroed {
                z_tracker: zeroed(),
                z_word: zeroed(),
                z_flag: zeroed(),
                z_bytes: zeroed(),
            },
            r_tracker: RegularDropTracker(0x55aa),
            r_value: failing,
        }));
        assert!(matches!(res, Err("boom")));
        assert_eq!(recorded_drops(), ([2, 1, 0, 0], 2));
    }

    struct OnlyZeroed {
        word: AtomicU32,
        flag: AtomicFlag,
    }

    #[test]
    fn init_zeroed_in_place_supports_only_zeroed_and_empty_zeroed() {
        let a = pin_infallible(crate::init_zeroed_in_place!(OnlyZeroed {
            zeroed {
                word: zeroed(),
                flag: zeroed(),
            }
        }));
        assert_eq!(a.word.load(Ordering::Relaxed), 0);
        assert!(!a.flag.is_set());

        let b = pin_infallible(crate::init_zeroed_in_place!(OnlyZeroed {
            zeroed {
                word: zeroed(),
                flag: zeroed(),
            },
        }));
        assert_eq!(b.word.load(Ordering::Relaxed), 0);
        assert!(!b.flag.is_set());

        let c = pin_infallible(crate::init_zeroed_in_place!(OnlyZeroed {
            zeroed {},
            word: AtomicU32::new(7),
            flag: AtomicFlag::new(true),
        }));
        assert_eq!(c.word.load(Ordering::Relaxed), 7);
        assert!(c.flag.is_set());
    }
}
