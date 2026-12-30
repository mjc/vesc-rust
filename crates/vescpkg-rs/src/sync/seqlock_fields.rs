//! [`SeqlockField`] and [`SeqlockDefaultInit`] implementations for primitives,
//! standard containers, physical units, and SDK value types.

use core::num::{NonZeroI8, NonZeroI16, NonZeroI32, NonZeroU8, NonZeroU16, NonZeroU32};
use core::sync::atomic::{
    AtomicI8, AtomicI16, AtomicI32, AtomicU8, AtomicU16, AtomicU32, Ordering,
};

#[cfg(feature = "in-place-init")]
use super::seqlock::SeqlockDefaultInit;
use super::seqlock::{OptionSeqlockStorage, SeqlockField, SeqlockPair};

#[inline]
const fn split_u64(value: u64) -> [u32; 2] {
    let [b0, b1, b2, b3, b4, b5, b6, b7] = value.to_le_bytes();
    [
        u32::from_le_bytes([b0, b1, b2, b3]),
        u32::from_le_bytes([b4, b5, b6, b7]),
    ]
}

#[inline]
const fn join_u64(lo: u32, hi: u32) -> u64 {
    let [b0, b1, b2, b3] = lo.to_le_bytes();
    let [b4, b5, b6, b7] = hi.to_le_bytes();
    u64::from_le_bytes([b0, b1, b2, b3, b4, b5, b6, b7])
}

#[inline]
const fn split_u128(value: u128) -> [u32; 4] {
    let [
        b0,
        b1,
        b2,
        b3,
        b4,
        b5,
        b6,
        b7,
        b8,
        b9,
        b10,
        b11,
        b12,
        b13,
        b14,
        b15,
    ] = value.to_le_bytes();
    [
        u32::from_le_bytes([b0, b1, b2, b3]),
        u32::from_le_bytes([b4, b5, b6, b7]),
        u32::from_le_bytes([b8, b9, b10, b11]),
        u32::from_le_bytes([b12, b13, b14, b15]),
    ]
}

#[inline]
const fn join_u128(w0: u32, w1: u32, w2: u32, w3: u32) -> u128 {
    let [b0, b1, b2, b3] = w0.to_le_bytes();
    let [b4, b5, b6, b7] = w1.to_le_bytes();
    let [b8, b9, b10, b11] = w2.to_le_bytes();
    let [b12, b13, b14, b15] = w3.to_le_bytes();
    u128::from_le_bytes([
        b0, b1, b2, b3, b4, b5, b6, b7, b8, b9, b10, b11, b12, b13, b14, b15,
    ])
}

#[cfg(feature = "in-place-init")]
#[inline]
fn init_atomic_zeroed<A: Default>() -> impl pin_init::Init<A, core::convert::Infallible> {
    pin_init::init_from_closure(|slot: pin_init::PinUninit<'_, A>| {
        Ok(slot.init_with_value(A::default()))
    })
}

#[cfg(feature = "in-place-init")]
#[inline]
fn init_atomic_f32(value: f32) -> impl pin_init::Init<AtomicU32, core::convert::Infallible> {
    pin_init::init_from_closure(move |slot: pin_init::PinUninit<'_, AtomicU32>| {
        Ok(slot.init_with_value(AtomicU32::new(value.to_bits())))
    })
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn load_ratio(storage: &AtomicU32) -> crate::Ratio {
    crate::Ratio::clamped(f32::from_bits(storage.load(Ordering::Relaxed)))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn load_signed_ratio(storage: &AtomicU32) -> crate::SignedRatio {
    crate::SignedRatio::clamped(f32::from_bits(storage.load(Ordering::Relaxed)))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn load_percent(storage: &AtomicU32) -> crate::Percent {
    crate::Percent::clamped(f32::from_bits(storage.load(Ordering::Relaxed)))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn load_motor_torque_constant(storage: &AtomicU32) -> crate::MotorTorqueConstant {
    crate::MotorTorqueConstant::try_from_newton_meters_per_amp(f32::from_bits(
        storage.load(Ordering::Relaxed),
    ))
    .unwrap_or(crate::MotorTorqueConstant::UNITY)
}

impl SeqlockField for () {
    type Storage = ();

    #[inline]
    fn new_storage(_initial: &Self) -> Self::Storage {}

    #[inline]
    fn store_relaxed(_storage: &Self::Storage, _value: &Self) {}

    #[inline]
    fn load_relaxed(_storage: &Self::Storage) -> Self {}
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for () {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        pin_init::init_from_closure(
            |slot: pin_init::PinUninit<'_, ()>| Ok(slot.init_with_value(())),
        )
    }
}

impl SeqlockField for bool {
    type Storage = AtomicU8;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        AtomicU8::new(u8::from(*initial))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        storage.store(u8::from(*value), Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        storage.load(Ordering::Relaxed) != 0
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for bool {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        init_atomic_zeroed()
    }
}

macro_rules! impl_atomic_int_seqlock {
    ($($ty:ty => $atomic:ty),+ $(,)?) => {
        $(
            impl SeqlockField for $ty {
                type Storage = $atomic;

                #[inline]
                fn new_storage(initial: &Self) -> Self::Storage {
                    <$atomic>::new(*initial)
                }

                #[inline]
                fn store_relaxed(storage: &Self::Storage, value: &Self) {
                    storage.store(*value, Ordering::Relaxed);
                }

                #[inline]
                fn load_relaxed(storage: &Self::Storage) -> Self {
                    storage.load(Ordering::Relaxed)
                }
            }

            #[cfg(feature = "in-place-init")]
            impl SeqlockDefaultInit for $ty {
                fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
                    init_atomic_zeroed()
                }
            }
        )+
    };
}

impl_atomic_int_seqlock!(
    u8 => AtomicU8,
    i8 => AtomicI8,
    u16 => AtomicU16,
    i16 => AtomicI16,
    u32 => AtomicU32,
    i32 => AtomicI32,
);

macro_rules! impl_nonzero_seqlock {
    ($($ty:ty => $atomic:ty),+ $(,)?) => {
        $(
            impl SeqlockField for $ty {
                type Storage = $atomic;

                #[inline]
                fn new_storage(initial: &Self) -> Self::Storage {
                    <$atomic>::new(initial.get())
                }

                #[inline]
                fn store_relaxed(storage: &Self::Storage, value: &Self) {
                    storage.store(value.get(), Ordering::Relaxed);
                }

                #[inline]
                fn load_relaxed(storage: &Self::Storage) -> Self {
                    // A torn read can briefly observe 0; `Seqlock` discards it when `seq1 != seq2`.
                    <$ty>::new(storage.load(Ordering::Relaxed)).unwrap_or(<$ty>::MIN)
                }
            }
        )+
    };
}

impl_nonzero_seqlock!(
    NonZeroU8 => AtomicU8,
    NonZeroI8 => AtomicI8,
    NonZeroU16 => AtomicU16,
    NonZeroI16 => AtomicI16,
    NonZeroU32 => AtomicU32,
    NonZeroI32 => AtomicI32,
);

impl SeqlockField for f32 {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        AtomicU32::new(initial.to_bits())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        storage.store(value.to_bits(), Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_bits(storage.load(Ordering::Relaxed))
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for f32 {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        init_atomic_zeroed()
    }
}

// 64-bit and 128-bit values split into 32-bit atomics so they compile cleanly on
// 32-bit `thumbv7em-none-eabihf`, which lacks hardware `AtomicU64`.
impl SeqlockField for u64 {
    type Storage = [AtomicU32; 2];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        let [lo, hi] = split_u64(*initial);
        [AtomicU32::new(lo), AtomicU32::new(hi)]
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        let [lo, hi] = split_u64(*value);
        let [lo_slot, hi_slot] = storage;
        lo_slot.store(lo, Ordering::Relaxed);
        hi_slot.store(hi, Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        let [lo_slot, hi_slot] = storage;
        join_u64(
            lo_slot.load(Ordering::Relaxed),
            hi_slot.load(Ordering::Relaxed),
        )
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for u64 {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <[u32; 2] as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for i64 {
    type Storage = [AtomicU32; 2];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        u64::new_storage(&u64::from_le_bytes(initial.to_le_bytes()))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        u64::store_relaxed(storage, &u64::from_le_bytes(value.to_le_bytes()));
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_le_bytes(u64::load_relaxed(storage).to_le_bytes())
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for i64 {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <[u32; 2] as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for f64 {
    type Storage = [AtomicU32; 2];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        u64::new_storage(&initial.to_bits())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        u64::store_relaxed(storage, &value.to_bits());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_bits(u64::load_relaxed(storage))
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for f64 {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <[u32; 2] as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for u128 {
    type Storage = [AtomicU32; 4];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        let [w0, w1, w2, w3] = split_u128(*initial);
        [
            AtomicU32::new(w0),
            AtomicU32::new(w1),
            AtomicU32::new(w2),
            AtomicU32::new(w3),
        ]
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        let [w0, w1, w2, w3] = split_u128(*value);
        let [s0, s1, s2, s3] = storage;
        s0.store(w0, Ordering::Relaxed);
        s1.store(w1, Ordering::Relaxed);
        s2.store(w2, Ordering::Relaxed);
        s3.store(w3, Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        let [s0, s1, s2, s3] = storage;
        join_u128(
            s0.load(Ordering::Relaxed),
            s1.load(Ordering::Relaxed),
            s2.load(Ordering::Relaxed),
            s3.load(Ordering::Relaxed),
        )
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for u128 {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <[u32; 4] as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for i128 {
    type Storage = [AtomicU32; 4];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        u128::new_storage(&u128::from_le_bytes(initial.to_le_bytes()))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        u128::store_relaxed(storage, &u128::from_le_bytes(value.to_le_bytes()));
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_le_bytes(u128::load_relaxed(storage).to_le_bytes())
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for i128 {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <[u32; 4] as SeqlockDefaultInit>::init_storage_default()
    }
}

#[cfg(target_pointer_width = "32")]
impl SeqlockField for usize {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        AtomicU32::new(u32::from_le_bytes(initial.to_le_bytes()))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        storage.store(u32::from_le_bytes(value.to_le_bytes()), Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_le_bytes(storage.load(Ordering::Relaxed).to_le_bytes())
    }
}

#[cfg(target_pointer_width = "64")]
impl SeqlockField for usize {
    type Storage = [AtomicU32; 2];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        u64::new_storage(&u64::from_le_bytes(initial.to_le_bytes()))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        u64::store_relaxed(storage, &u64::from_le_bytes(value.to_le_bytes()));
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_le_bytes(u64::load_relaxed(storage).to_le_bytes())
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for usize {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        #[cfg(target_pointer_width = "32")]
        {
            <u32 as SeqlockDefaultInit>::init_storage_default()
        }
        #[cfg(target_pointer_width = "64")]
        {
            <u64 as SeqlockDefaultInit>::init_storage_default()
        }
    }
}

#[cfg(target_pointer_width = "32")]
impl SeqlockField for isize {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        AtomicU32::new(u32::from_le_bytes(initial.to_le_bytes()))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        storage.store(u32::from_le_bytes(value.to_le_bytes()), Ordering::Relaxed);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_le_bytes(storage.load(Ordering::Relaxed).to_le_bytes())
    }
}

#[cfg(target_pointer_width = "64")]
impl SeqlockField for isize {
    type Storage = [AtomicU32; 2];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        u64::new_storage(&u64::from_le_bytes(initial.to_le_bytes()))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        u64::store_relaxed(storage, &u64::from_le_bytes(value.to_le_bytes()));
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_le_bytes(u64::load_relaxed(storage).to_le_bytes())
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for isize {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        #[cfg(target_pointer_width = "32")]
        {
            <u32 as SeqlockDefaultInit>::init_storage_default()
        }
        #[cfg(target_pointer_width = "64")]
        {
            <u64 as SeqlockDefaultInit>::init_storage_default()
        }
    }
}

impl<T: SeqlockField, const N: usize> SeqlockField for [T; N] {
    type Storage = [T::Storage; N];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        core::array::from_fn(|index| match initial.get(index) {
            Some(item) => T::new_storage(item),
            None => unreachable_index(),
        })
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        for (slot, item) in storage.iter().zip(value.iter()) {
            T::store_relaxed(slot, item);
        }
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        core::array::from_fn(|index| match storage.get(index) {
            Some(slot) => T::load_relaxed(slot),
            None => unreachable_index(),
        })
    }
}

#[cold]
fn unreachable_index() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockDefaultInit, const N: usize> SeqlockDefaultInit for [T; N] {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        use pin_init::Init as _;

        pin_init::init_from_closure(|mut slot: pin_init::PinUninit<'_, [T::Storage; N]>| {
            let base = slot.get_mut().as_mut_ptr().cast::<T::Storage>();
            for index in 0..N {
                let elem_init = T::init_storage_default();
                // SAFETY: `base` points to exclusively owned uninitialized storage
                // for `[T::Storage; N]`, and `index < N` stays strictly inside
                // the array bounds. Each element is initialized once and
                // `elem_init` is infallible.
                unsafe {
                    let elem_slot = pin_init::PinUninit::new(
                        &mut *base.add(index).cast::<core::mem::MaybeUninit<T::Storage>>(),
                    );
                    let _ = elem_init.__init(elem_slot);
                }
            }
            // SAFETY: Every element `0..N` has been initialized above.
            Ok(unsafe { slot.init_ok() })
        })
    }
}

impl<T: SeqlockField + Default> SeqlockField for Option<T> {
    type Storage = OptionSeqlockStorage<T::Storage>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        match initial {
            Some(value) => OptionSeqlockStorage {
                is_some: AtomicU8::new(1),
                value: T::new_storage(value),
            },
            None => OptionSeqlockStorage {
                is_some: AtomicU8::new(0),
                value: T::new_storage(&T::default()),
            },
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        match value {
            Some(inner) => {
                T::store_relaxed(&storage.value, inner);
                storage.is_some.store(1, Ordering::Relaxed);
            }
            None => {
                storage.is_some.store(0, Ordering::Relaxed);
            }
        }
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        if storage.is_some.load(Ordering::Relaxed) != 0 {
            Some(T::load_relaxed(&storage.value))
        } else {
            None
        }
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockDefaultInit + Default> SeqlockDefaultInit for Option<T> {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        use pin_init::Init as _;

        pin_init::init_from_closure(
            |mut slot: pin_init::PinUninit<'_, OptionSeqlockStorage<T::Storage>>| {
                let ptr = slot.get_mut().as_mut_ptr();
                let value_init = T::init_storage_default();
                // SAFETY: `ptr` points to exclusively owned uninitialized
                // `OptionSeqlockStorage<T::Storage>`. Each field is initialized
                // exactly once and `value_init` is infallible.
                unsafe {
                    (&raw mut (*ptr).is_some).write(AtomicU8::new(0));
                    let value_slot = pin_init::PinUninit::new(
                        &mut *(&raw mut (*ptr).value).cast::<core::mem::MaybeUninit<T::Storage>>(),
                    );
                    let _ = value_init.__init(value_slot);
                    Ok(slot.init_ok())
                }
            },
        )
    }
}

impl<A: SeqlockField, B: SeqlockField> SeqlockField for (A, B) {
    type Storage = SeqlockPair<A::Storage, B::Storage>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: A::new_storage(&initial.0),
            second: B::new_storage(&initial.1),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        A::store_relaxed(&storage.first, &value.0);
        B::store_relaxed(&storage.second, &value.1);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        (
            A::load_relaxed(&storage.first),
            B::load_relaxed(&storage.second),
        )
    }
}

#[cfg(feature = "in-place-init")]
impl<A: SeqlockDefaultInit, B: SeqlockDefaultInit> SeqlockDefaultInit for (A, B) {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        super::seqlock::init_seqlock_pair(A::init_storage_default(), B::init_storage_default())
    }
}

macro_rules! impl_delegated_seqlock {
    ($($ty:ty => $inner:ty, |$val:ident| $to:expr, |$raw:ident| $from:expr);+ $(;)?) => {
        $(
            impl SeqlockField for $ty {
                type Storage = <$inner as SeqlockField>::Storage;

                #[inline]
                fn new_storage(initial: &Self) -> Self::Storage {
                    let $val = *initial;
                    let inner: $inner = $to;
                    <$inner as SeqlockField>::new_storage(&inner)
                }

                #[inline]
                fn store_relaxed(storage: &Self::Storage, value: &Self) {
                    let $val = *value;
                    let inner: $inner = $to;
                    <$inner as SeqlockField>::store_relaxed(storage, &inner);
                }

                #[inline]
                fn load_relaxed(storage: &Self::Storage) -> Self {
                    let $raw: $inner = <$inner as SeqlockField>::load_relaxed(storage);
                    $from
                }
            }
        )+
    };
}

macro_rules! impl_delegated_default_seqlock {
    ($($ty:ty => $inner:ty, |$val:ident| $to:expr, |$raw:ident| $from:expr);+ $(;)?) => {
        impl_delegated_seqlock!($($ty => $inner, |$val| $to, |$raw| $from);+);
        $(
            #[cfg(feature = "in-place-init")]
            impl SeqlockDefaultInit for $ty {
                fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
                    <$inner as SeqlockDefaultInit>::init_storage_default()
                }
            }
        )+
    };
}

impl_delegated_default_seqlock!(
    // Physical units (`vescpkg_rs_units`)
    crate::Angle => f32, |v| v.as_degrees(), |r| Self::from_degrees(r);
    crate::AngularVelocity => f32, |v| v.as_degrees_per_second(), |r| Self::from_degrees_per_second(r);
    crate::Voltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::Current => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::Power => f32, |v| v.as_watts(), |r| Self::from_watts(r);
    crate::Resistance => f32, |v| v.as_ohms(), |r| Self::from_ohms(r);
    crate::Inductance => f32, |v| v.as_henries(), |r| Self::from_henries(r);
    crate::FluxLinkage => f32, |v| v.as_webers(), |r| Self::from_webers(r);
    crate::Temperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::VescSeconds => f32, |v| v.as_seconds(), |r| Self::from_seconds(r);
    crate::TickDuration => u32, |v| v.as_ticks(), |r| Self::from_ticks(r);
    crate::SystemInstant => u32, |v| v.as_ticks(), |r| Self::from_ticks(r);
    crate::SampleRate => f32, |v| v.as_hertz(), |r| Self::from_hertz(r);
    crate::Frequency => f32, |v| v.as_hertz(), |r| Self::from_hertz(r);
    crate::Distance => f32, |v| v.as_meters(), |r| Self::from_meters(r);
    crate::Speed => f32, |v| v.as_meters_per_second(), |r| Self::from_meters_per_second(r);
    crate::Acceleration => f32, |v| v.as_meters_per_second_squared(), |r| Self::from_meters_per_second_squared(r);
    crate::AccelerationG => f32, |v| v.as_g(), |r| Self::from_g(r);
    crate::Rpm => f32, |v| v.as_revolutions_per_minute(), |r| Self::from_revolutions_per_minute(r);
    crate::RpmPerSecond => f32, |v| v.as_rpm_per_second(), |r| Self::from_rpm_per_second(r);
    crate::Torque => f32, |v| v.as_newton_meters(), |r| Self::from_newton_meters(r);
    crate::TachometerSteps => i32, |v| v.as_steps(), |r| Self::from_steps(r);
    crate::DeciampCurrent => i16, |v| v.as_deciamps(), |r| Self::from_deciamps(r);
    crate::Energy => f32, |v| v.as_watt_hours(), |r| Self::from_watt_hours(r);
    crate::Charge => f32, |v| v.as_amp_hours(), |r| Self::from_amp_hours(r);
    crate::EnergyPerDistance => f32, |v| v.as_watt_hours_per_meter(), |r| Self::from_watt_hours_per_meter(r);
    crate::DistancePerEnergy => f32, |v| v.as_meters_per_watt_hour(), |r| Self::from_meters_per_watt_hour(r);
    crate::MagneticFluxDensity => f32, |v| v.as_microteslas(), |r| Self::from_microteslas(r);
    crate::Latitude => f64, |v| v.as_degrees(), |r| Self::from_degrees(r);
    crate::Longitude => f64, |v| v.as_degrees(), |r| Self::from_degrees(r);
    crate::Height => f32, |v| v.as_meters(), |r| Self::from_meters(r);
    // Control gains
    crate::MahonyPitchGain => f32, |v| v.value(), |r| Self::new(r);
    crate::MahonyRollGain => f32, |v| v.value(), |r| Self::new(r);
    crate::PidScale => f32, |v| v.value(), |r| Self::new(r);
    crate::RateCurrentGain => f32, |v| v.as_amps_per_degree_per_second(), |r| Self::new(r);
    crate::IntegralCurrentGain => f32, |v| v.as_amps_per_degree_per_tick(), |r| Self::new(r);
    // VESC domain wrappers
    crate::MotorCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::InputCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::BatteryCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::BrakeCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::HandbrakeCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::PhaseCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::TotalMotorCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::DirectionalMotorCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::AverageMotorCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::PeakMotorCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::DCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::QCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::OpenLoopCurrent => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::BatteryVoltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::InputVoltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::CellVoltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::DVoltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::QVoltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::MotorTemperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::MosfetTemperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::AverageMosfetTemperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::PeakMosfetTemperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::AverageMotorTemperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::PeakMotorTemperature => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::TemperatureLimitStart => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::TemperatureLimitEnd => f32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::DutyCycle => crate::SignedRatio, |v| v.ratio(), |r| Self::new(r);
    crate::DutyCycleLimit => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::DutyCycleMinimum => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::Pwm => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::CurrentRelative => crate::SignedRatio, |v| v.ratio(), |r| Self::new(r);
    crate::BrakeCurrentRelative => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::HandbrakeRelative => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::PpmInput => crate::SignedRatio, |v| v.ratio(), |r| Self::new(r);
    crate::JoystickX => crate::SignedRatio, |v| v.ratio(), |r| Self::new(r);
    crate::JoystickY => crate::SignedRatio, |v| v.ratio(), |r| Self::new(r);
    crate::MotorCurrentLimit => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::InputCurrentLimit => f32, |v| v.as_amps(), |r| Self::from_amps(r);
    crate::ElectricalSpeed => f32, |v| v.as_revolutions_per_minute(), |r| Self::from_revolutions_per_minute(r);
    crate::MechanicalSpeed => f32, |v| v.as_revolutions_per_minute(), |r| Self::from_revolutions_per_minute(r);
    crate::VehicleSpeed => f32, |v| v.as_meters_per_second(), |r| Self::from_meters_per_second(r);
    crate::AverageVehicleSpeed => f32, |v| v.as_meters_per_second(), |r| Self::from_meters_per_second(r);
    crate::PeakVehicleSpeed => f32, |v| v.as_meters_per_second(), |r| Self::from_meters_per_second(r);
    crate::TripDistance => f32, |v| v.as_meters(), |r| Self::from_meters(r);
    crate::SignedTripDistance => f32, |v| v.as_meters(), |r| Self::from_meters(r);
    crate::OdometerMeters => u64, |v| v.as_meters(), |r| Self::from_meters(r);
    crate::MotorTorque => f32, |v| v.as_newton_meters(), |r| Self::from_newton_meters(r);
    crate::BatteryLevel => f32, |v| v.as_fraction(), |r| Self::from_fraction(r);
    crate::WattHoursDischarged => f32, |v| v.as_watt_hours(), |r| Self::from_watt_hours(r);
    crate::WattHoursCharged => f32, |v| v.as_watt_hours(), |r| Self::from_watt_hours(r);
    crate::WattHoursRemaining => f32, |v| v.as_watt_hours(), |r| Self::from_watt_hours(r);
    crate::AmpHoursDischarged => f32, |v| v.as_amp_hours(), |r| Self::from_amp_hours(r);
    crate::AmpHoursCharged => f32, |v| v.as_amp_hours(), |r| Self::from_amp_hours(r);
    crate::PidPosition => f32, |v| v.as_degrees(), |r| Self::from_degrees(r);
    crate::OpenLoopPhase => f32, |v| v.as_degrees(), |r| Self::from_degrees(r);
    crate::AbsoluteTachometerSteps => i32, |v| v.as_steps(), |r| Self::from_steps(r);
    crate::CanControllerId => u8, |v| v.as_u8(), |r| Self::new(r);
    crate::CanStandardId => u16, |v| v.as_u16(), |r| Self::try_new(r).unwrap_or_default();
    crate::CanExtendedId => u32, |v| v.as_u32(), |r| Self::try_new(r).unwrap_or_default();
    crate::CanPayloadLen => u8, |v| v.as_u8(), |r| Self::try_new(r).unwrap_or_default();
    crate::WorldYawRate => f32, |v| v.as_radians_per_second(), |r| Self::from_radians_per_second(r);
    crate::WireByte => u8, |v| v.as_u8(), |r| Self::new(r);
    crate::BmsTemperature => i32, |v| v.as_degrees_celsius(), |r| Self::from_degrees_celsius(r);
    crate::FirmwareFaultWireCode => u8, |v| v.wire_code(), |r| Self::from_wire_code(r);
    crate::DataRecorderFlags => u8, |v| v.bits(), |r| Self::from_bits_truncate(r);
);

impl SeqlockField for crate::Ratio {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        f32::new_storage(&initial.as_ratio())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        f32::store_relaxed(storage, &value.as_ratio());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        load_ratio(storage)
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::Ratio {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <f32 as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for crate::SignedRatio {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        f32::new_storage(&initial.as_ratio())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        f32::store_relaxed(storage, &value.as_ratio());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        load_signed_ratio(storage)
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::SignedRatio {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <f32 as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for crate::Percent {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        f32::new_storage(&initial.as_percent())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        f32::store_relaxed(storage, &value.as_percent());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        load_percent(storage)
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::Percent {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <f32 as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for crate::MotorTorqueConstant {
    type Storage = AtomicU32;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        f32::new_storage(&initial.as_newton_meters_per_amp())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        f32::store_relaxed(storage, &value.as_newton_meters_per_amp());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        load_motor_torque_constant(storage)
    }
}

impl_delegated_seqlock!(
    crate::BatteryCellCount => NonZeroU16, |v| v.get(), |r| Self::new(r);
    crate::MotorPoleCount => NonZeroU16, |v| v.get(), |r| Self::new(r);
    crate::BaudRate => NonZeroU32, |v| v.get(), |r| Self::new(r);
    crate::PacketLength => NonZeroU32, |v| v.get(), |r| Self::new(r);
    crate::MotorTorqueLimit => f32, |v| v.as_newton_meters(), |r| Self::from_newton_meters(r);
    crate::GearRatio => f32, |v| v.as_f32(), |r| Self::try_new(r).unwrap_or(Self::UNITY);
    crate::AdcVoltage => f32, |v| v.as_volts(), |r| Self::from_volts(r);
    crate::AdcDecodedLevel => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::BrakeLeverLevel => crate::Ratio, |v| v.ratio(), |r| Self::new(r);
    crate::BrakeSwitch => bool, |v| matches!(v, Self::Pressed), |r| if r { Self::Pressed } else { Self::Released };
    crate::GnssHdop => f32, |v| v.as_unitless(), |r| Self::from_unitless(r);
    crate::AveragePower => f32, |v| v.as_watts(), |r| Self::from_watts(r);
    crate::PeakPower => f32, |v| v.as_watts(), |r| Self::from_watts(r);
    crate::AudioChannel => u8, |v| v.as_u8(), |r| Self::try_new(r).unwrap_or(Self::FIRST);
    crate::MotorSelection => i32, |v| v.index(), |r| Self::try_from(r).unwrap_or(Self::LastUsed);
    crate::ActiveMotor => i32, |v| v.index(), |r| Self::try_from(r).unwrap_or(Self::Motor1);
    crate::BatteryChemistry => u8, |v| v.as_u8(), |r| Self::from_raw(i32::from(r)).unwrap_or(Self::LithiumIon);
    crate::CanBaudRate => u8, |v| v.as_u8(), |r| Self::from_raw(i32::from(r)).unwrap_or(Self::Kbps125);
    crate::ImuAhrsMode => u8, |v| v.as_u8(), |r| Self::from_raw(i32::from(r)).unwrap_or(Self::Madgwick);
    crate::ShutdownMode => u8, |v| v.as_u8(), |r| Self::from_raw(i32::from(r)).unwrap_or(Self::AlwaysOff);
    crate::CanApplicationMode => u8, |v| v.as_u8(), |r| Self::from_raw(i32::from(r)).unwrap_or(Self::Vesc);
    // IMU component wrappers
    crate::ImuAccelerationX => crate::AccelerationG, |v| v.acceleration(), |r| Self::new(r);
    crate::ImuAccelerationY => crate::AccelerationG, |v| v.acceleration(), |r| Self::new(r);
    crate::ImuAccelerationZ => crate::AccelerationG, |v| v.acceleration(), |r| Self::new(r);
    crate::ImuAngularRateRoll => crate::AngularVelocity, |v| v.angular_velocity(), |r| Self::new(r);
    crate::ImuAngularRatePitch => crate::AngularVelocity, |v| v.angular_velocity(), |r| Self::new(r);
    crate::ImuAngularRateYaw => crate::AngularVelocity, |v| v.angular_velocity(), |r| Self::new(r);
    crate::ImuMagneticFieldX => crate::MagneticFluxDensity, |v| v.magnetic_flux_density(), |r| Self::new(r);
    crate::ImuMagneticFieldY => crate::MagneticFluxDensity, |v| v.magnetic_flux_density(), |r| Self::new(r);
    crate::ImuMagneticFieldZ => crate::MagneticFluxDensity, |v| v.magnetic_flux_density(), |r| Self::new(r);
    crate::ImuQuaternionW => f32, |v| v.as_f32(), |r| Self::new(r);
    crate::ImuQuaternionX => f32, |v| v.as_f32(), |r| Self::new(r);
    crate::ImuQuaternionY => f32, |v| v.as_f32(), |r| Self::new(r);
    crate::ImuQuaternionZ => f32, |v| v.as_f32(), |r| Self::new(r);
);

impl SeqlockField for crate::AngleCurrentGain {
    type Storage = SeqlockPair<AtomicU32, AtomicU32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: f32::new_storage(&initial.base_amps_per_degree()),
            second: crate::PidScale::new_storage(&initial.scale()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        f32::store_relaxed(&storage.first, &value.base_amps_per_degree());
        crate::PidScale::store_relaxed(&storage.second, &value.scale());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(f32::load_relaxed(&storage.first))
            .scaled_by(crate::PidScale::load_relaxed(&storage.second))
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::AngleCurrentGain {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        super::seqlock::init_seqlock_pair(
            <f32 as SeqlockDefaultInit>::init_storage_default(),
            init_atomic_f32(1.0),
        )
    }
}

impl SeqlockField for crate::ImuQuaternion {
    type Storage =
        SeqlockPair<SeqlockPair<AtomicU32, AtomicU32>, SeqlockPair<AtomicU32, AtomicU32>>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::ImuQuaternionW::new_storage(&initial.w()),
                second: crate::ImuQuaternionX::new_storage(&initial.x()),
            },
            second: SeqlockPair {
                first: crate::ImuQuaternionY::new_storage(&initial.y()),
                second: crate::ImuQuaternionZ::new_storage(&initial.z()),
            },
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::ImuQuaternionW::store_relaxed(&storage.first.first, &value.w());
        crate::ImuQuaternionX::store_relaxed(&storage.first.second, &value.x());
        crate::ImuQuaternionY::store_relaxed(&storage.second.first, &value.y());
        crate::ImuQuaternionZ::store_relaxed(&storage.second.second, &value.z());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_components(
            crate::ImuQuaternionW::load_relaxed(&storage.first.first),
            crate::ImuQuaternionX::load_relaxed(&storage.first.second),
            crate::ImuQuaternionY::load_relaxed(&storage.second.first),
            crate::ImuQuaternionZ::load_relaxed(&storage.second.second),
        )
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::ImuQuaternion {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        // Initialize to the unit identity quaternion `(1, 0, 0, 0)`, matching
        // `ImuOrientation::identity()`.
        super::seqlock::init_seqlock_pair(
            super::seqlock::init_seqlock_pair(
                init_atomic_f32(1.0),
                <f32 as SeqlockDefaultInit>::init_storage_default(),
            ),
            super::seqlock::init_seqlock_pair(
                <f32 as SeqlockDefaultInit>::init_storage_default(),
                <f32 as SeqlockDefaultInit>::init_storage_default(),
            ),
        )
    }
}

impl_delegated_default_seqlock!(
    crate::ImuOrientation => crate::ImuQuaternion, |v| v.quaternion(), |r| Self::from_quaternion(r);
);

impl SeqlockField for crate::ImuAttitude {
    type Storage = SeqlockPair<SeqlockPair<AtomicU32, AtomicU32>, AtomicU32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::Angle::new_storage(&initial.roll()),
                second: crate::Angle::new_storage(&initial.pitch()),
            },
            second: crate::Angle::new_storage(&initial.yaw()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::Angle::store_relaxed(&storage.first.first, &value.roll());
        crate::Angle::store_relaxed(&storage.first.second, &value.pitch());
        crate::Angle::store_relaxed(&storage.second, &value.yaw());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(
            crate::Angle::load_relaxed(&storage.first.first),
            crate::Angle::load_relaxed(&storage.first.second),
            crate::Angle::load_relaxed(&storage.second),
        )
    }
}

impl SeqlockField for crate::ImuAcceleration {
    type Storage = SeqlockPair<SeqlockPair<AtomicU32, AtomicU32>, AtomicU32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::AccelerationG::new_storage(&initial.x()),
                second: crate::AccelerationG::new_storage(&initial.y()),
            },
            second: crate::AccelerationG::new_storage(&initial.z()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::AccelerationG::store_relaxed(&storage.first.first, &value.x());
        crate::AccelerationG::store_relaxed(&storage.first.second, &value.y());
        crate::AccelerationG::store_relaxed(&storage.second, &value.z());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_axes(
            crate::ImuAccelerationX::new(crate::AccelerationG::load_relaxed(&storage.first.first)),
            crate::ImuAccelerationY::new(crate::AccelerationG::load_relaxed(&storage.first.second)),
            crate::ImuAccelerationZ::new(crate::AccelerationG::load_relaxed(&storage.second)),
        )
    }
}

impl SeqlockField for crate::ImuAngularRate {
    type Storage = SeqlockPair<SeqlockPair<AtomicU32, AtomicU32>, AtomicU32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::AngularVelocity::new_storage(&initial.roll()),
                second: crate::AngularVelocity::new_storage(&initial.pitch()),
            },
            second: crate::AngularVelocity::new_storage(&initial.yaw()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::AngularVelocity::store_relaxed(&storage.first.first, &value.roll());
        crate::AngularVelocity::store_relaxed(&storage.first.second, &value.pitch());
        crate::AngularVelocity::store_relaxed(&storage.second, &value.yaw());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_axes(
            crate::ImuAngularRateRoll::new(crate::AngularVelocity::load_relaxed(
                &storage.first.first,
            )),
            crate::ImuAngularRatePitch::new(crate::AngularVelocity::load_relaxed(
                &storage.first.second,
            )),
            crate::ImuAngularRateYaw::new(crate::AngularVelocity::load_relaxed(&storage.second)),
        )
    }
}

impl SeqlockField for crate::ImuMagneticField {
    type Storage = SeqlockPair<SeqlockPair<AtomicU32, AtomicU32>, AtomicU32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::MagneticFluxDensity::new_storage(&initial.x()),
                second: crate::MagneticFluxDensity::new_storage(&initial.y()),
            },
            second: crate::MagneticFluxDensity::new_storage(&initial.z()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::MagneticFluxDensity::store_relaxed(&storage.first.first, &value.x());
        crate::MagneticFluxDensity::store_relaxed(&storage.first.second, &value.y());
        crate::MagneticFluxDensity::store_relaxed(&storage.second, &value.z());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_axes(
            crate::ImuMagneticFieldX::new(crate::MagneticFluxDensity::load_relaxed(
                &storage.first.first,
            )),
            crate::ImuMagneticFieldY::new(crate::MagneticFluxDensity::load_relaxed(
                &storage.first.second,
            )),
            crate::ImuMagneticFieldZ::new(crate::MagneticFluxDensity::load_relaxed(
                &storage.second,
            )),
        )
    }
}

impl SeqlockField for crate::ImuReadSample {
    type Storage = SeqlockPair<
        SeqlockPair<
            <crate::ImuAcceleration as SeqlockField>::Storage,
            <crate::ImuAngularRate as SeqlockField>::Storage,
        >,
        SeqlockPair<<crate::ImuMagneticField as SeqlockField>::Storage, AtomicU32>,
    >;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::ImuAcceleration::new_storage(&initial.acceleration()),
                second: crate::ImuAngularRate::new_storage(&initial.angular_rate()),
            },
            second: SeqlockPair {
                first: crate::ImuMagneticField::new_storage(&initial.magnetic_field()),
                second: crate::VescSeconds::new_storage(&initial.period()),
            },
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::ImuAcceleration::store_relaxed(&storage.first.first, &value.acceleration());
        crate::ImuAngularRate::store_relaxed(&storage.first.second, &value.angular_rate());
        crate::ImuMagneticField::store_relaxed(&storage.second.first, &value.magnetic_field());
        crate::VescSeconds::store_relaxed(&storage.second.second, &value.period());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::from_parts(
            crate::ImuAcceleration::load_relaxed(&storage.first.first),
            crate::ImuAngularRate::load_relaxed(&storage.first.second),
            crate::ImuMagneticField::load_relaxed(&storage.second.first),
            crate::VescSeconds::load_relaxed(&storage.second.second),
        )
    }
}

impl<Frame, Unit> SeqlockField for crate::Vec3<Frame, Unit> {
    type Storage = [AtomicU32; 3];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        <[f32; 3] as SeqlockField>::new_storage(&initial.as_array())
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        <[f32; 3] as SeqlockField>::store_relaxed(storage, &value.as_array());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(<[f32; 3] as SeqlockField>::load_relaxed(storage))
    }
}

#[cfg(feature = "in-place-init")]
impl<Frame, Unit> SeqlockDefaultInit for crate::Vec3<Frame, Unit> {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        <[f32; 3] as SeqlockDefaultInit>::init_storage_default()
    }
}

impl SeqlockField for crate::FirmwareVersion {
    type Storage = SeqlockPair<SeqlockPair<AtomicI32, AtomicI32>, AtomicI32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: i32::new_storage(&initial.major()),
                second: i32::new_storage(&initial.minor()),
            },
            second: i32::new_storage(&initial.beta()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        i32::store_relaxed(&storage.first.first, &value.major());
        i32::store_relaxed(&storage.first.second, &value.minor());
        i32::store_relaxed(&storage.second, &value.beta());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(
            i32::load_relaxed(&storage.first.first),
            i32::load_relaxed(&storage.first.second),
            i32::load_relaxed(&storage.second),
        )
    }
}

impl<T: SeqlockField> SeqlockField for crate::DirectionalCurrentLimits<T> {
    type Storage = SeqlockPair<T::Storage, T::Storage>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: T::new_storage(&initial.positive()),
            second: T::new_storage(&initial.negative()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        T::store_relaxed(&storage.first, &value.positive());
        T::store_relaxed(&storage.second, &value.negative());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(
            T::load_relaxed(&storage.first),
            T::load_relaxed(&storage.second),
        )
    }
}

#[cfg(feature = "in-place-init")]
impl<T: SeqlockDefaultInit> SeqlockDefaultInit for crate::DirectionalCurrentLimits<T> {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        super::seqlock::init_seqlock_pair(T::init_storage_default(), T::init_storage_default())
    }
}

impl SeqlockField for crate::BatteryLevelSnapshot {
    type Storage = SeqlockPair<AtomicU32, AtomicU32>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: crate::BatteryLevel::new_storage(&initial.level()),
            second: crate::WattHoursRemaining::new_storage(&initial.watt_hours_remaining()),
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::BatteryLevel::store_relaxed(&storage.first, &value.level());
        crate::WattHoursRemaining::store_relaxed(&storage.second, &value.watt_hours_remaining());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(
            crate::BatteryLevel::load_relaxed(&storage.first),
            crate::WattHoursRemaining::load_relaxed(&storage.second),
        )
    }
}

impl SeqlockField for crate::BmsSample {
    type Storage = SeqlockPair<
        SeqlockPair<SeqlockPair<AtomicU32, AtomicU32>, AtomicI32>,
        SeqlockPair<SeqlockPair<AtomicI32, AtomicI32>, AtomicU32>,
    >;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: SeqlockPair {
                    first: crate::Voltage::new_storage(&initial.cell_low_voltage()),
                    second: crate::Voltage::new_storage(&initial.cell_high_voltage()),
                },
                second: crate::BmsTemperature::new_storage(&initial.cell_low_temperature()),
            },
            second: SeqlockPair {
                first: SeqlockPair {
                    first: crate::BmsTemperature::new_storage(&initial.cell_high_temperature()),
                    second: crate::BmsTemperature::new_storage(&initial.bms_high_temperature()),
                },
                second: crate::VescSeconds::new_storage(&initial.message_age()),
            },
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::Voltage::store_relaxed(&storage.first.first.first, &value.cell_low_voltage());
        crate::Voltage::store_relaxed(&storage.first.first.second, &value.cell_high_voltage());
        crate::BmsTemperature::store_relaxed(&storage.first.second, &value.cell_low_temperature());
        crate::BmsTemperature::store_relaxed(
            &storage.second.first.first,
            &value.cell_high_temperature(),
        );
        crate::BmsTemperature::store_relaxed(
            &storage.second.first.second,
            &value.bms_high_temperature(),
        );
        crate::VescSeconds::store_relaxed(&storage.second.second, &value.message_age());
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self::new(
            crate::Voltage::load_relaxed(&storage.first.first.first),
            crate::Voltage::load_relaxed(&storage.first.first.second),
            crate::BmsTemperature::load_relaxed(&storage.first.second),
            crate::BmsTemperature::load_relaxed(&storage.second.first.first),
            crate::BmsTemperature::load_relaxed(&storage.second.first.second),
            crate::VescSeconds::load_relaxed(&storage.second.second),
        )
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::BmsSample {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        super::seqlock::init_seqlock_pair(
            super::seqlock::init_seqlock_pair(
                super::seqlock::init_seqlock_pair(
                    <crate::Voltage as SeqlockDefaultInit>::init_storage_default(),
                    <crate::Voltage as SeqlockDefaultInit>::init_storage_default(),
                ),
                <crate::BmsTemperature as SeqlockDefaultInit>::init_storage_default(),
            ),
            super::seqlock::init_seqlock_pair(
                super::seqlock::init_seqlock_pair(
                    <crate::BmsTemperature as SeqlockDefaultInit>::init_storage_default(),
                    <crate::BmsTemperature as SeqlockDefaultInit>::init_storage_default(),
                ),
                <crate::VescSeconds as SeqlockDefaultInit>::init_storage_default(),
            ),
        )
    }
}

impl SeqlockField for crate::FirmwareFaultRecord {
    type Storage = SeqlockPair<SeqlockPair<AtomicU32, AtomicU8>, SeqlockPair<AtomicU8, AtomicU8>>;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: crate::SystemInstant::new_storage(&initial.timestamp),
                second: u8::new_storage(&initial.id),
            },
            second: SeqlockPair {
                first: bool::new_storage(&initial.active),
                second: crate::FirmwareFaultWireCode::new_storage(&initial.code),
            },
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        crate::SystemInstant::store_relaxed(&storage.first.first, &value.timestamp);
        u8::store_relaxed(&storage.first.second, &value.id);
        bool::store_relaxed(&storage.second.first, &value.active);
        crate::FirmwareFaultWireCode::store_relaxed(&storage.second.second, &value.code);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self {
            timestamp: crate::SystemInstant::load_relaxed(&storage.first.first),
            id: u8::load_relaxed(&storage.first.second),
            active: bool::load_relaxed(&storage.second.first),
            code: crate::FirmwareFaultWireCode::load_relaxed(&storage.second.second),
        }
    }
}

#[cfg(feature = "in-place-init")]
impl SeqlockDefaultInit for crate::FirmwareFaultRecord {
    fn init_storage_default() -> impl pin_init::Init<Self::Storage, core::convert::Infallible> {
        super::seqlock::init_seqlock_pair(
            super::seqlock::init_seqlock_pair(
                <crate::SystemInstant as SeqlockDefaultInit>::init_storage_default(),
                <u8 as SeqlockDefaultInit>::init_storage_default(),
            ),
            super::seqlock::init_seqlock_pair(
                <bool as SeqlockDefaultInit>::init_storage_default(),
                <crate::FirmwareFaultWireCode as SeqlockDefaultInit>::init_storage_default(),
            ),
        )
    }
}

impl<const N: usize> SeqlockField for crate::FirmwareFaultHistory<N> {
    type Storage = SeqlockPair<
        SeqlockPair<SeqlockPair<AtomicU32, AtomicU8>, AtomicU8>,
        SeqlockPair<
            <[Option<crate::FirmwareFaultRecord>; N] as SeqlockField>::Storage,
            SeqlockPair<<usize as SeqlockField>::Storage, <usize as SeqlockField>::Storage>,
        >,
    >;

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        SeqlockPair {
            first: SeqlockPair {
                first: SeqlockPair {
                    first: u32::new_storage(&initial.active_alert_mask),
                    second: crate::FirmwareFaultWireCode::new_storage(&initial.code),
                },
                second: bool::new_storage(&initial.fatal),
            },
            second: SeqlockPair {
                first: <[Option<crate::FirmwareFaultRecord>; N] as SeqlockField>::new_storage(
                    &initial.records,
                ),
                second: SeqlockPair {
                    first: usize::new_storage(&initial.ring_next),
                    second: usize::new_storage(&initial.ring_len),
                },
            },
        }
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        u32::store_relaxed(&storage.first.first.first, &value.active_alert_mask);
        crate::FirmwareFaultWireCode::store_relaxed(&storage.first.first.second, &value.code);
        bool::store_relaxed(&storage.first.second, &value.fatal);
        <[Option<crate::FirmwareFaultRecord>; N] as SeqlockField>::store_relaxed(
            &storage.second.first,
            &value.records,
        );
        usize::store_relaxed(&storage.second.second.first, &value.ring_next);
        usize::store_relaxed(&storage.second.second.second, &value.ring_len);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        Self {
            active_alert_mask: u32::load_relaxed(&storage.first.first.first),
            code: crate::FirmwareFaultWireCode::load_relaxed(&storage.first.first.second),
            fatal: bool::load_relaxed(&storage.first.second),
            records: <[Option<crate::FirmwareFaultRecord>; N] as SeqlockField>::load_relaxed(
                &storage.second.first,
            ),
            ring_next: usize::load_relaxed(&storage.second.second.first),
            ring_len: usize::load_relaxed(&storage.second.second.second),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::seqlock::Seqlock;
    #[cfg(feature = "in-place-init")]
    use super::super::seqlock::SeqlockDefaultInit;
    use crate::{
        AngleCurrentGain, ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX,
        ImuQuaternionY, ImuQuaternionZ, IntegralCurrentGain, MahonyPitchGain, MahonyRollGain,
        PidScale, RateCurrentGain,
    };

    fn assert_round_trip<T: super::SeqlockField + PartialEq + core::fmt::Debug>(
        initial: T,
        next: T,
    ) {
        let (lock, mut perm) = Seqlock::<T>::new_pair(initial);
        assert_eq!(lock.read(), Some(initial));
        lock.write(&mut perm, next);
        assert_eq!(lock.read(), Some(next));
    }

    #[cfg(feature = "in-place-init")]
    fn assert_default_init_equals<T: SeqlockDefaultInit + PartialEq + core::fmt::Debug>(
        expected: T,
    ) {
        use pin_init::Init as _;

        let (init, _perm) = Seqlock::<T>::init_in_place_default();
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for `Seqlock<T>`,
        // and `__init` is infallible so `storage` is initialized on return.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.read(), Some(expected));
    }

    #[test]
    fn control_and_imu_round_trip() {
        assert_round_trip(
            AngleCurrentGain::new(10.0).scaled_by(PidScale::new(0.5)),
            AngleCurrentGain::new(12.5).scaled_by(PidScale::new(0.25)),
        );
        let gain = AngleCurrentGain::new(11.25).scaled_by(PidScale::new(0.75));
        let (gain_lock, mut gain_perm) = Seqlock::<AngleCurrentGain>::new_pair(gain);
        let read_gain = gain_lock.read().expect("angle current gain readable");
        assert_eq!(
            read_gain.base_amps_per_degree().to_bits(),
            gain.base_amps_per_degree().to_bits()
        );
        assert_eq!(
            read_gain.scale().value().to_bits(),
            gain.scale().value().to_bits()
        );
        let neg_zero_gain = AngleCurrentGain::new(-0.0).scaled_by(PidScale::new(-0.0));
        gain_lock.write(&mut gain_perm, neg_zero_gain);
        let read_neg_zero = gain_lock.read().expect("negative zero gain readable");
        assert_eq!(
            read_neg_zero.base_amps_per_degree().to_bits(),
            (-0.0_f32).to_bits()
        );
        assert_eq!(
            read_neg_zero.scale().value().to_bits(),
            (-0.0_f32).to_bits()
        );

        assert_round_trip(PidScale::new(0.5), PidScale::new(1.75));
        assert_round_trip(MahonyPitchGain::new(1.2), MahonyPitchGain::new(2.4));
        assert_round_trip(MahonyRollGain::new(0.8), MahonyRollGain::new(1.6));
        assert_round_trip(RateCurrentGain::new(0.35), RateCurrentGain::new(-0.75));
        assert_round_trip(
            IntegralCurrentGain::new(0.01),
            IntegralCurrentGain::new(0.05),
        );

        let q1 = ImuQuaternion::from_components(
            ImuQuaternionW::new(1.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        );
        let q2 = ImuQuaternion::from_components(
            ImuQuaternionW::new(0.5),
            ImuQuaternionX::new(-0.5),
            ImuQuaternionY::new(0.5),
            ImuQuaternionZ::new(-0.5),
        );
        assert_round_trip(q1, q2);
        assert_round_trip(
            ImuOrientation::from_quaternion(q1),
            ImuOrientation::from_quaternion(q2),
        );
        assert_round_trip(
            crate::DataRecorderFlags::empty(),
            crate::DataRecorderFlags::RECORDING | crate::DataRecorderFlags::AUTOSTOP,
        );
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn control_and_imu_init_in_place_default_matches_expected() {
        assert_default_init_equals(AngleCurrentGain::default());
        assert_default_init_equals(PidScale::default());
        assert_default_init_equals(MahonyPitchGain::default());
        assert_default_init_equals(MahonyRollGain::default());
        assert_default_init_equals(RateCurrentGain::default());
        assert_default_init_equals(IntegralCurrentGain::default());
        assert_default_init_equals(ImuOrientation::identity());
        assert_default_init_equals(ImuOrientation::identity().quaternion());
        assert_default_init_equals(crate::DataRecorderFlags::empty());
        assert_default_init_equals(crate::FirmwareFaultRecord {
            timestamp: crate::SystemInstant::from_ticks(0),
            id: 0,
            active: false,
            code: crate::FirmwareFaultWireCode::from_wire_code(0),
        });
    }

    #[test]
    fn firmware_fault_history_round_trip() {
        let initial = crate::FirmwareFaultHistory::<4>::default();
        let mut next = initial;
        next.update(
            crate::FirmwareFault::Active(crate::FirmwareFaultId::AbsoluteOverCurrent),
            crate::SystemInstant::from_ticks(10),
            true,
        );
        next.record_alert(2, true, crate::SystemInstant::from_ticks(20));
        next.record_alert(3, true, crate::SystemInstant::from_ticks(30));
        next.record_alert(2, false, crate::SystemInstant::from_ticks(40));
        next.record_alert(4, true, crate::SystemInstant::from_ticks(50));

        assert_round_trip(initial, next);

        let (lock, mut perm) = Seqlock::<crate::FirmwareFaultHistory<4>>::new_pair(next);
        lock.write(&mut perm, initial);
        assert_eq!(lock.read(), Some(initial));
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn firmware_fault_history_init_in_place_zeroed_works() {
        use pin_init::Init as _;

        let (init, mut perm) =
            Seqlock::<crate::FirmwareFaultHistory<4>, ()>::init_in_place_zeroed();
        let mut storage = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage` is exclusively owned, valid for
        // `Seqlock<FirmwareFaultHistory<4>, ()>`, and `__init` is infallible so
        // `storage` is initialized on return.
        let lock = unsafe {
            let _ok = init.__init(pin_init::PinUninit::new(&mut storage));
            storage.assume_init_ref()
        };
        assert_eq!(lock.sequence(), 0);
        assert_eq!(
            lock.read(),
            Some(crate::FirmwareFaultHistory::<4>::default())
        );

        let mut updated = crate::FirmwareFaultHistory::<4>::default();
        updated.update(
            crate::FirmwareFault::Active(crate::FirmwareFaultId::OverTemperatureFet),
            crate::SystemInstant::from_ticks(7),
            true,
        );
        updated.record_alert(2, true, crate::SystemInstant::from_ticks(9));
        lock.write(&mut perm, updated);
        assert_eq!(lock.read(), Some(updated));

        let (init_20, _perm_20) =
            Seqlock::<crate::FirmwareFaultHistory<20>, ()>::init_in_place_zeroed();
        let mut storage_20 = core::mem::MaybeUninit::uninit();
        // SAFETY: `storage_20` is exclusively owned, valid for
        // `Seqlock<FirmwareFaultHistory<20>, ()>`, and `__init` is infallible.
        let lock_20 = unsafe {
            let _ok = init_20.__init(pin_init::PinUninit::new(&mut storage_20));
            storage_20.assume_init_ref()
        };
        assert_eq!(
            lock_20.read(),
            Some(crate::FirmwareFaultHistory::<20>::default())
        );
    }
}
