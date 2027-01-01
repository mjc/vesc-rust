//! Atomic storage for copyable values represented by one packed `u32`.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, Ordering};

/// Conversion between a copyable value and its exact 32-bit storage form.
pub trait PackU32: Copy {
    /// Encode this value into 32 bits.
    fn pack_u32(self) -> u32;

    /// Decode a value from its 32-bit storage form.
    fn unpack_u32(bits: u32) -> Self;
}

/// Atomic storage for values represented by one `u32`.
#[repr(transparent)]
pub struct AtomicPacked<T: PackU32> {
    raw: AtomicU32,
    _marker: PhantomData<fn() -> T>,
}

// SAFETY: `AtomicPacked` is `#[repr(transparent)]` over `AtomicU32`; all-zero
// bytes initialize `AtomicU32::new(0)` and `PhantomData`.
unsafe impl<T: PackU32> crate::pin_init::ZeroInit for AtomicPacked<T> {}

impl<T: PackU32> AtomicPacked<T> {
    /// Construct atomic storage from raw packed bits.
    #[inline]
    #[must_use]
    pub const fn from_raw(bits: u32) -> Self {
        Self {
            raw: AtomicU32::new(bits),
            _marker: PhantomData,
        }
    }

    /// Construct atomic storage initialized with `value`.
    #[inline]
    #[must_use]
    pub fn new(value: T) -> Self {
        Self::from_raw(value.pack_u32())
    }

    /// Load and decode the current value (`Ordering::Acquire`).
    #[inline]
    #[must_use]
    pub fn load(&self) -> T {
        T::unpack_u32(self.raw.load(Ordering::Acquire))
    }

    /// Load in the global sequentially consistent order.
    #[inline]
    pub fn load_sequential(&self) -> T {
        T::unpack_u32(self.raw.load(Ordering::SeqCst))
    }

    /// Encode and store `value` (`Ordering::Release`).
    #[inline]
    pub fn store(&self, value: T) {
        self.raw.store(value.pack_u32(), Ordering::Release);
    }

    /// Store in the global sequentially consistent order.
    #[inline]
    pub fn store_sequential(&self, value: T) {
        self.raw.store(value.pack_u32(), Ordering::SeqCst);
    }

    /// Replace the value and return the previous decoded value (`Ordering::AcqRel`).
    #[inline]
    #[must_use]
    pub fn swap(&self, value: T) -> T {
        T::unpack_u32(self.raw.swap(value.pack_u32(), Ordering::AcqRel))
    }

    /// Load the raw packed bits (`Ordering::Acquire`).
    #[inline]
    #[must_use]
    pub fn raw(&self) -> u32 {
        self.raw.load(Ordering::Acquire)
    }
}

impl<T: PackU32 + Default> Default for AtomicPacked<T> {
    fn default() -> Self {
        Self::new(T::default())
    }
}

impl<T: PackU32 + core::fmt::Debug> core::fmt::Debug for AtomicPacked<T> {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_tuple("AtomicPacked")
            .field(&self.load())
            .finish()
    }
}

/// Create atomic storage for a packed value using relaxed ordering.
#[inline]
pub fn new_packed_storage<T: PackU32>(initial: &T) -> AtomicU32 {
    AtomicU32::new((*initial).pack_u32())
}

/// Store a packed value with relaxed ordering for use inside a seqlock.
#[inline]
pub fn store_packed_relaxed<T: PackU32>(storage: &AtomicU32, value: &T) {
    storage.store((*value).pack_u32(), Ordering::Relaxed);
}

/// Load and decode a packed value with relaxed ordering for use inside a seqlock.
#[inline]
#[must_use]
pub fn load_packed_relaxed<T: PackU32>(storage: &AtomicU32) -> T {
    T::unpack_u32(storage.load(Ordering::Relaxed))
}

#[cfg(test)]
mod tests {
    use core::sync::atomic::AtomicU32;

    use super::{
        AtomicPacked, PackU32, load_packed_relaxed, new_packed_storage, store_packed_relaxed,
    };
    use crate::sync::SeqlockField;

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    struct Sample(u32);

    impl PackU32 for Sample {
        fn pack_u32(self) -> u32 {
            self.0
        }

        fn unpack_u32(bits: u32) -> Self {
            Self(bits)
        }
    }

    impl SeqlockField for Sample {
        type Storage = AtomicU32;

        fn new_storage(initial: &Self) -> Self::Storage {
            new_packed_storage(initial)
        }

        fn store_relaxed(storage: &Self::Storage, value: &Self) {
            store_packed_relaxed(storage, value);
        }

        fn load_relaxed(storage: &Self::Storage) -> Self {
            load_packed_relaxed(storage)
        }
    }

    #[test]
    fn atomic_packed_operations_and_default() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<AtomicPacked<Sample>>();

        let value = AtomicPacked::new(Sample(11));
        assert_eq!(value.load(), Sample(11));
        value.store(Sample(17));
        assert_eq!(value.swap(Sample(23)), Sample(17));
        assert_eq!(value.raw(), 23);
        assert_eq!(AtomicPacked::<Sample>::default().load(), Sample::default());
    }

    #[test]
    fn zero_init_matches_raw_zero() {
        // SAFETY: all-zero bytes validly initialize the atomic and marker.
        let zeroed =
            unsafe { core::mem::MaybeUninit::<AtomicPacked<Sample>>::zeroed().assume_init() };
        assert_eq!(zeroed.raw(), AtomicPacked::<Sample>::from_raw(0).raw());
    }

    #[test]
    fn seqlock_field_helpers_round_trip() {
        let initial = Sample(31);
        let storage = Sample::new_storage(&initial);
        Sample::store_relaxed(&storage, &Sample(47));
        assert_eq!(Sample::load_relaxed(&storage), Sample(47));
    }
}
