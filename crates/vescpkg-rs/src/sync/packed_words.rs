//! Little-endian packing for byte payloads stored as atomic 32-bit words.

use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};

/// Pack bytes into little-endian words, zero-padding all unused destination bytes.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn pack_bytes_le(bytes: &[u8], dst: &mut [u32]) {
    let mut bytes = bytes.iter().copied();
    for word in dst {
        *word = next_word(&mut bytes);
    }
}

fn next_word(bytes: &mut impl Iterator<Item = u8>) -> u32 {
    u32::from_le_bytes(core::array::from_fn(|_| bytes.next().unwrap_or(0)))
}

/// Unpack little-endian words into bytes, zero-filling any remaining destination.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn unpack_bytes_le(src: &[u32], dst: &mut [u8]) {
    for (index, dst_byte) in dst.iter_mut().enumerate() {
        let word = src.get(index >> 2).copied().unwrap_or(0);
        *dst_byte = (word >> ((index & 3) << 3)).to_le_bytes()[0];
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn store_u32_words(storage: &[AtomicU32], value: &[u32]) {
    for (dst, word) in storage.iter().zip(value) {
        dst.store(*word, Ordering::Relaxed);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn load_u32_words_uninit(storage: &[AtomicU32], out: &mut [MaybeUninit<u32>]) {
    for (dst, word) in out.iter_mut().zip(storage) {
        dst.write(word.load(Ordering::Relaxed));
    }
}

/// Fixed-size little-endian words that can be atomically stored in a seqlock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct PackedWords<const WORDS: usize>(pub [u32; WORDS]);

// SAFETY: `PackedWords` contains only `u32` values, whose all-zero bit pattern
// is valid for every word in the array.
unsafe impl<const WORDS: usize> crate::pin_init::ZeroInit for PackedWords<WORDS> {}

impl<const WORDS: usize> Default for PackedWords<WORDS> {
    #[inline]
    fn default() -> Self {
        Self([0; WORDS])
    }
}

impl<const WORDS: usize> PackedWords<WORDS> {
    /// All-zero packed words.
    pub const ZERO: Self = Self([0; WORDS]);

    /// Pack bytes into a fixed-size word array, truncating excess input.
    #[inline]
    #[must_use]
    pub fn from_bytes_le(bytes: &[u8]) -> Self {
        let mut bytes = bytes.iter().copied();
        Self(core::array::from_fn(|_| next_word(&mut bytes)))
    }

    /// Replace all words with a packed byte prefix, zeroing stale trailing words.
    #[inline]
    pub fn pack_from(&mut self, bytes: &[u8]) {
        pack_bytes_le(bytes, &mut self.0);
    }

    /// Unpack these words into `dst`, zero-filling beyond the stored words.
    #[inline]
    pub fn unpack_into(&self, dst: &mut [u8]) {
        self.with_bytes_le(|bytes| {
            let (out, tail) = dst.split_at_mut(dst.len().min(bytes.len()));
            for (target, &byte) in out.iter_mut().zip(bytes) {
                *target = byte;
            }
            tail.fill(0);
        });
    }

    /// Inspect all little-endian bytes, including any trailing padding.
    ///
    /// Little-endian targets borrow the snapshot directly. Big-endian targets
    /// convert the words to little-endian bytes for the duration of the call.
    #[inline]
    pub fn with_bytes_le<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        #[cfg(target_endian = "little")]
        // SAFETY: Every u32 consists of four initialized bytes with no padding.
        // Arrays are contiguous, u8 has alignment one, and the shared view
        // cannot outlive this borrow. This is a plain snapshot, not atomic storage.
        let bytes = unsafe { &*core::ptr::from_ref(&self.0).cast::<[[u8; 4]; WORDS]>() };
        #[cfg(target_endian = "big")]
        let bytes = &self.0.map(u32::to_le_bytes);
        f(bytes.as_flattened())
    }

    /// Edit the little-endian bytes of this private snapshot, including padding.
    #[inline]
    pub fn with_bytes_le_mut<R>(&mut self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        #[cfg(target_endian = "little")]
        {
            // SAFETY: Each u32 has four initialized bytes, no padding and
            // accepts every bit pattern. The byte view has weaker alignment
            // and exclusively borrows this non-atomic array for the call.
            let bytes =
                unsafe { &mut *core::ptr::from_mut(&mut self.0).cast::<[[u8; 4]; WORDS]>() };
            f(bytes.as_flattened_mut())
        }
        #[cfg(target_endian = "big")]
        {
            let mut bytes = self.0.map(u32::to_le_bytes);
            let result = f(bytes.as_flattened_mut());
            self.0 = bytes.map(u32::from_le_bytes);
            result
        }
    }

    /// Borrow the packed word array.
    #[inline]
    #[must_use]
    pub const fn as_words(&self) -> &[u32; WORDS] {
        &self.0
    }

    /// Mutably borrow the packed word array.
    #[inline]
    #[must_use]
    pub fn as_words_mut(&mut self) -> &mut [u32; WORDS] {
        &mut self.0
    }
}

impl<const WORDS: usize> super::seqlock::SeqlockField for PackedWords<WORDS> {
    type Storage = [AtomicU32; WORDS];

    #[inline]
    fn new_storage(initial: &Self) -> Self::Storage {
        core::array::from_fn(|i| AtomicU32::new(initial.0.get(i).copied().unwrap_or(0)))
    }

    #[inline]
    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        store_u32_words(storage, &value.0);
    }

    #[inline]
    fn load_relaxed(storage: &Self::Storage) -> Self {
        let mut out = MaybeUninit::<Self>::uninit();
        // SAFETY: `Self: Copy` (`Unpin`), so pinning imposes no extra
        // obligation, and `load_relaxed_into` returns `InitOk` proving `out`
        // was fully initialized.
        unsafe {
            let slot = crate::pin_init::PinUninit::new(&mut out);
            let _ = Self::load_relaxed_into(storage, slot);
            out.assume_init()
        }
    }

    #[inline]
    fn load_relaxed_into<'a>(
        storage: &Self::Storage,
        mut slot: crate::pin_init::PinUninit<'a, Self>,
    ) -> crate::pin_init::InitOk<'a, Self> {
        // SAFETY: `PackedWords<WORDS>` is `#[repr(transparent)]` over
        // `[u32; WORDS]`, so `MaybeUninit<Self>` and `[MaybeUninit<u32>; WORDS]`
        // share identical layout. Both `storage` and `dst` have exact length
        // `WORDS`, so `load_u32_words_uninit` initializes every element before
        // `slot.init_ok()`.
        unsafe {
            let dst = &mut *slot
                .get_mut()
                .as_mut_ptr()
                .cast::<[MaybeUninit<u32>; WORDS]>();
            load_u32_words_uninit(storage, dst);
            slot.init_ok()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::PackedWords;
    use crate::sync::{ConfigMailbox, Seqlock};

    #[test]
    fn non_multiple_of_four_byte_lengths_round_trip() {
        let input: [u8; 282] = core::array::from_fn(|i| u8::try_from(i % 251).unwrap_or(0));
        let packed = PackedWords::<71>::from_bytes_le(&input);
        let mut output = [0_u8; 282];
        packed.unpack_into(&mut output);
        assert_eq!(output, input);

        let short = PackedWords::<2>::from_bytes_le(&[1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(short.as_words(), &[0x0403_0201, 0x0007_0605]);
    }

    #[test]
    fn byte_view_exposes_little_endian_words_including_padding() {
        let words = PackedWords([0x0123_4567, 0x0000_abcd]);
        words.with_bytes_le(|bytes| assert_eq!(bytes, &[0x67, 0x45, 0x23, 0x01, 0xcd, 0xab, 0, 0]));
        PackedWords::<0>::ZERO.with_bytes_le(|bytes| assert_eq!(bytes, []));
        let input = [0x11, 0x22, 0x33, 0x44, 0x55];
        let short = PackedWords::<1>::from_bytes_le(&input);
        short.with_bytes_le(|bytes| assert_eq!(bytes, &input[..4]));
    }

    #[test]
    fn byte_edits_cross_word_boundaries_and_preserve_neighbors() {
        let mut words = PackedWords([0x0123_4567, 0x89ab_cdef]);
        words.with_bytes_le_mut(|bytes| bytes[3..5].copy_from_slice(&[0xaa, 0xbb]));
        assert_eq!(words.as_words(), &[0xaa23_4567, 0x89ab_cdbb]);
        let mut dst = [0xff; 9];
        words.unpack_into(&mut dst);
        assert_eq!(dst, [0x67, 0x45, 0x23, 0xaa, 0xbb, 0xcd, 0xab, 0x89, 0]);
    }

    #[test]
    fn pack_from_clears_stale_tail_words() {
        let mut packed = PackedWords::<3>::from_bytes_le(&[1, 2, 3, 4, 5, 6, 7, 8, 9]);
        packed.pack_from(&[42]);
        assert_eq!(packed.as_words(), &[42, 0, 0]);
    }

    #[test]
    fn seqlock_and_config_mailbox_round_trip() {
        let initial = PackedWords::<71>::from_bytes_le(&[1, 2, 3]);
        let lock = Seqlock::new_shared(initial);
        let next = PackedWords::<71>::from_bytes_le(&[9; 282]);
        lock.write_shared(next);
        assert_eq!(lock.read(), Some(next));

        let mailbox = ConfigMailbox::new(PackedWords::<25>::ZERO);
        let staged = PackedWords::<25>::from_bytes_le(&[7; 99]);
        let seq = mailbox.stage(staged);
        assert_eq!(mailbox.read_unapplied(), Some((seq, staged)));
    }
}
