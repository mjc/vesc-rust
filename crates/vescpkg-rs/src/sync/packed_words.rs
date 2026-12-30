//! Little-endian packing for byte payloads stored as atomic 32-bit words.

use core::sync::atomic::{AtomicU32, Ordering};

/// Pack bytes into little-endian words, zero-padding all unused destination bytes.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn pack_bytes_le(bytes: &[u8], dst: &mut [u32]) {
    for word in dst.iter_mut() {
        *word = 0;
    }
    let mut bytes = bytes.iter().copied();
    for word in dst.iter_mut() {
        let b0 = bytes.next().unwrap_or(0);
        let b1 = bytes.next().unwrap_or(0);
        let b2 = bytes.next().unwrap_or(0);
        let b3 = bytes.next().unwrap_or(0);
        *word = u32::from_le_bytes([b0, b1, b2, b3]);
    }
}

/// Unpack little-endian words into bytes, zero-filling any remaining destination.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn unpack_bytes_le(src: &[u32], dst: &mut [u8]) {
    dst.fill(0);
    for (bytes, word) in dst.chunks_mut(4).zip(src.iter()) {
        let encoded = word.to_le_bytes();
        for (dst_byte, byte) in bytes.iter_mut().zip(encoded) {
            *dst_byte = byte;
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn store_u32_words(storage: &[AtomicU32], value: &[u32]) {
    for (dst, word) in storage.iter().zip(value) {
        dst.store(*word, Ordering::Relaxed);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn load_u32_words(storage: &[AtomicU32], out: &mut [u32]) {
    for (dst, word) in out.iter_mut().zip(storage) {
        *dst = word.load(Ordering::Relaxed);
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
    fn default() -> Self {
        Self([0; WORDS])
    }
}

impl<const WORDS: usize> PackedWords<WORDS> {
    /// All-zero packed words.
    pub const ZERO: Self = Self([0; WORDS]);

    /// Pack bytes into a fixed-size word array, truncating excess input.
    #[must_use]
    pub fn from_bytes_le(bytes: &[u8]) -> Self {
        let mut packed = Self::ZERO;
        pack_bytes_le(bytes, &mut packed.0);
        packed
    }

    /// Replace all words with a packed byte prefix, zeroing stale trailing words.
    pub fn pack_from(&mut self, bytes: &[u8]) {
        pack_bytes_le(bytes, &mut self.0);
    }

    /// Unpack these words into `dst`, zero-filling beyond the stored words.
    pub fn unpack_into(&self, dst: &mut [u8]) {
        unpack_bytes_le(&self.0, dst);
    }

    /// Borrow the packed word array.
    #[must_use]
    pub const fn as_words(&self) -> &[u32; WORDS] {
        &self.0
    }

    /// Mutably borrow the packed word array.
    #[must_use]
    pub fn as_words_mut(&mut self) -> &mut [u32; WORDS] {
        &mut self.0
    }
}

impl<const WORDS: usize> super::seqlock::SeqlockField for PackedWords<WORDS> {
    type Storage = [AtomicU32; WORDS];

    fn new_storage(initial: &Self) -> Self::Storage {
        core::array::from_fn(|i| AtomicU32::new(initial.0.get(i).copied().unwrap_or(0)))
    }

    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        store_u32_words(storage, &value.0);
    }

    fn load_relaxed(storage: &Self::Storage) -> Self {
        let mut out = [0_u32; WORDS];
        load_u32_words(storage, &mut out);
        Self(out)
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
