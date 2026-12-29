//! Allocation-free overwriting FIFO byte ring buffer.

/// Fixed-capacity overwriting FIFO byte ring buffer (`no_std`, zero-alloc).
///
/// When full, [`push`](Self::push) and [`extend`](Self::extend) discard the
/// oldest buffered byte(s) to make room for new data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ByteRingBuffer<const N: usize> {
    buf: [u8; N],
    head: usize,
    len: usize,
}

impl<const N: usize> ByteRingBuffer<N> {
    /// Construct an empty ring buffer.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(N > 0, "ByteRingBuffer capacity must be greater than zero");
        }
        Self {
            buf: [0; N],
            head: 0,
            len: 0,
        }
    }

    /// Initialize `ptr` to an empty ring buffer without staging `[u8; N]` on the stack.
    ///
    /// # Safety
    ///
    /// `ptr` must be valid for writes of `Self` and properly aligned.
    unsafe fn write_default(ptr: *mut Self) {
        const {
            assert!(N > 0, "ByteRingBuffer capacity must be greater than zero");
        }
        // SAFETY: Caller guarantees `ptr` is valid for writes and aligned.
        // Every field (`[u8; N]`, `usize`, `usize`) has a valid all-zero representation.
        unsafe {
            ptr.write_bytes(0, 1);
        }
    }

    /// Construct an empty ring buffer directly in place without staging `[u8; N]` on the stack.
    #[cfg(feature = "in-place-init")]
    #[must_use]
    pub fn init_in_place() -> impl pin_init::Init<Self, core::convert::Infallible> {
        pin_init::init_from_closure(|mut slot: pin_init::PinUninit<'_, Self>| {
            let ptr = slot.get_mut().as_mut_ptr();
            // SAFETY: `PinUninit` guarantees `ptr` is valid for writes and properly aligned,
            // and `write_default` initializes every field of `Self`.
            unsafe {
                Self::write_default(ptr);
                Ok(slot.init_ok())
            }
        })
    }

    /// Return the fixed capacity in bytes.
    #[inline]
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Return the number of buffered bytes currently stored.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Return `true` when no bytes are buffered.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Discard all buffered bytes.
    #[inline]
    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    /// Append one byte, overwriting the oldest byte if the buffer is already full.
    pub fn push(&mut self, byte: u8) {
        const {
            assert!(N > 0, "ByteRingBuffer capacity must be greater than zero");
        }
        let write_idx = self.wrapping_index(self.len);
        if let Some(slot) = self.buf.get_mut(write_idx) {
            *slot = byte;
        }
        if self.len < N {
            self.len = self.len.saturating_add(1);
        } else {
            self.head = self.wrapping_index(1);
        }
    }

    /// Append all bytes from `bytes`, retaining the newest `N` bytes on overflow.
    pub fn extend(&mut self, bytes: &[u8]) {
        const {
            assert!(N > 0, "ByteRingBuffer capacity must be greater than zero");
        }
        let slice = if bytes.len() > N {
            let skip = bytes.len().saturating_sub(N);
            self.clear();
            bytes.get(skip..).unwrap_or(bytes)
        } else {
            bytes
        };
        for &byte in slice {
            self.push(byte);
        }
    }

    /// Drain up to `out.len()` buffered bytes in FIFO order, returning the count written.
    pub fn drain(&mut self, out: &mut [u8]) -> usize {
        const {
            assert!(N > 0, "ByteRingBuffer capacity must be greater than zero");
        }
        let count = out.len().min(self.len);
        if count == 0 {
            return 0;
        }
        let first_len = count.min(N.saturating_sub(self.head));
        let second_len = count.saturating_sub(first_len);
        let Some((dst_first, dst_rest)) = out.split_at_mut_checked(first_len) else {
            return 0;
        };
        if let Some(src_first) = self.buf.get(self.head..self.head.saturating_add(first_len)) {
            dst_first.copy_from_slice(src_first);
        }
        if second_len > 0
            && let (Some(dst_second), Some(src_second)) =
                (dst_rest.get_mut(..second_len), self.buf.get(..second_len))
        {
            dst_second.copy_from_slice(src_second);
        }
        self.head = self.wrapping_index(count);
        self.len = self.len.saturating_sub(count);
        count
    }

    #[inline]
    fn wrapping_index(&self, offset: usize) -> usize {
        let sum = self.head.wrapping_add(offset);
        if sum >= N { sum.wrapping_sub(N) } else { sum }
    }
}

impl<const N: usize> Default for ByteRingBuffer<N> {
    fn default() -> Self {
        let mut slot = core::mem::MaybeUninit::<Self>::uninit();
        // SAFETY: `slot.as_mut_ptr()` is valid for writes and aligned,
        // and `write_default` initializes every field of `Self`.
        unsafe {
            Self::write_default(slot.as_mut_ptr());
            slot.assume_init()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::ByteRingBuffer;

    #[test]
    fn push_extend_and_drain_preserve_fifo_and_overwrite_oldest() {
        let mut ring = ByteRingBuffer::<4>::new();
        assert!(ring.is_empty());
        assert_eq!(ring.capacity(), 4);

        ring.extend(&[1, 2, 3]);
        assert_eq!(ring.len(), 3);

        let mut out = [0_u8; 2];
        assert_eq!(ring.drain(&mut out), 2);
        assert_eq!(out, [1, 2]);
        assert_eq!(ring.len(), 1);

        // Wrap around and overwrite oldest byte (`3`).
        ring.extend(&[4, 5, 6, 7]);
        assert_eq!(ring.len(), 4);
        let mut full = [0_u8; 6];
        assert_eq!(ring.drain(&mut full), 4);
        assert_eq!(&full[..4], &[4, 5, 6, 7]);
        assert!(ring.is_empty());

        // Overflowing extend keeps newest `N` bytes.
        ring.extend(&[10, 11, 12, 13, 14, 15]);
        assert_eq!(ring.len(), 4);
        assert_eq!(ring.drain(&mut full), 4);
        assert_eq!(&full[..4], &[12, 13, 14, 15]);

        ring.push(42);
        ring.clear();
        assert!(ring.is_empty());
        assert_eq!(ring.drain(&mut full), 0);
    }

    #[test]
    fn default_matches_new() {
        let ring = ByteRingBuffer::<8>::default();
        assert_eq!(ring, ByteRingBuffer::<8>::new());
    }
}
