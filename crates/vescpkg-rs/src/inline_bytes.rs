//! Fixed-capacity inline byte storage for small, bounded payloads.

/// A fixed-capacity byte buffer that stores its active length inline.
#[derive(Clone, Copy)]
pub struct InlineBytes<const N: usize> {
    buf: [u8; N],
    len: u8,
}

// SAFETY: `buf` all-zero and `len = 0` is a valid empty `InlineBytes<N>`.
unsafe impl<const N: usize> crate::pin_init::ZeroInit for InlineBytes<N> {}

impl<const N: usize> InlineBytes<N> {
    /// Empty byte buffer with capacity `N`.
    pub const EMPTY: Self = {
        assert!(N <= u8::MAX as usize, "InlineBytes capacity must fit in u8");
        Self {
            buf: [0; N],
            len: 0,
        }
    };

    /// Construct an empty byte buffer with capacity `N`.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(N <= u8::MAX as usize, "InlineBytes capacity must fit in u8");
        }
        Self::EMPTY
    }

    /// Copy the first `N` bytes of `src` into a new buffer.
    #[inline]
    #[must_use]
    pub fn from_prefix(src: &[u8]) -> Self {
        const {
            assert!(N <= u8::MAX as usize, "InlineBytes capacity must fit in u8");
        }
        let mut out = Self::EMPTY;
        let _ = out.set_prefix(src);
        out
    }

    /// Copy `src` into a new buffer, returning `None` when it exceeds capacity.
    #[inline]
    #[must_use]
    pub fn try_from_slice(src: &[u8]) -> Option<Self> {
        const {
            assert!(N <= u8::MAX as usize, "InlineBytes capacity must fit in u8");
        }
        (src.len() <= N).then(|| Self::from_prefix(src))
    }

    /// Replace the active prefix with up to `N` bytes from `src`.
    #[inline]
    pub fn set_prefix(&mut self, src: &[u8]) -> usize {
        let mut copied = 0;
        for (dst, &byte) in self.buf.iter_mut().zip(src) {
            *dst = byte;
            copied += 1;
        }
        self.len = u8::try_from(copied).unwrap_or(u8::MAX);
        copied
    }

    /// Mark the buffer empty without clearing its backing bytes.
    #[inline]
    pub fn clear(&mut self) {
        self.len = 0;
    }

    /// Borrow the active bytes.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        self.buf.get(..usize::from(self.len)).unwrap_or(&self.buf)
    }

    /// Return the number of active bytes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Return the active length as a `u8`.
    #[must_use]
    pub const fn len_u8(&self) -> u8 {
        self.len
    }

    /// Return whether the buffer is empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Return the buffer capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }
}

impl<const N: usize> Default for InlineBytes<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> core::fmt::Debug for InlineBytes<N> {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_tuple("InlineBytes")
            .field(&self.as_slice())
            .finish()
    }
}

impl<const N: usize> core::ops::Deref for InlineBytes<N> {
    type Target = [u8];

    fn deref(&self) -> &Self::Target {
        self.as_slice()
    }
}

impl<const N: usize> AsRef<[u8]> for InlineBytes<N> {
    fn as_ref(&self) -> &[u8] {
        self.as_slice()
    }
}

impl<const N: usize> PartialEq for InlineBytes<N> {
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}

impl<const N: usize> Eq for InlineBytes<N> {}

#[cfg(test)]
mod tests {
    use super::InlineBytes;

    #[test]
    fn empty_and_default() {
        assert_eq!(InlineBytes::<4>::new(), InlineBytes::default());
        assert!(InlineBytes::<4>::EMPTY.is_empty());
        assert_eq!(InlineBytes::<4>::new().capacity(), 4);
    }

    #[test]
    fn from_prefix_truncates() {
        let bytes = InlineBytes::<3>::from_prefix(&[1, 2, 3, 4]);
        assert_eq!(bytes.as_slice(), &[1, 2, 3]);
        assert_eq!(bytes.len_u8(), 3);
    }

    #[test]
    fn try_from_slice_checks_capacity() {
        assert_eq!(
            InlineBytes::<2>::try_from_slice(&[4, 5]).as_deref(),
            Some(&[4, 5][..])
        );
        assert_eq!(InlineBytes::<2>::try_from_slice(&[4, 5, 6]), None);
    }

    #[test]
    fn set_prefix_clear_and_equality_ignore_stale_tail() {
        let mut bytes = InlineBytes::<4>::from_prefix(&[1, 2, 3, 4]);
        assert_eq!(bytes.set_prefix(&[9]), 1);
        assert_eq!(bytes, InlineBytes::from_prefix(&[9]));
        bytes.clear();
        assert_eq!(bytes, InlineBytes::new());
    }

    #[test]
    fn zero_init_matches_empty() {
        // SAFETY: all-zero bytes are a valid empty `InlineBytes<4>`.
        let zeroed = unsafe { core::mem::MaybeUninit::<InlineBytes<4>>::zeroed().assume_init() };
        assert_eq!(zeroed, InlineBytes::new());
    }
}
