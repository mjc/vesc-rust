use super::alloc::{alloc::alloc_zeroed, boxed::Box};
use core::{
    alloc::Layout,
    ptr::{self, NonNull},
};

/// Stable, fallibly allocated DMA storage. The allocator must use DMA-accessible RAM.
#[derive(Debug, PartialEq)]
pub struct DmaHalfWordBuffer(Box<[u16]>);

impl DmaHalfWordBuffer {
    /// Allocate zeroed half-words. Reject empty, oversized or failed allocations.
    #[must_use]
    pub fn new(count: usize) -> Option<Self> {
        if count == 0 {
            return None;
        }
        let layout = Layout::array::<u16>(count).ok()?;
        // SAFETY: The layout is nonempty and fits in isize. The global allocator
        // returns an aligned block or null, which we report to the caller.
        let data = NonNull::new(unsafe { alloc_zeroed(layout) })?.cast::<u16>();
        let slice = ptr::slice_from_raw_parts_mut(data.as_ptr(), count);
        // SAFETY: All elements are initialized, the layout matches the boxed
        // slice exactly and ownership of this global allocation transfers once.
        Some(Self(unsafe { Box::from_raw(slice) }))
    }

    /// Number of allocated pulses.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.0.len()
    }

    /// Borrow the initialized prefix after DMA has stopped.
    #[must_use]
    pub fn as_mut_slice(&mut self, count: usize) -> Option<&mut [u16]> {
        self.0.get_mut(..count)
    }

    /// Borrow the initialized prefix for DMA.
    #[must_use]
    pub fn as_slice(&self, count: usize) -> Option<&[u16]> {
        self.0.get(..count)
    }

    /// Transfer ownership of the allocation into a raw non-null slice pointer.
    pub(crate) fn into_raw(self) -> NonNull<[u16]> {
        // SAFETY: `Box::into_raw` always returns a non-null, properly aligned pointer.
        unsafe { NonNull::new_unchecked(Box::into_raw(self.0)) }
    }

    /// Reconstruct ownership of an allocation previously returned by [`Self::into_raw`].
    ///
    /// # Safety
    ///
    /// `ptr` must come from [`Self::into_raw`] and must not be aliased or freed twice.
    pub(crate) unsafe fn from_raw(ptr: NonNull<[u16]>) -> Self {
        // SAFETY: caller guarantees `ptr` uniquely owns a `DmaHalfWordBuffer` allocation.
        Self(unsafe { Box::from_raw(ptr.as_ptr()) })
    }

    /// Free the buffer once the stream has stopped.
    pub fn release(self) {
        drop(self);
    }

    /// Keep the allocation alive permanently after a failed shutdown.
    pub fn retain(self) {
        let _ = core::mem::ManuallyDrop::new(self);
    }
}

#[cfg(test)]
mod tests {
    use super::DmaHalfWordBuffer;

    #[test]
    fn dma_half_word_buffer_rejects_zero_and_overflow() {
        assert!(DmaHalfWordBuffer::new(0).is_none());
        assert!(DmaHalfWordBuffer::new((isize::MAX as usize) / 2 + 1).is_none());
        assert!(DmaHalfWordBuffer::new(usize::MAX).is_none());
    }

    #[test]
    fn dma_half_word_buffer_allocates_zeroed_aligned_half_words_and_releases_cleanly() {
        let mut buffer = DmaHalfWordBuffer::new(4).expect("non-zero allocation succeeds");
        assert_eq!(buffer.capacity(), 4);
        assert_eq!(buffer.as_slice(4), Some([0_u16; 4].as_slice()));
        assert_eq!(buffer.as_slice(5), None);
        assert_eq!(buffer.as_mut_slice(5), None);

        let words = buffer.as_mut_slice(3).expect("prefix borrow succeeds");
        words.copy_from_slice(&[10, 20, 30]);
        assert_eq!(buffer.as_slice(4), Some([10_u16, 20, 30, 0].as_slice()));

        buffer.release();
    }

    #[test]
    fn dma_half_word_buffer_preserves_pointer_address_and_mutability() {
        let mut buffer = DmaHalfWordBuffer::new(4).expect("non-zero allocation succeeds");
        let ro_addr = buffer.as_slice(4).expect("slice").as_ptr().addr();
        let rw_words = buffer.as_mut_slice(4).expect("mutable slice");
        assert_eq!(rw_words.as_ptr().addr(), ro_addr);

        rw_words[0] = 0x1234;
        rw_words[3] = 0x5678;

        let after = buffer.as_slice(4).expect("slice after mutation");
        assert_eq!(after.as_ptr().addr(), ro_addr);
        assert_eq!(after, [0x1234_u16, 0, 0, 0x5678].as_slice());

        buffer.release();
    }
}
