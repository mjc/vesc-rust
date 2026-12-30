//! Owned fixed-length byte buffer backed by firmware `malloc`/`free` on ARM.

#[cfg(not(target_arch = "arm"))]
extern crate alloc as host_alloc;

#[cfg(target_arch = "arm")]
use core::{ffi::c_void, ptr::NonNull};

/// Safe, owned, fixed-length byte buffer allocated directly from the VESC
/// firmware heap on ARM without requiring a `global_allocator`.
///
/// Host builds use `alloc::boxed::Box<[u8]>`.
#[must_use = "dropping FirmwareByteBuffer frees the allocated byte buffer"]
pub struct FirmwareByteBuffer {
    #[cfg(target_arch = "arm")]
    pointer: NonNull<u8>,
    #[cfg(target_arch = "arm")]
    len: usize,
    #[cfg(not(target_arch = "arm"))]
    bytes: host_alloc::boxed::Box<[u8]>,
}

// SAFETY: `FirmwareByteBuffer` exclusively owns its firmware heap allocation
// and exposes it only through borrows tied to `&self` or `&mut self`, matching
// `Box<[u8]>`.
#[cfg(target_arch = "arm")]
unsafe impl Send for FirmwareByteBuffer {}

// SAFETY: shared access exposes only `&[u8]`, which has no interior mutability
// and is safe to share across threads, matching `Box<[u8]>`.
#[cfg(target_arch = "arm")]
unsafe impl Sync for FirmwareByteBuffer {}

impl FirmwareByteBuffer {
    /// Allocate and zero-initialize a fixed-length byte buffer of `len` bytes.
    ///
    /// Returns `None` when `len == 0`, when `len` overflows `isize::MAX`, or
    /// when allocation fails.
    #[must_use]
    pub fn try_new_zeroed(len: usize) -> Option<Self> {
        if len == 0 || isize::try_from(len).is_err() {
            return None;
        }
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `len > 0` and fits within `isize::MAX`; firmware `malloc`
            // returns either null or a writable block of at least `len` bytes.
            let pointer = NonNull::new(unsafe { crate::ffi::malloc(len) })?.cast::<u8>();
            // SAFETY: `pointer` is a fresh writable allocation of `len` bytes.
            unsafe { pointer.as_ptr().write_bytes(0, len) };
            Some(Self { pointer, len })
        }
        #[cfg(not(target_arch = "arm"))]
        {
            let mut bytes = host_alloc::vec::Vec::new();
            bytes.try_reserve_exact(len).ok()?;
            bytes.resize(len, 0);
            Some(Self {
                bytes: bytes.into_boxed_slice(),
            })
        }
    }

    /// Return the allocated byte length.
    #[must_use]
    pub fn len(&self) -> usize {
        #[cfg(target_arch = "arm")]
        {
            self.len
        }
        #[cfg(not(target_arch = "arm"))]
        {
            self.bytes.len()
        }
    }

    /// Return whether the buffer contains no bytes.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Borrow the buffer contents as a shared byte slice.
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `pointer` was allocated with `len` bytes and
            // zero-initialized on construction; it remains live and exclusively
            // owned until `Drop`.
            unsafe { core::slice::from_raw_parts(self.pointer.as_ptr(), self.len) }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            &self.bytes
        }
    }

    /// Borrow the buffer contents as an exclusive mutable byte slice.
    #[must_use]
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `pointer` was allocated with `len` bytes and
            // zero-initialized on construction; `&mut self` guarantees exclusive
            // access until `Drop`.
            unsafe { core::slice::from_raw_parts_mut(self.pointer.as_ptr(), self.len) }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            &mut self.bytes
        }
    }
}

#[cfg(target_arch = "arm")]
impl Drop for FirmwareByteBuffer {
    fn drop(&mut self) {
        // SAFETY: `pointer` came from `crate::ffi::malloc` and is exclusively
        // owned by `self`; `Drop` runs at most once.
        unsafe {
            crate::ffi::free(self.pointer.cast::<c_void>().as_ptr());
        }
    }
}

impl core::fmt::Debug for FirmwareByteBuffer {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_struct("FirmwareByteBuffer")
            .field("len", &self.len())
            .finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use super::FirmwareByteBuffer;

    #[test]
    fn try_new_zeroed_rejects_zero_length() {
        assert!(FirmwareByteBuffer::try_new_zeroed(0).is_none());
    }

    #[test]
    fn try_new_zeroed_allocates_zeroed_bytes() {
        let buffer = FirmwareByteBuffer::try_new_zeroed(32).expect("allocate buffer");
        assert_eq!(buffer.len(), 32);
        assert!(!buffer.is_empty());
        assert_eq!(buffer.as_slice(), &[0_u8; 32]);
    }

    #[test]
    fn slice_access_reads_and_writes_bytes() {
        let mut buffer = FirmwareByteBuffer::try_new_zeroed(8).expect("allocate buffer");
        let payload = [1_u8, 2, 3, 4];
        buffer.as_mut_slice()[2..6].copy_from_slice(&payload);
        assert_eq!(buffer.as_slice(), &[0, 0, 1, 2, 3, 4, 0, 0]);
    }

    #[test]
    fn firmware_byte_buffer_is_send_and_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<FirmwareByteBuffer>();
    }
}
