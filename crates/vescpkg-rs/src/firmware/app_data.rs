use super::borrowed_slice;

/// Maximum app-data payload accepted by VESC firmware.
pub const MAX_APP_DATA_PAYLOAD_LEN: usize = 511;

/// Failure returned when an app-data callback cannot stage its reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum AppDataReplyError {
    /// The reply exceeds the firmware's 511-byte app-data limit.
    PayloadTooLarge,
    /// The requested response prefix length exceeds the caller's slice.
    SliceOutOfBounds,
}

impl core::fmt::Display for AppDataReplyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::PayloadTooLarge => f.write_str("app-data reply exceeds 511 bytes"),
            Self::SliceOutOfBounds => f.write_str("app-data reply length exceeds source slice"),
        }
    }
}

impl core::error::Error for AppDataReplyError {}

/// Borrowed application-data bytes delivered by firmware.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppDataPacket<'a>(&'a [u8]);

impl<'a> AppDataPacket<'a> {
    /// Wrap packet bytes for host-side callback tests.
    #[must_use]
    pub const fn from_bytes(bytes: &'a [u8]) -> Self {
        Self(bytes)
    }

    /// Borrow the packet payload.
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8] {
        self.0
    }
}

impl AsRef<[u8]> for AppDataPacket<'_> {
    fn as_ref(&self) -> &[u8] {
        self.0
    }
}

/// Runtime-owned storage for one app-data reply.
///
/// Packages choose the capacity through their [`crate::VescPackage`] reply
/// type. Storage is initialized in place, so large buffers never pass through
/// the loader's stack.
pub trait AppDataReplyStorage: Send + 'static {
    /// Largest reply, in bytes, this storage can stage.
    const CAPACITY: usize;

    /// Initialize storage directly in its final location.
    ///
    /// # Safety
    ///
    /// `slot` must point to valid, aligned, writable storage for `Self`.
    unsafe fn init_in_place(slot: *mut Self);

    /// Discard any staged reply.
    fn clear(&mut self);

    /// Borrow the full writable backing storage.
    fn as_mut_slice(&mut self) -> &mut [u8];

    /// Return the staged reply length, if a reply is staged.
    fn staged_len(&self) -> Option<usize>;

    /// Mark the first `len` bytes of the backing storage as the staged reply.
    fn set_staged_len(&mut self, len: usize);

    /// Borrow the staged reply bytes, if a reply is staged.
    fn staged_bytes(&self) -> Option<&[u8]>;
}

/// Zero-byte reply storage for packages that never reply to app-data.
#[derive(Default)]
pub struct NoAppDataReply;

impl AppDataReplyStorage for NoAppDataReply {
    const CAPACITY: usize = 0;

    unsafe fn init_in_place(_slot: *mut Self) {}

    fn clear(&mut self) {}

    fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut []
    }

    fn staged_len(&self) -> Option<usize> {
        None
    }

    fn set_staged_len(&mut self, _len: usize) {}

    fn staged_bytes(&self) -> Option<&[u8]> {
        None
    }
}

const fn checked_capacity<const CAP: usize>() -> usize {
    assert!(
        CAP <= MAX_APP_DATA_PAYLOAD_LEN,
        "app-data reply buffer exceeds the 511-byte firmware limit"
    );
    CAP
}

/// Fixed-capacity reply storage for one app-data callback.
pub struct AppDataReplyBuffer<const CAP: usize = MAX_APP_DATA_PAYLOAD_LEN> {
    bytes: [u8; CAP],
    len: Option<u16>,
}

impl<const CAP: usize> AppDataReplyStorage for AppDataReplyBuffer<CAP> {
    const CAPACITY: usize = checked_capacity::<CAP>();

    unsafe fn init_in_place(slot: *mut Self) {
        // SAFETY: the caller guarantees `slot` points to valid, aligned,
        // writable storage for `Self`.
        unsafe {
            (&raw mut (*slot).bytes).write_bytes(0, 1);
            (&raw mut (*slot).len).write(None);
        }
    }

    fn clear(&mut self) {
        self.len = None;
    }

    fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut self.bytes
    }

    fn staged_len(&self) -> Option<usize> {
        self.len.map(usize::from)
    }

    fn set_staged_len(&mut self, len: usize) {
        self.len = u16::try_from(len).ok();
    }

    fn staged_bytes(&self) -> Option<&[u8]> {
        self.len.and_then(|len| self.bytes.get(..usize::from(len)))
    }
}

/// Outcome of staging a conditional app-data reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppDataReplyOutcome {
    /// A reply payload was staged for transmission.
    Staged,
    /// The handler chose not to emit a reply.
    NoReply,
}

/// Bounded byte cursor for staging a variable-length packet into a mutable buffer.
pub struct PacketWriter<'a> {
    bytes: &'a mut [u8],
    len: usize,
    overflowed: bool,
}

impl<'a> PacketWriter<'a> {
    /// Start writing at offset zero of `bytes`.
    #[must_use]
    pub fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            len: 0,
            overflowed: false,
        }
    }

    /// Return total capacity of the backing buffer in bytes.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.bytes.len()
    }

    /// Return the number of bytes written so far.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Return whether no bytes have been written yet.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Return how many bytes remain before reaching capacity.
    #[must_use]
    pub const fn remaining(&self) -> usize {
        self.bytes.len().saturating_sub(self.len)
    }

    /// Return whether any write attempted to exceed the backing buffer capacity.
    #[must_use]
    pub const fn overflowed(&self) -> bool {
        self.overflowed
    }

    /// Borrow the slice of bytes written so far.
    #[must_use]
    pub fn written(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or(self.bytes)
    }

    /// Append one byte if space remains, returning `false` on overflow.
    pub fn push_u8(&mut self, value: u8) -> bool {
        if let Some(slot) = self.bytes.get_mut(self.len) {
            *slot = value;
            self.len = self.len.saturating_add(1);
            true
        } else {
            self.overflowed = true;
            false
        }
    }

    /// Append as many bytes from `values` as fit, returning `false` on truncation.
    pub fn extend_from_slice(&mut self, values: &[u8]) -> bool {
        let Some(tail) = self.bytes.get_mut(self.len..) else {
            self.overflowed = true;
            return false;
        };
        let count = values.len().min(tail.len());
        if let (Some(dst), Some(src)) = (tail.get_mut(..count), values.get(..count)) {
            for (dst, src) in dst.iter_mut().zip(src) {
                *dst = *src;
            }
        }
        self.len = self.len.saturating_add(count);
        if count < values.len() {
            self.overflowed = true;
            false
        } else {
            true
        }
    }

    /// Append a big-endian `u16`.
    pub fn push_u16_be(&mut self, value: u16) -> bool {
        self.extend_from_slice(&value.to_be_bytes())
    }

    /// Append a little-endian `u16`.
    pub fn push_u16_le(&mut self, value: u16) -> bool {
        self.extend_from_slice(&value.to_le_bytes())
    }

    /// Append a big-endian `u32`.
    pub fn push_u32_be(&mut self, value: u32) -> bool {
        self.extend_from_slice(&value.to_be_bytes())
    }

    /// Append a little-endian `u32`.
    pub fn push_u32_le(&mut self, value: u32) -> bool {
        self.extend_from_slice(&value.to_le_bytes())
    }

    /// Overwrite an already-written byte at `index`, returning `false` if out of bounds.
    pub fn set_u8(&mut self, index: usize, value: u8) -> bool {
        if index < self.len
            && let Some(slot) = self.bytes.get_mut(index)
        {
            *slot = value;
            true
        } else {
            false
        }
    }
}

/// Callback-scoped writer for one app-data reply.
///
/// Package code can stage reply bytes through this capability but cannot
/// construct or retain the runtime-owned storage behind it.
pub struct AppDataReply<'a> {
    bytes: &'a mut [u8],
    staged_len: Option<usize>,
}

impl<'a> AppDataReply<'a> {
    pub(crate) fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            staged_len: None,
        }
    }

    /// Construct a reply writer over a test scratch buffer.
    #[cfg(any(test, feature = "test-support"))]
    #[must_use]
    pub fn new_for_test(bytes: &'a mut [u8]) -> Self {
        Self::new(bytes)
    }

    /// Return the largest reply this callback can stage.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.bytes.len()
    }

    /// Borrow the reply staged so far, if any.
    #[must_use]
    pub fn staged_bytes(&self) -> Option<&[u8]> {
        self.staged_len.and_then(|len| self.bytes.get(..len))
    }

    /// Discard any staged reply.
    pub fn clear(&mut self) {
        self.staged_len = None;
    }

    /// Copy one callback-local response into reply storage.
    ///
    /// Any previously staged reply is discarded, even when this write fails.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::PayloadTooLarge`] when `bytes` exceeds
    /// [`Self::capacity`].
    pub fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), AppDataReplyError> {
        self.staged_len = None;
        let destination = self
            .bytes
            .get_mut(..bytes.len())
            .ok_or(AppDataReplyError::PayloadTooLarge)?;
        for (dst, &src) in destination.iter_mut().zip(bytes) {
            *dst = src;
        }
        self.staged_len = Some(bytes.len());
        Ok(())
    }

    /// Stage a variable-length response using [`PacketWriter`].
    ///
    /// Any previously staged reply is discarded before `fill` runs.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::PayloadTooLarge`] when writes overflow
    /// [`Self::capacity`].
    pub fn write_with(
        &mut self,
        fill: impl FnOnce(&mut PacketWriter<'_>),
    ) -> Result<(), AppDataReplyError> {
        self.staged_len = None;
        let mut writer = PacketWriter::new(&mut *self.bytes);
        fill(&mut writer);
        if writer.overflowed() {
            return Err(AppDataReplyError::PayloadTooLarge);
        }
        self.staged_len = Some(writer.len());
        Ok(())
    }

    /// Stage a response written directly into reply storage.
    ///
    /// `fill` receives the full reply storage and returns the number of bytes
    /// it wrote from the start. Any previously staged reply is discarded before
    /// `fill` runs.
    ///
    /// # Errors
    ///
    /// Returns the error from `fill`, or [`AppDataReplyError::SliceOutOfBounds`]
    /// when `fill` reports more bytes than [`Self::capacity`].
    pub fn write_with_scratch(
        &mut self,
        fill: impl FnOnce(&mut [u8]) -> Result<usize, AppDataReplyError>,
    ) -> Result<(), AppDataReplyError> {
        self.staged_len = None;
        let len = fill(&mut *self.bytes)?;
        if len > self.bytes.len() {
            return Err(AppDataReplyError::SliceOutOfBounds);
        }
        self.staged_len = Some(len);
        Ok(())
    }
}

/// Convert firmware app-data callback arguments into a packet view.
pub(super) unsafe fn app_data_packet<'a>(data: *mut u8, len: u32) -> Option<AppDataPacket<'a>> {
    let len = usize::try_from(len).ok()?;
    // SAFETY: the caller guarantees the firmware buffer covers `len` bytes.
    unsafe { borrowed_slice(data.cast_const(), len) }.map(AppDataPacket)
}

/// App-data behavior for one package, run against lock-free shared state.
pub trait AppDataHandler<S: Send + Sync + 'static>: Send + 'static {
    /// Whether firmware should route app-data packets to this handler.
    const ENABLED: bool = true;

    /// Construct a default instance for a disabled handler when startup omits `write_app_data`.
    #[must_use]
    fn disabled_instance() -> Option<Self>
    where
        Self: Sized,
    {
        None
    }

    /// Handle one firmware app-data packet and optionally stage its reply.
    fn handle(
        &mut self,
        shared: &S,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        fw: &crate::Firmware,
        io: &mut crate::FirmwareEffects,
    );
}

impl<S: Send + Sync + 'static> AppDataHandler<S> for () {
    const ENABLED: bool = false;

    fn disabled_instance() -> Option<Self> {
        Some(())
    }

    fn handle(
        &mut self,
        _: &S,
        _: AppDataPacket<'_>,
        _: &mut AppDataReply<'_>,
        _: &crate::Firmware,
        _: &mut crate::FirmwareEffects,
    ) {
    }
}

/// Run a package's app-data handler and send any staged reply.
///
/// # Safety
///
/// `data` must be null with `len == 0` or point to `len` readable bytes that
/// stay valid for this call.
pub unsafe fn dispatch_app_data_for_package<P: crate::VescPackage>(
    program: crate::PackageProgramAddress,
    data: *mut u8,
    len: u32,
) {
    // SAFETY: the caller guarantees `data` covers `len` readable bytes for
    // this callback.
    let Some(packet) = (unsafe { app_data_packet(data, len) }) else {
        return;
    };
    let Some(header) = crate::runtime::header_from_program_address_for::<P>(program) else {
        return;
    };
    let _ = crate::runtime::with_package_app_data::<P, _>(
        header,
        |shared, app_data, storage, header| {
            #[cfg(target_arch = "arm")]
            let leases = Some(&header.gpio_leases);
            #[cfg(not(target_arch = "arm"))]
            let leases = {
                let _ = header;
                None
            };
            let fw = crate::Firmware::from_gpio_leases(leases);
            let mut io = crate::FirmwareEffects::new_with_gpio_leases(leases);
            let staged = {
                let mut reply = AppDataReply::new(storage.as_mut_slice());
                app_data.handle(shared, packet, &mut reply, &fw, &mut io);
                reply.staged_len
            };
            match staged {
                Some(len) => storage.set_staged_len(len),
                None => storage.clear(),
            }
            #[cfg(not(test))]
            {
                if <P::AppDataReply as AppDataReplyStorage>::CAPACITY > 0
                    && let Some(bytes) = storage.staged_bytes()
                {
                    let _ = crate::bindings::AppDataBindings::send_app_data_bytes(
                        &crate::bindings::RealBindings,
                        bytes,
                    );
                }
            }
        },
    );
}
