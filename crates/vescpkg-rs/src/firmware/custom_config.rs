use core::ffi::c_int;
use core::ptr::NonNull;

use vescpkg_rs_sys::MutablePacket;

use super::{borrowed_slice, mutable_bytes};

/// Borrowed serialized custom-config bytes with their firmware ABI length.
///
/// VESC's `set_cfg` callback carries only a pointer, so the callback's const
/// `LEN` is the length contract shared by get, set, and package state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigBytes<'a, const LEN: usize>(&'a [u8; LEN]);

impl<'a, const LEN: usize> ConfigBytes<'a, LEN> {
    /// Wrap serialized configuration bytes.
    #[must_use]
    pub const fn new(bytes: &'a [u8; LEN]) -> Self {
        Self(bytes)
    }

    /// Return the serialized configuration bytes.
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8; LEN] {
        self.0
    }
}

/// Borrowed custom-config XML bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigXml<'a>(&'a [u8]);

impl<'a> ConfigXml<'a> {
    /// Wrap custom-config XML bytes.
    #[must_use]
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self(bytes)
    }

    /// Return the XML bytes.
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8] {
        self.0
    }
}

/// Mutable custom-config output buffer for `get_cfg` callbacks.
pub(super) struct CustomConfigGetBuffer<'a>(MutablePacket<'a>);

impl CustomConfigGetBuffer<'_> {
    /// Borrow the firmware-provided output buffer.
    pub(super) unsafe fn new<'a>(buffer: *mut u8, len: usize) -> Option<CustomConfigGetBuffer<'a>> {
        // SAFETY: the caller guarantees the buffer is writable for `len` bytes.
        unsafe { mutable_bytes(buffer, len) }.map(CustomConfigGetBuffer)
    }

    /// Borrow the firmware-provided output bytes for a handler to fill.
    pub(super) fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut *self.0.0
    }

    /// Write serialized config bytes into the firmware-provided output buffer.
    pub(super) fn write(&mut self, payload: &[u8]) -> c_int {
        let Some(destination) = self.0.0.get_mut(..payload.len()) else {
            return 0;
        };
        for (dst, &src) in destination.iter_mut().zip(payload) {
            *dst = src;
        }
        c_int::try_from(payload.len()).unwrap_or(c_int::MAX)
    }
}

/// Lock-free custom-config behavior for one package.
///
/// `S` is the package's shared domain, borrowed without taking `state_lock`.
pub trait CustomConfigHandler<S: Send + Sync + 'static>: 'static {
    /// Whether firmware should route custom-config callbacks to this handler.
    const ENABLED: bool = true;

    /// Serialized config length in bytes.
    const LEN: usize;

    /// Package-specific configuration rejection.
    type Error;

    /// Return the static serialized default config.
    fn default_config() -> &'static [u8];

    /// Write the current serialized config into `out` and return its length.
    fn write_current_config(
        shared: &S,
        out: &mut [u8],
        fw: &crate::Firmware,
        lock: &mut crate::sync::NoSlowIo,
    ) -> usize;

    /// Store the serialized config bytes firmware provided.
    ///
    /// Custom-config writes run in the firmware comm callback, so handlers must
    /// stage lock-free updates (for example, via [`crate::sync::ConfigMailbox`])
    /// and cannot perform slow blocking flash/EEPROM/NVM I/O. The
    /// [`crate::sync::NoSlowIo`] token enforces this statically while still
    /// permitting non-blocking [`crate::sync::PackageMutex`] critical sections.
    ///
    /// # Errors
    ///
    /// Returns the package-specific error when the configuration is rejected.
    fn set_config(
        shared: &S,
        bytes: &[u8],
        fw: &crate::Firmware,
        lock: &mut crate::sync::NoSlowIo,
    ) -> Result<(), Self::Error>;

    /// Return the config XML bytes.
    fn config_xml() -> ConfigXml<'static>;
}

impl<S: Send + Sync + 'static> CustomConfigHandler<S> for () {
    const ENABLED: bool = false;
    const LEN: usize = 0;
    type Error = core::convert::Infallible;

    fn default_config() -> &'static [u8] {
        &[]
    }

    fn write_current_config(
        _: &S,
        _: &mut [u8],
        _: &crate::Firmware,
        _: &mut crate::sync::NoSlowIo,
    ) -> usize {
        0
    }

    fn set_config(
        _: &S,
        _: &[u8],
        _: &crate::Firmware,
        _: &mut crate::sync::NoSlowIo,
    ) -> Result<(), Self::Error> {
        Ok(())
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(&[])
    }
}

/// Firmware ABI trampoline for a package's custom-config get callback.
///
/// # Safety
///
/// `buffer` must point to `P::CustomConfig::LEN` writable bytes when the
/// firmware expects a config copy.
pub unsafe fn dispatch_custom_config_get_for_package<P: crate::VescPackage>(
    program: crate::PackageProgramAddress,
    buffer: *mut u8,
    is_default: bool,
) -> c_int {
    let len = <P::CustomConfig as CustomConfigHandler<P::Shared>>::LEN;
    // SAFETY: the caller guarantees a writable `LEN`-byte buffer for this callback.
    let Some(mut out) = (unsafe { CustomConfigGetBuffer::new(buffer, len) }) else {
        return 0;
    };
    if is_default {
        return out.write(<P::CustomConfig as CustomConfigHandler<P::Shared>>::default_config());
    }
    let Some(header) = crate::runtime::header_from_program_address_for::<P>(program) else {
        return 0;
    };
    crate::runtime::with_package_shared::<P, _>(header, |shared, header| {
        #[cfg(target_arch = "arm")]
        let leases = Some(&header.gpio_leases);
        #[cfg(not(target_arch = "arm"))]
        let leases = {
            let _ = header;
            None
        };
        let fw = crate::Firmware::from_gpio_leases(leases);
        let mut lock = crate::sync::NoSlowIo::new();
        let written = <P::CustomConfig as CustomConfigHandler<P::Shared>>::write_current_config(
            shared,
            out.as_mut_slice(),
            &fw,
            &mut lock,
        );
        c_int::try_from(written).unwrap_or(c_int::MAX)
    })
    .unwrap_or(0)
}

/// Firmware ABI trampoline for a package's custom-config set callback.
///
/// # Safety
///
/// VESC must uphold its `set_cfg` callback contract: `buffer` points to the
/// complete `P::CustomConfig::LEN`-byte serialized config for the duration of
/// this call. The C callback ABI does not provide a separate runtime length.
pub unsafe fn dispatch_custom_config_set_for_package<P: crate::VescPackage>(
    program: crate::PackageProgramAddress,
    buffer: *mut u8,
) -> bool {
    let len = <P::CustomConfig as CustomConfigHandler<P::Shared>>::LEN;
    // SAFETY: firmware upholds its `set_cfg` contract that `buffer` points to
    // `LEN` readable config bytes for the duration of this callback.
    let Some(bytes) = (unsafe { borrowed_slice(buffer.cast_const(), len) }) else {
        return false;
    };
    let Some(header) = crate::runtime::header_from_program_address_for::<P>(program) else {
        return false;
    };
    crate::runtime::with_package_shared::<P, _>(header, |shared, header| {
        #[cfg(target_arch = "arm")]
        let leases = Some(&header.gpio_leases);
        #[cfg(not(target_arch = "arm"))]
        let leases = {
            let _ = header;
            None
        };
        let fw = crate::Firmware::from_gpio_leases(leases);
        let mut lock = crate::sync::NoSlowIo::new();
        <P::CustomConfig as CustomConfigHandler<P::Shared>>::set_config(
            shared, bytes, &fw, &mut lock,
        )
        .is_ok()
    })
    .unwrap_or(false)
}

/// Firmware XML pointer output for `get_cfg_xml` callbacks.
pub(super) struct CustomConfigXmlOut(NonNull<*mut u8>);

impl CustomConfigXmlOut {
    /// Borrow the firmware-provided XML output pointer slot.
    pub(super) fn new(buffer: *mut *mut u8) -> Option<Self> {
        NonNull::new(buffer).map(Self)
    }

    /// Return XML bytes to firmware by pointer and byte count.
    pub(super) fn return_xml(self, xml: ConfigXml<'static>) -> c_int {
        // SAFETY: construction validated the output slot, and the static XML
        // bytes remain live after this callback returns.
        unsafe { *self.0.as_ptr() = xml.as_bytes().as_ptr().cast_mut() };
        c_int::try_from(xml.as_bytes().len()).unwrap_or(c_int::MAX)
    }
}

/// Firmware ABI trampoline for a package's custom-config XML callback.
///
/// The XML is static, so this trampoline does not touch package state.
///
/// # Safety
///
/// `buffer` must be a valid writable pointer to the firmware's output pointer slot.
pub unsafe fn dispatch_custom_config_xml_for_package<P: crate::VescPackage>(
    buffer: *mut *mut u8,
) -> c_int {
    CustomConfigXmlOut::new(buffer).map_or(0, |buffer| {
        buffer.return_xml(<P::CustomConfig as CustomConfigHandler<P::Shared>>::config_xml())
    })
}
