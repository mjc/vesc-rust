//! Safe adapters for firmware callback pointers.

use core::ptr::NonNull;

use vescpkg_rs_sys::{LbmValue, LibInfo, MutablePacket, StopHandler};

mod app_data;
mod custom_config;
#[cfg(test)]
mod tests;

pub use app_data::{
    AppDataHandler, AppDataPacket, AppDataReply, AppDataReplyBuffer, AppDataReplyError,
    AppDataReplyOutcome, AppDataReplyStorage, MAX_APP_DATA_PAYLOAD_LEN, NoAppDataReply,
    PacketWriter, dispatch_app_data_for_package,
};
pub use custom_config::{
    ConfigBytes, ConfigXml, CustomConfigHandler, dispatch_custom_config_get_for_package,
    dispatch_custom_config_set_for_package, dispatch_custom_config_xml_for_package,
};

/// Borrow nullable loader metadata from a firmware entrypoint.
///
/// # Safety
///
/// `info` must be null or point to live, exclusively borrowed loader metadata
/// for the returned borrow.
pub(crate) unsafe fn loader_info_mut<'a>(info: *mut LibInfo) -> Option<&'a mut LibInfo> {
    // SAFETY: the caller guarantees a non-null pointer is live and exclusively borrowed.
    NonNull::new(info).map(|mut info| unsafe { info.as_mut() })
}

/// Resolve a package-local code address through loader metadata.
#[cfg(any(test, all(not(test), target_arch = "arm")))]
pub(crate) fn resolve_native_handler_addr(info: &LibInfo, handler_addr: usize) -> usize {
    vescpkg_rs_sys::NativeImage::from_info(info).resolve_addr(handler_addr)
}

pub(crate) fn stop_handler_for_loader(info: &LibInfo, stop_handler: StopHandler) -> StopHandler {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        #[expect(
            clippy::as_conversions,
            reason = "Rust provides no non-cast conversion from a function pointer to its code address"
        )]
        fn address(handler: StopHandler) -> usize {
            handler as usize
        }

        let handler_addr = resolve_native_handler_addr(info, address(stop_handler));
        // SAFETY: `handler_addr` is the relocated address of the same stop
        // function and therefore retains its exact C ABI.
        unsafe { core::mem::transmute::<usize, StopHandler>(handler_addr) }
    }

    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        let _ = info;
        stop_handler
    }
}

/// Permission to perform slow or re-entrant firmware effects.
pub struct FirmwareEffects {
    #[cfg(all(not(test), target_arch = "arm"))]
    gpio_leases: Option<&'static crate::sync::AtomicBitmask>,
    _private: (),
}

impl FirmwareEffects {
    pub(crate) const fn new_with_gpio_leases(
        #[cfg(all(not(test), target_arch = "arm"))] gpio_leases: Option<
            &'static crate::sync::AtomicBitmask,
        >,
        #[cfg(not(all(not(test), target_arch = "arm")))] _gpio_leases: Option<
            &'static crate::sync::AtomicBitmask,
        >,
    ) -> Self {
        Self {
            #[cfg(all(not(test), target_arch = "arm"))]
            gpio_leases,
            _private: (),
        }
    }

    #[cfg(test)]
    pub(crate) const fn new() -> Self {
        Self::new_with_gpio_leases(None)
    }

    #[cfg(any(test, feature = "test-support"))]
    #[must_use]
    /// Construct an effects token for tests and test-support integrations.
    pub fn new_for_test() -> Self {
        Self::new_with_gpio_leases(None)
    }

    /// Access firmware capabilities during this unlocked effect phase.
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            crate::Firmware::from_gpio_leases(self.gpio_leases)
        }
        #[cfg(not(all(not(test), target_arch = "arm")))]
        {
            #[cfg(target_arch = "arm")]
            {
                crate::Firmware::from_gpio_leases(None)
            }
            #[cfg(not(target_arch = "arm"))]
            {
                crate::Firmware::new()
            }
        }
    }

    /// Return a lifetime-bound custom-EEPROM handle for this effect phase.
    #[must_use]
    pub const fn eeprom(&self) -> crate::Eeprom<'_> {
        crate::Eeprom::new(self)
    }

    /// Return a lifetime-bound mutable settings handle for this effect phase.
    #[must_use]
    pub const fn settings(&self) -> crate::SettingsMut<'_> {
        crate::SettingsMut::new(self)
    }

    /// Return a lifetime-bound NVM handle for this effect phase.
    #[must_use]
    pub const fn nvm(&self) -> crate::NvmEffects<'_> {
        crate::NvmEffects::new(crate::Nvm::new(), self)
    }

    /// Return a lifetime-bound controller-input handle for this effect phase.
    #[must_use]
    pub const fn inputs(&self) -> crate::InputsEffects<'_> {
        crate::InputsEffects::new(self)
    }

    /// Send a NUL-terminated C string directly through firmware's constant `%s` path.
    ///
    /// Static C-string literals (such as `c"saved"`) bypass stack buffering and byte copying.
    ///
    /// # Errors
    ///
    /// Returns [`crate::LogError::Unsupported`] when the target firmware does not expose its
    /// logging slot.
    pub fn log_cstr(&self, message: &core::ffi::CStr) -> Result<(), crate::LogError> {
        // SAFETY: `CStr` guarantees a readable, NUL-terminated C string for this call.
        let sent = unsafe { crate::ffi::printf_data(message.as_ptr()) };
        sent.ok_or(crate::LogError::Unsupported)
    }
}

/// Alias for the permission token used during slow firmware I/O.
pub type SlowIo = FirmwareEffects;

/// Convert `LispBM` extension callback arguments into typed values.
///
/// # Safety
///
/// `args` must be null with `arg_count == 0` or point to `arg_count` `LispBM`
/// values that stay valid for the returned borrow.
pub(crate) unsafe fn lbm_args<'a>(args: *mut u32, arg_count: u32) -> Option<&'a [LbmValue]> {
    let len = usize::try_from(arg_count).ok()?;
    // SAFETY: the caller guarantees the pointer covers `arg_count` live values.
    unsafe { borrowed_slice(args.cast::<LbmValue>().cast_const(), len) }
}

/// Compute the firmware `PROG_ADDR` for the package image that owns a symbol.
///
/// Package authors should pass a package-local callback symbol and receive a
/// typed `PackageProgramAddress`; the raw VESC name stays here because this is
/// the SDK boundary that mirrors `vesc_pkg_lib`.
///
/// VESC's loader identifies a native package by its loaded image base. The
/// package entry macro exports a tiny relocation-free helper next to `prog_ptr`
/// that returns that address regardless of where this callback is linked.
///
/// C map: `PROG_ADDR` is defined as `((uint32_t)&prog_ptr)` in
/// `third_party/vesc_pkg_lib/vesc_c_if.h:697`; VESC stores and calls that
/// native image base at `third_party/vesc/lispBM/lispif_c_lib.c:1087-1100`, and
/// `lib_get_arg` later matches it at `third_party/vesc/lispBM/lispif_c_lib.c:152-156`.
#[macro_export]
macro_rules! firmware_package_program_address {
    ($symbol:path) => {{
        unsafe extern "C" {
            fn __vescpkg_program_address() -> u32;
        }
        let _ = $symbol;
        // SAFETY: `package_start!` defines this package-local helper with the
        // declared C ABI and return type.
        $crate::__macro_support::PackageProgramAddress::new(unsafe { __vescpkg_program_address() })
    }};
}

/// Copy a fixed-size firmware array into Rust-owned storage.
///
/// # Safety
///
/// `values` must be null or point to `N` initialized, readable `T` values.
pub(crate) unsafe fn firmware_array<T: Copy, const N: usize>(values: *const T) -> Option<[T; N]> {
    let values = NonNull::new(values.cast_mut())?;
    // SAFETY: the caller guarantees `values` covers `N` initialized `T` values.
    let values = unsafe { core::slice::from_raw_parts(values.as_ptr().cast_const(), N) };
    values.try_into().ok()
}

unsafe fn borrowed_slice<'a, T>(data: *const T, len: usize) -> Option<&'a [T]> {
    if len == 0 {
        return Some(&[]);
    }

    len.checked_mul(core::mem::size_of::<T>())
        .filter(|bytes| isize::try_from(*bytes).is_ok())?;

    let data = NonNull::new(data.cast_mut())?;
    // SAFETY: the caller guarantees the non-null region contains `len` live
    // values; the byte-count check above keeps the slice within `isize::MAX`.
    Some(unsafe { core::slice::from_raw_parts(data.as_ptr(), len) })
}

unsafe fn mutable_bytes<'a>(data: *mut u8, len: usize) -> Option<MutablePacket<'a>> {
    isize::try_from(len).ok()?;
    let data = NonNull::new(data)?;
    // SAFETY: the caller guarantees exclusive access to `len` writable bytes;
    // the length check above keeps the slice within `isize::MAX`.
    Some(MutablePacket(unsafe {
        core::slice::from_raw_parts_mut(data.as_ptr(), len)
    }))
}
