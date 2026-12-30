//! Hidden implementation hooks for exported package macros.

use crate::pin_init;

/// Mark a function symbol whose PIC reference may materialize through the GOT.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_image_offset {
    ($name:ident) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        const _: () = {
            mod __vescpkg_image_offset_asm {
                core::arch::global_asm!(
                    concat!(".global __vescpkg_image_offset_", stringify!($name)),
                    concat!(
                        ".set __vescpkg_image_offset_",
                        stringify!($name),
                        ", ",
                        stringify!($name)
                    ),
                );
            }
        };
    };
}

/// Record a unique Rust-mangled callback symbol in `.vescpkg.image_offsets` when used on ARM.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_sym_image_offset {
    ($func:path) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        // SAFETY: assembler section directives emit metadata only and execute no instructions.
        unsafe {
            core::arch::asm!(
                ".pushsection .vescpkg.image_offsets,\"R\",%progbits",
                ".4byte {func}",
                ".popsection",
                func = sym $func,
                options(nomem, nostack, preserves_flags),
            );
        }
    };
}

/// Packet-thread callback role (`1536`-byte package stack budget).
#[doc(hidden)]
pub const __STACK_AUDIT_PACKET_CALLBACK: u32 = 1;
/// IMU-thread callback role (`640`-byte package stack budget).
#[doc(hidden)]
pub const __STACK_AUDIT_IMU_CALLBACK: u32 = 2;
/// Spawned firmware thread role (`working_area_bytes - 416` usable stack budget).
#[doc(hidden)]
pub const __STACK_AUDIT_THREAD_SPAWN: u32 = 3;

/// Record a stack-audit metadata entry `(kind, arg, func)` in `.vescpkg.stack_audit` on ARM.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_stack_audit_record {
    ($kind:expr, $arg:expr, $func:path) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        // SAFETY: assembler section directives emit non-allocated `(INFO)` metadata only.
        unsafe {
            core::arch::asm!(
                ".pushsection .vescpkg.stack_audit,\"R\",%progbits",
                ".balign 4",
                ".4byte {kind}",
                ".4byte {arg}",
                ".4byte {func}",
                ".popsection",
                kind = const $kind,
                arg = const $arg,
                func = sym $func,
                options(nomem, nostack, preserves_flags),
            );
        }
    };
}

/// Convert an IMU read callback function pointer into its package-local address.
#[doc(hidden)]
#[must_use]
#[expect(
    clippy::as_conversions,
    reason = "Rust provides no non-cast conversion from a function pointer to its code address"
)]
pub fn __imu_read_addr(func: crate::ffi::ImuReadCallback) -> usize {
    func as usize
}

/// Convert an app-data callback function pointer into its package-local address.
#[doc(hidden)]
#[must_use]
#[expect(
    clippy::as_conversions,
    reason = "Rust provides no non-cast conversion from a function pointer to its code address"
)]
pub fn __app_data_addr(func: crate::ffi::AppDataHandler) -> usize {
    func as usize
}

/// Convert a custom-config getter function pointer into its package-local address.
#[doc(hidden)]
#[must_use]
#[expect(
    clippy::as_conversions,
    reason = "Rust provides no non-cast conversion from a function pointer to its code address"
)]
pub fn __custom_config_get_addr(func: crate::ffi::CustomConfigGet) -> usize {
    func as usize
}

/// Convert a custom-config setter function pointer into its package-local address.
#[doc(hidden)]
#[must_use]
#[expect(
    clippy::as_conversions,
    reason = "Rust provides no non-cast conversion from a function pointer to its code address"
)]
pub fn __custom_config_set_addr(func: crate::ffi::CustomConfigSet) -> usize {
    func as usize
}

/// Convert a custom-config XML getter function pointer into its package-local address.
#[doc(hidden)]
#[must_use]
#[expect(
    clippy::as_conversions,
    reason = "Rust provides no non-cast conversion from a function pointer to its code address"
)]
pub fn __custom_config_xml_addr(func: crate::ffi::CustomConfigXml) -> usize {
    func as usize
}

#[doc(hidden)]
#[must_use]
pub fn __vescpkg_current_program_address() -> u32 {
    crate::runtime::current_package_program_address().get()
}

pub use crate::init::{
    PackageTrampolines, dispatch_app_data, dispatch_custom_config_get, dispatch_custom_config_set,
    dispatch_custom_config_xml, dispatch_imu_read, run_package_init,
};
pub use crate::types::loader::{LoaderInfo, PackageProgramAddress};

/// Build an infallible in-place initializer that loads a
/// [`crate::sync::SeqlockField`] directly into a struct field slot via
/// [`crate::sync::SeqlockField::load_relaxed_into`].
#[doc(hidden)]
#[inline]
pub fn seqlock_load_field_init<'a, T: crate::sync::SeqlockField + 'a>(
    storage: &'a T::Storage,
) -> impl crate::pin_init::Init<T, core::convert::Infallible> + 'a {
    crate::pin_init::init_from_closure(move |dst| Ok(T::load_relaxed_into(storage, dst)))
}

/// Materialize a [`crate::sync::SeqlockField`] by delegating to
/// [`crate::sync::SeqlockField::load_relaxed_into`].
#[doc(hidden)]
#[inline]
pub fn seqlock_load_via_into<T: crate::sync::SeqlockField>(storage: &T::Storage) -> T {
    let mut slot = core::mem::MaybeUninit::<T>::uninit();
    // SAFETY: `slot` is local uninitialized storage held exclusively for this
    // call, and `T::load_relaxed_into` does not move or expose it after returning.
    let dst = unsafe { crate::pin_init::PinUninit::new(&mut slot) };
    let ok = T::load_relaxed_into(storage, dst);
    let _ = ok;
    // SAFETY: `T::load_relaxed_into` returned `InitOk<'_, T>`, proving `slot` is initialized.
    unsafe { slot.assume_init() }
}

/// Run an infallible `Init<T, Infallible>` directly into `dst`, returning `InitOk<'_, T>`.
#[doc(hidden)]
#[inline]
pub fn seqlock_run_init_into<T>(
    init: impl crate::pin_init::Init<T, core::convert::Infallible>,
    dst: crate::pin_init::PinUninit<'_, T>,
) -> crate::pin_init::InitOk<'_, T> {
    crate::pin_init::unwrap_infallible(init.__init(dst))
}

/// Drop guard that drops an already-initialized struct field if a later field
/// fails or unwinds during [`crate::init_in_place!`].
#[doc(hidden)]
pub struct FieldInitGuard<'a, T> {
    ptr: *mut T,
    committed: &'a core::cell::Cell<bool>,
}

impl<T> Drop for FieldInitGuard<'_, T> {
    fn drop(&mut self) {
        if !self.committed.get() {
            // SAFETY: `FieldInitGuard` is only constructed after `self.ptr` was
            // initialized by `Init::__init`, and `committed` remains `false` only
            // when a subsequent field failed or unwound before the parent completed.
            unsafe {
                core::ptr::drop_in_place(self.ptr);
            }
        }
    }
}

/// Initialize one struct field in place through [`pin_init::Init`].
///
/// # Safety
///
/// `dst` must point to valid, properly aligned, exclusively owned uninitialized
/// storage for `F`.
#[doc(hidden)]
#[inline]
pub unsafe fn init_field_in_place<F, I, E>(
    dst: *mut F,
    init: I,
    committed: &core::cell::Cell<bool>,
) -> Result<FieldInitGuard<'_, F>, E>
where
    I: pin_init::Init<F, E>,
{
    // SAFETY: Caller guarantees `dst` points to valid, aligned, exclusively owned
    // uninitialized storage for `F`, which has identical layout to `MaybeUninit<F>`.
    let slot = unsafe { pin_init::PinUninit::new(&mut *dst.cast::<core::mem::MaybeUninit<F>>()) };
    match init.__init(slot) {
        Ok(_ok) => Ok(FieldInitGuard {
            ptr: dst,
            committed,
        }),
        Err(err) => Err(err.into_inner()),
    }
}

/// Complete initialization on a zero-filled struct field via
/// [`pin_init::AlreadyZeroedInit::__init_on_zeroed`] and register a drop guard
/// for [`crate::init_zeroed_in_place!`].
///
/// # Safety
///
/// `dst` must point to valid, properly aligned, exclusively owned storage for
/// `F` whose bytes have already been zero-filled.
#[doc(hidden)]
#[inline]
pub unsafe fn assume_zeroed_field<F, I>(
    dst: *mut F,
    init: I,
    committed: &core::cell::Cell<bool>,
) -> FieldInitGuard<'_, F>
where
    I: pin_init::AlreadyZeroedInit<F>,
{
    // SAFETY: Caller guarantees `dst` points to valid, aligned, exclusively
    // owned zero-filled storage for `F`, which has identical layout to
    // `MaybeUninit<F>`.
    let slot = unsafe { pin_init::PinUninit::new(&mut *dst.cast::<core::mem::MaybeUninit<F>>()) };
    // SAFETY: Caller guarantees `*dst` contains all-zero bytes, satisfying
    // `AlreadyZeroedInit::__init_on_zeroed`.
    let _ok = unsafe { init.__init_on_zeroed(slot) };
    FieldInitGuard {
        ptr: dst,
        committed,
    }
}

/// Complete an in-place initialization begun by [`crate::init_in_place!`].
///
/// # Safety
///
/// If `res` is `Ok(())`, every field of `T` inside `slot` must have been
/// fully initialized and all field drop guards must have been disarmed.
#[doc(hidden)]
#[inline]
pub unsafe fn finish_init_in_place<T, E>(
    slot: pin_init::PinUninit<'_, T>,
    res: Result<(), E>,
) -> pin_init::InitResult<'_, T, E> {
    match res {
        Ok(()) => {
            // SAFETY: Caller guarantees every field of `T` is initialized.
            Ok(unsafe { slot.init_ok() })
        }
        Err(err) => Err(slot.init_err(err)),
    }
}
