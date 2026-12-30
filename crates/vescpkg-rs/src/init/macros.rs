/// Define VESC firmware entrypoints, host `main`, and monomorphized PIC
/// callback trampolines for a declarative [`crate::VescPackage`] implementation.
///
/// Forms:
/// - `vesc_package!(MyPkg);` — package crate (emits host `fn main() {}` stub).
/// - `vesc_package!(MyPkg, library);` — library crate (suppresses host `fn main() {}`).
///
/// Static `extern "C"` trampolines for `P::Imu`, `P::AppData`, and
/// `P::CustomConfig` are emitted automatically whenever the corresponding
/// handler's `ENABLED` constant is `true`.
#[macro_export]
macro_rules! vesc_package {
    ($package:path $(,)?) => {
        $crate::vesc_package!(@emit_main true);
        $crate::vesc_package!(@emit_entry $package);
    };
    ($package:path, library $(,)?) => {
        $crate::vesc_package!(@emit_main false);
        $crate::vesc_package!(@emit_entry $package);
    };
    (@emit_main true) => {
        #[cfg(all(not(target_arch = "arm"), not(test)))]
        fn main() {}
    };
    (@emit_main false) => {};
    (@emit_entry $package:path) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        #[used]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_ptr")]
        pub(crate) static prog_ptr: u32 = 0;

        /// Return this package's loaded image base for runtime header lookup.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_address")]
        pub extern "C" fn __vescpkg_program_address() -> u32 {
            let address: u32;
            // SAFETY: `prog_ptr` is the first word in the package image and
            // this helper is linked into the adjacent program-address section,
            // within the range of Thumb's PC-relative `adr` instruction.
            unsafe {
                core::arch::asm!(
                    "adr {address}, prog_ptr",
                    address = out(reg) address,
                    options(readonly, nostack, preserves_flags),
                );
            }
            address
        }

        /// Firmware loader entrypoint that runs the declarative package startup.
        #[cfg(not(test))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        extern "C" fn package_lib_init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            trait __VescpkgImuSlot {
                fn addr() -> ::core::option::Option<usize>;
            }
            trait __VescpkgAppDataSlot {
                fn addr() -> ::core::option::Option<usize>;
            }
            trait __VescpkgCustomConfigSlot {
                fn addrs() -> (
                    ::core::option::Option<usize>,
                    ::core::option::Option<usize>,
                    ::core::option::Option<usize>,
                );
            }

            struct __VescpkgImuTable<const ENABLED: bool>;
            struct __VescpkgAppDataTable<const ENABLED: bool>;
            struct __VescpkgCustomConfigTable<const ENABLED: bool>;

            impl __VescpkgImuSlot for __VescpkgImuTable<false> {
                #[inline(always)]
                fn addr() -> ::core::option::Option<usize> {
                    ::core::option::Option::None
                }
            }

            impl __VescpkgImuSlot for __VescpkgImuTable<true> {
                #[inline(always)]
                fn addr() -> ::core::option::Option<usize> {
                    #[inline(never)]
                    unsafe extern "C" fn __vescpkg_imu_read(
                        acc: *mut f32,
                        gyro: *mut f32,
                        mag: *mut f32,
                        dt: f32,
                    ) {
                        // SAFETY: firmware invokes the IMU read callback with
                        // valid 3-float buffers for the duration of this call.
                        unsafe {
                            $crate::__macro_support::dispatch_imu_read::<$package>(
                                acc, gyro, mag, dt,
                            );
                        }
                    }

                    $crate::__vescpkg_sym_image_offset!(__vescpkg_imu_read);
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_IMU_CALLBACK,
                        0_u32,
                        __vescpkg_imu_read
                    );
                    ::core::option::Option::Some($crate::__macro_support::__imu_read_addr(
                        __vescpkg_imu_read,
                    ))
                }
            }

            impl __VescpkgAppDataSlot for __VescpkgAppDataTable<false> {
                #[inline(always)]
                fn addr() -> ::core::option::Option<usize> {
                    ::core::option::Option::None
                }
            }

            impl __VescpkgAppDataSlot for __VescpkgAppDataTable<true> {
                #[inline(always)]
                fn addr() -> ::core::option::Option<usize> {
                    #[inline(never)]
                    unsafe extern "C" fn __vescpkg_app_data(data: *mut u8, len: u32) {
                        // SAFETY: firmware invokes the app-data callback with
                        // `data` pointing to `len` readable bytes for this call.
                        unsafe {
                            $crate::__macro_support::dispatch_app_data::<$package>(data, len);
                        }
                    }

                    $crate::__vescpkg_sym_image_offset!(__vescpkg_app_data);
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_app_data
                    );
                    ::core::option::Option::Some($crate::__macro_support::__app_data_addr(
                        __vescpkg_app_data,
                    ))
                }
            }

            impl __VescpkgCustomConfigSlot for __VescpkgCustomConfigTable<false> {
                #[inline(always)]
                fn addrs() -> (
                    ::core::option::Option<usize>,
                    ::core::option::Option<usize>,
                    ::core::option::Option<usize>,
                ) {
                    (
                        ::core::option::Option::None,
                        ::core::option::Option::None,
                        ::core::option::Option::None,
                    )
                }
            }

            impl __VescpkgCustomConfigSlot for __VescpkgCustomConfigTable<true> {
                #[inline(always)]
                fn addrs() -> (
                    ::core::option::Option<usize>,
                    ::core::option::Option<usize>,
                    ::core::option::Option<usize>,
                ) {
                    #[inline(never)]
                    unsafe extern "C" fn __vescpkg_custom_config_get(
                        buffer: *mut u8,
                        is_default: bool,
                    ) -> ::core::ffi::c_int {
                        // SAFETY: firmware invokes `get_cfg` with a writable `LEN`-byte buffer.
                        unsafe {
                            $crate::__macro_support::dispatch_custom_config_get::<$package>(
                                buffer, is_default,
                            )
                        }
                    }

                    #[inline(never)]
                    unsafe extern "C" fn __vescpkg_custom_config_set(buffer: *mut u8) -> bool {
                        // SAFETY: firmware invokes `set_cfg` with a readable `LEN`-byte buffer.
                        unsafe {
                            $crate::__macro_support::dispatch_custom_config_set::<$package>(buffer)
                        }
                    }

                    #[inline(never)]
                    unsafe extern "C" fn __vescpkg_custom_config_xml(
                        buffer: *mut *mut u8,
                    ) -> ::core::ffi::c_int {
                        // SAFETY: firmware invokes `get_cfg_xml` with one writable pointer slot.
                        unsafe {
                            $crate::__macro_support::dispatch_custom_config_xml::<$package>(buffer)
                        }
                    }

                    $crate::__vescpkg_sym_image_offset!(__vescpkg_custom_config_get);
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_custom_config_set);
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_custom_config_xml);
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_custom_config_get
                    );
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_custom_config_set
                    );
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_custom_config_xml
                    );
                    (
                        ::core::option::Option::Some(
                            $crate::__macro_support::__custom_config_get_addr(
                                __vescpkg_custom_config_get,
                            ),
                        ),
                        ::core::option::Option::Some(
                            $crate::__macro_support::__custom_config_set_addr(
                                __vescpkg_custom_config_set,
                            ),
                        ),
                        ::core::option::Option::Some(
                            $crate::__macro_support::__custom_config_xml_addr(
                                __vescpkg_custom_config_xml,
                            ),
                        ),
                    )
                }
            }

            let imu_read = <__VescpkgImuTable<
                {
                    <<$package as $crate::VescPackage>::Imu as $crate::ImuReadHandler<
                        <$package as $crate::VescPackage>::Shared,
                    >>::ENABLED
                },
            > as __VescpkgImuSlot>::addr();
            let app_data = <__VescpkgAppDataTable<
                {
                    <<$package as $crate::VescPackage>::AppData as $crate::AppDataHandler<
                        <$package as $crate::VescPackage>::Shared,
                    >>::ENABLED
                },
            > as __VescpkgAppDataSlot>::addr();
            let (custom_config_get, custom_config_set, custom_config_xml) =
                <__VescpkgCustomConfigTable<
                    {
                        <<$package as $crate::VescPackage>::CustomConfig as $crate::CustomConfigHandler<
                            <$package as $crate::VescPackage>::Shared,
                        >>::ENABLED
                    },
                > as __VescpkgCustomConfigSlot>::addrs();

            let trampolines = $crate::__macro_support::PackageTrampolines {
                imu_read,
                app_data,
                custom_config_get,
                custom_config_set,
                custom_config_xml,
            };

            // SAFETY: firmware invokes `init` with null or an exclusively
            // borrowed `LoaderInfo` valid for the package startup call, and
            // `trampolines` carries every enabled package-local callback address.
            unsafe { $crate::__macro_support::run_package_init::<$package>(info, trampolines) }
        }

        /// ARM package initializer placed in the firmware init section.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".init_fun")]
        pub extern "C" fn init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    };
}

/// Initialize a struct directly in place as a [`crate::pin_init::Init`] value
/// without staging it on the stack.
///
/// Each field expression may be either a plain field value `T` or any nested
/// [`crate::pin_init::Init<T, E>`] initializer. Missing, duplicate, or packed
/// fields are rejected at compile time.
#[macro_export]
macro_rules! init_in_place {
    ($($seg:ident)::+ ( $init:expr $(,)? )) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $($seg)::+>| {
                let _ = || -> $($seg)::+ {
                    fn __vescpkg_never<T>() -> T {
                        loop {}
                    }
                    $($seg)::+(__vescpkg_never())
                };
                let _ = |__vescpkg_ref: &$($seg)::+| {
                    let _ = &__vescpkg_ref.0;
                };
                let __vescpkg_base: *mut $($seg)::+ = __vescpkg_slot.get_mut().as_mut_ptr();
                let __vescpkg_res = '__vescpkg_init: {
                    let __vescpkg_committed = ::core::cell::Cell::new(false);
                    let __vescpkg_init = $init;
                    let __vescpkg_field_ptr = {
                        // SAFETY: `__vescpkg_base` points to valid, aligned, uninitialized
                        // storage for the tuple struct, and the compile-time closures above verify
                        // it is a non-packed single-field tuple struct.
                        unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).0) }
                    };
                    // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned,
                    // uninitialized field slot.
                    let _vescpkg_guard = match unsafe {
                        $crate::__macro_support::init_field_in_place(
                            __vescpkg_field_ptr,
                            __vescpkg_init,
                            &__vescpkg_committed,
                        )
                    } {
                        ::core::result::Result::Ok(guard) => guard,
                        ::core::result::Result::Err(err) => {
                            #[allow(unreachable_code)]
                            break '__vescpkg_init ::core::result::Result::Err(err);
                        }
                    };
                    __vescpkg_committed.set(true);
                    ::core::result::Result::Ok(())
                };
                // SAFETY: When `__vescpkg_res` is `Ok(())`, field `0` was initialized
                // and the drop guard was disarmed by setting `__vescpkg_committed` to `true`.
                unsafe {
                    $crate::__macro_support::finish_init_in_place(__vescpkg_slot, __vescpkg_res)
                }
            },
        )
    };
    ($ty:path { $($field:ident : $init:expr),* $(,)? }) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $ty>| {
                let _ = || -> $ty {
                    fn __vescpkg_never<T>() -> T {
                        loop {}
                    }
                    $ty {
                        $( $field: __vescpkg_never(), )*
                    }
                };
                let _ = |__vescpkg_ref: &$ty| {
                    $( let _ = &__vescpkg_ref.$field; )*
                };
                let __vescpkg_base: *mut $ty = __vescpkg_slot.get_mut().as_mut_ptr();
                let __vescpkg_res = '__vescpkg_init: {
                    let __vescpkg_committed = ::core::cell::Cell::new(false);
                    $(
                        let __vescpkg_init = $init;
                        let __vescpkg_field_ptr = {
                            // SAFETY: `__vescpkg_base` points to valid, aligned, uninitialized
                            // storage for `$ty`, and the compile-time closures above verify
                            // every field is unique, exhaustive, and not unaligned/packed.
                            unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).$field) }
                        };
                        // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned,
                        // uninitialized field slot; `_vescpkg_guard` drops the field if any
                        // later field fails or unwinds.
                        let _vescpkg_guard = match unsafe {
                            $crate::__macro_support::init_field_in_place(
                                __vescpkg_field_ptr,
                                __vescpkg_init,
                                &__vescpkg_committed,
                            )
                        } {
                            ::core::result::Result::Ok(guard) => guard,
                            ::core::result::Result::Err(err) => {
                                #[allow(unreachable_code)]
                                break '__vescpkg_init ::core::result::Result::Err(err);
                            }
                        };
                    )*
                    __vescpkg_committed.set(true);
                    ::core::result::Result::Ok(())
                };
                // SAFETY: When `__vescpkg_res` is `Ok(())`, every field of `$ty` was
                // initialized and all drop guards were disarmed by setting `__vescpkg_committed`
                // to `true`.
                unsafe {
                    $crate::__macro_support::finish_init_in_place(__vescpkg_slot, __vescpkg_res)
                }
            },
        )
    };
}

/// Initialize a struct directly in place with a single zero-fill (`write_bytes(0, 1)`)
/// covering the whole struct.
///
/// Fields listed under `zeroed { ... }` must supply an
/// [`crate::pin_init::AlreadyZeroedInit<FieldType>`] initializer (such as
/// [`crate::pin_init::zeroed`], zero-valid sync constructors, or patching
/// constructors such as [`crate::sync::Seqlock::init_in_place_unwritten`] and
/// [`crate::sync::Seqlock::init_in_place`]), skipping per-field zeroing while
/// applying only any required non-zero patches via
/// [`crate::pin_init::AlreadyZeroedInit::__init_on_zeroed`] and registering drop
/// guards for error/unwind safety. Remaining fields are initialized with
/// [`crate::pin_init::Init`] just like [`crate::init_in_place!`].
#[macro_export]
macro_rules! init_zeroed_in_place {
    (@chain $base:ident, $committed:ident, []) => {{
        $committed.set(true);
        ::core::result::Result::Ok(())
    }};
    (@chain $base:ident, $committed:ident, [ $field:ident : $init:expr $(, $rest_field:ident : $rest_init:expr )* ]) => {{
        let __vescpkg_init = $init;
        let __vescpkg_field_ptr = {
            // SAFETY: `$base` points to valid, aligned, zero-filled storage for
            // the target struct, and the compile-time closures above verify every
            // field is unique, exhaustive, and not unaligned/packed.
            unsafe { ::core::ptr::addr_of_mut!((*$base).$field) }
        };
        // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned field
        // slot; `_vescpkg_guard` drops the field if any later field fails or
        // unwinds.
        unsafe {
            $crate::__macro_support::init_field_in_place(
                __vescpkg_field_ptr,
                __vescpkg_init,
                &$committed,
            )
        }
        .and_then(|_vescpkg_guard| {
            $crate::init_zeroed_in_place!(
                @chain $base, $committed, [ $( $rest_field : $rest_init ),* ]
            )
        })
    }};
    (@body $ty:path, $slot:ident,
        zeroed { $($zfield:ident : $zinit:expr),* },
        regular { $($field:ident : $init:expr),* }
    ) => {{
        let _ = || -> $ty {
            fn __vescpkg_never<T>() -> T {
                loop {}
            }
            $ty {
                $( $zfield: __vescpkg_never(), )*
                $( $field: __vescpkg_never(), )*
            }
        };
        let _ = |__vescpkg_ref: &$ty| {
            $( let _ = &__vescpkg_ref.$zfield; )*
            $( let _ = &__vescpkg_ref.$field; )*
        };
        let __vescpkg_base: *mut $ty = $slot.get_mut().as_mut_ptr();
        let __vescpkg_res = {
            let __vescpkg_committed = ::core::cell::Cell::new(false);
            $(
                let __vescpkg_zinit = $zinit;
                let __vescpkg_zfield_ptr = {
                    // SAFETY: `__vescpkg_base` points to valid, aligned,
                    // zero-filled storage for `$ty`, and the compile-time
                    // closures above verify every field is unique,
                    // exhaustive, and not unaligned/packed.
                    unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).$zfield) }
                };
                // SAFETY: `__vescpkg_base` was zero-filled by the wrapper and
                // `assume_zeroed_field` completes initialization via
                // `AlreadyZeroedInit::__init_on_zeroed` on the zeroed
                // slot; `_vescpkg_zguard` drops the field if any later
                // field fails or unwinds.
                let _vescpkg_zguard = unsafe {
                    $crate::__macro_support::assume_zeroed_field(
                        __vescpkg_zfield_ptr,
                        __vescpkg_zinit,
                        &__vescpkg_committed,
                    )
                };
            )*
            $crate::init_zeroed_in_place!(
                @chain __vescpkg_base, __vescpkg_committed, [ $( $field : $init ),* ]
            )
        };
        // SAFETY: When `__vescpkg_res` is `Ok(())`, every zeroed field was
        // validated by `AlreadyZeroedInit`, every regular field was
        // initialized by `init_field_in_place`, and all drop guards were
        // disarmed by setting `__vescpkg_committed` to `true`.
        unsafe {
            $crate::__macro_support::finish_init_in_place($slot, __vescpkg_res)
        }
    }};
    (@expand $ty:path {
        zeroed { $($zfield:ident : $zinit:expr),* },
        regular { $($field:ident : $init:expr),* }
    }) => {{
        let __vescpkg_init_fn = $crate::pin_init::__constrain_zeroed_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $ty>| {
                $crate::init_zeroed_in_place!(
                    @body $ty, __vescpkg_slot,
                    zeroed { $($zfield : $zinit),* },
                    regular { $($field : $init),* }
                )
            },
        );
        // SAFETY: `__vescpkg_init_fn` starts from a zero-filled `$ty` (or an
        // outer zero-filled slot) and initializes every declared field while
        // the existing guards clean up fields on unwind.
        unsafe { $crate::pin_init::already_zeroed_from_closure(__vescpkg_init_fn) }
    }};
    (@expand_try $ty:path {
        zeroed { $($zfield:ident : $zinit:expr),* },
        regular { $($field:ident : $init:expr),* }
    }) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $ty>| {
                // SAFETY: `__vescpkg_slot` points to valid, aligned,
                // exclusively owned uninitialized storage for `$ty`.
                unsafe { __vescpkg_slot.get_mut().as_mut_ptr().write_bytes(0, 1) };
                $crate::init_zeroed_in_place!(
                    @body $ty, __vescpkg_slot,
                    zeroed { $($zfield : $zinit),* },
                    regular { $($field : $init),* }
                )
            },
        )
    };
    (try $ty:path {
        zeroed { $($zfield:ident : $zinit:expr),* $(,)? } $(,)?
    }) => {
        $crate::init_zeroed_in_place!(@expand_try $ty {
            zeroed { $($zfield : $zinit),* },
            regular {}
        })
    };
    (try $ty:path {
        zeroed { $($zfield:ident : $zinit:expr),* $(,)? },
        $($field:ident : $init:expr),+ $(,)?
    }) => {
        $crate::init_zeroed_in_place!(@expand_try $ty {
            zeroed { $($zfield : $zinit),* },
            regular { $($field : $init),+ }
        })
    };
    ($ty:path {
        zeroed { $($zfield:ident : $zinit:expr),* $(,)? } $(,)?
    }) => {
        $crate::init_zeroed_in_place!(@expand $ty {
            zeroed { $($zfield : $zinit),* },
            regular {}
        })
    };
    ($ty:path {
        zeroed { $($zfield:ident : $zinit:expr),* $(,)? },
        $($field:ident : $init:expr),+ $(,)?
    }) => {
        $crate::init_zeroed_in_place!(@expand $ty {
            zeroed { $($zfield : $zinit),* },
            regular { $($field : $init),+ }
        })
    };
}
