//! Bare-metal Cortex-M0 HAL for HK32F030MF4P6 (`thumbv6m-none-eabi`).
//!
//! Single-owner, polled peripherals (interrupts masked). Wraps `cortex-m`,
//! `embedded-hal` 1.0, and `embedded-io` 0.6 while staying within the 16 KiB
//! flash / 2 KiB SRAM budgets and passing `lcm-flash`'s static Thumb-1 audit.

pub mod clock;
pub mod flash;
pub mod gpio;
pub mod iwdg;
#[doc(hidden)]
pub mod mmio;
pub mod system;
pub mod tim1;
pub mod time;
pub mod usart;
pub mod ws2812;

/// Emit the HK32F030M Cortex-M0 vector table (`.vectors`), 8-byte image marker
/// (`.marker`), `Halt` exception handler, `#[panic_handler]`, compact ARM EABI
/// memory helpers, and `Reset` entrypoint.
///
/// The linker script (`lcm.ld`) places `.vectors` (192 bytes) followed
/// immediately by `.marker` (8 bytes), matching `lcm-flash`'s dual-slot format.
///
/// `Reset` performs no `.data`/`.bss` initialization and jumps directly to
/// `$entry`; linked images must enforce `SIZEOF(.data) == 0 && SIZEOF(.bss) == 0`.
#[macro_export]
macro_rules! boot_image {
    (marker = $marker:expr, entry = $entry:path $(,)?) => {
        #[repr(C)]
        #[derive(Clone, Copy)]
        union __Hk32Vector {
            sp: u32,
            handler: unsafe extern "C" fn() -> !,
        }

        // SAFETY: linker places these 48 words at the start of the image.
        #[used]
        #[unsafe(link_section = ".vectors")]
        static __HK32_VECTORS: [__Hk32Vector; 48] = {
            const {
                assert!(
                    core::mem::size_of::<[__Hk32Vector; 48]>() == $crate::VECTORS_LEN,
                    "vector table size must match VECTORS_LEN"
                );
            }
            let mut table = [__Hk32Vector { handler: Halt }; 48];
            table[0] = __Hk32Vector {
                sp: $crate::INITIAL_MSP,
            };
            table[1] = __Hk32Vector { handler: Reset };
            table
        };

        // SAFETY: packaging tool verifies this 8-byte marker right after `.vectors`.
        #[used]
        #[unsafe(link_section = ".marker")]
        static __HK32_MARKER: [u8; 8] = *$marker;

        // SAFETY: unique vector target of this name in the linked binary.
        #[unsafe(no_mangle)]
        extern "C" fn Halt() -> ! {
            $crate::hal::system::halt()
        }

        #[panic_handler]
        fn __hk32_panic(_: &core::panic::PanicInfo) -> ! {
            Halt()
        }

        // SAFETY: unique reset entry symbol referenced by `lcm.ld` (`ENTRY(Reset)`).
        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub extern "C" fn Reset() -> ! {
            $entry()
        }

        // Compact ARM EABI memory helpers for this single-core Thumb target.
        // Copying through `MaybeUninit<u8>` preserves uninitialized padding
        // bytes without UB, and volatile accesses prevent LLVM from lowering
        // these loops back into recursive `__aeabi_memcpy` / `__aeabi_memset`
        // calls.
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memcpy(
            dst: *mut core::mem::MaybeUninit<u8>,
            src: *const core::mem::MaybeUninit<u8>,
            mut n: usize,
        ) {
            while n != 0 {
                n -= 1;
                // SAFETY: caller guarantees valid non-overlapping byte ranges of length n.
                unsafe { dst.add(n).write_volatile(src.add(n).read_volatile()) };
            }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memcpy4(
            dst: *mut core::mem::MaybeUninit<u8>,
            src: *const core::mem::MaybeUninit<u8>,
            n: usize,
        ) {
            // SAFETY: byte copy covers word-aligned inputs.
            unsafe { __aeabi_memcpy(dst, src, n) }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memcpy8(
            dst: *mut core::mem::MaybeUninit<u8>,
            src: *const core::mem::MaybeUninit<u8>,
            n: usize,
        ) {
            // SAFETY: byte copy covers doubleword-aligned inputs.
            unsafe { __aeabi_memcpy(dst, src, n) }
        }

        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memset(dst: *mut u8, mut n: usize, c: i32) {
            let byte = c.to_le_bytes()[0];
            while n != 0 {
                n -= 1;
                // SAFETY: caller guarantees valid writable byte range of length n.
                unsafe { dst.add(n).write_volatile(byte) };
            }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memset4(dst: *mut u8, n: usize, c: i32) {
            // SAFETY: byte fill covers word-aligned inputs.
            unsafe { __aeabi_memset(dst, n, c) }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memset8(dst: *mut u8, n: usize, c: i32) {
            // SAFETY: byte fill covers doubleword-aligned inputs.
            unsafe { __aeabi_memset(dst, n, c) }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memclr(dst: *mut u8, n: usize) {
            // SAFETY: zero fill delegates to __aeabi_memset.
            unsafe { __aeabi_memset(dst, n, 0) }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memclr4(dst: *mut u8, n: usize) {
            // SAFETY: zero fill covers word-aligned inputs.
            unsafe { __aeabi_memset(dst, n, 0) }
        }

        #[doc(hidden)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __aeabi_memclr8(dst: *mut u8, n: usize) {
            // SAFETY: zero fill covers doubleword-aligned inputs.
            unsafe { __aeabi_memset(dst, n, 0) }
        }
    };
}
