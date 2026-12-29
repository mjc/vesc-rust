//! Cortex-M4F hardware `vsqrt.f32` wrapper, falling back to
//! [`vescpkg_rs_units::math::sqrt`] on non-VFP targets.

#[cfg(all(
    target_arch = "arm",
    target_abi = "eabihf",
    not(target_feature = "vfp2")
))]
#[unsafe(naked)]
extern "C" fn vsqrt_f32(_x: f32) -> f32 {
    // SAFETY: `thumbv7em-none-eabihf` uses the `aapcs-vfp` ABI, passing and
    // returning `f32` in `s0`. Using `naked_asm!` keeps the value in `s0`
    // without a GPR<->FPU `vmov` bounce while staying compatible with Rust
    // toolchains (MSRV 1.89..1.96) where `inout(sreg)` requires `vfp2`.
    core::arch::naked_asm!(".fpu fpv4-sp-d16", "vsqrt.f32 s0, s0", "bx lr");
}

#[inline]
#[must_use]
pub(crate) fn sqrt(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_abi = "eabihf", target_feature = "vfp2"))]
    {
        let mut value = x;
        // SAFETY: `vsqrt.f32` reads and writes only the supplied single-precision FPU register.
        unsafe {
            core::arch::asm!(
                "vsqrt.f32 {0}, {0}",
                inout(sreg) value,
                options(pure, nomem, nostack, preserves_flags),
            );
        }
        value
    }
    #[cfg(all(
        target_arch = "arm",
        target_abi = "eabihf",
        not(target_feature = "vfp2")
    ))]
    {
        vsqrt_f32(x)
    }
    #[cfg(not(all(target_arch = "arm", target_abi = "eabihf")))]
    {
        vescpkg_rs_units::math::sqrt(x)
    }
}
