//! Pure-Rust, position-independent `no_std` single-precision math.
//!
//! Zero `libm` dependency, zero `unsafe`, and compatible with Cortex-M0
//! (`thumbv6m-none-eabi`), Cortex-M4F (`thumbv7em-none-eabihf`), and host.
//!
//! Note: `vescpkg-rs` provides a hardware `vsqrt.f32` wrapper for Cortex-M4F
//! callers that want the single-instruction FPU square root instead of
//! [`sqrt`]'s portable restoring integer algorithm.

mod exp_pow;
mod inv_trig;
mod round_rem;
mod sqrt;
mod trig;

#[cfg(test)]
mod tests;

pub use exp_pow::{exp, exp_neg, one_minus_exp_neg, pow, pow2_neg_quarter, tanh};
pub use inv_trig::{acos, acos_with, asin, asin_with, atan, atan2, fast_atan2};
pub use round_rem::{floor, fmod, round};
pub use sqrt::sqrt;
pub use trig::{cos, sin, sin_cos, tan};

/// `1.5 * 2^23` — adding and subtracting this rounds `|x| <= 2^22` to nearest integer.
pub(super) const MAGIC_ROUND: f32 = 12_582_912.0;
