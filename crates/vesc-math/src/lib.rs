//! Zero-dependency, position-independent `no_std` embedded math, compile-time
//! constant division, fixed-point helpers, and small ring cursors for VESC crates.
//!
//! Runs identically on Cortex-M0 (`thumbv6m-none-eabi`), Cortex-M4F
//! (`thumbv7em-none-eabihf`), and host targets without `libm`, `std`, or `alloc`.
//!
//! Note: `vescpkg-rs` provides a hardware `vsqrt.f32` wrapper on Cortex-M4F for
//! callers that want the single-instruction FPU square root instead of
//! [`sqrt`]'s portable restoring integer algorithm.

#![no_std]
#![deny(warnings)]
#![forbid(unused_extern_crates)]
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

pub mod const_div;
mod exp_pow;
pub mod fixed_point;
mod inv_trig;
pub mod ring;
mod round_rem;
mod sqrt;
mod trig;

#[cfg(test)]
mod tests;

pub use const_div::{
    BoundedU32, By, DivConst, div_ceil_const_u8, div_ceil_const_u16, div_ceil_const_u32,
    div_const_u8, div_const_u16, div_const_u32, div_rem_const_u8, div_rem_const_u16,
    div_rem_const_u32, rem_const_u8, rem_const_u16, rem_const_u32, scale_ratio_floor,
    scale_ratio_round,
};
pub use exp_pow::{exp, exp_neg, one_minus_exp_neg, pow, pow2_neg_quarter, tanh};
pub use fixed_point::{
    div_rem_permille_by_10, div_rem_u16_by_10, div_u8_by_3, div_u16_by_10, div_u32_by_10_000,
    percent_floor_from_permille, percent_to_u8, scale_u8, scale_u8_by_tenths, slew_toward_i8,
};
pub use inv_trig::{acos, acos_with, asin, asin_with, atan, atan2, fast_atan2};
pub use ring::FixedRingIndex;
pub use round_rem::{floor, fmod, round};
pub use sqrt::sqrt;
pub use trig::{cos, sin, sin_cos, tan};

/// `1.5 * 2^23` — adding and subtracting this rounds `|x| <= 2^22` to nearest integer.
pub(crate) const MAGIC_ROUND: f32 = 12_582_912.0;
