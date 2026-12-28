//! Community HK32F030MF4P6 Light Control Module (LCM) firmware.
//!
//! Pure, hardware-agnostic firmware logic ([`Module`], [`app`], [`power`])
//! compiles and tests on the host with `#![forbid(unsafe_code)]`. Bare-metal
//! `thumbv6m-none-eabi` builds wire it to the physical PintV / ADV2 LCM board
//! through `board` on top of the [`hk32f030m`] platform crate.

#![no_std]
#![cfg_attr(not(target_os = "none"), forbid(unsafe_code))]

/// Hardware-agnostic LCM application controller driven by `embedded-hal` 1.0 traits.
pub mod app;
/// Single-owner UART and lighting state machine.
pub mod module;
/// Conservative power-off policy for the LCM application.
pub mod power;

/// Bare-metal PintV / ADV2 LCM board support package (HK32F030MF4P6).
#[cfg(all(target_os = "none", feature = "pintv"))]
pub mod board;

pub use lcm_protocol::recovery;
pub use module::Module;

#[cfg(test)]
mod tests;
