//! Offline dual-slot bundler, ARMv6-M (Thumb-1) safety auditor, ST-Link SWD
//! programmer, and UART/BLE OTA updater for the HK32F030MF4P6 LCM controller.
//!
//! # Architecture
//!
//! The crate is organized into four domain subsystems (all `#![forbid(unsafe_code)]`):
//!
//! - [`chip`]: HK32F030MF4P6 memory map, peripheral register constants,
//!   [`chip::MemoryArea`] range classifier, and [`chip::WriteProtection`] /
//!   [`chip::OptionBytes`] decoders and safety checks.
//! - [`firmware`]: `.bin` and Intel `.hex` loader (via `ihex`) with strict
//!   main-flash bounds checks, dual-slot A/B bundle creation and validation in
//!   [`firmware::dual_slot`], and the compiler-agnostic Thumb-1 static safety
//!   verifier in [`firmware::audit`].
//! - [`programmer`]: Probe-independent [`FlashDevice`] trait and guarded
//!   backup/verify/write workflows, backed by ST-Link SWD ([`programmer::swd`]),
//!   direct UART / `unix:` ([`programmer::uart`]), and VESC BLE
//!   ([`programmer::ble`]).
//! - [`cli`]: `clap` command-line parser, subcommand handlers (`audit`,
//!   `flash`, `probe`, `bundle`, `ota`), and [`run_os_args`] entrypoint.
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::as_conversions,
        clippy::cast_lossless,
        clippy::cast_possible_truncation,
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss
    )
)]

pub mod chip;
pub mod cli;
pub mod firmware;
pub mod programmer;

pub use cli::run_os_args;
pub use programmer::FlashDevice;
