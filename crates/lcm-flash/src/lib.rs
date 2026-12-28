//! Offline packager, Thumb-1 safety checker, ST-Link programmer, and UART
//! updater for the HK32F030MF4P6 bench LCM controller.
//!
//! If you are new to embedded Rust, start with the high-level flow:
//!
//! 1. **Load & check** an image offline with [`hex`] and [`audit`].
//! 2. **Package** a dual-slot factory image with [`image`], or stage a raw
//!    standalone firmware image through [`swd::plan`].
//! 3. **Talk to hardware** only through [`mod@bench`]'s guarded workflow, backed
//!    by an ST-Link SWD session in [`swd`] or a serial recovery link in
//!    [`uart`].
//!
//! Every module is safe Rust (`#![forbid(unsafe_code)]`) and shares the exact
//! HK32F030MF4P6 hardware constants defined in [`hk32`].
//!
//! # Modules
//!
//! - [`hk32`]: HK32F030MF4P6 memory map, option-byte addresses, and peripheral
//!   register constants shared across all checks and transports.
//! - [`hex`]: Raw `.bin` and Intel `.hex` image loader that enforces strict
//!   main-flash bounds (`0x0800_0000..0x0800_4000`) and validates Cortex-M0
//!   vector tables.
//! - [`audit`]: Compiler-agnostic ARMv6-M (Thumb-1) static safety verifier
//!   that blocks Option Byte writes, `FLASH_CR` option bits, SWD pin
//!   reconfiguration (`PD5`/`PB5`/`PA13`/`PA14`), and unsafe GPIO/bus writes
//!   in dual-slot applications.
//! - [`mod@bench`]: Probe-independent backup, verify, and guarded flash-replace
//!   workflow driven through the [`Device`] trait so safety invariants are
//!   unit-tested without hardware.
//! - [`swd`]: `probe-rs` ST-Link SWD transport, probe enumeration, target
//!   geometry stripping (main flash only), and offline transfer planning.
//! - [`image`]: Offline creation, validation, and slot packaging of private
//!   16 KiB dual-slot factory images.
//! - [`uart`]: Direct 115200-baud UART (and `unix:` emulator socket) updater
//!   for installing the inactive application slot via the recovery loader.
#![forbid(unsafe_code)]

// Pre-existing pedantic/doc lints live in the sibling-owned modules below.
#[allow(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]
pub mod audit;
#[allow(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]
pub mod bench;
#[allow(
    missing_docs,
    clippy::missing_errors_doc,
    clippy::missing_panics_doc,
    clippy::must_use_candidate
)]
pub mod ble;
#[allow(
    missing_docs,
    clippy::missing_errors_doc,
    clippy::missing_panics_doc,
    clippy::must_use_candidate
)]
pub mod hex;
#[allow(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]
pub mod hk32;
#[allow(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]
pub mod image;
#[allow(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]
pub mod swd;
mod thumb;
#[allow(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]
pub mod uart;

pub use bench::Device;
