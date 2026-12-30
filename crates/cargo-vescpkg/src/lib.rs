//! Command-line tool for building, installing, and debugging Rust VESC packages.

#[cfg(feature = "cli")]
mod build;
#[cfg(feature = "cli")]
mod build_script;
#[cfg(feature = "cli")]
mod cli;
mod digest;
#[cfg(feature = "cli")]
mod elf_audit;
/// Decoded `.vescpkg` archive reader and validation types.
pub mod package;
#[cfg(feature = "cli")]
mod package_format;
mod package_wire;
#[cfg(feature = "cli")]
mod size_report;

#[cfg(feature = "cli")]
pub mod deploy;
/// Loopback target and report types.
#[cfg(feature = "cli")]
pub mod loopback;
#[cfg(feature = "cli")]
pub mod package_install;
/// Package install transport implementations and BLE command helpers.
#[cfg(feature = "cli")]
pub mod package_transport;
/// Standalone `cargo vesc` command dispatcher.
#[cfg(feature = "cli")]
pub mod vesc;

#[cfg(feature = "cli")]
pub use cli::run_args;
#[cfg(feature = "cli")]
pub use cli::run_os_args;
