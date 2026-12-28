//! Slot-specific LCM bench application.
#![cfg_attr(target_os = "none", no_std, no_main)]
#[cfg(not(target_os = "none"))]
fn main() {}
#[cfg(target_os = "none")]
mod app;
#[cfg(target_os = "none")]
mod hw;
