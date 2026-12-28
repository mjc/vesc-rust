//! HK32F030MF4P6 memory map, register definitions, and bare-metal Cortex-M0 HAL.
//!
//! Host tools (such as `lcm-flash` and the Unicorn emulator test) use the
//! `no_std`, zero-`unsafe` [`memory`] and [`regs`] modules as the single source
//! of truth for chip addresses, register offsets, and safety bitmasks.
//!
//! Bare-metal `thumbv6m-none-eabi` firmware additionally gets the `hal`
//! peripheral drivers (backed by `cortex-m`, `embedded-hal` 1.0, and
//! `embedded-io`) and the `boot_image!` startup macro.

#![no_std]
#![deny(warnings, clippy::pedantic)]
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

/// HK32F030MF4P6 physical memory map and address-range classifier.
pub mod memory;
/// HK32F030MF4P6 peripheral base addresses, register offsets, and bitmasks.
pub mod regs;

#[cfg(target_os = "none")]
pub mod hal;

#[cfg(target_os = "none")]
pub use cortex_m;

pub use memory::{
    FLASH_BASE, FLASH_END, FLASH_SIZE, INITIAL_MSP, MainFlashPage, MemoryArea, PAGE_SIZE,
    SRAM_BASE, SRAM_END, VECTORS_LEN,
};
pub use regs::{
    AhbClocks, AlternateFunction, Apb2Clocks, BaudDivider, GpioPin, GpioPort, IOMUX_BASE,
    IOMUX_END, IwdgPrescaler, IwdgReload, OutputSpeed, OutputType, Pin, PinMode, PortConfig, Pull,
    RegisterUpdate, ResetCause, SysTickReload,
};
