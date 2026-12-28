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

/// HK32F030MF4P6 physical memory map and address-range classifier.
pub mod memory;
/// HK32F030MF4P6 peripheral base addresses, register offsets, and bitmasks.
pub mod regs;

#[cfg(target_os = "none")]
pub mod hal;

#[cfg(target_os = "none")]
pub use cortex_m;

pub use memory::{
    EEPROM_END, EEPROM_START, FLASH_BASE, FLASH_END, FLASH_SIZE, HSI_TRIM_ADDR, INITIAL_MSP,
    MainFlashPage, MemoryArea, OPT_BYTES_BASE, OPT_BYTES_END, OPT_BYTES_WORD_END, PAGE_SIZE,
    PERIPH_START, SRAM_BASE, SRAM_END, SYSTEM_MEM_END, SYSTEM_MEM_START, VECTORS_LEN,
    classify_range, overlaps_u32, overlaps_u64,
};
pub use regs::{
    AhbClocks, AlternateFunction, Apb2Clocks, BaudDivider, FLASH_CR, FLASH_CR_FORBIDDEN_MASK,
    FLASH_CTRL_BASE, FLASH_CTRL_END, FLASH_OBR_ADDR, FLASH_OPTKEYR, FLASH_WRPR_ADDR,
    FlashCrOptionBits, GPIO_AFRH, GPIO_AFRL, GPIO_BASE, GPIO_BRR, GPIO_BSRR, GPIO_END, GPIO_IDR,
    GPIO_LCKR, GPIO_LCKR_ALL_PINS, GPIO_LCKR_LOCK_KEY, GPIO_MODER, GPIO_ODR, GPIO_OSPEEDR,
    GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE, GpioAddress, GpioPin,
    GpioPort, GpioRegister, HK32_SWD_AFRL_MASK, HK32_SWD_MOD_MASK, HK32_SWD_MODER_AF,
    HK32_SWD_OTYPE_MASK, IWDG_BASE, IWDG_END, IWDG_KEY_RELOAD, IWDG_KEY_START, IWDG_KEY_UNLOCK,
    IWDG_KR, IwdgPrescaler, IwdgReload, LOADER_PROTECTED, OBR_OPTERR, OBR_RDPRT1, OBR_RDPRT2,
    OPT_KEY1, OPT_KEY2, OutputSpeed, OutputType, Pin, PinMode, PortConfig, Pull, RCC_BASE, RCC_END,
    RDP_UNLOCKED_HALFWORD, RegisterUpdate, ResetCause, STM32_SWCLK_PIN, STM32_SWDIO_PIN, SWCLK_PIN,
    SWD_AFRH_MASK, SWD_MOD_MASK, SWD_MODER_AF, SWD_OTYPE_MASK, SWDIO_PIN, SYSCFG_BASE, SYSCFG_END,
    SysTickReload, TIM1_BASE, USART1_BASE, is_swd_safe_1bit, is_swd_safe_2bit, is_swd_safe_afrh,
    is_swd_safe_afrl, is_valid_gpio_port, swd_1bit_mask, swd_2bit_mask, swd_afrh_mask,
    swd_afrl_mask,
};
