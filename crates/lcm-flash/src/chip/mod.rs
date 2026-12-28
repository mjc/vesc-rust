//! HK32F030MF4P6 memory map, option-byte definitions, and typed peripheral
//! helpers.
//!
//! Chip-wide memory map and register definitions live in the shared `no_std`
//! [`hk32f030m`] platform crate; this module adds board-level pin constants
//! (`CHARGER_ENABLE_PIN`) and host option-byte/write-protection decoders.

pub mod protection;

pub use hk32f030m::{
    EEPROM_END, EEPROM_START, FLASH_BASE, FLASH_CR, FLASH_CR_FORBIDDEN_MASK, FLASH_CTRL_BASE,
    FLASH_CTRL_END, FLASH_END, FLASH_OBR_ADDR, FLASH_OPTKEYR, FLASH_SIZE, FLASH_WRPR_ADDR,
    FlashCrOptionBits, GPIO_AFRH, GPIO_AFRL, GPIO_BASE, GPIO_BRR, GPIO_BSRR, GPIO_END, GPIO_LCKR,
    GPIO_MODER, GPIO_ODR, GPIO_OSPEEDR, GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE, GPIOB_BASE,
    GPIOC_BASE, GPIOD_BASE, GpioAddress, GpioPin, GpioPort, GpioRegister, HK32_SWD_AFRL_MASK,
    HK32_SWD_MOD_MASK, HK32_SWD_MODER_AF, HK32_SWD_OTYPE_MASK, INITIAL_MSP, IWDG_BASE, IWDG_END,
    IWDG_KEY_RELOAD, IWDG_KR, LOADER_PROTECTED, MemoryArea, OBR_OPTERR, OBR_RDPRT1, OBR_RDPRT2,
    OPT_BYTES_BASE, OPT_BYTES_END, OPT_BYTES_WORD_END, OPT_KEY1, OPT_KEY2, PERIPH_START, RCC_BASE,
    RCC_END, RDP_UNLOCKED_HALFWORD, SRAM_BASE, SRAM_END, STM32_SWCLK_PIN, STM32_SWDIO_PIN,
    SWCLK_PIN, SWD_AFRH_MASK, SWD_MOD_MASK, SWD_MODER_AF, SWD_OTYPE_MASK, SWDIO_PIN, SYSCFG_BASE,
    SYSCFG_END, SYSTEM_MEM_END, SYSTEM_MEM_START, VECTORS_LEN, classify_range, overlaps_u32,
    overlaps_u64,
};
pub use lcm_protocol::recovery::LOADER_SIZE;
#[cfg(test)]
pub use lcm_protocol::recovery::SLOTS_BASE as SLOT_A_BASE;
pub use protection::{OptionBytes, WriteProtection};

/// Base address of dual-slot application slot B (`0x0800_3000`).
#[cfg(test)]
pub const SLOT_B_BASE: u32 = lcm_protocol::recovery::slot_base(1);

/// `PC5` drives the battery charge MOSFET on the `PintV` / `ADV2` LCM board.
pub const CHARGER_ENABLE_PIN: GpioPin = GpioPin::new(5);

#[cfg(test)]
mod tests;
