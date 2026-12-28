//! HK32F030MF4P6 peripheral base addresses, register offsets, bitmasks, and
//! validated configuration types (HKMicroChip DFP 1.0.17).

#![forbid(unsafe_code)]

mod flash_regs;
mod gpio;
mod periph;
mod rcc_regs;

#[cfg(test)]
mod tests;

pub use flash_regs::{
    FLASH_CR, FLASH_CR_FORBIDDEN_MASK, FLASH_CTRL_BASE, FLASH_CTRL_END, FLASH_OBR_ADDR,
    FLASH_OPTKEYR, FLASH_WRPR_ADDR, FlashCrOptionBits, LOADER_PROTECTED, OBR_OPTERR, OBR_RDPRT1,
    OBR_RDPRT2, OPT_KEY1, OPT_KEY2, RDP_UNLOCKED_HALFWORD, flash,
};
pub use gpio::{
    AlternateFunction, GPIO_AFRH, GPIO_AFRL, GPIO_BASE, GPIO_BRR, GPIO_BSRR, GPIO_END, GPIO_IDR,
    GPIO_LCKR, GPIO_LCKR_ALL_PINS, GPIO_LCKR_LOCK_KEY, GPIO_MODER, GPIO_ODR, GPIO_OSPEEDR,
    GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE, GpioAddress, GpioPin,
    GpioPort, GpioRegister, HK32_SWD_AFRL_MASK, HK32_SWD_MOD_MASK, HK32_SWD_MODER_AF,
    HK32_SWD_OTYPE_MASK, OutputSpeed, OutputType, Pin, PinMode, PortConfig, Pull, RegisterUpdate,
    STM32_SWCLK_PIN, STM32_SWDIO_PIN, SWCLK_PIN, SWD_AFRH_MASK, SWD_MOD_MASK, SWD_MODER_AF,
    SWD_OTYPE_MASK, SWDIO_PIN, is_swd_safe_1bit, is_swd_safe_2bit, is_swd_safe_afrh,
    is_swd_safe_afrl, is_swd_safe_bsrr, is_valid_gpio_port, swd_1bit_mask, swd_2bit_mask,
    swd_afrh_mask, swd_afrl_mask,
};
pub use periph::{
    BaudDivider, IWDG_BASE, IWDG_END, IWDG_KEY_RELOAD, IWDG_KEY_START, IWDG_KEY_UNLOCK, IWDG_KR,
    IWDG_SR_ADDR, IwdgPrescaler, IwdgReload, SysTickReload, TIM1_BASE, USART1_BASE, iwdg, tim1,
    usart1,
};
pub use rcc_regs::{
    AhbClocks, Apb2Clocks, IOMUX_BASE, IOMUX_END, RCC_BASE, RCC_END, ResetCause, SYSCFG_BASE,
    SYSCFG_END, rcc,
};
