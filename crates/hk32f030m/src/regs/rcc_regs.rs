//! HK32F030M Reset and Clock Control (`RCC`), `SYSCFG`, and `IOMUX` definitions.

use bitflags::bitflags;

/// Base address of System Configuration controller (`SYSCFG`, `0x4001_0000`).
pub const SYSCFG_BASE: u32 = 0x4001_0000;
/// Exclusive end of `SYSCFG` (`0x4001_0400`).
pub const SYSCFG_END: u32 = 0x4001_0400;

/// Base address of the pin-mux controller (`IOMUX`, containing `PKG_PIN_SEL` /
/// `PIN_FUNC_SEL` for `PB5`/`PD5`, `0x4001_7C00`).
pub const IOMUX_BASE: u32 = 0x4001_7c00;
/// Exclusive end of `IOMUX` (`0x4001_8000`).
pub const IOMUX_END: u32 = 0x4001_8000;

/// Base address of Reset and Clock Control (`RCC`, `0x4002_1000`).
pub const RCC_BASE: u32 = 0x4002_1000;
/// Exclusive end of `RCC`.
pub const RCC_END: u32 = 0x4002_1400;

/// Reset and Clock Control (`RCC`) register offsets and flags.
pub mod rcc {
    /// `RCC_CR` offset (`+0x00`): HSI control and trim.
    pub const CR: u32 = 0x00;
    /// `RCC_CFGR` offset (`+0x04`): system clock mux and bus prescalers.
    pub const CFGR: u32 = 0x04;
    /// `RCC_AHBENR` offset (`+0x14`): AHB peripheral clocks (`GPIOA..D`).
    pub const AHBENR: u32 = 0x14;
    /// `RCC_APB2ENR` offset (`+0x18`): APB2 peripheral clocks (`ADC1`, `TIM1`, `USART1`).
    pub const APB2ENR: u32 = 0x18;
    /// `RCC_CSR` offset (`+0x24`): reset cause flags and clear bit.
    pub const CSR: u32 = 0x24;
    /// `RCC_CFGR3` offset (`+0x30`): `USART1` clock source.
    pub const CFGR3: u32 = 0x30;
    /// HK32-specific `RCC_CFGR4`/flash interface divider register (`+0xE8`).
    pub const FLASH_CLK_DIV: u32 = 0xe8;

    /// `RCC_CR.HSION` (bit 0): internal 32 MHz oscillator enable.
    pub const CR_HSION: u32 = 1 << 0;
    /// `RCC_CR.HSIRDY` (bit 1).
    pub const CR_HSIRDY: u32 = 1 << 1;
    /// `RCC_CR.HSITRIM` bit shift (`bits 13:3`).
    pub const CR_HSITRIM_SHIFT: u32 = 3;
    /// Unshifted 11-bit `RCC_CR.HSITRIM` value mask (`0x7FF`).
    pub const CR_HSITRIM_VALUE_MASK: u32 = 0x7ff;
    /// Shifted `RCC_CR.HSITRIM` field mask (`0x3FF8`, bits `13:3`).
    pub const CR_HSITRIM_MASK: u32 = CR_HSITRIM_VALUE_MASK << CR_HSITRIM_SHIFT;
    /// `RCC_CFGR` mask for `SW[1:0] | HPRE[3:0] | PPRE[2:0]` (`0x7F3`).
    /// Clearing selects HSI with `/1` AHB and APB prescalers.
    pub const CFGR_HSI_PRESCALER_MASK: u32 = 0b11 | (0b1111 << 4) | (0b111 << 8);
    /// `RCC_CFGR.SWS` system clock switch status field mask (`bits 3:2`).
    pub const CFGR_SWS_MASK: u32 = 0b11 << 2;
    /// `RCC_CFGR.SWS` value indicating HSI is the active system clock (`0b00`).
    pub const CFGR_SWS_HSI: u32 = 0b00 << 2;
    /// `RCC_CFGR3.USART1SW` field mask (`bits 1:0`); clearing selects `PCLK`.
    pub const CFGR3_USART1SW_MASK: u32 = 0b11;
    /// Bit shift for the HK32 flash interface clock divider in `FLASH_CLK_DIV`.
    pub const FLASH_CLK_DIV_SHIFT: u32 = 11;
    /// Field mask for the HK32 flash interface clock divider (`bits 14:11`, `0x7800`).
    pub const FLASH_CLK_DIV_MASK: u32 = 0b1111 << FLASH_CLK_DIV_SHIFT;
    /// HK32 flash interface clock divider `/8` (matches vendor `SystemInit`).
    pub const FLASH_CLK_DIV_8: u32 = 7 << FLASH_CLK_DIV_SHIFT;
    /// `RCC_CSR.RMVF` (bit 24): write 1 to clear reset flags.
    pub const CSR_RMVF: u32 = 1 << 24;
    /// `RCC_CSR.SFTRSTF` (bit 28): software reset flag.
    pub const CSR_SFTRSTF: u32 = 1 << 28;
    /// `RCC_CSR.IWDGRSTF` (bit 29): independent watchdog reset flag.
    pub const CSR_IWDGRSTF: u32 = 1 << 29;
    /// `RCC_CSR.WWDGRSTF` (bit 30): window watchdog reset flag.
    pub const CSR_WWDGRSTF: u32 = 1 << 30;
    /// `RCC_CSR.LPWRRSTF` (bit 31): low-power management reset flag.
    pub const CSR_LPWRRSTF: u32 = 1 << 31;

    /// `RCC_AHBENR` mask enabling `GPIOA | GPIOB | GPIOC | GPIOD` clocks.
    pub const AHBENR_GPIOA_TO_D: u32 = (1 << 17) | (1 << 18) | (1 << 19) | (1 << 20);
    /// `RCC_APB2ENR.ADCEN` (bit 9).
    pub const APB2ENR_ADC1: u32 = 1 << 9;
    /// `RCC_APB2ENR.TIM1EN` (bit 11).
    pub const APB2ENR_TIM1: u32 = 1 << 11;
    /// `RCC_APB2ENR.USART1EN` (bit 14).
    pub const APB2ENR_USART1: u32 = 1 << 14;

    /// Return `true` when the factory HSI trim word (`0x1FFF_F820`) has a
    /// non-zero 11-bit `HSITRIM` value (`CR_HSITRIM_VALUE_MASK = 0x7FF`) and no
    /// overlapping set bits between its low and high halfwords
    /// (`(trim & CR_HSITRIM_VALUE_MASK) != 0 && (trim & (trim >> 16)) == 0`).
    ///
    /// Rejects blank `0x0000_0000` words and words whose active `bits 10:0` are
    /// zero (such as `0x07FF_F800`) so callers never wipe the reset default
    /// `HSITRIM` bits to zero. Note: this checks non-overlapping halfwords only
    /// rather than exact bitwise complement
    /// (`(trim ^ (trim >> 16)) & 0xffff == 0xffff`).
    #[must_use]
    pub const fn has_non_overlapping_hsi_trim(trim: u32) -> bool {
        (trim & CR_HSITRIM_VALUE_MASK) != 0 && (trim & (trim >> 16)) == 0
    }
}

bitflags! {
    /// Typed AHB peripheral clock enable mask for `RCC_AHBENR`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct AhbClocks: u32 {
        /// `GPIOA` clock gate (`IOPAEN`, bit 17).
        const GPIOA = 1 << 17;
        /// `GPIOB` clock gate (`IOPBEN`, bit 18).
        const GPIOB = 1 << 18;
        /// `GPIOC` clock gate (`IOPCEN`, bit 19).
        const GPIOC = 1 << 19;
        /// `GPIOD` clock gate (`IOPDEN`, bit 20).
        const GPIOD = 1 << 20;
        /// All four GPIO ports (`GPIOA..=GPIOD`).
        const GPIOA_TO_D = rcc::AHBENR_GPIOA_TO_D;
    }
}

bitflags! {
    /// Typed APB2 peripheral clock enable mask for `RCC_APB2ENR`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Apb2Clocks: u32 {
        /// `ADC1` clock gate (`ADCEN`, bit 9).
        const ADC1 = rcc::APB2ENR_ADC1;
        /// `TIM1` clock gate (`TIM1EN`, bit 11).
        const TIM1 = rcc::APB2ENR_TIM1;
        /// `USART1` clock gate (`USART1EN`, bit 14).
        const USART1 = rcc::APB2ENR_USART1;
    }
}

/// Reset cause decoded from `RCC_CSR` before clearing reset flags (`RMVF`).
///
/// Encoding the cause as an enum prevents impossible combinations such as an
/// independent watchdog reset that is not also a warm reset, while preserving
/// window-watchdog (`WWDGRSTF`) and low-power (`LPWRRSTF`) reset flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetCause {
    /// Cold power-on, external pin, or unflagged reset.
    Cold,
    /// Software reset (`RCC_CSR.SFTRSTF`).
    Software,
    /// Independent watchdog reset (`RCC_CSR.IWDGRSTF`).
    Watchdog,
    /// Window watchdog reset (`RCC_CSR.WWDGRSTF`).
    WindowWatchdog,
    /// Low-power management reset (`RCC_CSR.LPWRRSTF`).
    LowPower,
}

impl ResetCause {
    /// Decode `RCC_CSR` reset flags (precedence: `IWDG`, `WWDG`, `SFT`, `LPWR`).
    #[must_use]
    pub const fn from_csr(csr: u32) -> Self {
        if csr & rcc::CSR_IWDGRSTF != 0 {
            Self::Watchdog
        } else if csr & rcc::CSR_WWDGRSTF != 0 {
            Self::WindowWatchdog
        } else if csr & rcc::CSR_SFTRSTF != 0 {
            Self::Software
        } else if csr & rcc::CSR_LPWRRSTF != 0 {
            Self::LowPower
        } else {
            Self::Cold
        }
    }

    /// Return `true` if the previous reset was triggered by `IWDG`.
    #[must_use]
    pub const fn is_watchdog(self) -> bool {
        match self {
            Self::Watchdog => true,
            Self::Cold | Self::Software | Self::WindowWatchdog | Self::LowPower => false,
        }
    }

    /// Return `true` for loader warm resets (`Software` or `IWDG` `Watchdog`).
    #[must_use]
    pub const fn is_warm(self) -> bool {
        match self {
            Self::Software | Self::Watchdog => true,
            Self::Cold | Self::WindowWatchdog | Self::LowPower => false,
        }
    }
}
