//! HK32F030MF4P6 memory map, option-byte, and peripheral register constants.
//!
//! ```text
//! HK32F030MF4P6 (ARM Cortex-M0, TSSOP-20: PD5 = SWDIO, PB5 = SWCLK)
//! +------------------------+---------------------------+--------------------+
//! | 0x0800_0000..0x0800_2000 | Main Flash: Loader (8 KiB) | Key at +0x1FE0  |
//! | 0x0800_2000..0x0800_3000 | Main Flash: Slot A (4 KiB) | App 0 + manifest|
//! | 0x0800_3000..0x0800_4000 | Main Flash: Slot B (4 KiB) | App 1 + manifest|
//! +------------------------+---------------------------+--------------------+
//! | 0x0C00_0000..0x0C00_01C0 | EEPROM (448 B)             | Forbidden       |
//! | 0x1FFF_E000..0x2000_0000 | System Memory (8 KiB)      | Bootloader ROM  |
//! | 0x1FFF_F800..0x1FFF_F818 | Option Bytes (OB0..OB5)    | Forbidden write |
//! +------------------------+---------------------------+--------------------+
//! | 0x2000_0000..0x2000_0800 | SRAM (2 KiB)               | MSP = 0x20000800|
//! +------------------------+---------------------------+--------------------+
//! | 0x4002_2000..0x4002_2400 | Flash Ctrl (OPTKEYR/CR/OBR/WRPR)             |
//! | 0x4800_0000..0x4800_0400 | GPIOA   | 0x4800_0400..0x4800_0800 | GPIOB   |
//! | 0x4800_0800..0x4800_0C00 | GPIOC   | 0x4800_0C00..0x4800_1000 | GPIOD   |
//! +------------------------+---------------------------+--------------------+
//! ```

#[cfg(test)]
use lcm_protocol::recovery::{BASE as APP_FLASH_BASE, slot_base};
use std::fmt;

pub use lcm_protocol::recovery::{FLASH_BASE, FLASH_SIZE, INITIAL_MSP, LOADER_SIZE};

#[allow(clippy::cast_possible_truncation)]
pub const FLASH_END: u32 = FLASH_BASE + FLASH_SIZE as u32;
#[cfg(test)]
pub const SLOT_A_BASE: u32 = APP_FLASH_BASE;
#[cfg(test)]
pub const SLOT_B_BASE: u32 = slot_base(1);

pub const SRAM_BASE: u32 = 0x2000_0000;
pub const SRAM_END: u32 = INITIAL_MSP;

pub const EEPROM_START: u32 = 0x0c00_0000;
pub const EEPROM_END: u32 = 0x0c00_01c0;
pub const SYSTEM_MEM_START: u32 = 0x1fff_e000;
pub const SYSTEM_MEM_END: u32 = 0x2000_0000;

pub const OPT_BYTES_BASE: u32 = 0x1fff_f800;
pub const OPT_BYTES_WORD_END: u32 = 0x1fff_f818;
pub const OPT_BYTES_END: u32 = 0x2000_0000;

pub const PERIPH_START: u32 = 0x4000_0000;

pub const FLASH_CTRL_BASE: u32 = 0x4002_2000;
pub const FLASH_CTRL_END: u32 = 0x4002_2400;
pub const FLASH_OPTKEYR: u32 = 0x4002_2008;
pub const FLASH_CR: u32 = 0x4002_2010;
pub const FLASH_OBR_ADDR: u32 = 0x4002_201c;
pub const FLASH_WRPR_ADDR: u32 = 0x4002_2020;

/// `OPTPG (1<<4) | OPTER (1<<5) | OPTWRE (1<<9) | OBL_LAUNCH (1<<13)`.
pub const FLASH_CR_FORBIDDEN_MASK: u32 = 0x2230;
pub const LOADER_PROTECTED: u32 = 0xffff_0000;
pub const OBR_OPTERR: u32 = 1 << 0;
pub const OBR_RDPRT1: u32 = 1 << 1;
pub const OBR_RDPRT2: u32 = 1 << 2;
pub const RDP_UNLOCKED_HALFWORD: u32 = 0x55aa;

pub const OPT_KEY1: u32 = 0x0819_2a3b;
pub const OPT_KEY2: u32 = 0x4c5d_6e7f;

pub const IWDG_BASE: u32 = 0x4000_3000;
pub const IWDG_END: u32 = 0x4000_3400;
pub const IWDG_KR: u32 = IWDG_BASE;
pub const IWDG_KEY_RELOAD: u32 = 0xaaaa;

pub const SYSCFG_BASE: u32 = 0x4001_0000;
pub const SYSCFG_END: u32 = 0x4001_0400;
pub const RCC_BASE: u32 = 0x4002_1000;
pub const RCC_END: u32 = 0x4002_1400;

pub const GPIO_BASE: u32 = 0x4800_0000;
pub const GPIO_END: u32 = 0x4800_1800;
pub const GPIOA_BASE: u32 = 0x4800_0000;
pub const GPIOB_BASE: u32 = 0x4800_0400;
pub const GPIOC_BASE: u32 = 0x4800_0800;
pub const GPIOD_BASE: u32 = 0x4800_0c00;

pub const GPIO_MODER: u32 = 0x00;
pub const GPIO_OTYPER: u32 = 0x04;
pub const GPIO_OSPEEDR: u32 = 0x08;
pub const GPIO_PUPDR: u32 = 0x0c;
pub const GPIO_ODR: u32 = 0x14;
pub const GPIO_BSRR: u32 = 0x18;
pub const GPIO_LCKR: u32 = 0x1c;
pub const GPIO_AFRL: u32 = 0x20;
pub const GPIO_AFRH: u32 = 0x24;
pub const GPIO_BRR: u32 = 0x28;

/// `PB5` (SWCLK) and `PD5` (SWDIO) on HK32F030MF4P6 TSSOP-20: bits `11:10` in
/// `MODER`/`OSPEEDR`/`PUPDR`, bit 5 in `OTYPER`, bits `23:20` in `AFRL`.
pub const HK32_SWD_MOD_MASK: u32 = 0x0000_0c00;
pub const HK32_SWD_MODER_AF: u32 = 0x0000_0800;
pub const HK32_SWD_OTYPE_MASK: u32 = 1 << 5;
pub const HK32_SWD_AFRL_MASK: u32 = 0x00f0_0000;

/// `PA13` (bits 26..=27) and `PA14` (bits 28..=29) in `MODER`/`OSPEEDR`/`PUPDR`.
pub const SWD_MOD_MASK: u32 = 0x3c00_0000;
/// `PA13`/`PA14` AF mode (`0b10` each) in `GPIOA_MODER`.
pub const SWD_MODER_AF: u32 = 0x2800_0000;
/// `PA13` (bit 13) and `PA14` (bit 14) in `OTYPER`.
pub const SWD_OTYPE_MASK: u32 = 0x6000;
/// `PA13`/`PA14` (bits 27:20) in `GPIOA_AFRH`.
pub const SWD_AFRH_MASK: u32 = 0x0ff0_0000;

/// Half-open interval overlap check for `u32` address ranges.
#[inline]
pub const fn overlaps_u32(a_start: u32, a_end: u32, b_start: u32, b_end: u32) -> bool {
    a_start < b_end && a_end > b_start
}

/// Half-open interval overlap check for `u64` address ranges.
#[inline]
pub const fn overlaps_u64(a_start: u64, a_end: u64, b_start: u64, b_end: u64) -> bool {
    a_start < b_end && a_end > b_start
}

/// Coarse region classification for `HK32F030MF4P6` address ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemoryArea {
    /// Ordinary 16 KiB main flash (`0x0800_0000..0x0800_4000`).
    MainFlash,
    /// Option Bytes (`0x1FFF_F800..0x1FFF_F818`). Checked before `SystemMemory`.
    OptionBytes,
    /// Factory bootloader ROM (`0x1FFF_E000..0x2000_0000`, excluding Option Bytes).
    SystemMemory,
    /// On-chip EEPROM (`0x0C00_0000..0x0C00_01C0`).
    Eeprom,
    /// Memory-mapped peripheral register space (`>= 0x4000_0000`).
    Peripherals,
    /// Any other address range outside ordinary main flash (including SRAM).
    OutsideFlash,
}

impl MemoryArea {
    /// Plain-English description with address bounds for diagnostics.
    #[must_use]
    pub const fn description(self) -> &'static str {
        match self {
            Self::MainFlash => "HK32 main flash (0x08000000..0x08004000)",
            Self::OptionBytes => "HK32 Option Bytes (0x1ffff800..0x1ffff818)",
            Self::SystemMemory => "System Memory (0x1fffe000..0x20000000)",
            Self::Eeprom => "EEPROM (0x0c000000..0x0c0001c0)",
            Self::Peripherals => "peripheral space (>= 0x40000000)",
            Self::OutsideFlash => "outside HK32 main flash (0x08000000..0x08004000)",
        }
    }
}

impl fmt::Display for MemoryArea {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.description())
    }
}

/// Classify a half-open `start..end` address range against the `HK32F030MF4P6` memory map.
#[must_use]
pub const fn classify_range(start: u64, end: u64) -> MemoryArea {
    if overlaps_u64(start, end, OPT_BYTES_BASE as u64, OPT_BYTES_WORD_END as u64) {
        return MemoryArea::OptionBytes;
    }
    if overlaps_u64(start, end, SYSTEM_MEM_START as u64, SYSTEM_MEM_END as u64) {
        return MemoryArea::SystemMemory;
    }
    if overlaps_u64(start, end, EEPROM_START as u64, EEPROM_END as u64) {
        return MemoryArea::Eeprom;
    }
    if end > PERIPH_START as u64 {
        return MemoryArea::Peripherals;
    }
    if start >= FLASH_BASE as u64 && end <= FLASH_END as u64 {
        return MemoryArea::MainFlash;
    }
    MemoryArea::OutsideFlash
}
