//! HK32F030MF4P6 memory map, option-byte definitions, and typed peripheral
//! helpers.
//!
//! If you are new to microcontrollers, the key idea is **memory-mapped I/O
//! (MMIO)**: hardware peripherals (flash controller, GPIO pins, watchdog timer)
//! appear as ordinary memory addresses. Writing a 32-bit word to `0x4800_0400`
//! does not store data in RAM — it changes how physical pins on Port B behave.
//!
//! ```text
//! HK32F030MF4P6 (ARM Cortex-M0, TSSOP-20: PD5 = SWDIO, PB5 = SWCLK)
//! +--------------------------+-----------------------------+------------------+
//! | 0x0800_0000..0x0800_2000 | Main Flash: Loader (8 KiB)  | Key at +0x1FE0   |
//! | 0x0800_2000..0x0800_3000 | Main Flash: Slot A (4 KiB)  | App 0 + manifest |
//! | 0x0800_3000..0x0800_4000 | Main Flash: Slot B (4 KiB)  | App 1 + manifest |
//! +--------------------------+-----------------------------+------------------+
//! | 0x0C00_0000..0x0C00_01C0 | EEPROM (448 B)              | Forbidden        |
//! | 0x1FFF_E000..0x2000_0000 | System Memory (8 KiB)       | Bootloader ROM   |
//! | 0x1FFF_F800..0x1FFF_F818 | Option Bytes (OB0..OB5)     | Forbidden write  |
//! +--------------------------+-----------------------------+------------------+
//! | 0x2000_0000..0x2000_0800 | SRAM (2 KiB)                | MSP = 0x20000800 |
//! +--------------------------+-----------------------------+------------------+
//! | 0x4002_2000..0x4002_2400 | Flash Ctrl (OPTKEYR/CR/OBR/WRPR)               |
//! | 0x4800_0000..0x4800_0400 | GPIOA   | 0x4800_0400..0x4800_0800 | GPIOB     |
//! | 0x4800_0800..0x4800_0C00 | GPIOC   | 0x4800_0C00..0x4800_1000 | GPIOD     |
//! +--------------------------+-----------------------------+------------------+
//! ```

pub mod protection;

use bitflags::bitflags;
#[cfg(test)]
use lcm_protocol::recovery::{SLOTS_BASE as APP_FLASH_BASE, slot_base};
use std::fmt;

pub use lcm_protocol::recovery::{FLASH_BASE, FLASH_SIZE, INITIAL_MSP, LOADER_SIZE, VECTORS_LEN};
pub use protection::{OptionBytes, WriteProtection};

/// Exclusive end address of the 16 KiB main flash (`0x0800_4000`).
#[allow(clippy::cast_possible_truncation)]
pub const FLASH_END: u32 = FLASH_BASE + FLASH_SIZE as u32;
/// Base address of dual-slot application slot A (`0x0800_2000`).
#[cfg(test)]
pub const SLOT_A_BASE: u32 = APP_FLASH_BASE;
/// Base address of dual-slot application slot B (`0x0800_3000`).
#[cfg(test)]
pub const SLOT_B_BASE: u32 = slot_base(1);

/// Start of on-chip 2 KiB SRAM (`0x2000_0000`).
pub const SRAM_BASE: u32 = 0x2000_0000;
/// Exclusive end of on-chip SRAM and default initial stack pointer (`0x2000_0800`).
pub const SRAM_END: u32 = INITIAL_MSP;

/// Start of on-chip EEPROM (`0x0C00_0000`).
pub const EEPROM_START: u32 = 0x0c00_0000;
/// Exclusive end of on-chip EEPROM (`0x0C00_01C0`).
pub const EEPROM_END: u32 = 0x0c00_01c0;
/// Start of factory bootloader ROM (`0x1FFF_E000`).
pub const SYSTEM_MEM_START: u32 = 0x1fff_e000;
/// Exclusive end of System Memory (`0x2000_0000`).
pub const SYSTEM_MEM_END: u32 = 0x2000_0000;

/// Start of the HK32 Option Bytes block (`0x1FFF_F800`).
///
/// Option Bytes store chip-wide non-volatile settings including readout
/// protection (`RDP`). Writing `RDP2` (`0x33CC`) permanently disables SWD
/// debugging and cannot be undone.
pub const OPT_BYTES_BASE: u32 = 0x1fff_f800;
/// Exclusive end of the 6 Option Byte words (`OB0..=OB5`).
///
/// Factory calibration data (such as HSI clock trim at `0x1FFF_F820`) lives
/// immediately after this address, so standalone firmware is allowed to read
/// constants past `OPT_BYTES_WORD_END`.
pub const OPT_BYTES_WORD_END: u32 = 0x1fff_f818;
/// Exclusive end of the Option Bytes region rejected for writes (`0x2000_0000`).
pub const OPT_BYTES_END: u32 = 0x2000_0000;

/// Start of memory-mapped peripheral register space (`0x4000_0000`).
pub const PERIPH_START: u32 = 0x4000_0000;

/// Base address of the Flash controller (`0x4002_2000`).
pub const FLASH_CTRL_BASE: u32 = 0x4002_2000;
/// Exclusive end of the Flash controller register block (`0x4002_2400`).
pub const FLASH_CTRL_END: u32 = 0x4002_2400;
/// Flash Option Byte unlock key register (`FLASH_OPTKEYR`, `0x4002_2008`).
pub const FLASH_OPTKEYR: u32 = 0x4002_2008;
/// Flash control register (`FLASH_CR`, `0x4002_2010`).
pub const FLASH_CR: u32 = 0x4002_2010;
/// Flash Option Byte status register (`FLASH_OBR`, `0x4002_201C`).
pub const FLASH_OBR_ADDR: u32 = 0x4002_201c;
/// Flash write-protection status register (`FLASH_WRPR`, `0x4002_2020`).
pub const FLASH_WRPR_ADDR: u32 = 0x4002_2020;

bitflags! {
    /// Option-byte control bits inside `FLASH_CR` (`0x4002_2010`).
    ///
    /// Setting any of these bits starts or enables Option Byte modification,
    /// which can permanently lock the chip if misconfigured.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct FlashCrOptionBits: u32 {
        /// Option byte programming enable (`OPTPG`, bit 4).
        const OPTPG = 1 << 4;
        /// Option byte erase enable (`OPTER`, bit 5).
        const OPTER = 1 << 5;
        /// Option byte write unlock flag (`OPTWRE`, bit 9).
        const OPTWRE = 1 << 9;
        /// Reload Option Bytes from flash and reset the chip (`OBL_LAUNCH`, bit 13).
        const OBL_LAUNCH = 1 << 13;
    }
}

/// Bitmask of all forbidden Option Byte control bits in `FLASH_CR` (`0x2230`).
pub const FLASH_CR_FORBIDDEN_MASK: u32 = FlashCrOptionBits::all().bits();
/// Expected `FLASH_WRPR` value when only the 8 KiB loader is write-protected.
pub const LOADER_PROTECTED: u32 = 0xffff_0000;
/// `FLASH_OBR.OPTERR`: set when Option Bytes fail complement verification on boot.
pub const OBR_OPTERR: u32 = 1 << 0;
/// `FLASH_OBR.RDPRT1`: readout protection level 1 (reversible via mass erase).
pub const OBR_RDPRT1: u32 = 1 << 1;
/// `FLASH_OBR.RDPRT2`: readout protection level 2 (permanent chip lockout).
pub const OBR_RDPRT2: u32 = 1 << 2;
/// Unlocked `RDP` / `nRDP` halfword in `OB0` (`RDP0`: `0xAA` with complement `0x55`).
pub const RDP_UNLOCKED_HALFWORD: u32 = 0x55aa;

/// First magic word required to unlock Option Byte writes via `FLASH_OPTKEYR`.
pub const OPT_KEY1: u32 = 0x0819_2a3b;
/// Second magic word required to unlock Option Byte writes via `FLASH_OPTKEYR`.
pub const OPT_KEY2: u32 = 0x4c5d_6e7f;

/// Base address of the Independent Watchdog (`IWDG`, `0x4000_3000`).
pub const IWDG_BASE: u32 = 0x4000_3000;
/// Exclusive end of the `IWDG` register block (`0x4000_3400`).
pub const IWDG_END: u32 = 0x4000_3400;
/// Watchdog key register (`IWDG_KR`, `0x4000_3000`).
pub const IWDG_KR: u32 = IWDG_BASE;
/// Magic value written to `IWDG_KR` to reload ("pet") the watchdog counter.
///
/// Dual-slot apps may write only this value to `IWDG_KR` to keep the chip from
/// resetting; unlocking (`0x5555`) or reconfiguring `IWDG` is rejected.
pub const IWDG_KEY_RELOAD: u32 = 0xaaaa;

/// Base address of System Configuration / pin-mux controller (`SYSCFG`/`IOMUX`).
pub const SYSCFG_BASE: u32 = 0x4001_0000;
/// Exclusive end of `SYSCFG`/`IOMUX`.
pub const SYSCFG_END: u32 = 0x4001_0400;
/// Base address of Reset and Clock Control (`RCC`, `0x4002_1000`).
pub const RCC_BASE: u32 = 0x4002_1000;
/// Exclusive end of `RCC`.
pub const RCC_END: u32 = 0x4002_1400;

/// Start of all GPIO port register blocks (`0x4800_0000`).
pub const GPIO_BASE: u32 = 0x4800_0000;
/// Exclusive end of all GPIO port slots, including reserved ports (`0x4800_1800`).
pub const GPIO_END: u32 = 0x4800_1800;
/// Size of one GPIO port register block (1 KiB).
const GPIO_PORT_STRIDE: u32 = 0x400;
/// Base address of `GPIOA`.
pub const GPIOA_BASE: u32 = GPIO_BASE;
/// Base address of `GPIOB`.
pub const GPIOB_BASE: u32 = GPIO_BASE + GPIO_PORT_STRIDE;
/// Base address of `GPIOC`.
pub const GPIOC_BASE: u32 = GPIO_BASE + 2 * GPIO_PORT_STRIDE;
/// Base address of `GPIOD`.
pub const GPIOD_BASE: u32 = GPIO_BASE + 3 * GPIO_PORT_STRIDE;

/// `GPIOx_MODER` offset (`+0x00`): pin direction / mode (2 bits per pin).
pub const GPIO_MODER: u32 = 0x00;
/// `GPIOx_OTYPER` offset (`+0x04`): push-pull vs open-drain (1 bit per pin).
pub const GPIO_OTYPER: u32 = 0x04;
/// `GPIOx_OSPEEDR` offset (`+0x08`): output slew speed (2 bits per pin).
pub const GPIO_OSPEEDR: u32 = 0x08;
/// `GPIOx_PUPDR` offset (`+0x0C`): internal pull-up / pull-down (2 bits per pin).
pub const GPIO_PUPDR: u32 = 0x0c;
/// `GPIOx_ODR` offset (`+0x14`): full 16-pin output data register.
pub const GPIO_ODR: u32 = 0x14;
/// `GPIOx_BSRR` offset (`+0x18`): atomic per-pin set (bits `0..=15`) and reset (bits `16..=31`).
pub const GPIO_BSRR: u32 = 0x18;
/// `GPIOx_LCKR` offset (`+0x1C`): locks pin configuration until reset.
pub const GPIO_LCKR: u32 = 0x1c;
/// `GPIOx_AFRL` offset (`+0x20`): alternate-function mux for pins `0..=7` (4 bits per pin).
pub const GPIO_AFRL: u32 = 0x20;
/// `GPIOx_AFRH` offset (`+0x24`): alternate-function mux for pins `8..=15` (4 bits per pin).
pub const GPIO_AFRH: u32 = 0x24;
/// `GPIOx_BRR` offset (`+0x28`): atomic per-pin output reset (bits `0..=15`).
pub const GPIO_BRR: u32 = 0x28;

/// A single pin index (`0..=15`) within one GPIO port (`GPIOA`..=`GPIOD`).
///
/// STM32/HK32 GPIO registers pack fields for all 16 pins into 32-bit words:
/// - `MODER`, `OSPEEDR`, `PUPDR`: 2 bits per pin (`pin * 2`)
/// - `OTYPER`, `ODR`, `BSRR` set, `BRR`: 1 bit per pin (`pin`)
/// - `AFRL` (pins `0..=7`) / `AFRH` (pins `8..=15`): 4 bits per pin (`(pin % 8) * 4`)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpioPin(u8);

impl GpioPin {
    /// Construct a validated GPIO pin number (`0..=15`).
    ///
    /// # Panics
    ///
    /// Panics if `index >= 16`.
    #[must_use]
    pub const fn new(index: u8) -> Self {
        assert!(index < 16, "GPIO pin index must be in 0..=15");
        Self(index)
    }

    /// Single-bit mask for `OTYPER`, `ODR`, `BSRR` set, and `BRR`.
    #[must_use]
    pub const fn bit(self) -> u32 {
        1 << self.0
    }

    /// Two-bit field mask for `MODER`, `OSPEEDR`, and `PUPDR`.
    #[must_use]
    pub const fn mode_mask(self) -> u32 {
        0b11 << (self.0 * 2)
    }

    /// Alternate-function mode value (`0b10`) positioned for `MODER`.
    #[must_use]
    pub const fn mode_alternate_function(self) -> u32 {
        0b10 << (self.0 * 2)
    }

    /// Four-bit field mask positioned inside `AFRL` (pins `0..=7`) or `AFRH` (pins `8..=15`).
    #[must_use]
    pub const fn afr_mask(self) -> u32 {
        0b1111 << ((self.0 % 8) * 4)
    }
}

/// GPIO port identifier on `HK32F030MF4P6`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpioPort {
    /// Port A (`0x4800_0000..0x4800_0400`).
    A,
    /// Port B (`0x4800_0400..0x4800_0800`).
    B,
    /// Port C (`0x4800_0800..0x4800_0C00`).
    C,
    /// Port D (`0x4800_0C00..0x4800_1000`).
    D,
}

impl GpioPort {
    /// Decode a GPIO port from any address inside `GPIO_BASE..GPIO_END`.
    ///
    /// Returns `None` for reserved port slots (`0x4800_1000..0x4800_1800`).
    #[must_use]
    pub const fn from_addr(addr: u32) -> Option<Self> {
        match addr & !(GPIO_PORT_STRIDE - 1) {
            GPIOA_BASE => Some(Self::A),
            GPIOB_BASE => Some(Self::B),
            GPIOC_BASE => Some(Self::C),
            GPIOD_BASE => Some(Self::D),
            _ => None,
        }
    }
}

/// Named register offset within a 1 KiB GPIO port block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpioRegister {
    /// Mode register (`+0x00`): input, output, alternate function, or analog.
    Moder,
    /// Output type register (`+0x04`): push-pull vs open-drain.
    Otyper,
    /// Output speed register (`+0x08`): drive strength / slew rate.
    Ospeedr,
    /// Pull-up/pull-down register (`+0x0C`): internal resistor selection.
    Pupdr,
    /// Output data register (`+0x14`): overwrites all 16 pin outputs at once.
    Odr,
    /// Bit set/reset register (`+0x18`): atomic per-pin set or reset.
    Bsrr,
    /// Configuration lock register (`+0x1C`): freezes pin setup until reset.
    Lckr,
    /// Alternate-function low register (`+0x20`): mux selector for pins `0..=7`.
    AfrL,
    /// Alternate-function high register (`+0x24`): mux selector for pins `8..=15`.
    AfrH,
    /// Bit reset register (`+0x28`): atomic per-pin output reset.
    Brr,
}

impl GpioRegister {
    /// Decode a register offset inside a 1 KiB GPIO port block.
    #[must_use]
    pub const fn from_offset(offset: u32) -> Option<Self> {
        match offset {
            GPIO_MODER => Some(Self::Moder),
            GPIO_OTYPER => Some(Self::Otyper),
            GPIO_OSPEEDR => Some(Self::Ospeedr),
            GPIO_PUPDR => Some(Self::Pupdr),
            GPIO_ODR => Some(Self::Odr),
            GPIO_BSRR => Some(Self::Bsrr),
            GPIO_LCKR => Some(Self::Lckr),
            GPIO_AFRL => Some(Self::AfrL),
            GPIO_AFRH => Some(Self::AfrH),
            GPIO_BRR => Some(Self::Brr),
            _ => None,
        }
    }

    /// Human-readable register name for diagnostics.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Moder => "MODER",
            Self::Otyper => "OTYPER",
            Self::Ospeedr => "OSPEEDR",
            Self::Pupdr => "PUPDR",
            Self::Odr => "ODR",
            Self::Bsrr => "BSRR",
            Self::Lckr => "LCKR",
            Self::AfrL => "AFRL",
            Self::AfrH => "AFRH",
            Self::Brr => "BRR",
        }
    }

    /// Whether writing this register changes pin electrical configuration or
    /// muxing (forbidden in dual-slot apps).
    #[must_use]
    pub const fn is_configuration(self) -> bool {
        match self {
            Self::Moder
            | Self::Otyper
            | Self::Ospeedr
            | Self::Pupdr
            | Self::Lckr
            | Self::AfrL
            | Self::AfrH => true,
            Self::Odr | Self::Bsrr | Self::Brr => false,
        }
    }
}

impl fmt::Display for GpioRegister {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Decoded address inside the GPIO peripheral block (`0x4800_0000..0x4800_1800`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpioAddress {
    /// Port (`None` for reserved port slots `0x4800_1000..0x4800_1800`).
    pub port: Option<GpioPort>,
    /// Register within the 1 KiB port block.
    pub register: Option<GpioRegister>,
}

impl GpioAddress {
    /// Decode a GPIO register address (`GPIO_BASE..GPIO_END`).
    #[must_use]
    pub const fn from_addr(addr: u32) -> Self {
        Self {
            port: GpioPort::from_addr(addr),
            register: GpioRegister::from_offset(addr & (GPIO_PORT_STRIDE - 1)),
        }
    }
}

/// `PB5` (SWCLK) pin on HK32F030MF4P6 TSSOP-20.
pub const SWCLK_PIN: GpioPin = GpioPin::new(5);
/// `PD5` (SWDIO) pin on HK32F030MF4P6 TSSOP-20.
pub const SWDIO_PIN: GpioPin = GpioPin::new(5);
/// `PA13` (standard STM32 SWDIO) pin.
pub const STM32_SWDIO_PIN: GpioPin = GpioPin::new(13);
/// `PA14` (standard STM32 SWCLK) pin.
pub const STM32_SWCLK_PIN: GpioPin = GpioPin::new(14);
/// `PC5` drives the battery charge MOSFET on the `PintV` LCM board.
pub const CHARGER_ENABLE_PIN: GpioPin = GpioPin::new(5);

/// `PB5`/`PD5` 2-bit field mask in `MODER`/`OSPEEDR`/`PUPDR` (`0x0000_0C00`).
pub const HK32_SWD_MOD_MASK: u32 = SWCLK_PIN.mode_mask();
/// `PB5`/`PD5` alternate-function mode value (`0b10`) in `MODER` (`0x0000_0800`).
pub const HK32_SWD_MODER_AF: u32 = SWCLK_PIN.mode_alternate_function();
/// `PB5`/`PD5` 1-bit field mask in `OTYPER` (`1 << 5`).
pub const HK32_SWD_OTYPE_MASK: u32 = SWCLK_PIN.bit();
/// `PB5`/`PD5` 4-bit field mask in `AFRL` (`0x00F0_0000`).
pub const HK32_SWD_AFRL_MASK: u32 = SWCLK_PIN.afr_mask();

/// `PA13`/`PA14` 2-bit field masks in `MODER`/`OSPEEDR`/`PUPDR` (`0x3C00_0000`).
pub const SWD_MOD_MASK: u32 = STM32_SWDIO_PIN.mode_mask() | STM32_SWCLK_PIN.mode_mask();
/// `PA13`/`PA14` alternate-function mode (`0b10` each) in `GPIOA_MODER` (`0x2800_0000`).
pub const SWD_MODER_AF: u32 =
    STM32_SWDIO_PIN.mode_alternate_function() | STM32_SWCLK_PIN.mode_alternate_function();
/// `PA13`/`PA14` 1-bit field masks in `OTYPER` (`0x6000`).
pub const SWD_OTYPE_MASK: u32 = STM32_SWDIO_PIN.bit() | STM32_SWCLK_PIN.bit();
/// `PA13`/`PA14` 4-bit field masks in `GPIOA_AFRH` (`0x0FF0_0000`).
pub const SWD_AFRH_MASK: u32 = STM32_SWDIO_PIN.afr_mask() | STM32_SWCLK_PIN.afr_mask();

/// Half-open interval overlap check for `u32` address ranges.
#[inline]
#[must_use]
pub const fn overlaps_u32(a_start: u32, a_end: u32, b_start: u32, b_end: u32) -> bool {
    a_start < b_end && a_end > b_start
}

/// Half-open interval overlap check for `u64` address ranges.
#[inline]
#[must_use]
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

#[cfg(test)]
mod tests;
