//! HK32F030MF4P6 peripheral base addresses, register offsets, and bitmasks
//! (HKMicroChip DFP 1.0.17).

#![forbid(unsafe_code)]

use bitflags::bitflags;
use core::fmt;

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

/// Flash controller register offsets and constants.
pub mod flash {
    /// `FLASH_ACR` offset (`+0x00`): latency / access control.
    pub const ACR: u32 = 0x00;
    /// `FLASH_KEYR` offset (`+0x04`): main flash unlock key register.
    pub const KEYR: u32 = 0x04;
    /// `FLASH_SR` offset (`+0x0C`): status register.
    pub const SR: u32 = 0x0c;
    /// `FLASH_CR` offset (`+0x10`): control register.
    pub const CR: u32 = 0x10;
    /// `FLASH_AR` offset (`+0x14`): page-erase address register.
    pub const AR: u32 = 0x14;
    /// `FLASH_WRPR` offset (`+0x20`): active-low write protection bitmap.
    pub const WRPR: u32 = 0x20;

    /// First main-flash unlock key written to `FLASH_KEYR`.
    pub const KEY1: u32 = 0x4567_0123;
    /// Second main-flash unlock key written to `FLASH_KEYR`.
    pub const KEY2: u32 = 0xcdef_89ab;

    /// `FLASH_SR.BSY`: operation in progress.
    pub const SR_BSY: u32 = 1 << 0;
    /// `FLASH_SR` programming and write-protection error flags (`PGERR | WRPRTERR`).
    pub const SR_ERR_MASK: u32 = (1 << 2) | (1 << 4);
    /// `FLASH_SR` clearable status flags (`PGERR | WRPRTERR | EOP`).
    pub const SR_CLEAR_ALL: u32 = (1 << 2) | (1 << 4) | (1 << 5);

    /// `FLASH_CR.PG`: halfword programming enable.
    pub const CR_PG: u32 = 1 << 0;
    /// `FLASH_CR.PER`: 128-byte page erase enable.
    pub const CR_PER: u32 = 1 << 1;
    /// `FLASH_CR.STRT`: trigger page erase.
    pub const CR_STRT: u32 = 1 << 6;
    /// `FLASH_CR.LOCK`: lock main flash controller.
    pub const CR_LOCK: u32 = 1 << 7;
    /// `FLASH_CR` guard mask checked right after unlock: `LOCK | OPTWRE | OPTER | OPTPG`.
    pub const CR_UNSAFE_AFTER_UNLOCK: u32 = CR_LOCK | (1 << 9) | (1 << 5) | (1 << 4);
}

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
/// Magic value written to `IWDG_KR` to unlock `IWDG_PR` and `IWDG_RLR`.
pub const IWDG_KEY_UNLOCK: u32 = 0x5555;
/// Magic value written to `IWDG_KR` to start the independent watchdog.
pub const IWDG_KEY_START: u32 = 0xcccc;

/// Independent Watchdog (`IWDG`) register offsets.
pub mod iwdg {
    /// `IWDG_KR` offset (`+0x00`).
    pub const KR: u32 = 0x00;
    /// `IWDG_PR` offset (`+0x04`): prescaler (`6` = `/256`).
    pub const PR: u32 = 0x04;
    /// `IWDG_RLR` offset (`+0x08`): 12-bit reload value.
    pub const RLR: u32 = 0x08;
    /// Prescaler divider `/256` (~445 Hz tick at HK32's ~114 kHz LSI).
    pub const PR_DIV256: u32 = 6;
}

/// Base address of System Configuration / pin-mux controller (`SYSCFG`/`IOMUX`).
pub const SYSCFG_BASE: u32 = 0x4001_0000;
/// Exclusive end of `SYSCFG`/`IOMUX`.
pub const SYSCFG_END: u32 = 0x4001_0400;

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
    /// `RCC_AHBENR` offset (`+0x14`): AHB peripheral clocks (GPIOA..D).
    pub const AHBENR: u32 = 0x14;
    /// `RCC_APB2ENR` offset (`+0x18`): APB2 peripheral clocks (ADC1, TIM1, USART1).
    pub const APB2ENR: u32 = 0x18;
    /// `RCC_CSR` offset (`+0x24`): reset cause flags and clear bit.
    pub const CSR: u32 = 0x24;
    /// `RCC_CFGR3` offset (`+0x30`): USART1 clock source.
    pub const CFGR3: u32 = 0x30;
    /// HK32-specific `RCC_CFGR4`/flash interface divider register (`+0xE8`).
    pub const FLASH_CLK_DIV: u32 = 0xe8;

    /// `RCC_CR.HSIRDY` (bit 1).
    pub const CR_HSIRDY: u32 = 1 << 1;
    /// `RCC_CSR.RMVF` (bit 24): write 1 to clear reset flags.
    pub const CSR_RMVF: u32 = 1 << 24;
    /// `RCC_CSR.SFTRSTF` (bit 28): software reset flag.
    pub const CSR_SFTRSTF: u32 = 1 << 28;
    /// `RCC_CSR.IWDGRSTF` (bit 29): independent watchdog reset flag.
    pub const CSR_IWDGRSTF: u32 = 1 << 29;

    /// `RCC_AHBENR` mask enabling `GPIOA | GPIOB | GPIOC | GPIOD` clocks.
    pub const AHBENR_GPIOA_TO_D: u32 = (1 << 17) | (1 << 18) | (1 << 19) | (1 << 20);
    /// `RCC_APB2ENR.ADCEN` (bit 9).
    pub const APB2ENR_ADC1: u32 = 1 << 9;
    /// `RCC_APB2ENR.TIM1EN` (bit 11).
    pub const APB2ENR_TIM1: u32 = 1 << 11;
    /// `RCC_APB2ENR.USART1EN` (bit 14).
    pub const APB2ENR_USART1: u32 = 1 << 14;
}

/// Base address of `TIM1` (`0x4001_2C00`).
pub const TIM1_BASE: u32 = 0x4001_2c00;

/// Advanced timer `TIM1` register offsets.
pub mod tim1 {
    /// `TIM1_CR1` (`+0x00`): counter enable.
    pub const CR1: u32 = 0x00;
    /// `TIM1_CR2` (`+0x04`): idle output states.
    pub const CR2: u32 = 0x04;
    /// `TIM1_EGR` (`+0x14`): event generation (`UG`).
    pub const EGR: u32 = 0x14;
    /// `TIM1_CCMR1` (`+0x18`): capture/compare mode 1.
    pub const CCMR1: u32 = 0x18;
    /// `TIM1_CCER` (`+0x20`): capture/compare enable and polarity.
    pub const CCER: u32 = 0x20;
    /// `TIM1_PSC` (`+0x28`): prescaler.
    pub const PSC: u32 = 0x28;
    /// `TIM1_ARR` (`+0x2C`): auto-reload period.
    pub const ARR: u32 = 0x2c;
    /// `TIM1_CCR2` (`+0x38`): channel 2 compare value.
    pub const CCR2: u32 = 0x38;
    /// `TIM1_BDTR` (`+0x44`): break and dead-time (`MOE`).
    pub const BDTR: u32 = 0x44;
}

/// Base address of `USART1` (`0x4001_3800`).
pub const USART1_BASE: u32 = 0x4001_3800;

/// `USART1` register offsets and status bits.
pub mod usart1 {
    /// `USART1_CR1` (`+0x00`): enable, TX/RX enable (`UE | RE | TE = 13`).
    pub const CR1: u32 = 0x00;
    /// `USART1_BRR` (`+0x0C`): baud rate divider.
    pub const BRR: u32 = 0x0c;
    /// `USART1_ISR` (`+0x1C`): interrupt and status register.
    pub const ISR: u32 = 0x1c;
    /// `USART1_ICR` (`+0x20`): interrupt flag clear register.
    pub const ICR: u32 = 0x20;
    /// `USART1_RDR` (`+0x24`): receive data register.
    pub const RDR: u32 = 0x24;
    /// `USART1_TDR` (`+0x28`): transmit data register.
    pub const TDR: u32 = 0x28;

    /// `USART1_CR1`: `UE | RE | TE`.
    pub const CR1_ENABLE_TX_RX: u32 = (1 << 0) | (1 << 2) | (1 << 3);
    /// `USART1_ISR`: parity, framing, noise, and overrun error bits (`PE | FE | NF | ORE`).
    pub const ISR_ERRORS: u32 = 0x0f;
    /// `USART1_ISR.RXNE`: receive data register not empty (bit 5).
    pub const ISR_RXNE: u32 = 1 << 5;
    /// `USART1_ISR.TXE`: transmit data register empty (bit 7).
    pub const ISR_TXE: u32 = 1 << 7;
}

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
/// `GPIOx_IDR` offset (`+0x10`): input data register.
pub const GPIO_IDR: u32 = 0x10;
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

    /// Raw pin number (`0..=15`).
    #[must_use]
    pub const fn index(self) -> u8 {
        self.0
    }

    /// Single-bit mask for `OTYPER`, `IDR`, `ODR`, `BSRR` set, and `BRR`.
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
    /// Base MMIO address of this GPIO port.
    #[must_use]
    pub const fn base(self) -> u32 {
        match self {
            Self::A => GPIOA_BASE,
            Self::B => GPIOB_BASE,
            Self::C => GPIOC_BASE,
            Self::D => GPIOD_BASE,
        }
    }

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
    /// Input data register (`+0x10`): sampled logic levels for pins `0..=15`.
    Idr,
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
            GPIO_IDR => Some(Self::Idr),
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
            Self::Idr => "IDR",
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
            Self::Idr | Self::Odr | Self::Bsrr | Self::Brr => false,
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
