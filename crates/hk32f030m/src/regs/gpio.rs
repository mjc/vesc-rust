//! HK32F030M GPIO port addresses, typed pin builders, and SWD safety masks.

use core::fmt;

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

/// `GPIOx_LCKR` mask selecting the 8 implemented HK32F030M port pins (`bits 0..=7`;
/// User Manual §8.3.8 reserves `bits 15:8` at reset value `0`).
pub const GPIO_LCKR_ALL_PINS: u32 = 0x00ff;
/// `GPIOx_LCKR.LCKK` lock-key trigger bit (bit 16).
pub const GPIO_LCKR_LOCK_KEY: u32 = 1 << 16;

/// `GPIOx_MODER` 2-bit pin mode encoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PinMode {
    /// Digital input (`0b00`).
    Input = 0b00,
    /// General-purpose output (`0b01`).
    Output = 0b01,
    /// Peripheral alternate function (`0b10`).
    AlternateFunction = 0b10,
    /// Analog mode (`0b11`).
    Analog = 0b11,
}

/// `GPIOx_PUPDR` 2-bit internal pull resistor encoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pull {
    /// No internal pull resistor (`0b00`).
    None = 0b00,
    /// Internal pull-up (`0b01`).
    Up = 0b01,
    /// Internal pull-down (`0b10`).
    Down = 0b10,
}

/// `GPIOx_OTYPER` 1-bit output driver encoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OutputType {
    /// Push-pull output (`0`).
    PushPull = 0,
    /// Open-drain output (`1`).
    OpenDrain = 1,
}

/// `GPIOx_OSPEEDR` 2-bit output slew rate encoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OutputSpeed {
    /// Low speed (`0b00`).
    Low = 0b00,
    /// Medium speed (`0b01`).
    Medium = 0b01,
    /// High speed (`0b11`).
    High = 0b11,
}

/// `GPIOx_AFRL` / `GPIOx_AFRH` 4-bit alternate-function selector (`AF0..=AF7` on HK32F030M).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AlternateFunction {
    /// `AF0` (SWD / system).
    Af0 = 0,
    /// `AF1` (`USART1`, etc.).
    Af1 = 1,
    /// `AF2` (`SPI` / `I²S`, etc.).
    Af2 = 2,
    /// `AF3` (`TIM1`, including `PB4` `TIM1_CH2N`).
    Af3 = 3,
    /// `AF4` (`TIM2`, etc.).
    Af4 = 4,
    /// `AF5` (`RCC`, etc.).
    Af5 = 5,
    /// `AF6` (beeper, etc.).
    Af6 = 6,
    /// `AF7` (`ADC1` analog / miscellaneous).
    Af7 = 7,
}

/// A single register-slot pin index (`0..=15`) within one GPIO port (`GPIOA`..=`GPIOD`).
///
/// Index bounds match the 16-bit hardware register layout and host auditor
/// model rather than physical HK32F030MF4P6 TSSOP-20 package bonding.
///
/// # Examples
///
/// ```
/// use hk32f030m::regs::{AlternateFunction, GpioPin, OutputType, PinMode, Pull};
///
/// let pc3 = GpioPin::new(3);
/// assert_eq!(pc3.mode_mask(), 0b11 << 6);
/// assert_eq!(pc3.mode(PinMode::Input), 0);
/// assert_eq!(pc3.pull(Pull::Up), 0b01 << 6);
///
/// let pd6 = GpioPin::new(6);
/// assert_eq!(pd6.otype(OutputType::OpenDrain), 1 << 6);
/// assert_eq!(pd6.afr_mask(), 0x0f00_0000);
/// assert_eq!(pd6.afr(AlternateFunction::Af1), 0x0100_0000);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpioPin(u8);

impl GpioPin {
    /// Construct a validated GPIO register pin index (`0..=15`; does not verify
    /// physical bonding on TSSOP-20).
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

    /// Positioned 2-bit `GPIOx_MODER` value for this pin.
    #[must_use]
    pub const fn mode(self, mode: PinMode) -> u32 {
        let bits = match mode {
            PinMode::Input => 0b00,
            PinMode::Output => 0b01,
            PinMode::AlternateFunction => 0b10,
            PinMode::Analog => 0b11,
        };
        bits << (self.0 * 2)
    }

    /// Positioned 2-bit `GPIOx_PUPDR` value for this pin.
    #[must_use]
    pub const fn pull(self, pull: Pull) -> u32 {
        let bits = match pull {
            Pull::None => 0b00,
            Pull::Up => 0b01,
            Pull::Down => 0b10,
        };
        bits << (self.0 * 2)
    }

    /// Positioned 2-bit `GPIOx_OSPEEDR` value for this pin.
    #[must_use]
    pub const fn speed(self, speed: OutputSpeed) -> u32 {
        let bits = match speed {
            OutputSpeed::Low => 0b00,
            OutputSpeed::Medium => 0b01,
            OutputSpeed::High => 0b11,
        };
        bits << (self.0 * 2)
    }

    /// Positioned 1-bit `GPIOx_OTYPER` value for this pin.
    #[must_use]
    pub const fn otype(self, otype: OutputType) -> u32 {
        let bit = match otype {
            OutputType::PushPull => 0,
            OutputType::OpenDrain => 1,
        };
        bit << self.0
    }

    /// Alternate-function mode value (`0b10`) positioned for `MODER`.
    #[must_use]
    pub const fn mode_alternate_function(self) -> u32 {
        self.mode(PinMode::AlternateFunction)
    }

    /// Four-bit field mask positioned inside `AFRL` (pins `0..=7`) or `AFRH` (pins `8..=15`).
    #[must_use]
    pub const fn afr_mask(self) -> u32 {
        0b1111 << ((self.0 % 8) * 4)
    }

    /// Four-bit alternate-function selector positioned inside `AFRL` (`0..=7`) or `AFRH` (`8..=15`).
    #[must_use]
    pub const fn afr(self, af: AlternateFunction) -> u32 {
        let bits = match af {
            AlternateFunction::Af0 => 0,
            AlternateFunction::Af1 => 1,
            AlternateFunction::Af2 => 2,
            AlternateFunction::Af3 => 3,
            AlternateFunction::Af4 => 4,
            AlternateFunction::Af5 => 5,
            AlternateFunction::Af6 => 6,
            AlternateFunction::Af7 => 7,
        };
        bits << ((self.0 % 8) * 4)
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

    /// Decode a GPIO port from an exact port base address (`GPIOA_BASE..=GPIOD_BASE`).
    #[must_use]
    pub const fn from_base(base: u32) -> Option<Self> {
        match base {
            GPIOA_BASE => Some(Self::A),
            GPIOB_BASE => Some(Self::B),
            GPIOC_BASE => Some(Self::C),
            GPIOD_BASE => Some(Self::D),
            _ => None,
        }
    }

    /// Decode a GPIO port from any address inside `GPIO_BASE..GPIO_END`.
    ///
    /// Returns `None` for reserved port slots (`0x4800_1000..0x4800_1800`).
    #[must_use]
    pub const fn from_addr(addr: u32) -> Option<Self> {
        Self::from_base(addr & !(GPIO_PORT_STRIDE - 1))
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

/// Returns `true` if `port` is a valid HK32F030M GPIO base (`GPIOA..=GPIOD`).
#[must_use]
pub const fn is_valid_gpio_port(port: u32) -> bool {
    GpioPort::from_base(port).is_some()
}

/// Protected SWD 2-bit field mask (`MODER`/`OSPEEDR`/`PUPDR`) for `port`.
#[must_use]
pub const fn swd_2bit_mask(port: u32) -> u32 {
    match port {
        GPIOA_BASE => SWD_MOD_MASK,
        GPIOB_BASE | GPIOD_BASE => HK32_SWD_MOD_MASK,
        _ => 0,
    }
}

/// Protected SWD low-half 1-bit pin mask (`OTYPER`, `BRR`, and set-only half of `BSRR`).
#[must_use]
pub const fn swd_1bit_mask(port: u32) -> u32 {
    match port {
        GPIOA_BASE => SWD_OTYPE_MASK,
        GPIOB_BASE | GPIOD_BASE => HK32_SWD_OTYPE_MASK,
        _ => 0,
    }
}

/// Protected SWD 4-bit field mask in `AFRL` (`PB5`/`PD5`).
#[must_use]
pub const fn swd_afrl_mask(port: u32) -> u32 {
    match port {
        GPIOB_BASE | GPIOD_BASE => HK32_SWD_AFRL_MASK,
        _ => 0,
    }
}

/// Protected SWD 4-bit field mask in `AFRH` (`PA13`/`PA14`).
#[must_use]
pub const fn swd_afrh_mask(port: u32) -> u32 {
    match port {
        GPIOA_BASE => SWD_AFRH_MASK,
        _ => 0,
    }
}

/// Returns `true` if `port` is valid and `(clear, set)` leaves protected SWD pins untouched in a 2-bit GPIO register.
#[must_use]
pub const fn is_swd_safe_2bit(port: u32, clear: u32, set: u32) -> bool {
    is_valid_gpio_port(port) && ((clear | set) & swd_2bit_mask(port)) == 0
}

/// Returns `true` if `port` is valid and `(clear, set)` leaves protected SWD pins untouched in a
/// low-half 1-bit GPIO register (`OTYPER`, `BRR`, or the `0..=15` set half of `BSRR`).
///
/// For full 32-bit `GPIOx_BSRR` writes covering both set (`0..=15`) and reset
/// (`16..=31`) halves, use [`is_swd_safe_bsrr`].
#[must_use]
pub const fn is_swd_safe_1bit(port: u32, clear: u32, set: u32) -> bool {
    is_valid_gpio_port(port) && ((clear | set) & swd_1bit_mask(port)) == 0
}

/// Returns `true` if `port` is a valid HK32F030M GPIO base (`GPIOA..=GPIOD`)
/// and a full 32-bit `GPIOx_BSRR` write leaves protected SWD pins untouched in
/// both the set half (`bits 0..=15`) and the reset half (`bits 16..=31`).
#[must_use]
pub const fn is_swd_safe_bsrr(port: u32, bsrr: u32) -> bool {
    if !is_valid_gpio_port(port) {
        return false;
    }
    let combined = (bsrr & 0xffff) | (bsrr >> 16);
    (combined & swd_1bit_mask(port)) == 0
}

/// Returns `true` if `port` is valid and `(clear, set)` leaves protected SWD pins untouched in `GPIOx_AFRL`.
#[must_use]
pub const fn is_swd_safe_afrl(port: u32, clear: u32, set: u32) -> bool {
    is_valid_gpio_port(port) && ((clear | set) & swd_afrl_mask(port)) == 0
}

/// Returns `true` if `port` is valid and `(clear, set)` leaves protected SWD pins untouched in `GPIOx_AFRH`.
#[must_use]
pub const fn is_swd_safe_afrh(port: u32, clear: u32, set: u32) -> bool {
    is_valid_gpio_port(port) && ((clear | set) & swd_afrh_mask(port)) == 0
}

/// Compile-time validated GPIO pin bound to a specific port base (`GPIOA..=GPIOD`)
/// and non-SWD pin index (`0..=15`).
///
/// Board-specific pin policies (such as keeping `PC5` low) remain in the board
/// layer; `Pin` enforces only HK32F030M port bounds, pin bounds, and SWD
/// preservation (`PB5`, `PD5`, `PA13`, `PA14`).
///
/// # Examples
///
/// ```
/// use hk32f030m::regs::{GPIOC_BASE, Pin};
///
/// const PC3: Pin<GPIOC_BASE, 3> = Pin::new();
/// assert_eq!(PC3.index(), 3);
/// assert_eq!(PC3.bit(), 1 << 3);
/// assert_eq!(PC3.mode_mask(), 0b11 << 6);
/// assert_eq!(PC3.afr_mask(), 0x0000_f000);
/// assert!(PC3.uses_afrl());
/// ```
///
/// Protected SWD pins are rejected at compile time:
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOA_BASE, Pin};
/// const _BAD: Pin<GPIOA_BASE, 13> = Pin::new();
/// ```
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOA_BASE, Pin};
/// const _BAD: Pin<GPIOA_BASE, 14> = Pin::new();
/// ```
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOB_BASE, Pin};
/// const _BAD: Pin<GPIOB_BASE, 5> = Pin::new();
/// ```
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOD_BASE, Pin};
/// const _BAD: Pin<GPIOD_BASE, 5> = Pin::new();
/// ```
///
/// Invalid ports and pin numbers `>= 16` are rejected at compile time:
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIO_END, Pin};
/// const _BAD: Pin<GPIO_END, 0> = Pin::new();
/// ```
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOC_BASE, Pin};
/// const _BAD: Pin<GPIOC_BASE, 16> = Pin::new();
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin<const PORT: u32, const N: u8> {
    _private: (),
}

impl<const PORT: u32, const N: u8> Pin<PORT, N> {
    const fn assert_configurable() {
        assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        assert!(N < 16, "GPIO pin index must be in 0..=15");
        assert!(
            is_swd_safe_1bit(PORT, 1 << N, 0),
            "refusing to configure protected SWD pin"
        );
    }

    /// Construct a compile-time validated non-SWD pin handle.
    #[must_use]
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        const {
            Self::assert_configurable();
        }
        Self { _private: () }
    }

    /// Underlying [`GpioPin`] (single source of truth for field encoding).
    #[must_use]
    #[allow(clippy::unused_self)]
    pub const fn as_pin(self) -> GpioPin {
        GpioPin(N)
    }

    /// Raw pin number (`0..=15`).
    #[must_use]
    pub const fn index(self) -> u8 {
        self.as_pin().index()
    }

    /// Single-bit mask for `OTYPER`, `IDR`, `ODR`, `BSRR` set, and `BRR`.
    #[must_use]
    pub const fn bit(self) -> u32 {
        self.as_pin().bit()
    }

    /// Two-bit field mask for `MODER`, `OSPEEDR`, and `PUPDR`.
    #[must_use]
    pub const fn mode_mask(self) -> u32 {
        self.as_pin().mode_mask()
    }

    /// Four-bit field mask inside `AFRL` (`0..=7`) or `AFRH` (`8..=15`).
    #[must_use]
    pub const fn afr_mask(self) -> u32 {
        self.as_pin().afr_mask()
    }

    /// Returns `true` when alternate-function muxing resides in `AFRL` (`0..=7`).
    #[must_use]
    #[allow(clippy::unused_self)]
    pub const fn uses_afrl(self) -> bool {
        N < 8
    }

    /// Positioned 2-bit `GPIOx_MODER` value for this pin.
    #[must_use]
    pub const fn mode(self, mode: PinMode) -> u32 {
        self.as_pin().mode(mode)
    }

    /// Positioned 2-bit `GPIOx_PUPDR` value for this pin.
    #[must_use]
    pub const fn pull(self, pull: Pull) -> u32 {
        self.as_pin().pull(pull)
    }

    /// Positioned 2-bit `GPIOx_OSPEEDR` value for this pin.
    #[must_use]
    pub const fn speed(self, speed: OutputSpeed) -> u32 {
        self.as_pin().speed(speed)
    }

    /// Positioned 1-bit `GPIOx_OTYPER` value for this pin.
    #[must_use]
    pub const fn otype(self, otype: OutputType) -> u32 {
        self.as_pin().otype(otype)
    }

    /// Positioned 4-bit alternate-function value for `AFRL` (`0..=7`) or `AFRH` (`8..=15`).
    #[must_use]
    pub const fn afr(self, af: AlternateFunction) -> u32 {
        self.as_pin().afr(af)
    }
}

/// Validated `(clear, set)` bitmask pair for a single `GPIOx_*` register update.
///
/// Guarantees `set & !clear == 0` so no unmasked bit can be silently merged into
/// a register field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RegisterUpdate {
    clear: u32,
    set: u32,
}

impl RegisterUpdate {
    /// No-op register update (`clear = 0, set = 0`).
    pub const EMPTY: Self = Self { clear: 0, set: 0 };

    /// Construct a validated `(clear, set)` update.
    ///
    /// # Panics
    ///
    /// Panics if `set` contains bits outside `clear`.
    #[must_use]
    pub const fn new(clear: u32, set: u32) -> Self {
        Self::try_new(clear, set).expect("set bits must be contained within field clear mask")
    }

    /// Fallible constructor returning `None` if `set` contains bits outside `clear`.
    #[must_use]
    pub const fn try_new(clear: u32, set: u32) -> Option<Self> {
        if set & !clear != 0 {
            return None;
        }
        Some(Self { clear, set })
    }

    /// Bitmask of field bits cleared before applying [`Self::set`].
    #[must_use]
    pub const fn clear(self) -> u32 {
        self.clear
    }

    /// Bitmask of field bits set after clearing [`Self::clear`].
    #[must_use]
    pub const fn set(self) -> u32 {
        self.set
    }

    /// Returns `true` if no bits are modified (`clear == 0 && set == 0`).
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.clear == 0 && self.set == 0
    }

    /// Merge a non-overlapping `(clear, set)` field update into `self`.
    ///
    /// # Panics
    ///
    /// Panics if `set` contains bits outside `clear`, or if `clear` overlaps
    /// bits already assigned in `self`.
    #[must_use]
    pub const fn merge(self, clear: u32, set: u32) -> Self {
        if let Some(merged) = self.try_merge(clear, set) {
            return merged;
        }
        assert!(
            set & !clear == 0,
            "set bits must be contained within field clear mask"
        );
        panic!("conflicting assignment to GPIO register field");
    }

    /// Fallible merge returning `None` if `set` escapes `clear` or conflicts with `self`.
    #[must_use]
    pub const fn try_merge(self, clear: u32, set: u32) -> Option<Self> {
        if set & !clear != 0 || self.clear & clear != 0 {
            return None;
        }
        Some(Self {
            clear: self.clear | clear,
            set: self.set | set,
        })
    }
}

/// Pure, `const`-evaluable builder accumulating validated `GPIOx_*` register
/// masks for a single HK32F030M port (`GPIOA..=GPIOD`).
///
/// Final masks are exposed as `const` [`RegisterUpdate`] values so firmware
/// keeps calling the existing const-generic `UnlockedGpio::configure_*`
/// methods without runtime loops or dynamic tables.
///
/// # Examples
///
/// ```
/// use hk32f030m::regs::{GPIOC_BASE, PinMode, PortConfig, Pull};
///
/// const PORTC: PortConfig<GPIOC_BASE> = PortConfig::empty()
///     .pull::<3>(Pull::Up)
///     .mode::<3>(PinMode::Input)
///     .mode::<6>(PinMode::Output)
///     .mode::<7>(PinMode::Output);
///
/// assert_eq!((PORTC.pupdr().clear(), PORTC.pupdr().set()), (0x00c0, 0x0040));
/// assert_eq!((PORTC.moder().clear(), PORTC.moder().set()), (0xf0c0, 0x5000));
/// ```
///
/// Conflicting assignments to the same field fail at compile time in `const` context:
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOC_BASE, PinMode, PortConfig};
///
/// const _BAD: PortConfig<GPIOC_BASE> = PortConfig::empty()
///     .mode::<3>(PinMode::Input)
///     .mode::<3>(PinMode::Output);
/// ```
///
/// Protected SWD pins fail at compile time:
///
/// ```compile_fail
/// use hk32f030m::regs::{GPIOD_BASE, PinMode, PortConfig};
///
/// const _BAD: PortConfig<GPIOD_BASE> = PortConfig::empty().mode::<5>(PinMode::Output);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortConfig<const PORT: u32> {
    moder: RegisterUpdate,
    otyper: RegisterUpdate,
    ospeedr: RegisterUpdate,
    pupdr: RegisterUpdate,
    afrl: RegisterUpdate,
    afrh: RegisterUpdate,
}

impl<const PORT: u32> PortConfig<PORT> {
    /// Start an empty configuration for validated port `PORT` (`GPIOA..=GPIOD`).
    #[must_use]
    pub const fn empty() -> Self {
        const {
            assert!(is_valid_gpio_port(PORT), "invalid HK32F030M GPIO port base");
        }
        Self {
            moder: RegisterUpdate::EMPTY,
            otyper: RegisterUpdate::EMPTY,
            ospeedr: RegisterUpdate::EMPTY,
            pupdr: RegisterUpdate::EMPTY,
            afrl: RegisterUpdate::EMPTY,
            afrh: RegisterUpdate::EMPTY,
        }
    }

    /// Assign `GPIOx_MODER` for non-SWD pin `N`.
    ///
    /// # Panics
    ///
    /// Panics if this pin's `MODER` field was already assigned or if `PORT`/`N` touches an SWD pin.
    #[must_use]
    pub const fn mode<const N: u8>(mut self, mode: PinMode) -> Self {
        let pin = Pin::<PORT, N>::new();
        self.moder = self.moder.merge(pin.mode_mask(), pin.mode(mode));
        self
    }

    /// Assign `GPIOx_OTYPER` for non-SWD pin `N`.
    ///
    /// # Panics
    ///
    /// Panics if this pin's `OTYPER` field was already assigned or if `PORT`/`N` touches an SWD pin.
    #[must_use]
    pub const fn otype<const N: u8>(mut self, otype: OutputType) -> Self {
        let pin = Pin::<PORT, N>::new();
        self.otyper = self.otyper.merge(pin.bit(), pin.otype(otype));
        self
    }

    /// Assign `GPIOx_OSPEEDR` for non-SWD pin `N`.
    ///
    /// # Panics
    ///
    /// Panics if this pin's `OSPEEDR` field was already assigned or if `PORT`/`N` touches an SWD pin.
    #[must_use]
    pub const fn speed<const N: u8>(mut self, speed: OutputSpeed) -> Self {
        let pin = Pin::<PORT, N>::new();
        self.ospeedr = self.ospeedr.merge(pin.mode_mask(), pin.speed(speed));
        self
    }

    /// Assign `GPIOx_PUPDR` for non-SWD pin `N`.
    ///
    /// # Panics
    ///
    /// Panics if this pin's `PUPDR` field was already assigned or if `PORT`/`N` touches an SWD pin.
    #[must_use]
    pub const fn pull<const N: u8>(mut self, pull: Pull) -> Self {
        let pin = Pin::<PORT, N>::new();
        self.pupdr = self.pupdr.merge(pin.mode_mask(), pin.pull(pull));
        self
    }

    /// Assign `GPIOx_AFRL` (`N < 8`) or `GPIOx_AFRH` (`N >= 8`) for non-SWD pin `N`.
    ///
    /// # Panics
    ///
    /// Panics if this pin's AFR field was already assigned or if `PORT`/`N` touches an SWD pin.
    #[must_use]
    pub const fn alternate<const N: u8>(mut self, af: AlternateFunction) -> Self {
        let pin = Pin::<PORT, N>::new();
        let (clear, set) = (pin.afr_mask(), pin.afr(af));
        if pin.uses_afrl() {
            self.afrl = self.afrl.merge(clear, set);
        } else {
            self.afrh = self.afrh.merge(clear, set);
        }
        self
    }

    /// Final validated `GPIOx_MODER` mask pair.
    #[must_use]
    pub const fn moder(self) -> RegisterUpdate {
        self.moder
    }

    /// Final validated `GPIOx_OTYPER` mask pair.
    #[must_use]
    pub const fn otyper(self) -> RegisterUpdate {
        self.otyper
    }

    /// Final validated `GPIOx_OSPEEDR` mask pair.
    #[must_use]
    pub const fn ospeedr(self) -> RegisterUpdate {
        self.ospeedr
    }

    /// Final validated `GPIOx_PUPDR` mask pair.
    #[must_use]
    pub const fn pupdr(self) -> RegisterUpdate {
        self.pupdr
    }

    /// Final validated `GPIOx_AFRL` mask pair (`pins 0..=7`).
    #[must_use]
    pub const fn afrl(self) -> RegisterUpdate {
        self.afrl
    }

    /// Final validated `GPIOx_AFRH` mask pair (`pins 8..=15`).
    #[must_use]
    pub const fn afrh(self) -> RegisterUpdate {
        self.afrh
    }
}
