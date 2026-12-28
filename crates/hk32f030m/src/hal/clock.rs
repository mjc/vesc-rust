//! HK32F030M RCC reset-cause inspection and HSI 32 MHz clock initialization.

use super::mmio::{modify, read, write};
use super::tim1::{Pwm100Hz, Tim1Ch2Pwm};
use super::time::{self, MillisecondTick};
use super::usart::{Uart1Ready, Usart1};
use crate::memory::HSI_TRIM_ADDR;
pub use crate::regs::{AhbClocks, Apb2Clocks, ResetCause};
use crate::regs::{BaudDivider, FLASH_CTRL_BASE, RCC_BASE, SysTickReload, flash, rcc};

/// Zero-sized proof that the HK32F030M system clock (`HCLK = PCLK`) is running
/// on trimmed 32 MHz HSI with 2 flash wait states.
///
/// Required by [`Self::start_millisecond_tick`], [`Self::start_uart1`],
/// [`Self::start_pwm100hz`], [`Tim1Ch2Pwm::init_100hz`], [`Usart1::init`], and
/// [`time::init_systick`] so baud rates and timer periods cannot be initialized
/// before 32 MHz clock setup.
#[derive(Debug)]
pub struct Hsi32Clocks {
    _private: (),
}

/// Zero-sized facade representing peripherals inherited by a separately linked
/// application after the bootloader finishes cold-boot initialization and locks
/// `GPIOA..D`.
///
/// Applications cannot receive Rust capability tokens across the boot jump;
/// [`Self::from_bootloader`] makes that boot-contract assumption explicit
/// rather than faking ownership through public `Default` implementations.
#[derive(Debug)]
pub struct InheritedPeripherals {
    /// Free-running 1 ms `SysTick` timer configured by the bootloader.
    pub tick: MillisecondTick,
    /// `USART1` configured for 8N1 polling by the bootloader.
    pub uart1: Uart1Ready,
    /// `TIM1_CH2` 100 Hz inverted PWM channel configured by the bootloader.
    pub pwm: Pwm100Hz,
}

const _: () = {
    assert!(core::mem::size_of::<Hsi32Clocks>() == 0);
    assert!(core::mem::size_of::<InheritedPeripherals>() == 0);
};

impl InheritedPeripherals {
    /// Claim handles to peripherals already initialized by the bootloader.
    ///
    /// # Safety
    ///
    /// Must only be called in an application image launched after the
    /// bootloader initialized trimmed 32 MHz HSI, 1 ms `SysTick`, `USART1`, and
    /// `TIM1_CH2` 100 Hz PWM, and locked `GPIOA..D` via `GPIOx_LCKR`. Callers
    /// must not alias peripherals initialized or owned elsewhere.
    #[must_use]
    pub const unsafe fn from_bootloader() -> Self {
        // SAFETY: caller upholds the bootloader peripheral-init contract.
        unsafe {
            Self {
                tick: MillisecondTick::inherited(),
                uart1: Uart1Ready::inherited(),
                pwm: Pwm100Hz::inherited(),
            }
        }
    }
}

impl Hsi32Clocks {
    /// Configured `SYSCLK`, `HCLK`, and `PCLK` frequency (32 MHz).
    pub const SYSCLK_HZ: u32 = 32_000_000;

    /// Compute the compile-time validated `USART1_BRR` divider for `BAUD` at 32 MHz `PCLK`.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves 32 MHz PCLK
    pub const fn baud_divider<const BAUD: u32>(&self) -> BaudDivider {
        const { BaudDivider::from_pclk(Self::SYSCLK_HZ, BAUD) }
    }

    /// Compute the compile-time validated 24-bit `SysTick` reload for `HZ` at 32 MHz `HCLK`.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves 32 MHz HCLK
    pub const fn systick_reload_hz<const HZ: u32>(&self) -> SysTickReload {
        const { SysTickReload::from_hz(Self::SYSCLK_HZ, HZ) }
    }

    /// Configure `SysTick` for a 1 kHz (1 ms) polling tick at 32 MHz `HCLK`
    /// and return [`MillisecondTick`].
    #[must_use]
    pub fn start_millisecond_tick(&self) -> MillisecondTick {
        time::init_systick(self, self.systick_reload_hz::<1_000>());
        MillisecondTick::new_unchecked()
    }

    /// Configure `USART1` (`8N1`, TX+RX) at compile-time validated `BAUD`
    /// (with 32 MHz `PCLK`) and return [`Uart1Ready`].
    #[must_use]
    pub fn start_uart1<const BAUD: u32>(&self) -> Uart1Ready {
        Usart1::init(self, self.baud_divider::<BAUD>());
        Uart1Ready::new_unchecked()
    }

    /// Configure `TIM1_CH2` for 100 Hz inverted PWM at 32 MHz `PCLK` (starting
    /// off) and return [`Pwm100Hz`].
    #[must_use]
    pub fn start_pwm100hz(&self) -> Pwm100Hz {
        Tim1Ch2Pwm::init_100hz(self);
        Pwm100Hz::new_unchecked()
    }
}

/// Read `RCC_CSR` reset flags and immediately clear them (`RMVF`).
#[must_use]
pub fn read_and_clear_reset_cause() -> ResetCause {
    let csr_addr = RCC_BASE + rcc::CSR;
    // SAFETY: `RCC_CSR` is a valid reset-control register; setting `RMVF` clears flags.
    let csr = unsafe {
        let csr = read(csr_addr);
        write(csr_addr, csr | rcc::CSR_RMVF);
        csr
    };
    ResetCause::from_csr(csr)
}

/// Enable typed AHB and APB2 peripheral clock gates.
pub fn enable_clocks(ahb: AhbClocks, apb2: Apb2Clocks) {
    // SAFETY: enabling clock gates in `RCC_AHBENR` and `RCC_APB2ENR`.
    unsafe {
        modify(RCC_BASE + rcc::AHBENR, 0, ahb.bits());
        modify(RCC_BASE + rcc::APB2ENR, 0, apb2.bits());
    }
}

/// Configure HK32F030M for 32 MHz HSI, `HCLK = PCLK = 32 MHz`, 2 flash wait
/// states, factory HSI trim (`0x1FFF_F820`), and flash interface clock `/8`
/// (matching vendor `SystemInit`), returning [`Hsi32Clocks`].
#[must_use]
pub fn init_hsi32() -> Hsi32Clocks {
    // SAFETY: loader-only clock initialization before flash or UART use.
    unsafe {
        modify(
            FLASH_CTRL_BASE + flash::ACR,
            flash::FLASH_ACR_LATENCY_MASK,
            flash::FLASH_ACR_LATENCY_2WS,
        );
        let trim = read(HSI_TRIM_ADDR);
        if trim & (trim >> 16) == 0 {
            modify(
                RCC_BASE + rcc::CR,
                rcc::CR_HSITRIM_MASK,
                (trim & rcc::CR_HSITRIM_VALUE_MASK) << rcc::CR_HSITRIM_SHIFT,
            );
        }
        while read(RCC_BASE + rcc::CR) & rcc::CR_HSIRDY == 0 {
            cortex_m::asm::nop();
        }
        modify(
            RCC_BASE + rcc::FLASH_CLK_DIV,
            rcc::FLASH_CLK_DIV_MASK,
            rcc::FLASH_CLK_DIV_8,
        );
        modify(RCC_BASE + rcc::CFGR, rcc::CFGR_HSI_PRESCALER_MASK, 0);
        modify(RCC_BASE + rcc::CFGR3, rcc::CFGR3_USART1SW_MASK, 0);
    }
    Hsi32Clocks { _private: () }
}
