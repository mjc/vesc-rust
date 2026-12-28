//! HK32F030M RCC reset-cause inspection and HSI 32 MHz clock initialization.

use super::mmio::{modify, read, write};
use super::tim1::Pwm100Hz;
use super::time::{self, MillisecondTick};
use super::usart::Uart1Ready;
use crate::memory::HSI_TRIM_ADDR;
pub use crate::regs::{AhbClocks, Apb2Clocks, ResetCause};
use crate::regs::{BaudDivider, FLASH_CTRL_BASE, RCC_BASE, SysTickReload, flash, rcc};

/// Zero-sized proof that the HK32F030M system clock (`HCLK = PCLK`) is running
/// on 32 MHz HSI (`RCC_CFGR.SWS` verified) with 2 conservative flash wait states.
///
/// Factory HSI trim (`0x1FFF_F820`) is applied when
/// [`rcc::has_non_overlapping_hsi_trim`] holds (non-zero 11-bit `HSITRIM`
/// value `(trim & CR_HSITRIM_VALUE_MASK) != 0` and no overlapping bits across
/// low/high halfwords); otherwise the reset default `HSITRIM` value is
/// retained. This rejects blank `0x0000_0000` and upper-bit-only words while
/// preserving verified hardware behavior until vendor silicon encoding is
/// confirmed (an exact complement check would be
/// `(trim ^ (trim >> 16)) & 0xffff == 0xffff`).
///
/// Required by [`Self::start_millisecond_tick`], [`Self::start_uart1`], and
/// [`Self::start_pwm100hz`] so baud rates and timer periods cannot be
/// initialized before 32 MHz clock setup.
#[derive(Debug)]
pub struct Hsi32Clocks {
    _private: (),
}

/// Zero-sized facade representing peripherals inherited by a separately linked
/// application after the bootloader finishes cold-boot initialization and locks
/// `GPIOA` and `GPIOB` (attempting `GPIOC`/`GPIOD` where supported by silicon).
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
    /// `TIM1_CH2N` 100 Hz inverted PWM channel (`PB4 AF3`) configured by the bootloader.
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
    /// bootloader initialized 32 MHz HSI, 1 ms `SysTick`, `USART1`, and
    /// `TIM1_CH2N` 100 Hz PWM, and locked `GPIOA`/`GPIOB` via `GPIOx_LCKR`.
    /// Callers must not alias peripherals initialized or owned elsewhere.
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
    ///
    /// Call once during cold boot; calling again resets `SYST->CVR` to `0`
    /// while preserving the 1 kHz period.
    #[must_use]
    pub fn start_millisecond_tick(&self) -> MillisecondTick {
        time::init_systick(self, self.systick_reload_hz::<1_000>());
        MillisecondTick::new_unchecked()
    }

    /// Enable `USART1EN`, configure `USART1` (`8N1`, TX+RX) at compile-time
    /// validated `BAUD` (with 32 MHz `PCLK`), and return [`Uart1Ready`].
    #[must_use]
    pub fn start_uart1<const BAUD: u32>(&self) -> Uart1Ready {
        // SAFETY: enabling `USART1EN` in `RCC_APB2ENR` before touching `USART1`.
        unsafe { modify(RCC_BASE + rcc::APB2ENR, 0, rcc::APB2ENR_USART1) };
        Uart1Ready::init(self, self.baud_divider::<BAUD>())
    }

    /// Enable `TIM1EN`, configure `TIM1_CH2N` (`PB4 AF3`) for 100 Hz inverted
    /// PWM at 32 MHz `PCLK` (starting off), and return [`Pwm100Hz`].
    #[must_use]
    pub fn start_pwm100hz(&self) -> Pwm100Hz {
        // SAFETY: enabling `TIM1EN` in `RCC_APB2ENR` before touching `TIM1`.
        unsafe { modify(RCC_BASE + rcc::APB2ENR, 0, rcc::APB2ENR_TIM1) };
        Pwm100Hz::init_100hz(self)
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
///
/// Inputs are masked against [`AhbClocks::all`] and [`Apb2Clocks::all`] so
/// unknown bits created via `bitflags::from_bits_retain` cannot be written.
pub fn enable_clocks(ahb: AhbClocks, apb2: Apb2Clocks) {
    let ahb_bits = ahb.bits() & AhbClocks::all().bits();
    let apb2_bits = apb2.bits() & Apb2Clocks::all().bits();
    // SAFETY: enabling validated clock gates in `RCC_AHBENR` and `RCC_APB2ENR`.
    unsafe {
        modify(RCC_BASE + rcc::AHBENR, 0, ahb_bits);
        modify(RCC_BASE + rcc::APB2ENR, 0, apb2_bits);
    }
}

/// Configure HK32F030M for 32 MHz HSI, `HCLK = PCLK = 32 MHz`, 2 conservative
/// flash wait states, optional factory HSI trim (`0x1FFF_F820`), and flash
/// interface clock `/8` (matching vendor `SystemInit`), returning [`Hsi32Clocks`].
///
/// - **Wait states:** HK32F030M User Manual §3.5.1 / datasheet Table 3-1 document
///   1 wait state (`0b001`) at 32 MHz and mark `0b010` reserved, while Hangshun's
///   SPL `SetSysClockToHSI_32M`, Floatwheel, and ALCM all run `0b010` (`FLASH_Latency_2`)
///   with cycle-timed WS2812 bitbanging. This crate retains `0b010` defensively until
///   `1 WS` + WS2812 pulse widths are re-characterized on an open bench chip.
/// - **Calibration fallback:** If the factory trim word at `0x1FFF_F820` has
///   zero active `HSITRIM` bits (`trim & 0x7ff == 0`) or overlapping set bits
///   across its low and high halfwords (`!rcc::has_non_overlapping_hsi_trim(trim)`),
///   the reset default `HSITRIM` value is retained (untrimmed nominal 32 MHz HSI).
///   This avoids blank `0x0000_0000` or upper-bit-only words wiping `HSITRIM`
///   to zero while preserving current verified hardware behavior until vendor
///   silicon encoding is confirmed; an exact complement check would be
///   `(trim ^ (trim >> 16)) & 0xffff == 0xffff`.
/// - **Verification:** Explicitly sets `RCC_CR.HSION`, waits for `HSIRDY`,
///   selects HSI with `/1` prescalers, and waits until `RCC_CFGR.SWS` confirms
///   HSI is the active system clock.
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
        if rcc::has_non_overlapping_hsi_trim(trim) {
            modify(
                RCC_BASE + rcc::CR,
                rcc::CR_HSITRIM_MASK,
                (trim & rcc::CR_HSITRIM_VALUE_MASK) << rcc::CR_HSITRIM_SHIFT,
            );
        }
        modify(RCC_BASE + rcc::CR, 0, rcc::CR_HSION);
        while read(RCC_BASE + rcc::CR) & rcc::CR_HSIRDY == 0 {
            cortex_m::asm::nop();
        }
        modify(
            RCC_BASE + rcc::FLASH_CLK_DIV,
            rcc::FLASH_CLK_DIV_MASK,
            rcc::FLASH_CLK_DIV_8,
        );
        modify(RCC_BASE + rcc::CFGR, rcc::CFGR_HSI_PRESCALER_MASK, 0);
        while read(RCC_BASE + rcc::CFGR) & rcc::CFGR_SWS_MASK != rcc::CFGR_SWS_HSI {
            cortex_m::asm::nop();
        }
        modify(RCC_BASE + rcc::CFGR3, rcc::CFGR3_USART1SW_MASK, 0);
    }
    Hsi32Clocks { _private: () }
}
