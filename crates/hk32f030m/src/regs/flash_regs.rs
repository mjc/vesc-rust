//! HK32F030M Flash controller and Option Byte protection definitions.

use bitflags::bitflags;

/// Base address of the Flash controller (`0x4002_2000`).
pub const FLASH_CTRL_BASE: u32 = 0x4002_2000;
/// Exclusive end of the Flash controller register block (`0x4002_2400`).
pub const FLASH_CTRL_END: u32 = 0x4002_2400;
/// Flash Option Byte unlock key register (`FLASH_OPTKEYR`, `0x4002_2008`).
pub const FLASH_OPTKEYR: u32 = 0x4002_2008;
/// Flash control register (`FLASH_CR`, `0x4002_2010`).
pub const FLASH_CR: u32 = FLASH_CTRL_BASE + flash::CR;
/// Flash Option Byte status register (`FLASH_OBR`, `0x4002_201C`).
pub const FLASH_OBR_ADDR: u32 = 0x4002_201c;
/// Flash write-protection status register (`FLASH_WRPR`, `0x4002_2020`).
pub const FLASH_WRPR_ADDR: u32 = FLASH_CTRL_BASE + flash::WRPR;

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
    /// `FLASH_SR` write-protection error flag (`WRPRTERR`, bit 4).
    ///
    /// Matches HK32F030M CMSIS header and the pinned 780-byte vendor flash
    /// algorithm (no `PGERR` bit 2 is defined on HK32F030M).
    pub const SR_ERR_MASK: u32 = 1 << 4;
    /// `FLASH_SR` clearable status flags (`WRPRTERR | EOP`, bits 4 and 5).
    pub const SR_CLEAR_ALL: u32 = (1 << 4) | (1 << 5);

    /// `FLASH_ACR` latency field mask (`bits 2:0`).
    pub const FLASH_ACR_LATENCY_MASK: u32 = 0b111;
    /// `FLASH_ACR` latency setting: `0b010` used by vendor `SetSysClockToHSI_32M`.
    ///
    /// Note: HK32F030M User Manual §3.5.1 documents `0b001` (1 wait state) for
    /// 32 MHz and marks `0b010` reserved, whereas Hangshun's SPL `SetSysClockToHSI_32M`
    /// (`system_hk32f030m.c`), shipped Floatwheel firmware, and ALCM (including
    /// cycle-sensitive `ws2812.s`) all execute with `0b010`. Retained defensively
    /// until `1 WS` + WS2812 timing is characterized on an exposed bench chip.
    pub const FLASH_ACR_LATENCY_2WS: u32 = 2;

    /// `FLASH_CR.PG`: halfword programming enable.
    pub const CR_PG: u32 = 1 << 0;
    /// `FLASH_CR.PER`: 128-byte page erase enable.
    pub const CR_PER: u32 = 1 << 1;
    /// `FLASH_CR.STRT`: trigger page erase.
    pub const CR_STRT: u32 = 1 << 6;
    /// `FLASH_CR.LOCK`: lock main flash controller.
    pub const CR_LOCK: u32 = 1 << 7;
    /// `FLASH_CR` guard mask checked right after unlock:
    /// `LOCK | OPTWRE | OPTER | OPTPG | OBL_LAUNCH`.
    pub const CR_UNSAFE_AFTER_UNLOCK: u32 = CR_LOCK | super::FLASH_CR_FORBIDDEN_MASK;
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
        ///
        /// `FLASH_CR[13]` is reserved in the HK32F030M RM (unlike STM32F0);
        /// defensively retained in [`FLASH_CR_FORBIDDEN_MASK`].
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
///
/// HK32F030M reuses the main-flash unlock key pair (`0x4567_0123` / `0xCDEF_89AB`)
/// and distinguishes `FLASH_KEYR` vs `FLASH_OPTKEYR` by register address.
pub const OPT_KEY1: u32 = flash::KEY1;
/// Second magic word required to unlock Option Byte writes via `FLASH_OPTKEYR`.
///
/// HK32F030M reuses the main-flash unlock key pair (`0x4567_0123` / `0xCDEF_89AB`)
/// and distinguishes `FLASH_KEYR` vs `FLASH_OPTKEYR` by register address.
pub const OPT_KEY2: u32 = flash::KEY2;
