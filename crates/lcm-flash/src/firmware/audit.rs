//! Static ARMv6-M (Thumb-1) safety verifier for `HK32F030MF4P6` firmware.
//!
//! This module inspects compiled machine-code binaries **before** they are
//! flashed onto the board. Its goal is to catch accidental hardware-bricking
//! mistakes in normal C and Rust builds without needing the microcontroller's
//! source code or a specific compiler.
//!
//! # Why these rules exist
//!
//! On an embedded microcontroller, hardware settings are controlled by writing
//! to special memory addresses (**memory-mapped I/O**, or MMIO). A stray write
//! can lock the chip permanently or turn on a power switch at the wrong time:
//!
//! - **Option Bytes (`0x1FFF_F800..0x1FFF_F818`) and `RDP2` lockout:**
//!   Option Bytes store chip-wide non-volatile settings, including readout
//!   protection (`RDP`). Setting `RDP2` permanently disables the debug port
//!   and cannot be undone. Every firmware image is forbidden from referencing
//!   Option Byte addresses (`OB0..=OB5`), the unlock register
//!   (`FLASH_OPTKEYR`), the STM32F4 unlock keys, or the option-byte control
//!   bits in `FLASH_CR` (`OPTPG`, `OPTER`, `OPTWRE`, `OBL_LAUNCH`).
//!   Because HK32F030M reuses its main-flash keys (`0x4567_0123`/`0xCDEF_89AB`)
//!   for `OPT_KEY1`/`OPT_KEY2`, those words are forbidden only in
//!   [`Policy::App`] images (standalone loaders need them for main flash).
//!
//!   Factory calibration values such as HSI clock trim live just after `OB5`
//!   (for example at `0x1FFF_F820`), so standalone firmware is still allowed
//!   to hold read-only address constants past `0x1FFF_F818`. Any actual write
//!   anywhere in `0x1FFF_F800..0x2000_0000` is rejected.
//!
//! - **SWD debug pins (`PB5` SWCLK, `PD5` SWDIO, and `PA13`/`PA14`):**
//!   SWD (Serial Wire Debug) is the two-wire connection the ST-Link programmer
//!   uses to inspect and reflash the chip. If firmware reconfigures those pins
//!   as ordinary GPIOs or remaps their alternate function, future SWD access
//!   is locked out. [`Policy::Standalone`] allows normal GPIO setup while
//!   rejecting changes to those pins' `MODER`, `OSPEEDR`, `PUPDR`, `OTYPER`,
//!   or `AFRL`/`AFRH` fields. (`GPIOx_LCKR` stays allowed so standalone
//!   loaders can lock those pins in place.)
//!
//! - **Charge MOSFET (`PC5`, apps only):**
//!   On the `PintV` LCM board, pin `PC5` drives the battery charger switch.
//!   Dual-slot apps share port C with the front and rear lights (`PC6`/`PC7`),
//!   so [`Policy::App`] rejects `GPIOC_ODR` (which overwrites all 16 pins at
//!   once) and allows `GPIOC_BSRR` only for known constant values whose `PC5`
//!   set bit (`1 << 5`) is `0`.
//!
//! - **Independent Watchdog (`IWDG_KR = 0xAAAA`, apps only):**
//!   Once enabled, the watchdog resets the chip unless software periodically
//!   writes the reload key `0xAAAA` ("petting the watchdog"). [`Policy::App`]
//!   allows that exact write and rejects unlocking (`0x5555`) or changing any
//!   other `IWDG` register.
//!
//! # Policies: `Standalone` vs `App`
//!
//! - [`Policy::Standalone`] applies to cold-boot images (the `lcm-loader`
//!   bootloader or regular C/ALCM firmware) that initialize clocks and pins
//!   themselves. It enforces Option Byte and SWD-pin safety.
//! - [`Policy::App`] applies to dual-slot applications (`lcm-a`/`lcm-b`)
//!   launched by the loader. Hardware initialization already happened, so apps
//!   are additionally barred from touching `FLASH`, `RCC`, `SYSCFG`,
//!   any GPIO configuration register, `GPIOC_ODR`, `PC5` via `GPIOC_BSRR`, and
//!   non-reload `IWDG` writes. `IOMUX` (`0x4001_7c00..0x4001_8000`) is
//!   forbidden in both policies to close the `PB5`/`PD5` SWD pinmux gap.
//!
//! # How the analysis works
//!
//! [`verify_binary`] runs in four small steps:
//!
//! 1. **Locate code bounds** (`Image::new`): validates image length and
//!    address bounds, reads the Cortex-M0 vector table to find the earliest
//!    code address, and trims trailing erased `0xFF` flash bytes.
//! 2. **Pass 1 — Map literal pools and basic blocks**
//!    (`collect_pools_and_blocks`): decodes instructions via `super::thumb`
//!    to mark 4-byte PC-relative constant tables (literal pools) and
//!    basic-block entry points (interrupt handlers, branch targets, and the
//!    instruction immediately after a branch or call).
//! 3. **Pass 2 — Scan forbidden constants** (`scan_forbidden_constants`):
//!    checks every 4-byte-aligned literal-pool word and non-code data word for
//!    forbidden addresses and unlock keys. Non-pool instruction pairs are
//!    skipped so adjacent Thumb-1 opcodes cannot produce false positives.
//! 4. **Pass 3 — Walk basic blocks** (`scan_thumb_blocks`): steps through
//!    each basic block with a small abstract register file (`KnownValue`)
//!    tracking constants and read-modify-write (RMW) bitmasks, resetting
//!    state at block boundaries and caller-saved registers across calls. It
//!    checks every store (`STR`/`STRH`/`STRB`/`STMIA`) and common helper-call
//!    argument conventions (`write(reg, val)` and `field(reg, mask, val)`).
//!
//! # What this verifier does NOT guarantee
//!
//! This is a fast **static safety net** for normal compiler output, not a
//! sandbox against deliberate obfuscation. It does not track register values
//! across basic-block branches, resolve indirect function-pointer tables, or
//! simulate arbitrary runtime-synthesized addresses.

use super::thumb::{self, AluOp, ExtendOp, Insn, LowRegList, Reg, ShiftOp};
use crate::chip::{
    CHARGER_ENABLE_PIN, FLASH_CR, FLASH_CTRL_BASE, FLASH_CTRL_END, FLASH_OPTKEYR,
    FlashCrOptionBits, GPIO_BASE, GPIO_END, GpioAddress, GpioPort, GpioRegister,
    HK32_SWD_AFRL_MASK, HK32_SWD_MOD_MASK, HK32_SWD_MODER_AF, HK32_SWD_OTYPE_MASK, IOMUX_BASE,
    IOMUX_END, IWDG_BASE, IWDG_END, IWDG_KEY_RELOAD, IWDG_KR, OPT_BYTES_BASE, OPT_BYTES_END,
    OPT_BYTES_WORD_END, OPT_KEY1, OPT_KEY2, RCC_BASE, RCC_END, SWD_AFRH_MASK, SWD_MOD_MASK,
    SWD_MODER_AF, SWD_OTYPE_MASK, SYSCFG_BASE, SYSCFG_END, VECTORS_LEN, overlaps_u32,
};
use std::fmt;
use vesc_protocol::LeReader;

/// STM32F4 Option Byte unlock keys (defensively forbidden in all policies).
const STM32F4_OPT_KEY1: u32 = 0x0819_2a3b;
const STM32F4_OPT_KEY2: u32 = 0x4c5d_6e7f;

/// Safety policy applied to a Cortex-M0 firmware image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Policy {
    /// Cold-boot standalone firmware (regular C/ALCM firmware or `lcm-loader`).
    ///
    /// Allows normal clock and GPIO initialization while blocking Option Byte
    /// writes, `FLASH_CR` option-byte bits, and SWD debug pin reconfiguration
    /// (`PB5`, `PD5`, `PA13`, `PA14`).
    Standalone,
    /// Dual-slot application (`lcm-a`/`lcm-b`) launched by `lcm-loader`.
    ///
    /// Blocks everything forbidden by [`Policy::Standalone`] plus `FLASH`,
    /// `RCC`, and `SYSCFG` references/writes, HK32 `OPT_KEY1`/`OPT_KEY2`
    /// constants, all GPIO configuration registers, `GPIOC_ODR`, `GPIOC_BSRR`
    /// writes that may set `PC5` (charge MOSFET), and any `IWDG` write other
    /// than `IWDG_KR = 0xAAAA`.
    App,
}

impl Policy {
    /// Return `true` when checking a loader-launched dual-slot application.
    #[must_use]
    pub const fn is_app(self) -> bool {
        match self {
            Self::Standalone => false,
            Self::App => true,
        }
    }
}

/// Peripheral block off-limits to [`Policy::App`] (or all images for [`Self::Iomux`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AppPeripheral {
    /// Flash memory controller (`0x4002_2000..0x4002_2400`).
    FlashCtrl,
    /// Reset and Clock Control (`0x4002_1000..0x4002_1400`).
    Rcc,
    /// System configuration controller (`SYSCFG`, `0x4001_0000..0x4001_0400`).
    Syscfg,
    /// HK32F030M pin multiplexer (`IOMUX`, `0x4001_7c00..0x4001_8000`).
    Iomux,
}

impl fmt::Display for AppPeripheral {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = match self {
            Self::FlashCtrl => "FLASH controller",
            Self::Rcc => "RCC",
            Self::Syscfg => "SYSCFG",
            Self::Iomux => "IOMUX",
        };
        f.write_str(name)
    }
}

/// Specific reason [`verify_binary`] rejected a firmware image.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum AuditError {
    /// Image has fewer than 8 bytes, so it cannot hold a Cortex-M0 vector table.
    #[error("firmware binary is too short ({len} bytes; need at least 8)")]
    BinaryTooShort {
        /// Actual image size in bytes.
        len: usize,
    },
    /// `base + bytes.len()` overflowed a 32-bit address.
    #[error("firmware address range overflows 32 bits (base {base:#010x}, length {len})")]
    AddressRangeOverflow {
        /// Load address of the first image byte.
        base: u32,
        /// Image length in bytes.
        len: usize,
    },
    /// A store address plus access width overflowed `u32`.
    #[error("store at {pc:#010x} overflows address {addr:#010x} (+{width} bytes)")]
    StoreAddressOverflow {
        /// Address of the offending instruction.
        pc: u32,
        /// Base address of the store.
        addr: u32,
        /// Store width in bytes (`1`, `2`, or `4`).
        width: u32,
    },
    /// A literal-pool or data word holds an Option Bytes address (`OB0..=OB5`).
    #[error("forbidden HK32 Option Bytes address constant {value:#010x} at {addr:#010x}")]
    ForbiddenOptionBytesConstant {
        /// Address inside the image containing the word.
        addr: u32,
        /// Offending 32-bit constant.
        value: u32,
    },
    /// A literal-pool or data word holds `FLASH_OPTKEYR` (`0x4002_2008`).
    #[error("forbidden FLASH_OPTKEYR address constant {value:#010x} at {addr:#010x}")]
    ForbiddenOptKeyRegConstant {
        /// Address inside the image containing the word.
        addr: u32,
        /// Offending 32-bit constant.
        value: u32,
    },
    /// A literal-pool or data word holds `OPT_KEY1` or `OPT_KEY2`.
    #[error("forbidden HK32 Option Byte unlock key {value:#010x} at {addr:#010x}")]
    ForbiddenOptUnlockKeyConstant {
        /// Address inside the image containing the word.
        addr: u32,
        /// Offending 32-bit unlock key word.
        value: u32,
    },
    /// A dual-slot app contains a literal-pool/data reference to a restricted peripheral.
    #[error("app contains forbidden {peripheral} address {value:#010x} at {addr:#010x}")]
    ForbiddenAppPeripheralConstant {
        /// Restricted peripheral block.
        peripheral: AppPeripheral,
        /// Address inside the image containing the word.
        addr: u32,
        /// Offending 32-bit address constant.
        value: u32,
    },
    /// An instruction stores into Option Bytes (`0x1FFF_F800..0x2000_0000`).
    #[error("forbidden write to HK32 Option Bytes ({addr:#010x}) at {pc:#010x}")]
    ForbiddenOptionBytesWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// An instruction stores into `FLASH_OPTKEYR` (`0x4002_2008`).
    #[error("forbidden write to FLASH_OPTKEYR ({addr:#010x}) at {pc:#010x}")]
    ForbiddenOptKeyRegWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A dual-slot app writes to `FLASH_CR` (`0x4002_2010`).
    #[error("app attempts forbidden write to FLASH_CR ({addr:#010x}) at {pc:#010x}")]
    ForbiddenAppFlashCrWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A standalone image sets Option Byte control bits in `FLASH_CR`.
    #[error("forbidden FLASH_CR option-byte write ({bits:?}) at {pc:#010x}")]
    ForbiddenFlashCrOptionBits {
        /// Address of the offending instruction.
        pc: u32,
        /// Offending Option Byte control bits set by the store.
        bits: FlashCrOptionBits,
    },
    /// A dual-slot app writes to a restricted peripheral block.
    #[error("app attempts forbidden write to {peripheral} ({addr:#010x}) at {pc:#010x}")]
    ForbiddenAppPeripheralWrite {
        /// Restricted peripheral block.
        peripheral: AppPeripheral,
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A dual-slot app performs an `IWDG` write other than `IWDG_KR = 0xAAAA`.
    #[error("app attempts forbidden write to IWDG ({addr:#010x}) at {pc:#010x}")]
    ForbiddenAppIwdgWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A dual-slot app writes to a GPIO configuration or lock register.
    #[error("app attempts forbidden GPIO reconfiguration ({addr:#010x}) at {pc:#010x}")]
    ForbiddenAppGpioConfigWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A dual-slot app writes to `GPIOC_ODR`, which could turn on `PC5`.
    #[error("app attempts forbidden GPIOC_ODR write ({addr:#010x}) at {pc:#010x}")]
    ForbiddenAppGpiocOdrWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A dual-slot app writes a value to `GPIOC_BSRR` that may set `PC5` (charge MOSFET).
    #[error("app attempts forbidden GPIOC_BSRR write (may set PC5 charge gate) at {pc:#010x}")]
    ForbiddenAppGpiocBsrrWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Store destination address.
        addr: u32,
    },
    /// A standalone image directly overwrites a protected SWD pin configuration field.
    #[error("forbidden {register} write ({value:#010x}) reconfigures {pin_name} at {pc:#010x}")]
    ForbiddenSwdWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Human-readable SWD pin label (e.g. `"PB5 (SWCLK)"`).
        pin_name: &'static str,
        /// GPIO configuration register written.
        register: GpioRegister,
        /// Constant value written to the register.
        value: u32,
    },
    /// A standalone image modifies a protected SWD pin field via read-modify-write.
    #[error("forbidden {register} RMW modifies {pin_name} at {pc:#010x}")]
    ForbiddenSwdReadModifyWrite {
        /// Address of the offending instruction.
        pc: u32,
        /// Human-readable SWD pin label (e.g. `"PD5 (SWDIO)"`).
        pin_name: &'static str,
        /// GPIO configuration register modified.
        register: GpioRegister,
    },
}

/// Verify an ARMv6-M binary image loaded at `base` against `policy`.
///
/// See the [module documentation](self) for the rules, analysis passes, and
/// limitations.
///
/// # Errors
///
/// Returns an [`AuditError`] if the image is too short, overflows the 32-bit
/// address space, contains a forbidden constant/key, or performs a forbidden
/// memory store or helper call under `policy`.
pub fn verify_binary(policy: Policy, base: u32, bytes: &[u8]) -> Result<(), AuditError> {
    let image = Image::new(base, bytes)?;
    let map = collect_pools_and_blocks(&image);
    scan_forbidden_constants(policy, &image, &map.is_pool)?;
    if image.code_end <= image.code_start + 2 {
        return Ok(());
    }
    scan_thumb_blocks(policy, &image, &map)
}

// ---------------------------------------------------------------------------
// Validated binary view and address conversion helpers
// ---------------------------------------------------------------------------

/// Maximum number of 4-byte Cortex-M0 vector table slots (`16` system + `32` IRQs).
const MAX_VECTOR_SLOTS: usize = VECTORS_LEN / 4;

/// Read-only view of a validated firmware image and its discovered code range.
struct Image<'a> {
    base: u32,
    end: u32,
    bytes: &'a [u8],
    code_start: usize,
    code_end: usize,
}

impl<'a> Image<'a> {
    fn new(base: u32, bytes: &'a [u8]) -> Result<Self, AuditError> {
        if bytes.len() < 8 {
            return Err(AuditError::BinaryTooShort { len: bytes.len() });
        }
        let end = u32::try_from(bytes.len())
            .ok()
            .and_then(|len| base.checked_add(len))
            .ok_or(AuditError::AddressRangeOverflow {
                base,
                len: bytes.len(),
            })?;

        let code_start = detect_code_start(base, end, bytes);
        let code_end = trim_trailing_erased(bytes, code_start);
        Ok(Self {
            base,
            end,
            bytes,
            code_start,
            code_end,
        })
    }

    fn read_u32_le(&self, off: usize) -> Option<u32> {
        LeReader::new(self.bytes.get(off..)?).read_u32().ok()
    }

    fn offset_to_addr(&self, off: usize) -> u32 {
        self.base + u32::try_from(off).unwrap_or(0)
    }

    /// Convert a target address into an image offset if `[addr, addr + size)`
    /// lies completely within the loaded binary.
    fn addr_to_offset(&self, addr: u32, size: u32) -> Option<usize> {
        let range_end = addr.checked_add(size)?;
        if addr < self.base || range_end > self.end {
            return None;
        }
        usize::try_from(addr - self.base).ok()
    }

    /// Convert a Thumb branch target address into an offset inside the code range.
    fn code_addr_to_offset(&self, addr: u32) -> Option<usize> {
        let off = self.addr_to_offset(addr, 1)?;
        (off >= self.code_start && off < self.code_end).then_some(off)
    }

    fn decode_at(&self, off: usize) -> (Insn, usize) {
        let slice = self.bytes.get(off..self.code_end).unwrap_or(&[]);
        thumb::decode(self.offset_to_addr(off), slice)
    }

    /// Yield the Thumb entry addresses (with bit 0 cleared) from vector slots `1..`.
    fn exception_targets(&self) -> impl Iterator<Item = u32> + '_ {
        exception_targets(self.bytes)
    }
}

/// On Cortex-M0, vector slot 0 is the initial stack pointer; slots `1..` are
/// Thumb function addresses whose lowest bit (`& 1`) must be `1`.
fn exception_targets(bytes: &[u8]) -> impl Iterator<Item = u32> + '_ {
    let count = (bytes.len() / 4).min(MAX_VECTOR_SLOTS);
    let mut reader = LeReader::new(bytes);
    let _ = reader.read_u32();
    (1..count)
        .filter_map(move |_| reader.read_u32().ok())
        .filter(|vec| vec & 1 == 1)
        .map(|vec| vec & !1)
}

/// Locate the earliest code offset referenced by the Cortex-M0 vector table.
fn detect_code_start(base: u32, end: u32, bytes: &[u8]) -> usize {
    let mut earliest = bytes.len();
    for target in exception_targets(bytes) {
        if target >= base + 8
            && target < end
            && let Ok(off) = usize::try_from(target - base)
        {
            earliest = earliest.min(off);
        }
    }
    if earliest < bytes.len() {
        earliest & !1
    } else {
        8
    }
}

/// Ignore trailing erased flash padding (`0xFF`), keeping an even halfword length.
fn trim_trailing_erased(bytes: &[u8], min_len: usize) -> usize {
    let mut end = bytes.len();
    while end > min_len && bytes[end - 1] == 0xff {
        end -= 1;
    }
    (end + 1).min(bytes.len()) & !1
}

// ---------------------------------------------------------------------------
// Pass 1: literal-pool and basic-block boundary discovery
// ---------------------------------------------------------------------------

/// Byte-indexed classification produced by Pass 1.
struct ImageMap {
    /// `true` at bytes belonging to a 4-byte PC-relative literal-pool constant.
    is_pool: Vec<bool>,
    /// `true` at the start of a basic block (where register state must reset).
    is_block: Vec<bool>,
}

impl ImageMap {
    fn new(len: usize) -> Self {
        Self {
            is_pool: vec![false; len],
            is_block: vec![false; len],
        }
    }

    fn mark_pool(&mut self, image: &Image<'_>, pool_addr: u32) {
        if let Some(off) = image.addr_to_offset(pool_addr, 4) {
            self.is_pool[off..off + 4].fill(true);
        }
    }

    fn mark_block(&mut self, image: &Image<'_>, target: Option<u32>) {
        if let Some(addr) = target
            && let Some(off) = image.code_addr_to_offset(addr)
        {
            self.is_block[off] = true;
        }
    }
}

/// Pass 1: decode instructions to mark literal-pool words and basic-block entries.
fn collect_pools_and_blocks(image: &Image<'_>) -> ImageMap {
    let mut map = ImageMap::new(image.bytes.len());
    if image.code_start < image.bytes.len() {
        map.is_block[image.code_start] = true;
    }

    // Every exception/interrupt vector enters a fresh basic block.
    for target in image.exception_targets() {
        map.mark_block(image, Some(target));
    }

    let mut off = image.code_start;
    while off + 2 <= image.code_end {
        if map.is_pool[off] {
            off += 2;
            continue;
        }
        let (insn, len) = image.decode_at(off);
        match insn {
            Insn::LdrLiteral { pool_addr, .. } => map.mark_pool(image, pool_addr),
            Insn::BranchLink { target } | Insn::Branch { target } => {
                // Both the target and the fall-through instruction start with
                // fresh register state.
                map.mark_block(image, target);
                if off + len < image.code_end {
                    map.is_block[off + len] = true;
                }
            }
            Insn::BranchCond { target } => map.mark_block(image, target),
            _ => {}
        }
        off += len;
    }

    map
}

// ---------------------------------------------------------------------------
// Pass 2: forbidden constant scan (literal pools and non-code data)
// ---------------------------------------------------------------------------

/// Scan 4-byte-aligned literal-pool and non-code data words for forbidden
/// Option Byte addresses, unlock keys, and (in apps) restricted peripheral bases.
///
/// Non-pool instruction pairs are skipped so adjacent 16-bit opcodes cannot
/// accidentally spell a peripheral address (for example `movs r2, #8` `0x2208`
/// followed by `ands r2, r0` `0x4002`).
fn scan_forbidden_constants(
    policy: Policy,
    image: &Image<'_>,
    is_pool: &[bool],
) -> Result<(), AuditError> {
    let mut off = 0usize;
    while let Some(word) = image.read_u32_le(off) {
        let in_code = off >= image.code_start && off < image.code_end;
        if in_code && !is_pool[off] {
            off += 4;
            continue;
        }
        let addr = image.offset_to_addr(off);
        if (OPT_BYTES_BASE..OPT_BYTES_WORD_END).contains(&word) {
            return Err(AuditError::ForbiddenOptionBytesConstant { addr, value: word });
        }
        if word == FLASH_OPTKEYR {
            return Err(AuditError::ForbiddenOptKeyRegConstant { addr, value: word });
        }
        if (IOMUX_BASE..IOMUX_END).contains(&word) {
            return Err(AuditError::ForbiddenAppPeripheralConstant {
                peripheral: AppPeripheral::Iomux,
                addr,
                value: word,
            });
        }
        if word == STM32F4_OPT_KEY1 || word == STM32F4_OPT_KEY2 {
            return Err(AuditError::ForbiddenOptUnlockKeyConstant { addr, value: word });
        }
        if policy.is_app() && (word == OPT_KEY1 || word == OPT_KEY2) {
            return Err(AuditError::ForbiddenOptUnlockKeyConstant { addr, value: word });
        }
        if policy.is_app()
            && let Some(peripheral) = app_forbidden_peripheral_for_addr(word)
        {
            return Err(AuditError::ForbiddenAppPeripheralConstant {
                peripheral,
                addr,
                value: word,
            });
        }
        off += 4;
    }
    Ok(())
}

const fn app_forbidden_peripheral_for_addr(word: u32) -> Option<AppPeripheral> {
    if word >= FLASH_CTRL_BASE && word < FLASH_CTRL_END {
        Some(AppPeripheral::FlashCtrl)
    } else if word >= RCC_BASE && word < RCC_END {
        Some(AppPeripheral::Rcc)
    } else if word >= SYSCFG_BASE && word < SYSCFG_END {
        Some(AppPeripheral::Syscfg)
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// Pass 3: per-block abstract value tracking and MMIO store policy checks
// ---------------------------------------------------------------------------

/// Bit-level summary of a read-modify-write (RMW) value loaded from a
/// peripheral register and updated with bitwise `AND`/`BIC`/`ORR`.
///
/// Embedded code commonly edits a single pin by loading a 32-bit control
/// register, clearing/setting just that pin's bits, and writing it back.
/// Tracking `modified_bits` lets the verifier allow safe edits to unrelated
/// pins while rejecting edits that touch protected SWD or option-byte bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ModifiedRegister {
    /// Register address the value was originally loaded from.
    source_addr: u32,
    /// Bits explicitly changed by `AND`/`BIC`/`ORR` (or helper mask args).
    modified_bits: u32,
    /// Bits guaranteed to be `1` when written back (for example after `ORR`).
    forced_ones: u32,
}

/// Abstract value tracked for one CPU register within a single basic block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum KnownValue {
    /// Runtime-dependent value (or unknown after a branch / call / stack load).
    #[default]
    Unknown,
    /// Exact 32-bit constant known at this point in the block.
    Constant(u32),
    /// Value loaded from an MMIO register and adjusted with bitwise ops.
    ModifiedRegister(ModifiedRegister),
}

impl KnownValue {
    const fn from_load(source_addr: u32) -> Self {
        Self::ModifiedRegister(ModifiedRegister {
            source_addr,
            modified_bits: 0,
            forced_ones: 0,
        })
    }

    const fn as_const(self) -> Option<u32> {
        match self {
            Self::Constant(v) => Some(v),
            Self::ModifiedRegister(_) | Self::Unknown => None,
        }
    }

    const fn and_mask(self, mask: u32) -> Self {
        match self {
            Self::Constant(v) => Self::Constant(v & mask),
            Self::ModifiedRegister(rmw) => Self::ModifiedRegister(ModifiedRegister {
                source_addr: rmw.source_addr,
                modified_bits: rmw.modified_bits | !mask,
                forced_ones: rmw.forced_ones & mask,
            }),
            Self::Unknown => Self::Unknown,
        }
    }

    const fn or_mask(self, bits: u32) -> Self {
        match self {
            Self::Constant(v) => Self::Constant(v | bits),
            Self::ModifiedRegister(rmw) => Self::ModifiedRegister(ModifiedRegister {
                source_addr: rmw.source_addr,
                modified_bits: rmw.modified_bits | bits,
                forced_ones: rmw.forced_ones | bits,
            }),
            Self::Unknown => Self::Unknown,
        }
    }
}

/// Current abstract values of all 16 Cortex-M0 registers (`r0..=r15`).
struct RegFile([KnownValue; 16]);

impl RegFile {
    const fn new() -> Self {
        Self([KnownValue::Unknown; 16])
    }

    const fn get(&self, reg: Reg) -> KnownValue {
        self.0[reg.index()]
    }

    const fn set(&mut self, reg: Reg, value: KnownValue) {
        self.0[reg.index()] = value;
    }

    fn clear_all(&mut self) {
        self.0.fill(KnownValue::Unknown);
    }

    /// Clear `r0..=r3` (arguments / return values clobbered by calls).
    fn clear_arg_regs(&mut self) {
        self.0[..4].fill(KnownValue::Unknown);
    }

    /// Clear ARM AAPCS caller-saved registers (`r0..=r3` and `r12`) across `BL`.
    fn clear_caller_saved(&mut self) {
        self.clear_arg_regs();
        self.set(Reg::R12, KnownValue::Unknown);
    }

    fn clear_low(&mut self, regs: LowRegList) {
        for reg in regs.iter() {
            self.set(reg, KnownValue::Unknown);
        }
    }
}

fn eval_add_sub(lhs: KnownValue, rhs: KnownValue, sub: bool) -> KnownValue {
    match (lhs.as_const(), rhs.as_const()) {
        (Some(a), Some(b)) => KnownValue::Constant(if sub {
            a.wrapping_sub(b)
        } else {
            a.wrapping_add(b)
        }),
        _ => KnownValue::Unknown,
    }
}

fn eval_shift_imm(val: KnownValue, op: ShiftOp, imm: u32) -> KnownValue {
    val.as_const().map_or(KnownValue::Unknown, |v| {
        KnownValue::Constant(match op {
            ShiftOp::Lsl | ShiftOp::Lsr if imm >= 32 => 0,
            ShiftOp::Lsl => v.wrapping_shl(imm),
            ShiftOp::Lsr => v.wrapping_shr(imm),
            ShiftOp::Asr => v.cast_signed().wrapping_shr(imm.min(31)).cast_unsigned(),
        })
    })
}

fn eval_alu_reg(op: AluOp, a: KnownValue, b: KnownValue) -> KnownValue {
    match op {
        AluOp::And => b.as_const().map_or_else(
            || {
                a.as_const()
                    .map_or(KnownValue::Unknown, |mask| b.and_mask(mask))
            },
            |mask| a.and_mask(mask),
        ),
        AluOp::Eor => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => KnownValue::Constant(x ^ y),
            _ => KnownValue::Unknown,
        },
        AluOp::Lsl => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => {
                let shift = y & 0xff;
                KnownValue::Constant(if shift >= 32 { 0 } else { x << shift })
            }
            _ => KnownValue::Unknown,
        },
        AluOp::Lsr => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => {
                let shift = y & 0xff;
                KnownValue::Constant(if shift >= 32 { 0 } else { x >> shift })
            }
            _ => KnownValue::Unknown,
        },
        AluOp::Asr => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => {
                let shift = (y & 0xff).min(31);
                KnownValue::Constant(x.cast_signed().wrapping_shr(shift).cast_unsigned())
            }
            _ => KnownValue::Unknown,
        },
        AluOp::Rsb => b.as_const().map_or(KnownValue::Unknown, |y| {
            KnownValue::Constant(0u32.wrapping_sub(y))
        }),
        AluOp::Orr => b.as_const().map_or_else(
            || {
                a.as_const()
                    .map_or(KnownValue::Unknown, |mask| b.or_mask(mask))
            },
            |mask| a.or_mask(mask),
        ),
        AluOp::Mul => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => KnownValue::Constant(x.wrapping_mul(y)),
            _ => KnownValue::Unknown,
        },
        AluOp::Bic => b
            .as_const()
            .map_or(KnownValue::Unknown, |mask| a.and_mask(!mask)),
        AluOp::Mvn => b
            .as_const()
            .map_or(KnownValue::Unknown, |y| KnownValue::Constant(!y)),
        // Flags-only instructions leave the destination register unchanged.
        AluOp::Tst | AluOp::Cmn => a,
        // Carry-dependent ops and rotates are conservatively treated as unknown.
        AluOp::Adc | AluOp::Sbc | AluOp::Ror => KnownValue::Unknown,
    }
}

fn eval_extend(op: ExtendOp, val: KnownValue) -> KnownValue {
    val.as_const().map_or(KnownValue::Unknown, |v| {
        let bytes = v.to_le_bytes();
        KnownValue::Constant(match op {
            ExtendOp::Sxth => {
                let lo = u16::from_le_bytes([bytes[0], bytes[1]]);
                i32::from(lo.cast_signed()).cast_unsigned()
            }
            ExtendOp::Sxtb => i32::from(bytes[0].cast_signed()).cast_unsigned(),
            ExtendOp::Uxth => v & 0xffff,
            ExtendOp::Uxtb => v & 0xff,
        })
    })
}

/// Pass 3: walk each basic block tracking constants and RMW bitmasks,
/// rejecting any store or helper call that violates `policy`.
fn scan_thumb_blocks(policy: Policy, image: &Image<'_>, map: &ImageMap) -> Result<(), AuditError> {
    let mut regs = RegFile::new();
    let mut off = image.code_start;

    while off + 2 <= image.code_end {
        if map.is_pool[off] {
            regs.clear_all();
            off += 2;
            continue;
        }
        if map.is_block[off] {
            regs.clear_all();
        }
        let pc = image.offset_to_addr(off);
        let (insn, len) = image.decode_at(off);
        step_insn(policy, image, pc, insn, &mut regs)?;
        off += len;
    }

    Ok(())
}

fn step_insn(
    policy: Policy,
    image: &Image<'_>,
    pc: u32,
    insn: Insn,
    regs: &mut RegFile,
) -> Result<(), AuditError> {
    match insn {
        Insn::MovImm { rd, imm } => regs.set(rd, KnownValue::Constant(imm)),
        Insn::AddSubImm { rd, rn, imm, sub } => {
            regs.set(
                rd,
                eval_add_sub(regs.get(rn), KnownValue::Constant(imm), sub),
            );
        }
        Insn::AddSubReg { rd, rn, rm, sub } => {
            regs.set(rd, eval_add_sub(regs.get(rn), regs.get(rm), sub));
        }
        Insn::ShiftImm { op, rd, rm, imm } => {
            regs.set(rd, eval_shift_imm(regs.get(rm), op, imm));
        }
        Insn::AluReg { op, rd, rm } => {
            regs.set(rd, eval_alu_reg(op, regs.get(rd), regs.get(rm)));
        }
        Insn::AddHigh { rd, rm } => {
            regs.set(rd, eval_add_sub(regs.get(rd), regs.get(rm), false));
        }
        Insn::MovHigh { rd, rm } => regs.set(rd, regs.get(rm)),
        Insn::Extend { op, rd, rm } => regs.set(rd, eval_extend(op, regs.get(rm))),
        Insn::Adr { rd, addr } => regs.set(rd, KnownValue::Constant(addr)),
        Insn::AddSpImm { rd } | Insn::LdrSp { rt: rd } => regs.set(rd, KnownValue::Unknown),
        Insn::StrSp { .. } | Insn::BranchCond { .. } | Insn::Other => {}
        Insn::LdrLiteral { rt, pool_addr } => {
            let value = image
                .addr_to_offset(pool_addr, 4)
                .and_then(|off| image.read_u32_le(off))
                .map_or(KnownValue::Unknown, KnownValue::Constant);
            regs.set(rt, value);
        }
        Insn::LdrReg { rt, rn, rm, .. } => {
            let value = eval_add_sub(regs.get(rn), regs.get(rm), false)
                .as_const()
                .map_or(KnownValue::Unknown, KnownValue::from_load);
            regs.set(rt, value);
        }
        Insn::StrReg { rt, rn, rm, width } => {
            if let Some(addr) = eval_add_sub(regs.get(rn), regs.get(rm), false).as_const() {
                check_store(policy, pc, addr, width.bytes(), regs.get(rt))?;
            }
        }
        Insn::LdrImm { rt, rn, offset, .. } => {
            let value = regs.get(rn).as_const().map_or(KnownValue::Unknown, |a| {
                KnownValue::from_load(a.wrapping_add(offset))
            });
            regs.set(rt, value);
        }
        Insn::StrImm {
            rt,
            rn,
            offset,
            width,
        } => {
            if let Some(addr) = regs.get(rn).as_const().map(|a| a.wrapping_add(offset)) {
                check_store(policy, pc, addr, width.bytes(), regs.get(rt))?;
            }
        }
        Insn::Pop {
            regs: pop_regs,
            pop_pc,
        } => {
            regs.clear_low(pop_regs);
            if pop_pc {
                regs.clear_all();
            }
        }
        Insn::Ldmia {
            rn,
            regs: load_regs,
        } => step_ldmia(regs, rn, load_regs),
        Insn::Stmia {
            rn,
            regs: store_regs,
        } => step_stmia(policy, pc, regs, rn, store_regs)?,
        Insn::BranchLink { .. } => {
            check_helper_call(policy, pc, regs)?;
            regs.clear_caller_saved();
        }
        Insn::BranchExchange { link: true } => regs.clear_arg_regs(),
        Insn::BranchExchange { link: false } | Insn::Branch { .. } => regs.clear_all(),
    }
    Ok(())
}

fn step_ldmia(regs: &mut RegFile, rn: Reg, load_regs: LowRegList) {
    regs.clear_low(load_regs);
    if !load_regs.contains(rn) {
        let next = regs.get(rn).as_const().map_or(KnownValue::Unknown, |a| {
            KnownValue::Constant(a.wrapping_add(load_regs.count() * 4))
        });
        regs.set(rn, next);
    }
}

fn step_stmia(
    policy: Policy,
    pc: u32,
    regs: &mut RegFile,
    rn: Reg,
    store_regs: LowRegList,
) -> Result<(), AuditError> {
    let mut cur = regs.get(rn).as_const();
    for reg in store_regs.iter() {
        if let Some(addr) = cur {
            check_store(policy, pc, addr, 4, regs.get(reg))?;
            cur = Some(addr.wrapping_add(4));
        }
    }
    regs.set(rn, cur.map_or(KnownValue::Unknown, KnownValue::Constant));
    Ok(())
}

/// Inspect common register-write helper conventions when `r0` holds a known
/// MMIO address:
/// - `write_reg(addr, value)` -> `r0 = addr, r1 = value`
/// - `update_field(addr, mask, value)` -> `r0 = addr, r1 = mask, r2 = value`
fn check_helper_call(policy: Policy, pc: u32, regs: &RegFile) -> Result<(), AuditError> {
    if let Some(addr) = regs.get(Reg::R0).as_const() {
        let val = match (regs.get(Reg::R1).as_const(), regs.get(Reg::R2).as_const()) {
            (Some(mask), Some(value)) => KnownValue::ModifiedRegister(ModifiedRegister {
                source_addr: addr,
                modified_bits: mask | value,
                forced_ones: value,
            }),
            (Some(value), None) => KnownValue::Constant(value),
            _ => KnownValue::Unknown,
        };
        check_store(policy, pc, addr, 4, val)?;
    }
    Ok(())
}

fn check_store(
    policy: Policy,
    pc: u32,
    addr: u32,
    width: u32,
    val: KnownValue,
) -> Result<(), AuditError> {
    let end = addr
        .checked_add(width)
        .ok_or(AuditError::StoreAddressOverflow { pc, addr, width })?;

    // Option Bytes, FLASH_OPTKEYR, and IOMUX are forbidden in every firmware image.
    if overlaps_u32(addr, end, OPT_BYTES_BASE, OPT_BYTES_END) {
        return Err(AuditError::ForbiddenOptionBytesWrite { pc, addr });
    }
    if overlaps_u32(addr, end, FLASH_OPTKEYR, FLASH_OPTKEYR + 4) {
        return Err(AuditError::ForbiddenOptKeyRegWrite { pc, addr });
    }
    if overlaps_u32(addr, end, IOMUX_BASE, IOMUX_END) {
        return Err(AuditError::ForbiddenAppPeripheralWrite {
            peripheral: AppPeripheral::Iomux,
            pc,
            addr,
        });
    }

    // FLASH_CR option-byte control bits are forbidden in standalone images;
    // apps cannot write FLASH_CR at all.
    if overlaps_u32(addr, end, FLASH_CR, FLASH_CR + 4) {
        if policy.is_app() {
            return Err(AuditError::ForbiddenAppFlashCrWrite { pc, addr });
        }
        let offending_raw = match val {
            KnownValue::Constant(v) => v,
            KnownValue::ModifiedRegister(rmw) => rmw.forced_ones,
            KnownValue::Unknown => 0,
        };
        let bits = FlashCrOptionBits::from_bits_truncate(offending_raw);
        if !bits.is_empty() {
            return Err(AuditError::ForbiddenFlashCrOptionBits { pc, bits });
        }
    }

    if policy.is_app() {
        check_app_store(pc, addr, end, val)
    } else {
        check_standalone_gpio_store(pc, addr, end, val)
    }
}

fn check_app_store(pc: u32, addr: u32, end: u32, val: KnownValue) -> Result<(), AuditError> {
    for (range_start, range_end, peripheral) in [
        (FLASH_CTRL_BASE, FLASH_CTRL_END, AppPeripheral::FlashCtrl),
        (RCC_BASE, RCC_END, AppPeripheral::Rcc),
        (SYSCFG_BASE, SYSCFG_END, AppPeripheral::Syscfg),
    ] {
        if overlaps_u32(addr, end, range_start, range_end) {
            return Err(AuditError::ForbiddenAppPeripheralWrite {
                peripheral,
                pc,
                addr,
            });
        }
    }

    if overlaps_u32(addr, end, IWDG_BASE, IWDG_END)
        && (addr != IWDG_KR || val != KnownValue::Constant(IWDG_KEY_RELOAD))
    {
        return Err(AuditError::ForbiddenAppIwdgWrite { pc, addr });
    }

    if overlaps_u32(addr, end, GPIO_BASE, GPIO_END) {
        let gpio = GpioAddress::from_addr(addr);
        if let Some(register) = gpio.register
            && register.is_configuration()
        {
            return Err(AuditError::ForbiddenAppGpioConfigWrite { pc, addr });
        }
        if gpio.port == Some(GpioPort::C) {
            match gpio.register {
                Some(GpioRegister::Odr) => {
                    return Err(AuditError::ForbiddenAppGpiocOdrWrite { pc, addr });
                }
                Some(GpioRegister::Bsrr) => {
                    // Apps may toggle PC6/PC7 (front/rear lights) via BSRR, but
                    // may never set bit 5 (PC5 charge MOSFET) or write an
                    // unknown bitmask. Bit 21 (reset PC5 off) stays allowed.
                    match val {
                        KnownValue::Constant(v) if (v & CHARGER_ENABLE_PIN.bit()) == 0 => {}
                        _ => return Err(AuditError::ForbiddenAppGpiocBsrrWrite { pc, addr }),
                    }
                }
                _ => {}
            }
        }
    }
    Ok(())
}

/// Protected SWD debug pins on one GPIO port for [`Policy::Standalone`].
struct ProtectedSwdPins {
    label: &'static str,
    mode_mask: u32,
    mode_alternate_function: u32,
    output_type_mask: u32,
    afr_register: GpioRegister,
    afr_mask: u32,
}

const HK32_PB5_SWCLK: ProtectedSwdPins = ProtectedSwdPins {
    label: "PB5 (SWCLK)",
    mode_mask: HK32_SWD_MOD_MASK,
    mode_alternate_function: HK32_SWD_MODER_AF,
    output_type_mask: HK32_SWD_OTYPE_MASK,
    afr_register: GpioRegister::AfrL,
    afr_mask: HK32_SWD_AFRL_MASK,
};

const HK32_PD5_SWDIO: ProtectedSwdPins = ProtectedSwdPins {
    label: "PD5 (SWDIO)",
    mode_mask: HK32_SWD_MOD_MASK,
    mode_alternate_function: HK32_SWD_MODER_AF,
    output_type_mask: HK32_SWD_OTYPE_MASK,
    afr_register: GpioRegister::AfrL,
    afr_mask: HK32_SWD_AFRL_MASK,
};

const STM32_PA13_PA14_SWD: ProtectedSwdPins = ProtectedSwdPins {
    label: "PA13/PA14 (SWD)",
    mode_mask: SWD_MOD_MASK,
    mode_alternate_function: SWD_MODER_AF,
    output_type_mask: SWD_OTYPE_MASK,
    afr_register: GpioRegister::AfrH,
    afr_mask: SWD_AFRH_MASK,
};

fn check_standalone_gpio_store(
    pc: u32,
    addr: u32,
    end: u32,
    val: KnownValue,
) -> Result<(), AuditError> {
    if !overlaps_u32(addr, end, GPIO_BASE, GPIO_END) {
        return Ok(());
    }
    let gpio = GpioAddress::from_addr(addr);
    let (Some(port), Some(register)) = (gpio.port, gpio.register) else {
        return Ok(());
    };
    let pins = match port {
        GpioPort::A => &STM32_PA13_PA14_SWD,
        GpioPort::B => &HK32_PB5_SWCLK,
        GpioPort::D => &HK32_PD5_SWDIO,
        GpioPort::C => return Ok(()),
    };
    check_swd_register(pc, addr, register, val, pins)
}

/// Ensure a write to one GPIO configuration register keeps `pins` in their
/// default SWD alternate-function state (`expected` under `mask`).
fn check_swd_register(
    pc: u32,
    addr: u32,
    register: GpioRegister,
    val: KnownValue,
    pins: &ProtectedSwdPins,
) -> Result<(), AuditError> {
    let (mask, expected) = match register {
        GpioRegister::Moder => (pins.mode_mask, pins.mode_alternate_function),
        GpioRegister::Ospeedr | GpioRegister::Pupdr => (pins.mode_mask, 0),
        GpioRegister::Otyper => (pins.output_type_mask, 0),
        reg if reg == pins.afr_register => (pins.afr_mask, 0),
        _ => return Ok(()),
    };

    match val {
        KnownValue::Constant(value) if (value & mask) != expected => {
            Err(AuditError::ForbiddenSwdWrite {
                pc,
                pin_name: pins.label,
                register,
                value,
            })
        }
        KnownValue::ModifiedRegister(rmw)
            if rmw.source_addr == addr && (rmw.modified_bits & mask) != 0 =>
        {
            Err(AuditError::ForbiddenSwdReadModifyWrite {
                pc,
                pin_name: pins.label,
                register,
            })
        }
        _ => Ok(()),
    }
}

#[cfg(test)]
#[path = "audit_tests.rs"]
mod tests;
