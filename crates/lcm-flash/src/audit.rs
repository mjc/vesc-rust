//! Fast, compiler-agnostic ARMv6-M (Thumb-1) binary safety verifier for
//! `HK32F030MF4P6` firmware images (regular C/ALCM firmware, dual-slot loader,
//! and dual-slot applications).
//!
//! Performs two O(N) checks with no compiler- or runtime-specific assumptions:
//! 1. Scans all 2-byte aligned 32-bit words for forbidden Option Byte
//!    addresses and unlock keys (`0x1FFF_F800..0x1FFF_F818`, `FLASH_OPTKEYR`,
//!    `0x0819_2A3B`, `0x4C5D_6E7F`, plus `FLASH`/`RCC`/`SYSCFG` in apps).
//! 2. Walks Thumb-1 basic blocks tracking constant addresses and register
//!    read-modify-write bit masks to reject Option Byte writes, `FLASH_CR`
//!    option-byte bits, SWD debug pin (`PD5`/`PB5`/`PA13`/`PA14`)
//!    reconfiguration in standalone images, and any GPIO reconfiguration or
//!    `FLASH`/`RCC`/`SYSCFG`/`GPIOC`-output write in dual-slot apps.

use crate::hk32::{
    FLASH_CR, FLASH_CR_FORBIDDEN_MASK, FLASH_CTRL_BASE, FLASH_CTRL_END, FLASH_OPTKEYR, GPIO_AFRH,
    GPIO_AFRL, GPIO_BASE, GPIO_BRR, GPIO_BSRR, GPIO_END, GPIO_LCKR, GPIO_MODER, GPIO_ODR,
    GPIO_OSPEEDR, GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE,
    HK32_SWD_AFRL_MASK, HK32_SWD_MOD_MASK, HK32_SWD_MODER_AF, HK32_SWD_OTYPE_MASK, OPT_BYTES_BASE,
    OPT_BYTES_END, OPT_BYTES_WORD_END, OPT_KEY1, OPT_KEY2, RCC_BASE, RCC_END, SWD_AFRH_MASK,
    SWD_MOD_MASK, SWD_MODER_AF, SWD_OTYPE_MASK, SYSCFG_BASE, SYSCFG_END, overlaps_u32,
};
use anyhow::{Result, bail, ensure};

/// Safety policy applied to a Cortex-M0 firmware image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Policy {
    /// Cold-boot standalone firmware (regular C/ALCM firmware or `lcm-loader`):
    /// allows normal GPIO initialization, blocks Option Byte writes and SWD
    /// debug pin (`PD5`/`PB5`/`PA13`/`PA14`) reconfiguration.
    Standalone,
    /// Dual-slot application (`lcm-a`/`lcm-b`) launched by the loader:
    /// blocks Option Byte writes, `FLASH`/`RCC`/`SYSCFG` writes, all GPIO
    /// configuration registers, and `GPIOC` output registers (`PC5` charging).
    App,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Val {
    #[default]
    Unknown,
    Const(u32),
    /// Value read from peripheral register `addr` and modified by bitwise ops.
    RegMod {
        addr: u32,
        mod_mask: u32,
        must1: u32,
        must0: u32,
    },
}

impl Val {
    const fn as_const(self) -> Option<u32> {
        match self {
            Self::Const(v) => Some(v),
            _ => None,
        }
    }

    const fn and_mask(self, mask: u32) -> Self {
        match self {
            Self::Const(v) => Self::Const(v & mask),
            Self::RegMod {
                addr,
                mod_mask,
                must1,
                must0,
            } => Self::RegMod {
                addr,
                mod_mask: mod_mask | !mask,
                must1: must1 & mask,
                must0: must0 | !mask,
            },
            Self::Unknown => Self::Unknown,
        }
    }

    const fn or_mask(self, bits: u32) -> Self {
        match self {
            Self::Const(v) => Self::Const(v | bits),
            Self::RegMod {
                addr,
                mod_mask,
                must1,
                must0,
            } => Self::RegMod {
                addr,
                mod_mask: mod_mask | bits,
                must1: must1 | bits,
                must0: must0 & !bits,
            },
            Self::Unknown => Self::Unknown,
        }
    }
}

/// Verify an ARMv6-M binary image loaded at `base` against `policy`.
pub fn verify_binary(policy: Policy, base: u32, bytes: &[u8]) -> Result<()> {
    ensure!(
        bytes.len() >= 8,
        "firmware binary is too short ({} bytes)",
        bytes.len()
    );
    let end = u32::try_from(bytes.len())
        .ok()
        .and_then(|n| base.checked_add(n))
        .ok_or_else(|| anyhow::anyhow!("firmware address range overflow"))?;

    let code_start = detect_code_start(base, bytes);
    let code_end = trim_trailing_erased(bytes, code_start);
    let (pool_offsets, block_starts) =
        collect_pools_and_blocks(base, end, bytes, code_start, code_end);
    scan_forbidden_constants(policy, base, bytes, code_start, code_end, &pool_offsets)?;
    if code_end <= code_start + 2 {
        return Ok(());
    }
    scan_thumb_blocks(
        policy,
        base,
        bytes,
        code_start,
        code_end,
        &pool_offsets,
        &block_starts,
    )
}

fn read_u16_le(bytes: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([bytes[off], bytes[off + 1]])
}

fn read_u32_le(bytes: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
}

/// Scan 4-byte aligned literal-pool and non-code data words for forbidden
/// Option Byte addresses, unlock keys, and (in apps) Flash/RCC/SYSCFG bases.
/// Skipping non-pool instruction pairs avoids false positives from adjacent
/// Thumb-1 halfwords (e.g. `movs r2, #8` `0x2208` + `ands r2, r0` `0x4002`).
fn scan_forbidden_constants(
    policy: Policy,
    base: u32,
    bytes: &[u8],
    code_start: usize,
    code_end: usize,
    is_pool: &[bool],
) -> Result<()> {
    let mut off = 0usize;
    while off + 4 <= bytes.len() {
        let in_code = off >= code_start && off < code_end;
        if in_code && !is_pool[off] {
            off += 4;
            continue;
        }
        let word = read_u32_le(bytes, off);
        let addr = base + u32::try_from(off).unwrap_or(0);
        if (OPT_BYTES_BASE..OPT_BYTES_WORD_END).contains(&word) {
            bail!("forbidden HK32 Option Bytes address constant {word:#010x} at {addr:#010x}");
        }
        if word == FLASH_OPTKEYR {
            bail!("forbidden FLASH_OPTKEYR address constant {word:#010x} at {addr:#010x}");
        }
        if word == OPT_KEY1 || word == OPT_KEY2 {
            bail!("forbidden HK32 Option Byte unlock key {word:#010x} at {addr:#010x}");
        }
        if policy == Policy::App {
            if (FLASH_CTRL_BASE..FLASH_CTRL_END).contains(&word) {
                bail!(
                    "app contains forbidden FLASH controller address {word:#010x} at {addr:#010x}"
                );
            }
            if (RCC_BASE..RCC_END).contains(&word) {
                bail!("app contains forbidden RCC address {word:#010x} at {addr:#010x}");
            }
            if (SYSCFG_BASE..SYSCFG_END).contains(&word) {
                bail!("app contains forbidden SYSCFG/IOMUX address {word:#010x} at {addr:#010x}");
            }
        }
        off += 4;
    }
    Ok(())
}

/// Locate the earliest code offset from the Cortex-M0 vector table.
fn detect_code_start(base: u32, bytes: &[u8]) -> usize {
    let end = base.saturating_add(u32::try_from(bytes.len()).unwrap_or(u32::MAX));
    let mut earliest = bytes.len();
    let max_vectors = (bytes.len() / 4).min(48);
    for idx in 1..max_vectors {
        let vec = read_u32_le(bytes, idx * 4);
        let target = vec & !1;
        if vec & 1 == 1 && target >= base + 8 && target < end {
            earliest = earliest.min((target - base) as usize);
        }
    }
    if earliest < bytes.len() {
        earliest & !1
    } else {
        8
    }
}

fn trim_trailing_erased(bytes: &[u8], min_len: usize) -> usize {
    let mut end = bytes.len();
    while end > min_len && bytes[end - 1] == 0xff {
        end -= 1;
    }
    // Round up to even halfword boundary within bytes.len().
    (end + 1).min(bytes.len()) & !1
}

fn is_thumb32_prefix(hw: u16) -> bool {
    matches!(hw >> 11, 0b11101..=0b11111)
}

fn collect_pools_and_blocks(
    base: u32,
    end: u32,
    bytes: &[u8],
    code_start: usize,
    code_end: usize,
) -> (Vec<bool>, Vec<bool>) {
    let mut is_pool = vec![false; bytes.len()];
    let mut is_block = vec![false; bytes.len()];
    if code_start < bytes.len() {
        is_block[code_start] = true;
    }

    // Mark all vector targets as basic-block starts.
    let max_vectors = (bytes.len() / 4).min(48);
    for idx in 1..max_vectors {
        let vec = read_u32_le(bytes, idx * 4);
        let target = vec & !1;
        if vec & 1 == 1 && target >= base && target < end {
            let off = (target - base) as usize;
            if off >= code_start && off < code_end {
                is_block[off] = true;
            }
        }
    }

    let mut off = code_start;
    while off + 2 <= code_end {
        if is_pool[off] {
            off += 2;
            continue;
        }
        let insn = read_u16_le(bytes, off);
        let pc = base + u32::try_from(off).unwrap_or(0);
        if is_thumb32_prefix(insn) && off + 4 <= code_end {
            let hw2 = read_u16_le(bytes, off + 2);
            // BL target marks a block start; instruction after BL also resets state.
            if (insn & 0xf800 == 0xf000) && (hw2 & 0xd000 == 0xd000) {
                if let Some(target) = decode_bl_target(pc, insn, hw2)
                    && target >= base
                    && target < end
                {
                    let toff = (target - base) as usize;
                    if toff >= code_start && toff < code_end {
                        is_block[toff] = true;
                    }
                }
                if off + 4 < code_end {
                    is_block[off + 4] = true;
                }
            }
            off += 4;
            continue;
        }

        // LDR Rt, [PC, #imm8*4]
        if insn & 0xf800 == 0x4800 {
            let imm = u32::from(insn & 0xff) * 4;
            let pool_addr = ((pc + 4) & !3).wrapping_add(imm);
            if pool_addr >= base && pool_addr + 4 <= end {
                let poff = (pool_addr - base) as usize;
                for slot in &mut is_pool[poff..poff + 4] {
                    *slot = true;
                }
            }
        } else if insn & 0xf000 == 0xd000 {
            let cond = (insn >> 8) & 0xf;
            if cond < 0x0e {
                let imm8 = i32::from((insn & 0xff).to_le_bytes()[0].cast_signed());
                let target = i64::from(pc) + 4 + i64::from(imm8) * 2;
                if let Ok(t) = u32::try_from(target)
                    && t >= base
                    && t < end
                {
                    let toff = (t - base) as usize;
                    if toff >= code_start && toff < code_end {
                        is_block[toff] = true;
                    }
                }
            }
        } else if insn & 0xf800 == 0xe000 {
            let raw = i32::from(insn & 0x07ff);
            let imm11 = if raw & 0x400 != 0 { raw | !0x7ff } else { raw };
            let target = i64::from(pc) + 4 + i64::from(imm11) * 2;
            if let Ok(t) = u32::try_from(target)
                && t >= base
                && t < end
            {
                let toff = (t - base) as usize;
                if toff >= code_start && toff < code_end {
                    is_block[toff] = true;
                }
            }
            if off + 2 < code_end {
                is_block[off + 2] = true;
            }
        }
        off += 2;
    }

    (is_pool, is_block)
}

fn decode_bl_target(pc: u32, hw1: u16, hw2: u16) -> Option<u32> {
    let s = u32::from((hw1 >> 10) & 1);
    let imm10 = u32::from(hw1 & 0x03ff);
    let j1 = u32::from((hw2 >> 13) & 1);
    let j2 = u32::from((hw2 >> 11) & 1);
    let imm11 = u32::from(hw2 & 0x07ff);
    let i1 = (!(j1 ^ s)) & 1;
    let i2 = (!(j2 ^ s)) & 1;
    let raw = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
    let signed = if s != 0 {
        (raw | 0xfe00_0000).cast_signed()
    } else {
        raw.cast_signed()
    };
    u32::try_from(i64::from(pc) + 4 + i64::from(signed)).ok()
}

#[allow(clippy::too_many_lines)]
fn scan_thumb_blocks(
    policy: Policy,
    base: u32,
    bytes: &[u8],
    code_start: usize,
    code_end: usize,
    is_pool: &[bool],
    is_block: &[bool],
) -> Result<()> {
    let end = base + u32::try_from(bytes.len()).unwrap_or(0);
    let mut regs = [Val::Unknown; 16];
    let mut off = code_start;

    while off + 2 <= code_end {
        if is_pool[off] {
            regs = [Val::Unknown; 16];
            off += 2;
            continue;
        }
        if is_block[off] {
            regs = [Val::Unknown; 16];
        }
        let pc = base + u32::try_from(off).unwrap_or(0);
        let insn = read_u16_le(bytes, off);

        if is_thumb32_prefix(insn) && off + 4 <= code_end {
            let hw2 = read_u16_le(bytes, off + 2);
            if (insn & 0xf800 == 0xf000) && (hw2 & 0xd000 == 0xd000) {
                // Check common helper-call convention `field(reg, mask, value)` or
                // `write(reg, value)` when `r0` holds a known MMIO address.
                if let Some(addr) = regs[0].as_const() {
                    if let (Some(mask), Some(value)) = (regs[1].as_const(), regs[2].as_const()) {
                        let rmw = Val::RegMod {
                            addr,
                            mod_mask: mask | value,
                            must1: value,
                            must0: mask & !value,
                        };
                        check_store(policy, pc, addr, 4, rmw)?;
                    } else if let Some(value) = regs[1].as_const() {
                        check_store(policy, pc, addr, 4, Val::Const(value))?;
                    } else {
                        check_store(policy, pc, addr, 4, Val::Unknown)?;
                    }
                }
                // Caller-saved r0..r3 are clobbered by calls.
                for r in &mut regs[..4] {
                    *r = Val::Unknown;
                }
                regs[12] = Val::Unknown;
            }
            off += 4;
            continue;
        }

        // Shift by immediate / ADD / SUB (000x_xxxx)
        if insn & 0xe000 == 0x0000 {
            let op = (insn >> 11) & 3;
            let rd = usize::from(insn & 7);
            let rm = usize::from((insn >> 3) & 7);
            if op == 3 {
                let sub = (insn >> 9) & 1 != 0;
                let is_imm = (insn >> 10) & 1 != 0;
                let rn = rm;
                let rhs = if is_imm {
                    Val::Const(u32::from((insn >> 6) & 7))
                } else {
                    regs[usize::from((insn >> 6) & 7)]
                };
                regs[rd] = match (regs[rn].as_const(), rhs.as_const()) {
                    (Some(a), Some(b)) => Val::Const(if sub {
                        a.wrapping_sub(b)
                    } else {
                        a.wrapping_add(b)
                    }),
                    _ => Val::Unknown,
                };
            } else {
                let imm5 = u32::from((insn >> 6) & 0x1f);
                regs[rd] = match regs[rm].as_const() {
                    Some(v) => Val::Const(match op {
                        0 => v.wrapping_shl(imm5),
                        1 => {
                            if imm5 == 0 {
                                0
                            } else {
                                v.wrapping_shr(imm5)
                            }
                        }
                        _ => {
                            let sh = if imm5 == 0 { 31 } else { imm5 };
                            v.cast_signed().wrapping_shr(sh).cast_unsigned()
                        }
                    }),
                    None => Val::Unknown,
                };
            }
        }
        // MOV / CMP / ADD / SUB immediate 8-bit (001x_xxxx)
        else if insn & 0xe000 == 0x2000 {
            let op = (insn >> 11) & 3;
            let rd = usize::from((insn >> 8) & 7);
            let imm8 = u32::from(insn & 0xff);
            match op {
                0 => regs[rd] = Val::Const(imm8),
                1 => {}
                2 => {
                    regs[rd] = regs[rd]
                        .as_const()
                        .map_or(Val::Unknown, |a| Val::Const(a.wrapping_add(imm8)));
                }
                _ => {
                    regs[rd] = regs[rd]
                        .as_const()
                        .map_or(Val::Unknown, |a| Val::Const(a.wrapping_sub(imm8)));
                }
            }
        }
        // Data-processing register (010000_xxxx)
        else if insn & 0xfc00 == 0x4000 {
            let op = (insn >> 6) & 0xf;
            let rm = usize::from((insn >> 3) & 7);
            let rdn = usize::from(insn & 7);
            let a = regs[rdn];
            let b = regs[rm];
            regs[rdn] = match op {
                0 => b.as_const().map_or_else(
                    || a.as_const().map_or(Val::Unknown, |m| b.and_mask(m)),
                    |m| a.and_mask(m),
                ),
                1 => match (a.as_const(), b.as_const()) {
                    (Some(x), Some(y)) => Val::Const(x ^ y),
                    _ => Val::Unknown,
                },
                2 => match (a.as_const(), b.as_const()) {
                    (Some(x), Some(y)) => {
                        Val::Const(if (y & 0xff) >= 32 { 0 } else { x << (y & 0xff) })
                    }
                    _ => Val::Unknown,
                },
                3 => match (a.as_const(), b.as_const()) {
                    (Some(x), Some(y)) => {
                        Val::Const(if (y & 0xff) >= 32 { 0 } else { x >> (y & 0xff) })
                    }
                    _ => Val::Unknown,
                },
                4 => match (a.as_const(), b.as_const()) {
                    (Some(x), Some(y)) => {
                        let sh = (y & 0xff).min(31);
                        Val::Const(x.cast_signed().wrapping_shr(sh).cast_unsigned())
                    }
                    _ => Val::Unknown,
                },
                9 => b
                    .as_const()
                    .map_or(Val::Unknown, |y| Val::Const(0u32.wrapping_sub(y))),
                12 => b.as_const().map_or_else(
                    || a.as_const().map_or(Val::Unknown, |m| b.or_mask(m)),
                    |m| a.or_mask(m),
                ),
                13 => match (a.as_const(), b.as_const()) {
                    (Some(x), Some(y)) => Val::Const(x.wrapping_mul(y)),
                    _ => Val::Unknown,
                },
                14 => b.as_const().map_or(Val::Unknown, |m| a.and_mask(!m)),
                15 => b.as_const().map_or(Val::Unknown, |y| Val::Const(!y)),
                8 | 10 | 11 => a, // TST / CMP / CMN
                _ => Val::Unknown,
            };
        }
        // Special data / BX / BLX (010001_xxxx)
        else if insn & 0xfc00 == 0x4400 {
            let op = (insn >> 8) & 3;
            let rm = usize::from((insn >> 3) & 0xf);
            let rdn = usize::from(((insn & 0x80) >> 4) | (insn & 7));
            match op {
                0 => {
                    regs[rdn] = match (regs[rdn].as_const(), regs[rm].as_const()) {
                        (Some(a), Some(b)) => Val::Const(a.wrapping_add(b)),
                        _ => Val::Unknown,
                    };
                }
                1 => {} // CMP high
                2 => regs[rdn] = regs[rm],
                _ => {
                    // BX / BLX ends current block or clobbers caller-saved regs
                    if insn & 0x0080 != 0 {
                        for r in &mut regs[..4] {
                            *r = Val::Unknown;
                        }
                    } else {
                        regs = [Val::Unknown; 16];
                    }
                }
            }
        }
        // LDR Rt, [PC, #imm8*4] (01001_xxx)
        else if insn & 0xf800 == 0x4800 {
            let rt = usize::from((insn >> 8) & 7);
            let imm = u32::from(insn & 0xff) * 4;
            let pool_addr = ((pc + 4) & !3).wrapping_add(imm);
            regs[rt] = if pool_addr >= base && pool_addr + 4 <= end {
                Val::Const(read_u32_le(bytes, (pool_addr - base) as usize))
            } else {
                Val::Unknown
            };
        }
        // Load/Store register offset (0101_xxxx)
        else if insn & 0xf000 == 0x5000 {
            let op = (insn >> 9) & 7;
            let rm = usize::from((insn >> 6) & 7);
            let rn = usize::from((insn >> 3) & 7);
            let rt = usize::from(insn & 7);
            let addr = match (regs[rn].as_const(), regs[rm].as_const()) {
                (Some(a), Some(b)) => Some(a.wrapping_add(b)),
                _ => None,
            };
            match op {
                0..=2 => {
                    let width = match op {
                        0 => 4,
                        1 => 2,
                        _ => 1,
                    };
                    if let Some(a) = addr {
                        check_store(policy, pc, a, width, regs[rt])?;
                    }
                }
                _ => {
                    regs[rt] = addr.map_or(Val::Unknown, |a| Val::RegMod {
                        addr: a,
                        mod_mask: 0,
                        must1: 0,
                        must0: 0,
                    });
                }
            }
        }
        // Load/Store word/byte immediate offset (011x_xxxx)
        else if insn & 0xe000 == 0x6000 {
            let is_byte = (insn & 0x1000) != 0;
            let is_load = (insn & 0x0800) != 0;
            let imm5 = u32::from((insn >> 6) & 0x1f);
            let rn = usize::from((insn >> 3) & 7);
            let rt = usize::from(insn & 7);
            let width = if is_byte { 1 } else { 4 };
            let addr = regs[rn].as_const().map(|a| a.wrapping_add(imm5 * width));
            if is_load {
                regs[rt] = addr.map_or(Val::Unknown, |a| Val::RegMod {
                    addr: a,
                    mod_mask: 0,
                    must1: 0,
                    must0: 0,
                });
            } else if let Some(a) = addr {
                check_store(policy, pc, a, width, regs[rt])?;
            }
        }
        // Load/Store halfword immediate offset (1000_xxxx)
        else if insn & 0xf000 == 0x8000 {
            let is_load = (insn & 0x0800) != 0;
            let imm5 = u32::from((insn >> 6) & 0x1f);
            let rn = usize::from((insn >> 3) & 7);
            let rt = usize::from(insn & 7);
            let addr = regs[rn].as_const().map(|a| a.wrapping_add(imm5 * 2));
            if is_load {
                regs[rt] = addr.map_or(Val::Unknown, |a| Val::RegMod {
                    addr: a,
                    mod_mask: 0,
                    must1: 0,
                    must0: 0,
                });
            } else if let Some(a) = addr {
                check_store(policy, pc, a, 2, regs[rt])?;
            }
        }
        // SP-relative LDR / STR (1001_xxxx)
        else if insn & 0xf000 == 0x9000 {
            let is_load = (insn & 0x0800) != 0;
            let rt = usize::from((insn >> 8) & 7);
            if is_load {
                regs[rt] = Val::Unknown;
            }
        }
        // ADR / ADD Rd, SP, #imm (1010_xxxx)
        else if insn & 0xf000 == 0xa000 {
            let is_sp = (insn & 0x0800) != 0;
            let rd = usize::from((insn >> 8) & 7);
            let imm = u32::from(insn & 0xff) * 4;
            regs[rd] = if is_sp {
                Val::Unknown
            } else {
                Val::Const(((pc + 4) & !3).wrapping_add(imm))
            };
        }
        // Miscellaneous 16-bit (1011_xxxx): SXTH/SXTB/UXTH/UXTB, REV*, POP
        else if insn & 0xf000 == 0xb000 {
            if insn & 0xff00 == 0xb200 {
                let op = (insn >> 6) & 3;
                let rm = usize::from((insn >> 3) & 7);
                let rd = usize::from(insn & 7);
                regs[rd] = regs[rm].as_const().map_or(Val::Unknown, |v| {
                    Val::Const(match op {
                        0 => i32::from(v.to_le_bytes()[0]).cast_unsigned(), // placeholder fixed below
                        1 => i32::from(v.to_le_bytes()[0].cast_signed()).cast_unsigned(),
                        2 => v & 0xffff,
                        _ => v & 0xff,
                    })
                });
                if op == 0 {
                    regs[rd] = regs[rm].as_const().map_or(Val::Unknown, |v| {
                        let lo = u16::from_le_bytes([v.to_le_bytes()[0], v.to_le_bytes()[1]]);
                        Val::Const(i32::from(lo.cast_signed()).cast_unsigned())
                    });
                }
            } else if insn & 0xfe00 == 0xbc00 {
                // POP
                for (r, slot) in regs.iter_mut().enumerate().take(8) {
                    if insn & (1 << r) != 0 {
                        *slot = Val::Unknown;
                    }
                }
                if insn & 0x0100 != 0 {
                    regs = [Val::Unknown; 16];
                }
            }
        }
        // STMIA / LDMIA (1100_xxxx)
        else if insn & 0xf000 == 0xc000 {
            let is_load = (insn & 0x0800) != 0;
            let rn = usize::from((insn >> 8) & 7);
            let list = insn & 0xff;
            if is_load {
                for (r, slot) in regs.iter_mut().enumerate().take(8) {
                    if list & (1 << r) != 0 {
                        *slot = Val::Unknown;
                    }
                }
                if list & (1 << rn) == 0 {
                    let count = list.count_ones();
                    regs[rn] = regs[rn]
                        .as_const()
                        .map_or(Val::Unknown, |a| Val::Const(a.wrapping_add(count * 4)));
                }
            } else {
                let mut cur = regs[rn].as_const();
                for (r, &val) in regs.iter().enumerate().take(8) {
                    if list & (1 << r) != 0
                        && let Some(a) = cur
                    {
                        check_store(policy, pc, a, 4, val)?;
                        cur = Some(a.wrapping_add(4));
                    }
                }
                regs[rn] = cur.map_or(Val::Unknown, Val::Const);
            }
        }
        // Unconditional branch resets state for following instructions
        else if insn & 0xf800 == 0xe000 {
            regs = [Val::Unknown; 16];
        }

        off += 2;
    }

    Ok(())
}

fn check_store(policy: Policy, pc: u32, addr: u32, width: u32, val: Val) -> Result<()> {
    let end = addr
        .checked_add(width)
        .ok_or_else(|| anyhow::anyhow!("store at {pc:#010x} overflows address {addr:#010x}"))?;

    // Option Bytes and FLASH_OPTKEYR are forbidden in ALL firmwares.
    if overlaps_u32(addr, end, OPT_BYTES_BASE, OPT_BYTES_END) {
        bail!("forbidden write to HK32 Option Bytes ({addr:#010x}) at {pc:#010x}");
    }
    if overlaps_u32(addr, end, FLASH_OPTKEYR, FLASH_OPTKEYR + 4) {
        bail!("forbidden write to FLASH_OPTKEYR ({addr:#010x}) at {pc:#010x}");
    }

    // FLASH_CR option-byte bits (OPTPG | OPTER | OPTWRE | OBL_LAUNCH) are forbidden in ALL firmwares.
    if overlaps_u32(addr, end, FLASH_CR, FLASH_CR + 4) {
        if policy == Policy::App {
            bail!("app attempts forbidden write to FLASH_CR ({addr:#010x}) at {pc:#010x}");
        }
        match val {
            Val::Const(v) if v & FLASH_CR_FORBIDDEN_MASK != 0 => {
                bail!("forbidden FLASH_CR option-byte write ({v:#010x}) at {pc:#010x}");
            }
            Val::RegMod { must1, .. } if must1 & FLASH_CR_FORBIDDEN_MASK != 0 => {
                bail!("forbidden FLASH_CR option-byte RMW ({must1:#010x}) at {pc:#010x}");
            }
            _ => {}
        }
    }

    if policy == Policy::App {
        if overlaps_u32(addr, end, FLASH_CTRL_BASE, FLASH_CTRL_END) {
            bail!("app attempts forbidden write to FLASH controller ({addr:#010x}) at {pc:#010x}");
        }
        if overlaps_u32(addr, end, RCC_BASE, RCC_END) {
            bail!("app attempts forbidden write to RCC ({addr:#010x}) at {pc:#010x}");
        }
        if overlaps_u32(addr, end, SYSCFG_BASE, SYSCFG_END) {
            bail!("app attempts forbidden write to SYSCFG/IOMUX ({addr:#010x}) at {pc:#010x}");
        }
        if overlaps_u32(addr, end, GPIO_BASE, GPIO_END) {
            let port_base = addr & !0x3ff;
            let reg_off = addr & 0x3ff;
            if matches!(
                reg_off,
                GPIO_MODER
                    | GPIO_OTYPER
                    | GPIO_OSPEEDR
                    | GPIO_PUPDR
                    | GPIO_LCKR
                    | GPIO_AFRL
                    | GPIO_AFRH
            ) {
                bail!("app attempts forbidden GPIO reconfiguration ({addr:#010x}) at {pc:#010x}");
            }
            if port_base == GPIOC_BASE && matches!(reg_off, GPIO_ODR | GPIO_BSRR | GPIO_BRR) {
                bail!("app attempts forbidden GPIOC output write ({addr:#010x}) at {pc:#010x}");
            }
        }
        return Ok(());
    }

    // Policy::Standalone: protect HK32F030MF4P6 SWD pins (PB5 = SWCLK, PD5 = SWDIO)
    // and standard STM32 SWD pins (PA13/PA14) from accidental reconfiguration.
    if overlaps_u32(addr, end, GPIO_BASE, GPIO_END) {
        let port_base = addr & !0x3ff;
        let reg_off = addr & 0x3ff;
        if port_base == GPIOB_BASE || port_base == GPIOD_BASE {
            let pin_name = if port_base == GPIOB_BASE {
                "PB5 (SWCLK)"
            } else {
                "PD5 (SWDIO)"
            };
            check_swd_reg(
                pc,
                addr,
                reg_off,
                val,
                pin_name,
                HK32_SWD_MOD_MASK,
                HK32_SWD_MODER_AF,
                HK32_SWD_OTYPE_MASK,
                Some((GPIO_AFRL, HK32_SWD_AFRL_MASK)),
            )?;
        } else if port_base == GPIOA_BASE {
            check_swd_reg(
                pc,
                addr,
                reg_off,
                val,
                "PA13/PA14 (SWD)",
                SWD_MOD_MASK,
                SWD_MODER_AF,
                SWD_OTYPE_MASK,
                Some((GPIO_AFRH, SWD_AFRH_MASK)),
            )?;
        }
    }

    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn check_swd_reg(
    pc: u32,
    addr: u32,
    reg_off: u32,
    val: Val,
    pin_name: &str,
    mod_mask: u32,
    moder_af: u32,
    otype_mask: u32,
    afr: Option<(u32, u32)>,
) -> Result<()> {
    match reg_off {
        GPIO_MODER => match val {
            Val::Const(v) if (v & mod_mask) != moder_af => {
                bail!("forbidden MODER write ({v:#010x}) reconfigures {pin_name} at {pc:#010x}");
            }
            Val::RegMod {
                addr: src,
                mod_mask: m,
                ..
            } if src == addr && (m & mod_mask) != 0 => {
                bail!("forbidden MODER RMW modifies {pin_name} at {pc:#010x}");
            }
            _ => {}
        },
        GPIO_OSPEEDR | GPIO_PUPDR => match val {
            Val::Const(v) if (v & mod_mask) != 0 => {
                bail!("forbidden GPIO config write ({v:#010x}) modifies {pin_name} at {pc:#010x}");
            }
            Val::RegMod {
                addr: src,
                mod_mask: m,
                ..
            } if src == addr && (m & mod_mask) != 0 => {
                bail!("forbidden GPIO config RMW modifies {pin_name} at {pc:#010x}");
            }
            _ => {}
        },
        GPIO_OTYPER => match val {
            Val::Const(v) if (v & otype_mask) != 0 => {
                bail!("forbidden OTYPER write ({v:#010x}) modifies {pin_name} at {pc:#010x}");
            }
            Val::RegMod {
                addr: src,
                mod_mask: m,
                ..
            } if src == addr && (m & otype_mask) != 0 => {
                bail!("forbidden OTYPER RMW modifies {pin_name} at {pc:#010x}");
            }
            _ => {}
        },
        off if afr.is_some_and(|(afr_off, _)| off == afr_off) => {
            let (_, afr_mask) = afr.unwrap();
            match val {
                Val::Const(v) if (v & afr_mask) != 0 => {
                    bail!("forbidden AFR write ({v:#010x}) remaps {pin_name} at {pc:#010x}");
                }
                Val::RegMod {
                    addr: src,
                    mod_mask: m,
                    ..
                } if src == addr && (m & afr_mask) != 0 => {
                    bail!("forbidden AFR RMW remaps {pin_name} at {pc:#010x}");
                }
                _ => {}
            }
        }
        _ => {}
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hk32::{FLASH_BASE, INITIAL_MSP, SLOT_A_BASE, SLOT_B_BASE};
    use crate::image::{APP_MARKER, CODE_OFFSET, LOADER_MARKER};

    fn build_thumb_image(
        base: u32,
        marker: Option<&[u8; 8]>,
        insns: &[u16],
        pool: &[u32],
    ) -> Vec<u8> {
        let code_off = if marker.is_some() { CODE_OFFSET } else { 16 };
        let mut out = vec![0u8; code_off];
        out[..4].copy_from_slice(&INITIAL_MSP.to_le_bytes());
        let entry = base + u32::try_from(code_off).unwrap() + 1;
        let vec_count = if marker.is_some() { 48 } else { 4 };
        for i in 1..vec_count {
            out[i * 4..i * 4 + 4].copy_from_slice(&entry.to_le_bytes());
        }
        if let Some(m) = marker {
            out[192..200].copy_from_slice(m);
        }
        for &hw in insns {
            out.extend_from_slice(&hw.to_le_bytes());
        }
        while !out.len().is_multiple_of(4) {
            out.extend_from_slice(&0x46c0u16.to_le_bytes());
        }
        for &w in pool {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
    }

    #[test]
    fn app_allows_gpioa_bsrr_brr_and_usart_tx() {
        // movs r0, #0x48; lsls r0, r0, #24; movs r1, #2; str r1, [r0, #0x18]; str r1, [r0, #0x28]; b .
        let img = build_thumb_image(
            SLOT_A_BASE,
            Some(APP_MARKER),
            &[0x2048, 0x0600, 0x2102, 0x6181, 0x6281, 0xe7fe],
            &[],
        );
        verify_binary(Policy::App, SLOT_A_BASE, &img).unwrap();
    }

    #[test]
    fn app_rejects_gpioa_moder_via_literal_and_shift() {
        // Shift: movs r0, #0x48; lsls r0, #24; movs r1, #0x14; str r1, [r0, #0]; b .
        let shift = build_thumb_image(
            SLOT_A_BASE,
            Some(APP_MARKER),
            &[0x2048, 0x0600, 0x2114, 0x6001, 0xe7fe],
            &[],
        );
        assert!(verify_binary(Policy::App, SLOT_A_BASE, &shift).is_err());

        // Literal pool: ldr r0, [pc, #4]; movs r1, #0x14; str r1, [r0, #0]; b .
        let lit = build_thumb_image(
            SLOT_A_BASE,
            Some(APP_MARKER),
            &[0x4801, 0x2114, 0x6001, 0xe7fe],
            &[GPIOA_BASE],
        );
        assert!(verify_binary(Policy::App, SLOT_A_BASE, &lit).is_err());
    }

    #[test]
    fn app_rejects_gpioc_bsrr_gpiod_afrl_and_flash_ctrl() {
        // GPIOC_BSRR: ldr r0, [pc, #4]; movs r1, #0x20; str r1, [r0, #0x18]; b .
        let pc5 = build_thumb_image(
            SLOT_A_BASE,
            Some(APP_MARKER),
            &[0x4801, 0x2120, 0x6181, 0xe7fe],
            &[GPIOC_BASE],
        );
        assert!(verify_binary(Policy::App, SLOT_A_BASE, &pc5).is_err());

        // GPIOD_AFRL: ldr r0, [pc, #4]; movs r1, #1; str r1, [r0, #0x20]; b .
        let afrl = build_thumb_image(
            SLOT_A_BASE,
            Some(APP_MARKER),
            &[0x4801, 0x2101, 0x6201, 0xe7fe],
            &[GPIOD_BASE],
        );
        assert!(verify_binary(Policy::App, SLOT_A_BASE, &afrl).is_err());

        // FLASH_CTRL constant in app
        let flash = build_thumb_image(
            SLOT_A_BASE,
            Some(APP_MARKER),
            &[0x4801, 0x2101, 0x6001, 0xe7fe],
            &[FLASH_CTRL_BASE],
        );
        assert!(verify_binary(Policy::App, SLOT_A_BASE, &flash).is_err());
    }

    #[test]
    fn standalone_rejects_option_bytes_keys_optkeyr_and_flash_cr_option_bits() {
        // Raw C-style binary (no PVLDR001 marker!) referencing Option Byte unlock key via literal pool.
        let key_img = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[OPT_KEY1]);
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &key_img).is_err());

        // FLASH_OPTKEYR literal
        let optkeyr = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[FLASH_OPTKEYR]);
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &optkeyr).is_err());

        // Option Bytes address literal
        let optaddr = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[OPT_BYTES_BASE]);
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &optaddr).is_err());

        // Computed Option Bytes write without literal:
        // ldr r0, [pc, #8] (0x1fff_f7f0); adds r0, #0x10; movs r1, #0xcc; strh r1, [r0, #0]; b .
        let computed = build_thumb_image(
            FLASH_BASE,
            None,
            &[0x4802, 0x3010, 0x21cc, 0x8001, 0xe7fe, 0x46c0],
            &[OPT_BYTES_BASE - 0x10],
        );
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &computed).is_err());

        // FLASH_CR write with OPTPG (0x10):
        // ldr r0, [pc, #4]; movs r1, #0x10; str r1, [r0, #0x10]; b .
        let flash_cr = build_thumb_image(
            FLASH_BASE,
            None,
            &[0x4801, 0x2110, 0x6101, 0xe7fe],
            &[FLASH_CTRL_BASE],
        );
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &flash_cr).is_err());
    }

    #[test]
    fn standalone_allows_normal_gpio_and_rejects_swd_pin_reconfiguration() {
        // Safe GPIOD RMW for PD1/PD6 (preserves PD5 SWDIO):
        // ldr r0, [pc, #8]; ldr r1, [r0, #0]; ldr r2, [pc, #8]; bics r1, r2; str r1, [r0, #0]; b .
        let safe_pd1 = build_thumb_image(
            FLASH_BASE,
            None,
            &[0x4802, 0x6801, 0x4a02, 0x4391, 0x6001, 0xe7fe],
            &[GPIOD_BASE, 0x0000_300c],
        );
        verify_binary(Policy::Standalone, FLASH_BASE, &safe_pd1).unwrap();

        // Unsafe GPIOD RMW clearing PD5 (SWDIO, bits 11:10 = 0x0c00):
        let bad_pd5 = build_thumb_image(
            FLASH_BASE,
            None,
            &[0x4802, 0x6801, 0x4a02, 0x4391, 0x6001, 0xe7fe],
            &[GPIOD_BASE, 0x0000_0c00],
        );
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &bad_pd5).is_err());

        // Unsafe GPIOB direct MODER overwrite clearing PB5 (SWCLK):
        let bad_swclk = build_thumb_image(
            FLASH_BASE,
            None,
            &[0x4801, 0x2100, 0x6001, 0xe7fe],
            &[GPIOB_BASE],
        );
        assert!(verify_binary(Policy::Standalone, FLASH_BASE, &bad_swclk).is_err());

        // Safe HSI trim read constant 0x1FFF_F820 is allowed in standalone
        let hsi_trim = build_thumb_image(
            FLASH_BASE,
            Some(LOADER_MARKER),
            &[0x4801, 0x6801, 0xe7fe, 0x46c0],
            &[0x1fff_f820],
        );
        verify_binary(Policy::Standalone, FLASH_BASE, &hsi_trim).unwrap();
    }

    #[test]
    fn verifies_real_built_firmware_binaries_if_present() {
        let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let root = manifest_dir.parent().and_then(|p| p.parent()).unwrap();
        let candidates = [
            root.join("target/devenv-rust-1.101.0/thumbv6m-none-eabi/release"),
            root.join("target/devenv-rust-1.100.1/thumbv6m-none-eabi/release"),
            std::path::PathBuf::from(
                "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.101.0/thumbv6m-none-eabi/release",
            ),
            std::path::PathBuf::from(
                "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.100.1/thumbv6m-none-eabi/release",
            ),
        ];
        for dir in candidates {
            let loader_p = dir.join("lcm-loader.bin");
            let a_p = dir.join("lcm-a.bin");
            let b_p = dir.join("lcm-b.bin");
            if loader_p.exists() && a_p.exists() && b_p.exists() {
                let loader = std::fs::read(&loader_p).unwrap();
                let a = std::fs::read(&a_p).unwrap();
                let b = std::fs::read(&b_p).unwrap();
                verify_binary(Policy::Standalone, FLASH_BASE, &loader)
                    .expect("real lcm-loader.bin must pass Standalone audit");
                verify_binary(Policy::App, SLOT_A_BASE, &a)
                    .expect("real lcm-a.bin must pass App audit");
                verify_binary(Policy::App, SLOT_B_BASE, &b)
                    .expect("real lcm-b.bin must pass App audit");
            }
        }
    }
}
