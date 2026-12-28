//! Static ARMv6-M (Thumb-1) binary safety verifier for `HK32F030MF4P6`
//! firmware images (regular C/ALCM firmware, dual-slot loader, and dual-slot
//! applications).
//!
//! ## Scope and threat model
//!
//! This verifier is a fast, compiler-agnostic **static safety net** against
//! accidental bricking bugs in normal C and Rust builds:
//! - Writes to HK32 Option Bytes (`0x1FFF_F800..0x1FFF_F818`), `FLASH_OPTKEYR`,
//!   or `FLASH_CR` option-byte bits (`OPTPG`, `OPTER`, `OPTWRE`, `OBL_LAUNCH`).
//! - Accidental reconfiguration of SWD debug pins (`PD5` SWDIO, `PB5` SWCLK,
//!   and `PA13`/`PA14`) in [`Policy::Standalone`] images.
//! - Any GPIO configuration write, `FLASH`/`RCC`/`SYSCFG` write, or `GPIOC`
//!   output write (`PC5` charging) in [`Policy::App`] images.
//!
//! It is **not** a sandbox against deliberate adversarial obfuscation (for
//! example, runtime-synthesized addresses from arbitrary control flow, indirect
//! function-pointer tables, or cross-block register state).
//!
//! ## Passes
//!
//! 1. `collect_pools_and_blocks` decodes instructions via `thumb` to
//!    find PC-relative literal-pool words and basic-block entry points.
//! 2. `scan_forbidden_constants` checks 4-byte-aligned literal-pool and
//!    non-code data words for forbidden addresses and unlock keys (skipping
//!    non-pool instruction pairs to avoid false positives).
//! 3. `scan_thumb_blocks` walks each basic block tracking constant values and
//!    read-modify-write bit masks, rejecting forbidden MMIO stores.

use crate::hk32::{
    FLASH_CR, FLASH_CR_FORBIDDEN_MASK, FLASH_CTRL_BASE, FLASH_CTRL_END, FLASH_OPTKEYR, GPIO_AFRH,
    GPIO_AFRL, GPIO_BASE, GPIO_BSRR, GPIO_END, GPIO_LCKR, GPIO_MODER, GPIO_ODR, GPIO_OSPEEDR,
    GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE, HK32_SWD_AFRL_MASK,
    HK32_SWD_MOD_MASK, HK32_SWD_MODER_AF, HK32_SWD_OTYPE_MASK, IWDG_BASE, IWDG_END,
    IWDG_KEY_RELOAD, IWDG_KR, OPT_BYTES_BASE, OPT_BYTES_END, OPT_BYTES_WORD_END, OPT_KEY1,
    OPT_KEY2, RCC_BASE, RCC_END, SWD_AFRH_MASK, SWD_MOD_MASK, SWD_MODER_AF, SWD_OTYPE_MASK,
    SYSCFG_BASE, SYSCFG_END, overlaps_u32,
};
use crate::thumb::{self, AluOp, ExtendOp, Insn, ShiftOp};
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
    const fn fresh_load(addr: u32) -> Self {
        Self::RegMod {
            addr,
            mod_mask: 0,
            must1: 0,
            must0: 0,
        }
    }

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

fn decode_at(bytes: &[u8], code_end: usize, off: usize, pc: u32) -> (Insn, usize) {
    let hw1 = read_u16_le(bytes, off);
    let hw2 = (off + 4 <= code_end).then(|| read_u16_le(bytes, off + 2));
    thumb::decode(pc, hw1, hw2)
}

fn mark_block_target(
    target: Option<u32>,
    base: u32,
    end: u32,
    code_start: usize,
    code_end: usize,
    is_block: &mut [bool],
) {
    if let Some(addr) = target
        && addr >= base
        && addr < end
    {
        let toff = (addr - base) as usize;
        if toff >= code_start && toff < code_end {
            is_block[toff] = true;
        }
    }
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

/// Pass 1: find PC-relative literal pools and basic-block entry offsets.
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

    // Every exception/interrupt vector points to a basic-block entry.
    let max_vectors = (bytes.len() / 4).min(48);
    for idx in 1..max_vectors {
        let vec = read_u32_le(bytes, idx * 4);
        if vec & 1 == 1 {
            mark_block_target(
                Some(vec & !1),
                base,
                end,
                code_start,
                code_end,
                &mut is_block,
            );
        }
    }

    let mut off = code_start;
    while off + 2 <= code_end {
        if is_pool[off] {
            off += 2;
            continue;
        }
        let pc = base + u32::try_from(off).unwrap_or(0);
        let (insn, len) = decode_at(bytes, code_end, off, pc);
        match insn {
            Insn::LdrLiteral { pool_addr, .. } => {
                if pool_addr >= base && pool_addr.checked_add(4).is_some_and(|p_end| p_end <= end) {
                    let poff = (pool_addr - base) as usize;
                    is_pool[poff..poff + 4].fill(true);
                }
            }
            Insn::BranchLink { target } | Insn::Branch { target } => {
                // Target starts a new block; the instruction after a call or
                // unconditional branch must also start with fresh register state.
                mark_block_target(target, base, end, code_start, code_end, &mut is_block);
                if off + len < code_end {
                    is_block[off + len] = true;
                }
            }
            Insn::BranchCond { target } => {
                mark_block_target(target, base, end, code_start, code_end, &mut is_block);
            }
            _ => {}
        }
        off += len;
    }

    (is_pool, is_block)
}

fn eval_add_sub(lhs: Val, rhs: Val, sub: bool) -> Val {
    match (lhs.as_const(), rhs.as_const()) {
        (Some(a), Some(b)) => Val::Const(if sub {
            a.wrapping_sub(b)
        } else {
            a.wrapping_add(b)
        }),
        _ => Val::Unknown,
    }
}

fn eval_shift_imm(val: Val, op: ShiftOp, imm: u32) -> Val {
    val.as_const().map_or(Val::Unknown, |v| {
        Val::Const(match op {
            ShiftOp::Lsl => v.wrapping_shl(imm),
            ShiftOp::Lsr if imm == 0 => 0,
            ShiftOp::Lsr => v.wrapping_shr(imm),
            // In ARMv6-M, `ASRS #0` encodes a shift by 32, which fills with the sign bit.
            ShiftOp::Asr => {
                let sh = if imm == 0 { 31 } else { imm };
                v.cast_signed().wrapping_shr(sh).cast_unsigned()
            }
        })
    })
}

fn eval_alu_reg(op: AluOp, a: Val, b: Val) -> Val {
    match op {
        AluOp::And => b.as_const().map_or_else(
            || a.as_const().map_or(Val::Unknown, |m| b.and_mask(m)),
            |m| a.and_mask(m),
        ),
        AluOp::Eor => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => Val::Const(x ^ y),
            _ => Val::Unknown,
        },
        AluOp::Lsl => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => Val::Const(if (y & 0xff) >= 32 { 0 } else { x << (y & 0xff) }),
            _ => Val::Unknown,
        },
        AluOp::Lsr => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => Val::Const(if (y & 0xff) >= 32 { 0 } else { x >> (y & 0xff) }),
            _ => Val::Unknown,
        },
        AluOp::Asr => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => {
                let sh = (y & 0xff).min(31);
                Val::Const(x.cast_signed().wrapping_shr(sh).cast_unsigned())
            }
            _ => Val::Unknown,
        },
        AluOp::Rsb => b
            .as_const()
            .map_or(Val::Unknown, |y| Val::Const(0u32.wrapping_sub(y))),
        AluOp::Orr => b.as_const().map_or_else(
            || a.as_const().map_or(Val::Unknown, |m| b.or_mask(m)),
            |m| a.or_mask(m),
        ),
        AluOp::Mul => match (a.as_const(), b.as_const()) {
            (Some(x), Some(y)) => Val::Const(x.wrapping_mul(y)),
            _ => Val::Unknown,
        },
        AluOp::Bic => b.as_const().map_or(Val::Unknown, |m| a.and_mask(!m)),
        AluOp::Mvn => b.as_const().map_or(Val::Unknown, |y| Val::Const(!y)),
        // Flags-only instructions preserve the destination register.
        AluOp::Tst | AluOp::Cmp | AluOp::Cmn => a,
        AluOp::Adc | AluOp::Sbc | AluOp::Ror => Val::Unknown,
    }
}

fn eval_extend(op: ExtendOp, val: Val) -> Val {
    val.as_const().map_or(Val::Unknown, |v| {
        let bytes = v.to_le_bytes();
        Val::Const(match op {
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

/// Pass 3: walk each basic block tracking constants and MMIO read-modify-write
/// masks, rejecting any store that violates `policy`.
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
        let (insn, len) = decode_at(bytes, code_end, off, pc);
        step_insn(policy, base, end, bytes, pc, insn, &mut regs)?;
        off += len;
    }

    Ok(())
}

fn step_insn(
    policy: Policy,
    base: u32,
    end: u32,
    bytes: &[u8],
    pc: u32,
    insn: Insn,
    regs: &mut [Val; 16],
) -> Result<()> {
    match insn {
        Insn::MovImm { rd, imm } => regs[rd] = Val::Const(imm),
        Insn::AddSubImm { rd, rn, imm, sub } => {
            regs[rd] = eval_add_sub(regs[rn], Val::Const(imm), sub);
        }
        Insn::AddSubReg { rd, rn, rm, sub } => {
            regs[rd] = eval_add_sub(regs[rn], regs[rm], sub);
        }
        Insn::ShiftImm { op, rd, rm, imm } => regs[rd] = eval_shift_imm(regs[rm], op, imm),
        Insn::AluReg { op, rd, rm } => regs[rd] = eval_alu_reg(op, regs[rd], regs[rm]),
        Insn::AddHigh { rd, rm } => regs[rd] = eval_add_sub(regs[rd], regs[rm], false),
        Insn::MovHigh { rd, rm } => regs[rd] = regs[rm],
        Insn::Extend { op, rd, rm } => regs[rd] = eval_extend(op, regs[rm]),
        Insn::Adr { rd, addr } => regs[rd] = Val::Const(addr),
        Insn::AddSpImm { rd } | Insn::LdrSp { rt: rd } => regs[rd] = Val::Unknown,
        Insn::StrSp { .. } | Insn::BranchCond { .. } | Insn::Other => {}
        Insn::LdrLiteral { rt, pool_addr } => {
            regs[rt] = if pool_addr >= base
                && pool_addr.checked_add(4).is_some_and(|p_end| p_end <= end)
            {
                Val::Const(read_u32_le(bytes, (pool_addr - base) as usize))
            } else {
                Val::Unknown
            };
        }
        Insn::LdrReg { rt, rn, rm, .. } => {
            regs[rt] = eval_add_sub(regs[rn], regs[rm], false)
                .as_const()
                .map_or(Val::Unknown, Val::fresh_load);
        }
        Insn::StrReg { rt, rn, rm, width } => {
            if let Some(addr) = eval_add_sub(regs[rn], regs[rm], false).as_const() {
                check_store(policy, pc, addr, width.bytes(), regs[rt])?;
            }
        }
        Insn::LdrImm { rt, rn, offset, .. } => {
            regs[rt] = regs[rn]
                .as_const()
                .map_or(Val::Unknown, |a| Val::fresh_load(a.wrapping_add(offset)));
        }
        Insn::StrImm {
            rt,
            rn,
            offset,
            width,
        } => {
            if let Some(addr) = regs[rn].as_const().map(|a| a.wrapping_add(offset)) {
                check_store(policy, pc, addr, width.bytes(), regs[rt])?;
            }
        }
        Insn::Pop { reg_mask, pop_pc } => {
            clear_low_regs(regs, reg_mask);
            if pop_pc {
                *regs = [Val::Unknown; 16];
            }
        }
        Insn::Ldmia { rn, reg_mask } => {
            clear_low_regs(regs, reg_mask);
            if reg_mask & (1 << rn) == 0 {
                let count = reg_mask.count_ones();
                regs[rn] = regs[rn]
                    .as_const()
                    .map_or(Val::Unknown, |a| Val::Const(a.wrapping_add(count * 4)));
            }
        }
        Insn::Stmia { rn, reg_mask } => {
            let mut cur = regs[rn].as_const();
            for (r, &val) in regs.iter().enumerate().take(8) {
                if reg_mask & (1 << r) != 0
                    && let Some(addr) = cur
                {
                    check_store(policy, pc, addr, 4, val)?;
                    cur = Some(addr.wrapping_add(4));
                }
            }
            regs[rn] = cur.map_or(Val::Unknown, Val::Const);
        }
        Insn::BranchLink { .. } => {
            check_helper_call(policy, pc, regs)?;
            regs[..4].fill(Val::Unknown);
            regs[12] = Val::Unknown;
        }
        Insn::BranchExchange { link: true } => regs[..4].fill(Val::Unknown),
        Insn::BranchExchange { link: false } | Insn::Branch { .. } => {
            *regs = [Val::Unknown; 16];
        }
    }
    Ok(())
}

fn clear_low_regs(regs: &mut [Val; 16], reg_mask: u8) {
    for (r, slot) in regs.iter_mut().enumerate().take(8) {
        if reg_mask & (1 << r) != 0 {
            *slot = Val::Unknown;
        }
    }
}

/// Check common helper-call conventions `field(reg, mask, value)` and
/// `write(reg, value)` when `r0` holds a known MMIO address.
fn check_helper_call(policy: Policy, pc: u32, regs: &[Val; 16]) -> Result<()> {
    if let Some(addr) = regs[0].as_const() {
        let val = match (regs[1].as_const(), regs[2].as_const()) {
            (Some(mask), Some(value)) => Val::RegMod {
                addr,
                mod_mask: mask | value,
                must1: value,
                must0: mask & !value,
            },
            (Some(value), None) => Val::Const(value),
            _ => Val::Unknown,
        };
        check_store(policy, pc, addr, 4, val)?;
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
        return check_app_store(pc, addr, end, val);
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

fn check_app_store(pc: u32, addr: u32, end: u32, val: Val) -> Result<()> {
    if overlaps_u32(addr, end, FLASH_CTRL_BASE, FLASH_CTRL_END) {
        bail!("app attempts forbidden write to FLASH controller ({addr:#010x}) at {pc:#010x}");
    }
    if overlaps_u32(addr, end, RCC_BASE, RCC_END) {
        bail!("app attempts forbidden write to RCC ({addr:#010x}) at {pc:#010x}");
    }
    if overlaps_u32(addr, end, SYSCFG_BASE, SYSCFG_END) {
        bail!("app attempts forbidden write to SYSCFG/IOMUX ({addr:#010x}) at {pc:#010x}");
    }
    if overlaps_u32(addr, end, IWDG_BASE, IWDG_END)
        && (addr != IWDG_KR || !matches!(val, Val::Const(IWDG_KEY_RELOAD)))
    {
        bail!("app attempts forbidden write to IWDG ({addr:#010x}) at {pc:#010x}");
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
        if port_base == GPIOC_BASE {
            if reg_off == GPIO_ODR {
                bail!("app attempts forbidden GPIOC_ODR write ({addr:#010x}) at {pc:#010x}");
            }
            if reg_off == GPIO_BSRR {
                // Allow PC6 (LED_F) and PC7 (LED_B) light enables, but strictly
                // forbid setting PC5 (bit 5, charge MOSFET) or writing an unknown mask.
                match val {
                    Val::Const(v) if (v & (1 << 5)) == 0 => {}
                    _ => bail!(
                        "app attempts forbidden GPIOC_BSRR write (may set PC5 charge gate) at {pc:#010x}"
                    ),
                }
            }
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
mod tests;
