//! Forbidden constant scanning and role-specific memory-write safety policy.

use super::Role;
use super::domain::Val;
use crate::hk32::{
    APP_FLASH_BASE, APP_FLASH_END, FLASH_ACR, FLASH_AR, FLASH_CR, FLASH_CR_FORBIDDEN_MASK,
    FLASH_CTRL_BASE, FLASH_CTRL_END, FLASH_KEYR, FLASH_OPTKEYR, FLASH_SR, GPIO_AFRH, GPIO_AFRL,
    GPIO_BASE, GPIO_BRR, GPIO_BSRR, GPIO_END, GPIO_LCKR, GPIO_MODER, GPIO_ODR, GPIO_OSPEEDR,
    GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE, GPIOC_BASE, GPIOD_BASE, OPT_BYTES_BASE as OPT_BYTES_START,
    OPT_BYTES_END, OPT_BYTES_WORD_END, OPT_KEY1, OPT_KEY2, PC5_BIT, RCC_BASE, RCC_END, SRAM_BASE,
    SRAM_END, SWD_MOD_MASK, SWD_OTYPE_MASK, SYSCFG_BASE, SYSCFG_END, SYSTICK_BASE, SYSTICK_END,
    USART1_BASE, USART1_END, USART1_ICR, USART1_TDR, overlaps_u32,
};
use anyhow::{Result, bail, ensure};

pub(super) fn scan_forbidden_words(base: u32, bytes: &[u8]) -> Result<()> {
    let mut off = 0;
    while off + 4 <= bytes.len() {
        let w = u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]]);
        let addr = base.wrapping_add(u32::try_from(off).unwrap_or(u32::MAX));
        if (OPT_BYTES_START..OPT_BYTES_WORD_END).contains(&w) {
            bail!("forbidden Option Bytes address constant {w:#010x} at {addr:#010x}");
        }
        match w {
            FLASH_OPTKEYR => {
                bail!("forbidden FLASH_OPTKEYR constant {w:#010x} at {addr:#010x}");
            }
            OPT_KEY1 | OPT_KEY2 => {
                bail!("forbidden Option Byte unlock key constant {w:#010x} at {addr:#010x}");
            }
            _ => {}
        }
        off += 4;
    }
    Ok(())
}

pub(super) fn check_store(
    role: Role,
    pc: u32,
    addr_val: &Val,
    width: u32,
    data: &Val,
) -> Result<()> {
    match addr_val {
        Val::Stack { offset: Some(off) } => {
            let start = i64::from(SRAM_END) + i64::from(*off);
            let end = start + i64::from(width);
            ensure!(
                start >= i64::from(SRAM_BASE) && end <= i64::from(SRAM_END),
                "store at {pc:#010x} via stack pointer escapes SRAM ({start:#x}..{end:#x})"
            );
            Ok(())
        }
        Val::SramRange { lo, hi } => {
            let end = hi
                .checked_add(width)
                .ok_or_else(|| anyhow::anyhow!("store address overflow at {pc:#010x}"))?;
            ensure!(
                *lo >= SRAM_BASE && end <= SRAM_END,
                "store at {pc:#010x} via SRAM range escapes SRAM ({lo:#010x}..{end:#010x})"
            );
            Ok(())
        }
        Val::OneOf(addrs) => {
            for &a in addrs {
                check_store_exact(role, pc, a, width, data)?;
            }
            Ok(())
        }
        Val::Num(n) => {
            if let Some(addr) = n.is_exact() {
                return check_store_exact(role, pc, addr, width, data);
            }
            let end =
                n.hi.checked_add(width)
                    .ok_or_else(|| anyhow::anyhow!("store range overflow at {pc:#010x}"))?;
            if n.lo >= SRAM_BASE && end <= SRAM_END {
                return Ok(());
            }
            if role == Role::Loader && n.lo >= APP_FLASH_BASE && end <= APP_FLASH_END {
                return Ok(());
            }
            bail!(
                "store at {pc:#010x} targets unprovable address range {:#010x}..{end:#010x}",
                n.lo
            );
        }
        _ => {
            bail!("store at {pc:#010x} targets unknown or unresolvable address ({addr_val:?})")
        }
    }
}

pub(super) fn check_store_exact(
    role: Role,
    pc: u32,
    addr: u32,
    width: u32,
    data: &Val,
) -> Result<()> {
    let end = addr
        .checked_add(width)
        .ok_or_else(|| anyhow::anyhow!("store address overflow at {pc:#010x}"))?;

    // Unconditionally forbidden in both roles: Option Bytes & FLASH_OPTKEYR.
    if overlaps_u32(addr, end, OPT_BYTES_START, OPT_BYTES_END) {
        bail!("forbidden write to Option Bytes at {addr:#010x} (pc {pc:#010x})");
    }
    if overlaps_u32(addr, end, FLASH_OPTKEYR, FLASH_OPTKEYR + 4) {
        bail!("forbidden write to FLASH_OPTKEYR at {addr:#010x} (pc {pc:#010x})");
    }

    // SRAM allowed in both roles.
    if addr >= SRAM_BASE && end <= SRAM_END {
        return Ok(());
    }

    match role {
        Role::App => check_app_store(pc, addr, width, end),
        Role::Loader => check_loader_store(pc, addr, width, end, data),
    }
}

fn check_app_store(pc: u32, addr: u32, width: u32, end: u32) -> Result<()> {
    const GPIOA_BSRR: u32 = GPIOA_BASE + GPIO_BSRR;
    const GPIOA_BRR: u32 = GPIOA_BASE + GPIO_BRR;

    if width == 4 && matches!(addr, GPIOA_BSRR | GPIOA_BRR | USART1_ICR | USART1_TDR) {
        return Ok(());
    }
    if width == 4 && addr >= SYSTICK_BASE && end <= SYSTICK_END {
        return Ok(());
    }
    if overlaps_u32(addr, end, FLASH_CTRL_BASE, FLASH_CTRL_END) {
        bail!("app forbidden write to FLASH controller {addr:#010x} (pc {pc:#010x})");
    }
    if overlaps_u32(addr, end, GPIO_BASE, GPIO_END) {
        bail!("app forbidden write to GPIO register {addr:#010x} (pc {pc:#010x})");
    }
    if overlaps_u32(addr, end, RCC_BASE, RCC_END) {
        bail!("app forbidden write to RCC {addr:#010x} (pc {pc:#010x})");
    }
    if overlaps_u32(addr, end, SYSCFG_BASE, SYSCFG_END) {
        bail!("app forbidden write to SYSCFG {addr:#010x} (pc {pc:#010x})");
    }
    bail!("app forbidden write to {addr:#010x}..{end:#010x} (pc {pc:#010x})");
}

fn check_loader_store(pc: u32, addr: u32, width: u32, end: u32, data: &Val) -> Result<()> {
    // Application flash slots (0x0800_2000..0x0800_4000) for program().
    if addr >= APP_FLASH_BASE && end <= APP_FLASH_END {
        return Ok(());
    }
    // RCC, USART1, SysTick.
    if (addr >= RCC_BASE && end <= RCC_END)
        || (addr >= USART1_BASE && end <= USART1_END)
        || (addr >= SYSTICK_BASE && end <= SYSTICK_END)
    {
        return Ok(());
    }
    // FLASH controller: only ACR, KEYR, SR, CR (with forbidden bits proven 0), AR.
    if overlaps_u32(addr, end, FLASH_CTRL_BASE, FLASH_CTRL_END) {
        if width != 4 {
            bail!("loader non-word write to FLASH controller {addr:#010x} (pc {pc:#010x})");
        }
        return match addr {
            FLASH_ACR | FLASH_KEYR | FLASH_SR | FLASH_AR => Ok(()),
            FLASH_CR => {
                let may1 = data.as_num().may1;
                ensure!(
                    (may1 & FLASH_CR_FORBIDDEN_MASK) == 0,
                    "loader write to FLASH_CR at {pc:#010x} may set forbidden option bits ({may1:#010x} & {FLASH_CR_FORBIDDEN_MASK:#06x})"
                );
                Ok(())
            }
            _ => bail!("loader forbidden write to FLASH register {addr:#010x} (pc {pc:#010x})"),
        };
    }
    // GPIO registers.
    if overlaps_u32(addr, end, GPIO_BASE, GPIO_END) {
        if width != 4 {
            bail!("loader non-word write to GPIO {addr:#010x} (pc {pc:#010x})");
        }
        let port_base = addr & !0x3ff;
        let offset = addr & 0x3ff;
        return match (port_base, offset) {
            (GPIOA_BASE, GPIO_BSRR | GPIO_BRR | GPIO_LCKR)
            | (GPIOC_BASE, GPIO_MODER | GPIO_PUPDR | GPIO_BRR | GPIO_LCKR)
            | (GPIOD_BASE, GPIO_MODER | GPIO_OTYPER | GPIO_AFRL | GPIO_LCKR) => Ok(()),
            (GPIOA_BASE, GPIO_MODER | GPIO_OSPEEDR | GPIO_PUPDR) => {
                check_swd_preserved(pc, addr, data, SWD_MOD_MASK)
            }
            (GPIOA_BASE, GPIO_OTYPER) => check_swd_preserved(pc, addr, data, SWD_OTYPE_MASK),
            (GPIOA_BASE, GPIO_AFRH) => {
                bail!("loader forbidden write to GPIOA_AFRH (SWD pins) at {pc:#010x}")
            }
            (GPIOC_BASE, GPIO_BSRR | GPIO_ODR) => {
                let pc5_may_set = match data {
                    Val::RegMod {
                        addr: raddr,
                        mod_mask,
                        must0,
                        ..
                    } if *raddr == addr && offset == GPIO_ODR => {
                        (*mod_mask & PC5_BIT) != 0 && (*must0 & PC5_BIT) == 0
                    }
                    _ => (data.as_num().may1 & PC5_BIT) != 0,
                };
                ensure!(
                    !pc5_may_set,
                    "loader write to GPIOC {addr:#010x} at {pc:#010x} may assert PC5 (charging)"
                );
                Ok(())
            }
            _ => bail!("loader forbidden write to GPIO register {addr:#010x} (pc {pc:#010x})"),
        };
    }
    bail!("loader forbidden write to {addr:#010x}..{end:#010x} (pc {pc:#010x})");
}

fn check_swd_preserved(pc: u32, addr: u32, data: &Val, swd_mask: u32) -> Result<()> {
    match data {
        Val::RegMod {
            addr: src_addr,
            mod_mask,
            ..
        } if *src_addr == addr && (*mod_mask & swd_mask) == 0 => Ok(()),
        _ => bail!(
            "loader write to {addr:#010x} at {pc:#010x} does not preserve SWD pin bits ({swd_mask:#010x})"
        ),
    }
}
