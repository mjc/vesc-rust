//! Deterministic, fail-closed ARMv6-M (Thumb-1) static write/branch verifier.

use anyhow::{Result, bail, ensure};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const APP_FLASH_BASE: u32 = 0x0800_2000;
const APP_FLASH_END: u32 = 0x0800_4000;
const SLOT_A_BASE: u32 = 0x0800_2000;
const SLOT_B_BASE: u32 = 0x0800_3000;

const SRAM_BASE: u32 = 0x2000_0000;
const SRAM_END: u32 = 0x2000_0800;

const OPT_BYTES_START: u32 = 0x1fff_f800;
const OPT_BYTES_WORD_END: u32 = 0x1fff_f818;
const OPT_BYTES_END: u32 = 0x2000_0000;

const FLASH_CTRL_BASE: u32 = 0x4002_2000;
const FLASH_CTRL_END: u32 = 0x4002_2400;
const FLASH_ACR: u32 = 0x4002_2000;
const FLASH_KEYR: u32 = 0x4002_2004;
const FLASH_OPTKEYR: u32 = 0x4002_2008;
const FLASH_SR: u32 = 0x4002_200c;
const FLASH_CR: u32 = 0x4002_2010;
const FLASH_AR: u32 = 0x4002_2014;
/// `OPTPG (1<<4) | OPTER (1<<5) | OPTWRE (1<<9) | OBL_LAUNCH (1<<13)`.
const FLASH_CR_FORBIDDEN_MASK: u32 = 0x2230;

const OPT_KEY1: u32 = 0x0819_2a3b;
const OPT_KEY2: u32 = 0x4c5d_6e7f;

const RCC_BASE: u32 = 0x4002_1000;
const RCC_END: u32 = 0x4002_1400;
const USART1_BASE: u32 = 0x4001_3800;
const USART1_END: u32 = 0x4001_3c00;
const USART1_ICR: u32 = 0x4001_3820;
const USART1_TDR: u32 = 0x4001_3828;
const SYSTICK_BASE: u32 = 0xe000_e010;
const SYSTICK_END: u32 = 0xe000_e020;

const GPIO_BASE: u32 = 0x4800_0000;
const GPIO_END: u32 = 0x4800_1800;
const GPIOA_BASE: u32 = 0x4800_0000;
const GPIOC_BASE: u32 = 0x4800_0800;
const GPIOD_BASE: u32 = 0x4800_0c00;

const GPIO_MODER: u32 = 0x00;
const GPIO_OTYPER: u32 = 0x04;
const GPIO_OSPEEDR: u32 = 0x08;
const GPIO_PUPDR: u32 = 0x0c;
const GPIO_ODR: u32 = 0x14;
const GPIO_BSRR: u32 = 0x18;
const GPIO_LCKR: u32 = 0x1c;
const GPIO_AFRL: u32 = 0x20;
const GPIO_AFRH: u32 = 0x24;
const GPIO_BRR: u32 = 0x28;

/// `PA13` (bits 26..=27) and `PA14` (bits 28..=29) in `MODER`/`OSPEEDR`/`PUPDR`.
const SWD_MOD_MASK: u32 = 0x3c00_0000;
/// `PA13` (bit 13) and `PA14` (bit 14) in `OTYPER`.
const SWD_OTYPE_MASK: u32 = 0x6000;
/// `PC5` (bit 5) in `GPIOC_ODR`/`GPIOC_BSRR`.
const PC5_BIT: u32 = 1 << 5;

const VECTORS_LEN: usize = 192;
const MARKER_LEN: usize = 8;
const CODE_OFFSET: usize = VECTORS_LEN + MARKER_LEN;

const MAX_CALL_DEPTH: usize = 16;
const MAX_SET_ELEMS: usize = 96;
const MAX_LARGE_SET_ELEMS: usize = 8;
const MAX_BLOCK_VISITS: usize = 320;
const MAX_TOTAL_STEPS: usize = 500_000;
const MAX_RAMCODE_SIZE: usize = 256;

fn fits_one_of(vals: &[u32]) -> bool {
    vals.len() <= MAX_LARGE_SET_ELEMS
        || (vals.len() <= MAX_SET_ELEMS
            && vals
                .first()
                .zip(vals.last())
                .is_some_and(|(&lo, &hi)| hi.saturating_sub(lo) <= 256))
}

/// Image privilege role enforced by [`verify_binary`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Protected recovery loader (`lcm-loader`).
    Loader,
    /// Slot-specific application (`lcm-a` or `lcm-b`).
    App,
}

/// Statically verify an ARMv6-M (Thumb-1) LCM firmware binary.
///
/// Scans all 32-bit aligned words for forbidden Option Byte constants, then
/// performs a fail-closed abstract interpretation over all code reachable from
/// the vector table (plus any copied `.ramcode` in `Role::Loader`).
pub fn verify_binary(role: Role, base: u32, bytes: &[u8]) -> Result<()> {
    ensure!(
        bytes.len() >= CODE_OFFSET + 2,
        "image too short for Thumb-1 verification ({} bytes)",
        bytes.len()
    );
    let end = base
        .checked_add(bytes.len() as u32)
        .ok_or_else(|| anyhow::anyhow!("image base/size overflow"))?;
    let code_start = base
        .checked_add(CODE_OFFSET as u32)
        .ok_or_else(|| anyhow::anyhow!("image code start overflow"))?;

    scan_forbidden_words(base, bytes)?;

    // Collect unique vector entry points.
    let mut entries = BTreeSet::new();
    for index in 1..(VECTORS_LEN / 4) {
        let vec = read_u32_le(bytes, index * 4)?;
        ensure!(
            vec & 1 == 1,
            "vector entry {index} ({vec:#010x}) is not a Thumb address"
        );
        let target = vec & !1;
        ensure!(
            target >= code_start && target + 2 <= end,
            "vector entry {index} ({target:#010x}) outside code range {code_start:#010x}..{end:#010x}"
        );
        entries.insert(target);
    }

    let mut ctx = Verifier {
        role,
        base,
        end,
        code_start,
        bytes,
        ramcode: None,
        steps: 0,
        func_summaries: BTreeMap::new(),
        active_funcs: BTreeSet::new(),
    };

    for entry in entries {
        let init = State::initial();
        let _ = ctx.verify_func(entry, init, 0)?;
    }
    Ok(())
}

fn scan_forbidden_words(base: u32, bytes: &[u8]) -> Result<()> {
    let mut off = 0;
    while off + 4 <= bytes.len() {
        let w = u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]]);
        let addr = base.wrapping_add(off as u32);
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

fn read_u32_le(bytes: &[u8], off: usize) -> Result<u32> {
    let s = bytes
        .get(off..off + 4)
        .ok_or_else(|| anyhow::anyhow!("read out of image bounds at {off:#x}"))?;
    Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// Abstract numeric value combining tristate bits (`must1`/`may1`) and unsigned interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct Num {
    must1: u32,
    may1: u32,
    lo: u32,
    hi: u32,
}

impl Num {
    const TOP: Self = Self {
        must1: 0,
        may1: u32::MAX,
        lo: 0,
        hi: u32::MAX,
    };

    const fn exact(v: u32) -> Self {
        Self {
            must1: v,
            may1: v,
            lo: v,
            hi: v,
        }
    }

    fn normalize(mut self) -> Self {
        // Keep must1 <= may1.
        self.may1 |= self.must1;
        // Clamp interval with trivial bit bounds.
        if self.lo < self.must1 {
            self.lo = self.must1;
        }
        if self.hi > self.may1 {
            self.hi = self.may1;
        }
        if self.lo > self.hi {
            // Inconsistent (should not happen for valid inputs); fall back to bit-only bounds.
            self.lo = self.must1;
            self.hi = self.may1;
        }
        if self.lo == self.hi {
            self.must1 = self.lo;
            self.may1 = self.lo;
        } else {
            // Tighten may1 upper bits from hi.
            let msb_mask = if self.hi == u32::MAX {
                u32::MAX
            } else {
                let bits = 32 - self.hi.leading_zeros();
                if bits == 32 {
                    u32::MAX
                } else {
                    (1u32 << bits) - 1
                }
            };
            self.may1 &= msb_mask;
            // Tighten must1 common prefix when lo and hi share leading bits.
            let diff = self.lo ^ self.hi;
            let prefix_mask = if diff == 0 {
                u32::MAX
            } else {
                let k = 32 - diff.leading_zeros();
                if k >= 32 { 0 } else { !((1u32 << k) - 1) }
            };
            self.must1 |= self.lo & prefix_mask;
            self.may1 &= self.lo | !prefix_mask;
            self.may1 |= self.must1;
        }
        self
    }

    fn is_exact(self) -> Option<u32> {
        if self.lo == self.hi {
            Some(self.lo)
        } else if self.must1 == self.may1 {
            Some(self.must1)
        } else {
            None
        }
    }

    fn join(self, other: Self) -> Self {
        Self {
            must1: self.must1 & other.must1,
            may1: self.may1 | other.may1,
            lo: self.lo.min(other.lo),
            hi: self.hi.max(other.hi),
        }
        .normalize()
    }

    fn add(self, rhs: Self) -> Self {
        if let (Some(a), Some(b)) = (self.is_exact(), rhs.is_exact()) {
            return Self::exact(a.wrapping_add(b));
        }
        // If no carry is possible between any two bits, add == or!
        let (must1, may1) = if (self.may1 & rhs.may1) == 0 {
            (self.must1 | rhs.must1, self.may1 | rhs.may1)
        } else {
            (0, u32::MAX)
        };
        let (lo, hi) = match (self.lo.checked_add(rhs.lo), self.hi.checked_add(rhs.hi)) {
            (Some(l), Some(h)) => (l, h),
            _ => (0, u32::MAX),
        };
        Self {
            must1,
            may1,
            lo,
            hi,
        }
        .normalize()
    }

    fn sub(self, rhs: Self) -> Self {
        if let (Some(a), Some(b)) = (self.is_exact(), rhs.is_exact()) {
            return Self::exact(a.wrapping_sub(b));
        }
        if let (Some(l), Some(h)) = (self.lo.checked_sub(rhs.hi), self.hi.checked_sub(rhs.lo)) {
            Self {
                must1: 0,
                may1: u32::MAX,
                lo: l,
                hi: h,
            }
            .normalize()
        } else {
            Self::TOP
        }
    }

    fn and(self, rhs: Self) -> Self {
        let must1 = self.must1 & rhs.must1;
        let may1 = self.may1 & rhs.may1;
        Self {
            must1,
            may1,
            lo: must1,
            hi: may1,
        }
        .normalize()
    }

    fn or(self, rhs: Self) -> Self {
        let must1 = self.must1 | rhs.must1;
        let may1 = self.may1 | rhs.may1;
        Self {
            must1,
            may1,
            lo: self.lo.max(rhs.lo).max(must1),
            hi: may1,
        }
        .normalize()
    }

    fn xor(self, rhs: Self) -> Self {
        if let (Some(a), Some(b)) = (self.is_exact(), rhs.is_exact()) {
            return Self::exact(a ^ b);
        }
        let must0_a = !self.may1;
        let must0_b = !rhs.may1;
        let must1 = (self.must1 & must0_b) | (must0_a & rhs.must1);
        let may1 = (self.may1 & !rhs.must1) | (!self.must1 & rhs.may1);
        Self {
            must1,
            may1,
            lo: must1,
            hi: may1,
        }
        .normalize()
    }

    fn bic(self, rhs: Self) -> Self {
        let not_rhs = Self {
            must1: !rhs.may1,
            may1: !rhs.must1,
            lo: 0,
            hi: u32::MAX,
        };
        self.and(not_rhs)
    }

    fn not(self) -> Self {
        if let Some(a) = self.is_exact() {
            return Self::exact(!a);
        }
        let must1 = !self.may1;
        let may1 = !self.must1;
        Self {
            must1,
            may1,
            lo: must1,
            hi: may1,
        }
        .normalize()
    }

    fn shl(self, shift: u32) -> Self {
        if shift == 0 {
            return self;
        }
        if shift >= 32 {
            return Self::exact(0);
        }
        if let Some(a) = self.is_exact() {
            return Self::exact(a << shift);
        }
        let hi_shifted = if self.hi <= (u32::MAX >> shift) {
            (self.lo << shift, self.hi << shift)
        } else {
            (0, u32::MAX)
        };
        Self {
            must1: self.must1 << shift,
            may1: self.may1 << shift,
            lo: hi_shifted.0,
            hi: hi_shifted.1,
        }
        .normalize()
    }

    fn lsr(self, shift: u32) -> Self {
        if shift == 0 {
            return self;
        }
        if shift >= 32 {
            return Self::exact(0);
        }
        if let Some(a) = self.is_exact() {
            return Self::exact(a >> shift);
        }
        Self {
            must1: self.must1 >> shift,
            may1: self.may1 >> shift,
            lo: self.lo >> shift,
            hi: self.hi >> shift,
        }
        .normalize()
    }

    fn asr(self, shift: u32) -> Self {
        if shift == 0 {
            return self;
        }
        let s = shift.min(31);
        if let Some(a) = self.is_exact() {
            return Self::exact(((a as i32) >> s) as u32);
        }
        Self::TOP
    }
}

/// Abstract value lattice for ARMv6-M registers and stack slots.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum Val {
    Num(Num),
    /// Sorted, deduplicated small set of exact values (length 2..=MAX_SET_ELEMS).
    OneOf(Vec<u32>),
    /// Value derived from reading `addr`, tracking bits modified/set/cleared.
    RegMod {
        addr: u32,
        mod_mask: u32,
        must1: u32,
        must0: u32,
    },
    /// Pointer into SRAM stack frame. `offset` is signed offset from initial MSP (`0x2000_0800`).
    Stack {
        offset: Option<i32>,
    },
    /// Pointer into SRAM outside known exact SP offset.
    SramRange {
        lo: u32,
        hi: u32,
    },
    /// Saved link register / return sentinel.
    ReturnAddr,
    /// Authenticated app slot entry vector read from `[0x0800_2004]` or `[0x0800_3004]`.
    AppEntry,
    /// Completely unknown scalar or pointer.
    Unknown,
}

impl Val {
    const fn exact(v: u32) -> Self {
        Self::Num(Num::exact(v))
    }

    fn as_exact(&self) -> Option<u32> {
        match self {
            Self::Num(n) => n.is_exact(),
            Self::Stack { offset: Some(off) } => {
                let addr = (SRAM_END as i64).checked_add(i64::from(*off))?;
                u32::try_from(addr).ok()
            }
            _ => None,
        }
    }

    fn as_num(&self) -> Num {
        match self {
            Self::Num(n) => *n,
            Self::OneOf(vs) => vs
                .iter()
                .copied()
                .map(Num::exact)
                .reduce(Num::join)
                .unwrap_or(Num::TOP),
            Self::Stack { offset: Some(off) } => {
                let addr = (SRAM_END as i64 + i64::from(*off)) as u32;
                Num::exact(addr)
            }
            Self::SramRange { lo, hi } => Num {
                must1: 0,
                may1: u32::MAX,
                lo: *lo,
                hi: *hi,
            }
            .normalize(),
            Self::RegMod { must1, must0, .. } => Num {
                must1: *must1,
                may1: !*must0,
                lo: 0,
                hi: u32::MAX,
            }
            .normalize(),
            _ => Num::TOP,
        }
    }

    fn join(&self, other: &Self) -> Self {
        if self == other {
            return self.clone();
        }
        match (self, other) {
            (Self::Unknown, _) | (_, Self::Unknown) => Self::Unknown,
            (Self::Num(a), Self::Num(b)) => {
                if let (Some(x), Some(y)) = (a.is_exact(), b.is_exact()) {
                    if x == y {
                        return Self::exact(x);
                    }
                    let mut v = vec![x, y];
                    v.sort_unstable();
                    return Self::OneOf(v);
                }
                Self::Num(a.join(*b))
            }
            (Self::OneOf(xs), Self::Num(n)) | (Self::Num(n), Self::OneOf(xs)) => {
                if let Some(y) = n.is_exact() {
                    let mut v = xs.clone();
                    if !v.contains(&y) {
                        v.push(y);
                        v.sort_unstable();
                    }
                    if fits_one_of(&v) {
                        return Self::OneOf(v);
                    }
                }
                Self::Num(self.as_num().join(*n))
            }
            (Self::OneOf(xs), Self::OneOf(ys)) => {
                let mut v = xs.clone();
                for &y in ys {
                    if !v.contains(&y) {
                        v.push(y);
                    }
                }
                v.sort_unstable();
                if fits_one_of(&v) {
                    Self::OneOf(v)
                } else {
                    Self::Num(self.as_num().join(other.as_num()))
                }
            }
            (
                Self::RegMod {
                    addr: a1,
                    mod_mask: m1,
                    must1: o1,
                    must0: z1,
                },
                Self::RegMod {
                    addr: a2,
                    mod_mask: m2,
                    must1: o2,
                    must0: z2,
                },
            ) if a1 == a2 => Self::RegMod {
                addr: *a1,
                mod_mask: m1 | m2,
                must1: o1 & o2,
                must0: z1 & z2,
            },
            (Self::Stack { offset: Some(a) }, Self::Stack { offset: Some(b) }) => {
                if a == b {
                    Self::Stack { offset: Some(*a) }
                } else {
                    let lo = SRAM_END.wrapping_add_signed((*a).min(*b));
                    let hi = SRAM_END.wrapping_add_signed((*a).max(*b));
                    if (SRAM_BASE..=SRAM_END).contains(&lo) && (SRAM_BASE..=SRAM_END).contains(&hi)
                    {
                        Self::SramRange { lo, hi }
                    } else {
                        Self::Stack { offset: None }
                    }
                }
            }
            (Self::Stack { .. }, Self::Stack { .. }) => Self::Stack { offset: None },
            (Self::SramRange { lo: l1, hi: h1 }, Self::SramRange { lo: l2, hi: h2 }) => {
                Self::SramRange {
                    lo: (*l1).min(*l2),
                    hi: (*h1).max(*h2),
                }
            }
            (Self::SramRange { lo, hi }, Self::Stack { offset: Some(off) })
            | (Self::Stack { offset: Some(off) }, Self::SramRange { lo, hi }) => {
                let addr = SRAM_END.wrapping_add_signed(*off);
                if (SRAM_BASE..=SRAM_END).contains(&addr) {
                    Self::SramRange {
                        lo: (*lo).min(addr),
                        hi: (*hi).max(addr),
                    }
                } else {
                    Self::Stack { offset: None }
                }
            }
            (Self::SramRange { .. }, Self::Stack { offset: None })
            | (Self::Stack { offset: None }, Self::SramRange { .. }) => {
                Self::Stack { offset: None }
            }
            _ => Self::Unknown,
        }
    }

    fn widen(&self, next: &Self) -> Self {
        let joined = self.join(next);
        match (self, &joined) {
            (Self::Num(a), Self::Num(j)) if a != j => {
                let lo = if j.lo < a.lo { 0 } else { j.lo };
                let hi = if j.hi > a.hi { u32::MAX } else { j.hi };
                Self::Num(
                    Num {
                        must1: j.must1,
                        may1: j.may1,
                        lo,
                        hi,
                    }
                    .normalize(),
                )
            }
            (_, Self::OneOf(_)) if self != &joined => {
                let n = joined.as_num();
                Self::Num(
                    Num {
                        must1: n.must1,
                        may1: n.may1,
                        lo: 0,
                        hi: u32::MAX,
                    }
                    .normalize(),
                )
            }
            (Self::SramRange { lo: l1, hi: h1 }, Self::SramRange { lo: l2, hi: h2 }) => {
                let lo = if l2 < l1 { SRAM_BASE } else { *l2 };
                let hi = if h2 > h1 { SRAM_END } else { *h2 };
                Self::SramRange { lo, hi }
            }
            _ => joined,
        }
    }

    fn add(&self, rhs: &Self) -> Self {
        // Stack/SRAM pointer arithmetic.
        if let Some(res) = pointer_add(self, rhs).or_else(|| pointer_add(rhs, self)) {
            return res;
        }
        // RegMod + disjoint constant (compiler emits `adds r3, r5, #val` after `bics`).
        if let Some(res) = regmod_add(self, rhs).or_else(|| regmod_add(rhs, self)) {
            return res;
        }
        if let (Self::OneOf(xs), Some(b)) = (self, rhs.as_exact()) {
            let mut v: Vec<u32> = xs.iter().map(|x| x.wrapping_add(b)).collect();
            v.sort_unstable();
            v.dedup();
            return if v.len() == 1 {
                Self::exact(v[0])
            } else {
                Self::OneOf(v)
            };
        }
        if let (Some(a), Self::OneOf(ys)) = (self.as_exact(), rhs) {
            let mut v: Vec<u32> = ys.iter().map(|y| a.wrapping_add(*y)).collect();
            v.sort_unstable();
            v.dedup();
            return if v.len() == 1 {
                Self::exact(v[0])
            } else {
                Self::OneOf(v)
            };
        }
        if matches!(self, Self::Unknown) || matches!(rhs, Self::Unknown) {
            return Self::Unknown;
        }
        Self::Num(self.as_num().add(rhs.as_num()))
    }

    fn sub(&self, rhs: &Self) -> Self {
        if let Self::Stack { offset: Some(off) } = self
            && let Some(d) = rhs.as_exact()
            && let Some(new_off) = off.checked_sub(d as i32)
        {
            return Self::Stack {
                offset: Some(new_off),
            };
        }
        if let (Self::OneOf(xs), Some(b)) = (self, rhs.as_exact()) {
            let mut v: Vec<u32> = xs.iter().map(|x| x.wrapping_sub(b)).collect();
            v.sort_unstable();
            v.dedup();
            return if v.len() == 1 {
                Self::exact(v[0])
            } else {
                Self::OneOf(v)
            };
        }
        if matches!(self, Self::Unknown) || matches!(rhs, Self::Unknown) {
            return Self::Unknown;
        }
        Self::Num(self.as_num().sub(rhs.as_num()))
    }

    fn or(&self, rhs: &Self) -> Self {
        if let Some(res) = regmod_or(self, rhs).or_else(|| regmod_or(rhs, self)) {
            return res;
        }
        if matches!(self, Self::Unknown) || matches!(rhs, Self::Unknown) {
            return Self::Num(self.as_num().or(rhs.as_num()));
        }
        Self::Num(self.as_num().or(rhs.as_num()))
    }

    fn bic(&self, rhs: &Self) -> Self {
        if let Self::RegMod {
            addr,
            mod_mask,
            must1,
            must0,
        } = self
            && let Some(mask) = rhs.as_exact()
        {
            return Self::RegMod {
                addr: *addr,
                mod_mask: mod_mask | mask,
                must1: must1 & !mask,
                must0: must0 | mask,
            };
        }
        Self::Num(self.as_num().bic(rhs.as_num()))
    }

    fn and(&self, rhs: &Self) -> Self {
        if let Self::RegMod {
            addr,
            mod_mask,
            must1,
            must0,
        } = self
            && let Some(mask) = rhs.as_exact()
        {
            let cleared = !mask;
            return Self::RegMod {
                addr: *addr,
                mod_mask: mod_mask | cleared,
                must1: must1 & mask,
                must0: must0 | cleared,
            };
        }
        if let Self::RegMod {
            addr,
            mod_mask,
            must1,
            must0,
        } = rhs
            && let Some(mask) = self.as_exact()
        {
            let cleared = !mask;
            return Self::RegMod {
                addr: *addr,
                mod_mask: mod_mask | cleared,
                must1: must1 & mask,
                must0: must0 | cleared,
            };
        }
        Self::Num(self.as_num().and(rhs.as_num()))
    }
}

fn pointer_add(ptr: &Val, off: &Val) -> Option<Val> {
    match ptr {
        Val::Stack { offset: Some(base) } => {
            if let Some(d) = off.as_exact() {
                let d_signed = i32::try_from(d).ok()?;
                let new_off = base.checked_add(d_signed)?;
                let addr = (SRAM_END as i64).checked_add(i64::from(new_off))?;
                if (i64::from(SRAM_BASE)..=i64::from(SRAM_END)).contains(&addr) {
                    return Some(Val::Stack {
                        offset: Some(new_off),
                    });
                }
            }
            let n = off.as_num();
            let base_addr = (SRAM_END as i64).checked_add(i64::from(*base))?;
            let lo = base_addr.checked_add(i64::from(n.lo))?;
            let hi = base_addr.checked_add(i64::from(n.hi))?;
            if lo >= i64::from(SRAM_BASE) && hi <= i64::from(SRAM_END) {
                return Some(Val::SramRange {
                    lo: lo as u32,
                    hi: hi as u32,
                });
            }
            None
        }
        Val::SramRange { lo: blo, hi: bhi } => {
            let n = off.as_num();
            let lo = u64::from(*blo).checked_add(u64::from(n.lo))?;
            let hi = u64::from(*bhi).checked_add(u64::from(n.hi))?;
            if lo >= u64::from(SRAM_BASE) && hi <= u64::from(SRAM_END) {
                return Some(Val::SramRange {
                    lo: lo as u32,
                    hi: hi as u32,
                });
            }
            None
        }
        _ => None,
    }
}

fn regmod_or(rm: &Val, val: &Val) -> Option<Val> {
    if let Val::RegMod {
        addr,
        mod_mask,
        must1,
        must0,
    } = rm
        && let Some(mask) = val.as_exact()
    {
        return Some(Val::RegMod {
            addr: *addr,
            mod_mask: mod_mask | mask,
            must1: must1 | mask,
            must0: must0 & !mask,
        });
    }
    None
}

fn regmod_add(rm: &Val, val: &Val) -> Option<Val> {
    if let Val::RegMod {
        addr,
        mod_mask,
        must1,
        must0,
    } = rm
        && let Some(c) = val.as_exact()
        && (must0 & c) == c
    {
        // All bits set by `c` are proven 0 in `rm`, so addition equals bitwise OR with no carry.
        return Some(Val::RegMod {
            addr: *addr,
            mod_mask: mod_mask | c,
            must1: must1 | c,
            must0: must0 & !c,
        });
    }
    None
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum CmpInfo {
    RegImm { reg: u8, imm: u32 },
    RegReg { lhs: u8, rhs: u8 },
}

/// Optional sound provenance tracking `reg` relative to a stack slot `slot`
/// holding an upper bound (`val < stack[slot]` or `val == stack[slot] + 1`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Rel {
    /// Register holds a value strictly less than register `reg`.
    LtReg(u8),
    /// Register holds `stack[slot] + 1`.
    SuccOfSlot(i32),
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct State {
    regs: [Val; 16],
    /// Word-aligned stack slots keyed by signed byte offset from initial MSP (`0x2000_0800`).
    stack: BTreeMap<i32, Val>,
    last_cmp: Option<CmpInfo>,
    /// Sound inductive strict-less-than facts: `(a, b)` means `stack[a] < stack[b]`.
    slot_lt: BTreeSet<(i32, i32)>,
    /// Sound facts `(slot, reg)` meaning `stack[slot] < regs[reg]`.
    slot_lt_reg: BTreeSet<(i32, u8)>,
    /// Stack slot that each register was most recently loaded verbatim from.
    reg_eq_slot: [Option<i32>; 16],
    /// Transient per-register provenance for propagating `slot_lt`.
    reg_rel: [Option<Rel>; 16],
}

impl State {
    fn initial() -> Self {
        let mut regs = std::array::from_fn(|_| Val::Unknown);
        regs[13] = Val::Stack { offset: Some(0) };
        regs[14] = Val::ReturnAddr;
        Self {
            regs,
            stack: BTreeMap::new(),
            last_cmp: None,
            slot_lt: BTreeSet::new(),
            slot_lt_reg: BTreeSet::new(),
            reg_eq_slot: [None; 16],
            reg_rel: [None; 16],
        }
    }

    fn join(&self, other: &Self, widen: bool) -> (Self, bool) {
        let mut changed = false;
        let regs = std::array::from_fn(|i| {
            let v = if widen {
                self.regs[i].widen(&other.regs[i])
            } else {
                self.regs[i].join(&other.regs[i])
            };
            if v != self.regs[i] {
                changed = true;
            }
            v
        });
        let mut stack = BTreeMap::new();
        for (&k, v1) in &self.stack {
            if let Some(v2) = other.stack.get(&k) {
                let v = if widen { v1.widen(v2) } else { v1.join(v2) };
                if v != *v1 {
                    changed = true;
                }
                if !matches!(v, Val::Unknown) {
                    stack.insert(k, v);
                }
            } else {
                changed = true;
            }
        }
        let last_cmp = if self.last_cmp == other.last_cmp {
            self.last_cmp.clone()
        } else {
            None
        };
        if last_cmp != self.last_cmp {
            changed = true;
        }
        let slot_lt: BTreeSet<(i32, i32)> =
            self.slot_lt.intersection(&other.slot_lt).copied().collect();
        if slot_lt.len() != self.slot_lt.len() {
            changed = true;
        }
        let slot_lt_reg: BTreeSet<(i32, u8)> = self
            .slot_lt_reg
            .intersection(&other.slot_lt_reg)
            .copied()
            .collect();
        if slot_lt_reg.len() != self.slot_lt_reg.len() {
            changed = true;
        }
        let mut out_rel = [None; 16];
        for i in 0..16 {
            let r = if self.reg_rel[i] == other.reg_rel[i] {
                self.reg_rel[i]
            } else if let (Some(Rel::LtReg(r)), None) = (self.reg_rel[i], other.reg_rel[i])
                && other.regs[i].as_num().hi < other.regs[r as usize].as_num().lo
            {
                Some(Rel::LtReg(r))
            } else if let (None, Some(Rel::LtReg(r))) = (self.reg_rel[i], other.reg_rel[i])
                && self.regs[i].as_num().hi < self.regs[r as usize].as_num().lo
            {
                Some(Rel::LtReg(r))
            } else {
                None
            };
            if r != self.reg_rel[i] {
                changed = true;
            }
            out_rel[i] = r;
        }
        let reg_eq_slot = std::array::from_fn(|i| {
            let s = if self.reg_eq_slot[i] == other.reg_eq_slot[i] {
                self.reg_eq_slot[i]
            } else {
                None
            };
            if s != self.reg_eq_slot[i] {
                changed = true;
            }
            s
        });
        let reg_rel = out_rel;
        (
            Self {
                regs,
                stack,
                last_cmp,
                slot_lt,
                slot_lt_reg,
                reg_eq_slot,
                reg_rel,
            },
            changed,
        )
    }

    fn kill_slot_lt(&mut self, slot: i32) {
        self.slot_lt.retain(|&(a, b)| a != slot && b != slot);
        self.slot_lt_reg.retain(|&(s, _)| s != slot);
        for s in &mut self.reg_eq_slot {
            if *s == Some(slot) {
                *s = None;
            }
        }
        for r in &mut self.reg_rel {
            if matches!(*r, Some(Rel::SuccOfSlot(s)) if s == slot) {
                *r = None;
            }
        }
    }

    fn kill_reg_rel(&mut self, reg: usize) {
        self.reg_eq_slot[reg] = None;
        self.reg_rel[reg] = None;
        self.slot_lt_reg.retain(|&(_, r)| r as usize != reg);
        for r in &mut self.reg_rel {
            if matches!(*r, Some(Rel::LtReg(other)) if other as usize == reg) {
                *r = None;
            }
        }
    }

    /// Record sound `stack[slot] < stack[other]` whenever `val` and `stack[other]` prove it.
    fn update_slot_lt_on_write(&mut self, slot: i32, val: &Val, rel: Option<Rel>) {
        // First keep any existing `slot < b` facts only if proven for the new value,
        // or if `rel` explicitly says `LtSlot(b)`.
        let prev_lt_of_slot: Vec<i32> = self
            .slot_lt
            .iter()
            .filter_map(|&(a, b)| (a == slot).then_some(b))
            .collect();
        let prev_gt_of_slot: Vec<i32> = self
            .slot_lt
            .iter()
            .filter_map(|&(a, b)| (b == slot).then_some(a))
            .collect();
        self.slot_lt.retain(|&(a, b)| a != slot && b != slot);
        self.slot_lt_reg.retain(|&(s, _)| s != slot);
        // Any register previously carrying `LtSlot(slot)`/`SuccLtSlot(slot)` is now stale.
        for r in &mut self.reg_rel {
            if matches!(*r, Some(Rel::SuccOfSlot(s)) if s == slot) {
                *r = None;
            }
        }
        let vn = val.as_num();
        if let Some(Rel::LtReg(r)) = rel {
            self.slot_lt_reg.insert((slot, r));
        }
        for b in prev_lt_of_slot {
            if let Some(bv) = self.stack.get(&b)
                && vn.hi < bv.as_num().lo
            {
                self.slot_lt.insert((slot, b));
            }
        }
        for a in prev_gt_of_slot {
            if let Some(av) = self.stack.get(&a)
                && av.as_num().hi < vn.lo
            {
                self.slot_lt.insert((a, slot));
            }
        }
        // Only track `<` facts against small bounded scalar slots (not pointers).
        if let Some(c) = vn.is_exact()
            && c < 0x1000
        {
            for (&other, ov) in &self.stack {
                if other == slot {
                    continue;
                }
                let on = ov.as_num();
                if on.hi < 0x1000 {
                    if c < on.lo && on.lo > 0 {
                        self.slot_lt.insert((slot, other));
                    }
                    if on.hi < c {
                        self.slot_lt.insert((other, slot));
                    }
                }
            }
        }
    }

    fn update_slot_lt_on_store_reg(&mut self, slot: i32, src_reg: usize, val: &Val) {
        let rel = self.reg_rel[src_reg];
        let promoted: Vec<i32> = self
            .slot_lt_reg
            .iter()
            .filter_map(|&(s, r)| (r as usize == src_reg && s != slot).then_some(s))
            .collect();
        self.update_slot_lt_on_write(slot, val, rel);
        for s in promoted {
            self.slot_lt.insert((s, slot));
        }
        // Also remember `stack[slot] < regs[r]` for any register known > val (small scalars only).
        let vn = val.as_num();
        if vn.hi < 0x1000 {
            for r in 0..13 {
                if r == src_reg {
                    continue;
                }
                let rn = self.regs[r].as_num();
                if rn.hi < 0x1000 && vn.hi < rn.lo {
                    self.slot_lt_reg.insert((slot, r as u8));
                }
            }
        }
    }

    fn bound_val_with_rel(&self, reg: usize, val: Val) -> Val {
        let mut n = val.as_num();
        let mut tightened = false;
        if let Some(slot) = self.reg_eq_slot[reg] {
            for &(a, b) in &self.slot_lt {
                if a == slot
                    && let Some(bv) = self.stack.get(&b)
                {
                    let bhi = bv.as_num().hi;
                    if bhi > 0 && bhi > n.lo && bhi - 1 < n.hi {
                        n.hi = bhi - 1;
                        tightened = true;
                    }
                }
            }
        }
        if tightened {
            Val::Num(n.normalize())
        } else {
            val
        }
    }

    fn stack_write(&mut self, offset: i32, width: u32, val: Val) {
        let start = offset;
        let end = offset.saturating_add(width as i32);
        // Word-aligned 4-byte write stores the exact abstract value.
        if width == 4 && offset % 4 == 0 {
            if matches!(val, Val::Unknown) {
                self.stack.remove(&offset);
            } else {
                self.stack.insert(offset, val);
            }
            return;
        }
        // Single-byte/halfword write inside one aligned 4-byte slot preserves known bitmask.
        let aligned = offset & !3;
        if offset - aligned + width as i32 <= 4 && matches!(val, Val::Num(_) | Val::OneOf(_)) {
            let shift = ((offset - aligned) as u32) * 8;
            let field_mask = match width {
                1 => 0xffu32 << shift,
                2 => 0xffffu32 << shift,
                _ => u32::MAX,
            };
            let vn = val.as_num();
            let prev = self
                .stack
                .get(&aligned)
                .map(Val::as_num)
                .unwrap_or(Num::TOP);
            let must1 = (prev.must1 & !field_mask) | ((vn.must1 << shift) & field_mask);
            let may1 = (prev.may1 & !field_mask) | ((vn.may1 << shift) & field_mask);
            self.stack.insert(
                aligned,
                Val::Num(Num {
                    must1,
                    may1,
                    lo: must1,
                    hi: may1,
                }),
            );
            return;
        }
        // Other partial/unaligned writes invalidate overlapping 4-byte slots.
        self.stack
            .retain(|&slot, _| slot + 4 <= start || slot >= end);
    }

    fn stack_invalidate_range(&mut self, lo_addr: u32, hi_addr: u32) {
        let start = (i64::from(lo_addr) - i64::from(SRAM_END)) as i32;
        let end = (i64::from(hi_addr) - i64::from(SRAM_END)) as i32;
        let killed: Vec<i32> = self
            .stack
            .keys()
            .copied()
            .filter(|&slot| slot + 4 > start && slot < end)
            .collect();
        for slot in killed {
            self.stack.remove(&slot);
            self.kill_slot_lt(slot);
        }
    }

    fn stack_fill_zero_range(&mut self, lo_addr: u32, hi_addr: u32) {
        let start = (i64::from(lo_addr) - i64::from(SRAM_END)) as i32;
        let end = (i64::from(hi_addr) - i64::from(SRAM_END)) as i32;
        if start >= end {
            return;
        }
        let first_slot = start & !3;
        let last_slot = (end - 1) & !3;
        let mut slot = first_slot;
        while slot <= last_slot {
            let cov_lo = start.max(slot) - slot;
            let cov_hi = end.min(slot + 4) - slot;
            let mut zero_mask = 0u32;
            for b in cov_lo..cov_hi {
                zero_mask |= 0xffu32 << (b * 8);
            }
            if zero_mask == u32::MAX {
                self.stack.insert(slot, Val::exact(0));
            } else {
                let prev = self.stack.get(&slot).map(Val::as_num).unwrap_or(Num::TOP);
                let must1 = prev.must1 & !zero_mask;
                let may1 = prev.may1 & !zero_mask;
                self.stack.insert(
                    slot,
                    Val::Num(Num {
                        must1,
                        may1,
                        lo: must1,
                        hi: may1,
                    }),
                );
            }
            slot += 4;
        }
    }

    fn stack_read(&self, offset: i32, width: u32) -> Val {
        if width == 4 && offset % 4 == 0 {
            return self.stack.get(&offset).cloned().unwrap_or(Val::Unknown);
        }
        let max = match width {
            1 => 0xff,
            2 => 0xffff,
            _ => u32::MAX,
        };
        let aligned = offset & !3;
        if (offset - aligned) as u32 + width <= 4
            && let Some(Val::Num(n)) = self.stack.get(&aligned)
        {
            let shift = ((offset - aligned) as u32) * 8;
            let must1 = (n.must1 >> shift) & max;
            let may1 = (n.may1 >> shift) & max;
            return Val::Num(
                Num {
                    must1,
                    may1,
                    lo: must1,
                    hi: may1,
                }
                .normalize(),
            );
        }
        Val::Num(Num {
            must1: 0,
            may1: max,
            lo: 0,
            hi: max,
        })
    }

    /// Refine state for branch condition `cond` (returning `None` if provably unreachable).
    fn refine(&self, cond: u8) -> Option<Self> {
        let Some(cmp) = &self.last_cmp else {
            return Some(self.clone());
        };
        // Refine `lhs` from `slot_lt` on `cmp lhs, rhs; bne` when `lhs = stack[src] + 1`
        // and `rhs = stack[bound]` with `(src, bound) ∈ slot_lt`.
        if cond == 1
            && let CmpInfo::RegReg { lhs, rhs } = cmp
            && let Some(Rel::SuccOfSlot(src)) = self.reg_rel[*lhs as usize]
            && let Some(bound) = self.reg_eq_slot[*rhs as usize]
            && self.slot_lt.contains(&(src, bound))
        {
            let mut out = self.clone();
            out.reg_rel[*lhs as usize] = Some(Rel::LtReg(*rhs));
            return Some(out);
        }
        let (reg, imm) = match cmp {
            CmpInfo::RegImm { reg, imm } => (*reg, *imm),
            CmpInfo::RegReg { lhs, rhs } => {
                if let Some(c) = self.regs[*rhs as usize].as_exact() {
                    (*lhs, c)
                } else {
                    return Some(self.clone());
                }
            }
        };
        let cur = &self.regs[reg as usize];
        let n = match cur {
            Val::Num(n) => *n,
            Val::OneOf(vs) => {
                let filtered: Vec<u32> = vs
                    .iter()
                    .copied()
                    .filter(|&v| cond_holds_u32(cond, v, imm))
                    .collect();
                if filtered.is_empty() {
                    return None;
                }
                let mut out = self.clone();
                let narrowed = if filtered.len() == 1 {
                    Val::exact(filtered[0])
                } else {
                    Val::OneOf(filtered)
                };
                out.regs[reg as usize] = narrowed.clone();
                if let Some(slot) = out.reg_eq_slot[reg as usize] {
                    out.stack.insert(slot, narrowed);
                }
                return Some(out);
            }
            _ => return Some(self.clone()),
        };

        let (mut lo, mut hi) = (n.lo, n.hi);
        match cond {
            0 => {
                // EQ
                lo = lo.max(imm);
                hi = hi.min(imm);
            }
            1 => {
                // NE
                if lo == imm && hi == imm {
                    return None;
                } else if lo == imm {
                    lo = lo.saturating_add(1);
                } else if hi == imm {
                    hi = hi.saturating_sub(1);
                }
            }
            2 => {
                // CS/HS (unsigned >=)
                lo = lo.max(imm);
            }
            3 => {
                // CC/LO (unsigned <)
                if imm == 0 {
                    return None;
                }
                hi = hi.min(imm - 1);
            }
            8 => {
                // HI (unsigned >)
                if imm == u32::MAX {
                    return None;
                }
                lo = lo.max(imm + 1);
            }
            9 => {
                // LS (unsigned <=)
                hi = hi.min(imm);
            }
            _ => return Some(self.clone()),
        }
        if lo > hi {
            return None;
        }
        let refined = Num {
            must1: n.must1,
            may1: n.may1,
            lo,
            hi,
        }
        .normalize();
        let mut out = self.clone();
        let narrowed = Val::Num(refined);
        out.regs[reg as usize] = narrowed.clone();
        if let Some(slot) = out.reg_eq_slot[reg as usize] {
            out.stack.insert(slot, narrowed);
        }
        Some(out)
    }
}

fn cond_holds_u32(cond: u8, lhs: u32, rhs: u32) -> bool {
    match cond {
        0 => lhs == rhs,
        1 => lhs != rhs,
        2 => lhs >= rhs,
        3 => lhs < rhs,
        8 => lhs > rhs,
        9 => lhs <= rhs,
        _ => true,
    }
}

/// Copied `.ramcode` segment tracked in `Role::Loader`.
#[derive(Clone, Debug)]
struct Ramcode {
    dest_start: u32,
    bytes: Vec<u8>,
}

struct Verifier<'a> {
    role: Role,
    base: u32,
    end: u32,
    code_start: u32,
    bytes: &'a [u8],
    ramcode: Option<Ramcode>,
    steps: usize,
    /// Memoized return states (up to 2 disjunctive states to preserve `Option` discriminant correlation).
    func_summaries: BTreeMap<(u32, u64), Vec<State>>,
    active_funcs: BTreeSet<u32>,
}

fn state_fingerprint(entry: u32, s: &State) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    entry.hash(&mut h);
    for r in &s.regs[..4] {
        r.hash(&mut h);
    }
    s.regs[13].hash(&mut h);
    for (k, v) in &s.stack {
        k.hash(&mut h);
        v.hash(&mut h);
    }
    h.finish()
}

impl<'a> Verifier<'a> {
    fn in_flash_code(&self, addr: u32, len: u32) -> bool {
        addr >= self.code_start && addr.checked_add(len).is_some_and(|e| e <= self.end)
    }

    fn in_ramcode(&self, addr: u32, len: u32) -> bool {
        if self.role != Role::Loader {
            return false;
        }
        if let Some(rc) = &self.ramcode {
            let rc_end = rc.dest_start.saturating_add(rc.bytes.len() as u32);
            return addr >= rc.dest_start && addr.checked_add(len).is_some_and(|e| e <= rc_end);
        }
        false
    }

    fn read_insn_u16(&self, pc: u32) -> Result<u16> {
        if pc & 1 != 0 {
            bail!("unaligned instruction fetch at {pc:#010x}");
        }
        if self.in_flash_code(pc, 2) {
            let off = (pc - self.base) as usize;
            return Ok(u16::from_le_bytes([self.bytes[off], self.bytes[off + 1]]));
        }
        if let Some(rc) = &self.ramcode
            && self.in_ramcode(pc, 2)
        {
            let off = (pc - rc.dest_start) as usize;
            return Ok(u16::from_le_bytes([rc.bytes[off], rc.bytes[off + 1]]));
        }
        bail!(
            "instruction fetch at {pc:#010x} outside allowed code range {:#010x}..{:#010x}",
            self.code_start,
            self.end
        );
    }

    fn read_data(&self, addr: u32, width: u32) -> Option<u32> {
        if let Some(rc) = &self.ramcode {
            let rc_end = rc.dest_start.saturating_add(rc.bytes.len() as u32);
            if addr >= rc.dest_start && addr.checked_add(width).is_some_and(|e| e <= rc_end) {
                let off = (addr - rc.dest_start) as usize;
                return Some(read_width(&rc.bytes[off..], width));
            }
        }
        if addr >= self.base && addr.checked_add(width).is_some_and(|e| e <= self.end) {
            let off = (addr - self.base) as usize;
            return Some(read_width(&self.bytes[off..], width));
        }
        None
    }

    fn read_val(&self, state: &State, addr_val: &Val, width: u32) -> Val {
        if let Val::Stack { offset: Some(off) } = addr_val {
            let cur_sp = match state.regs[13] {
                Val::Stack { offset: Some(s) } => s,
                _ => i32::MIN,
            };
            let _ = cur_sp;
            return state.stack_read(*off, width);
        }
        if let Some(addr) = addr_val.as_exact() {
            if let Some(v) = self.read_data(addr, width) {
                return Val::exact(v);
            }
            if self.role == Role::Loader && width == 4 {
                if addr == SLOT_A_BASE + 4 || addr == SLOT_B_BASE + 4 {
                    return Val::AppEntry;
                }
                if (GPIO_BASE..GPIO_END).contains(&addr) {
                    return Val::RegMod {
                        addr,
                        mod_mask: 0,
                        must1: 0,
                        must0: 0,
                    };
                }
            }
        } else if self.role == Role::Loader && width == 4 {
            // Check if reading from `{0x0800_2004, 0x0800_3004}`.
            let is_app_entry = match addr_val {
                Val::OneOf(vs) => vs
                    .iter()
                    .all(|&a| a == SLOT_A_BASE + 4 || a == SLOT_B_BASE + 4),
                Val::Num(n) => {
                    n.must1 & !0x1000 == SLOT_A_BASE + 4 && n.may1 | 0x1000 == SLOT_B_BASE + 4
                }
                _ => false,
            };
            if is_app_entry {
                return Val::AppEntry;
            }
        }
        if let Val::OneOf(addrs) = addr_val {
            let mut vals = Vec::with_capacity(addrs.len());
            let mut all_flash = true;
            for &a in addrs {
                if let Some(v) = self.read_data(a, width) {
                    vals.push(v);
                } else {
                    all_flash = false;
                    break;
                }
            }
            if all_flash && !vals.is_empty() {
                vals.sort_unstable();
                vals.dedup();
                if vals.len() == 1 {
                    return Val::exact(vals[0]);
                }
                if vals.len() <= MAX_SET_ELEMS {
                    return Val::OneOf(vals);
                }
            }
        }
        match width {
            1 => Val::Num(Num {
                must1: 0,
                may1: 0xff,
                lo: 0,
                hi: 0xff,
            }),
            2 => Val::Num(Num {
                must1: 0,
                may1: 0xffff,
                lo: 0,
                hi: 0xffff,
            }),
            _ => Val::Unknown,
        }
    }

    fn check_store(&self, pc: u32, addr_val: &Val, width: u32, data: &Val) -> Result<()> {
        match addr_val {
            Val::Stack { offset: Some(off) } => {
                let start = (SRAM_END as i64) + i64::from(*off);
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
                    self.check_store_exact(pc, a, width, data)?;
                }
                Ok(())
            }
            Val::Num(n) => {
                if let Some(addr) = n.is_exact() {
                    return self.check_store_exact(pc, addr, width, data);
                }
                let end =
                    n.hi.checked_add(width)
                        .ok_or_else(|| anyhow::anyhow!("store range overflow at {pc:#010x}"))?;
                if n.lo >= SRAM_BASE && end <= SRAM_END {
                    return Ok(());
                }
                if self.role == Role::Loader && n.lo >= APP_FLASH_BASE && end <= APP_FLASH_END {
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

    fn check_store_exact(&self, pc: u32, addr: u32, width: u32, data: &Val) -> Result<()> {
        let end = addr
            .checked_add(width)
            .ok_or_else(|| anyhow::anyhow!("store address overflow at {pc:#010x}"))?;

        // Unconditionally forbidden in both roles: Option Bytes & FLASH_OPTKEYR.
        if addr < OPT_BYTES_END && end > OPT_BYTES_START {
            bail!("forbidden write to Option Bytes at {addr:#010x} (pc {pc:#010x})");
        }
        if addr < FLASH_OPTKEYR + 4 && end > FLASH_OPTKEYR {
            bail!("forbidden write to FLASH_OPTKEYR at {addr:#010x} (pc {pc:#010x})");
        }

        // SRAM allowed in both roles.
        if addr >= SRAM_BASE && end <= SRAM_END {
            return Ok(());
        }

        match self.role {
            Role::App => self.check_app_store(pc, addr, width, end),
            Role::Loader => self.check_loader_store(pc, addr, width, end, data),
        }
    }

    fn check_app_store(&self, pc: u32, addr: u32, width: u32, end: u32) -> Result<()> {
        if width == 4 && matches!(addr, 0x4800_0018 | 0x4800_0028 | USART1_ICR | USART1_TDR) {
            return Ok(());
        }
        if width == 4 && addr >= SYSTICK_BASE && end <= SYSTICK_END {
            return Ok(());
        }
        if addr < FLASH_CTRL_END && end > FLASH_CTRL_BASE {
            bail!("app forbidden write to FLASH controller {addr:#010x} (pc {pc:#010x})");
        }
        if addr < GPIO_END && end > GPIO_BASE {
            bail!("app forbidden write to GPIO register {addr:#010x} (pc {pc:#010x})");
        }
        if addr < RCC_END && end > RCC_BASE {
            bail!("app forbidden write to RCC {addr:#010x} (pc {pc:#010x})");
        }
        if addr < 0x4001_0400 && end > 0x4001_0000 {
            bail!("app forbidden write to SYSCFG {addr:#010x} (pc {pc:#010x})");
        }
        bail!("app forbidden write to {addr:#010x}..{end:#010x} (pc {pc:#010x})");
    }

    fn check_loader_store(
        &self,
        pc: u32,
        addr: u32,
        width: u32,
        end: u32,
        data: &Val,
    ) -> Result<()> {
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
        if addr < FLASH_CTRL_END && end > FLASH_CTRL_BASE {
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
        if addr < GPIO_END && end > GPIO_BASE {
            if width != 4 {
                bail!("loader non-word write to GPIO {addr:#010x} (pc {pc:#010x})");
            }
            let port_base = addr & !0x3ff;
            let offset = addr & 0x3ff;
            return match (port_base, offset) {
                (GPIOA_BASE, GPIO_BSRR | GPIO_BRR | GPIO_LCKR) => Ok(()),
                (GPIOA_BASE, GPIO_MODER | GPIO_OSPEEDR | GPIO_PUPDR) => {
                    check_swd_preserved(pc, addr, data, SWD_MOD_MASK)
                }
                (GPIOA_BASE, GPIO_OTYPER) => check_swd_preserved(pc, addr, data, SWD_OTYPE_MASK),
                (GPIOA_BASE, GPIO_AFRH) => {
                    bail!("loader forbidden write to GPIOA_AFRH (SWD pins) at {pc:#010x}")
                }
                (GPIOC_BASE, GPIO_MODER | GPIO_PUPDR | GPIO_BRR | GPIO_LCKR) => Ok(()),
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
                (GPIOD_BASE, GPIO_MODER | GPIO_OTYPER | GPIO_AFRL | GPIO_LCKR) => Ok(()),
                _ => bail!("loader forbidden write to GPIO register {addr:#010x} (pc {pc:#010x})"),
            };
        }
        bail!("loader forbidden write to {addr:#010x}..{end:#010x} (pc {pc:#010x})");
    }

    fn verify_func(&mut self, entry: u32, init: State, depth: usize) -> Result<Vec<State>> {
        ensure!(
            depth <= MAX_CALL_DEPTH,
            "call depth exceeded {MAX_CALL_DEPTH} entering {entry:#010x}"
        );
        // Prevent unbounded recursion; require bounded call graph.
        ensure!(
            !self.active_funcs.contains(&entry),
            "recursive call to {entry:#010x} is not supported"
        );
        let fp = state_fingerprint(entry, &init);
        if let Some(cached) = self.func_summaries.get(&(entry, fp)) {
            return Ok(cached.clone());
        }

        // Fast, exact summary for known `__aeabi_memcpy` and `__aeabi_memclr`/`__aeabi_memset` helpers.
        if self.is_memcpy_entry(entry) {
            return Ok(vec![self.handle_memcpy(entry, &init)?]);
        }
        if self.is_memclr_entry(entry) {
            let mut memset_init = init;
            memset_init.regs[2] = Val::exact(0);
            return Ok(vec![self.handle_memset(entry, &memset_init)?]);
        }
        if self.is_memset_entry(entry) {
            return Ok(vec![self.handle_memset(entry, &init)?]);
        }
        if self.is_apply_fields_entry(entry) {
            return Ok(vec![self.handle_apply_fields(entry, &init)?]);
        }

        self.active_funcs.insert(entry);
        // Track up to 2 states per PC partitioned by a boolean discriminant stack slot
        // (e.g. Rust `Option<(u8, _)>` where `disc == 0` leaves payload uninitialized and
        // `disc == 1` initializes payload to `{0, 1}`).
        let mut states: BTreeMap<(u32, u8), State> = BTreeMap::new();
        let mut visits: BTreeMap<(u32, u8), usize> = BTreeMap::new();
        let mut queue: VecDeque<(u32, u8)> = VecDeque::new();
        let mut in_queue: BTreeSet<(u32, u8)> = BTreeSet::new();
        let mut return_by_tag: [Option<State>; 3] = [None, None, None];
        // First stack slot written with both exact 0 and exact 1 inside this function.
        let entry_sp = match init.regs[13] {
            Val::Stack { offset: Some(sp) } => sp,
            _ => i32::MIN,
        };
        let allow_split = matches!(init.regs[0], Val::Stack { .. });
        let mut split_slot: Option<i32> = None;
        let mut saw_zero_slot: BTreeSet<i32> = BTreeSet::new();
        let mut saw_one_slot: BTreeSet<i32> = BTreeSet::new();
        let mut has_non_sp_store = false;

        let start_key = (entry, 0);
        states.insert(start_key, init);
        queue.push_back(start_key);
        in_queue.insert(start_key);

        while let Some(key) = queue.pop_front() {
            let (pc, _) = key;
            in_queue.remove(&key);
            self.steps += 1;
            ensure!(
                self.steps <= MAX_TOTAL_STEPS,
                "static verifier step limit exceeded at {pc:#010x} (entry {entry:#010x}, depth {depth}, visits {:?})",
                visits.get(&key)
            );
            let st = states.get(&key).cloned().expect("queued state exists");
            let v = visits.entry(key).or_insert(0);
            *v += 1;
            let use_widen = if !has_non_sp_store
                && self.read_insn_u16(pc).is_ok_and(|w| w & 0xf000 != 0x5000)
            {
                *v > 6
            } else {
                *v > 104
            };
            ensure!(
                *v <= MAX_BLOCK_VISITS,
                "static verifier failed to converge at {pc:#010x}"
            );

            // Detect any non-SP store in this function so pure loops like `crc()` widen promptly.
            if let Ok(w) = self.read_insn_u16(pc)
                && ((w & 0xf000 == 0x5000 && ((w >> 9) & 7) < 3)
                    || (w & 0xe000 == 0x6000 && (w & 0x0800) == 0)
                    || (w & 0xf000 == 0x8000 && (w & 0x0800) == 0)
                    || (w & 0xf800 == 0xc000))
            {
                has_non_sp_store = true;
            }

            let mut tag_rets: Vec<State> = Vec::new();
            let res = self.step_insn(pc, st, depth, &mut tag_rets);
            for rs in tag_rets {
                let slot = usize::from(key.1);
                if let Some(prev) = return_by_tag[slot].as_mut() {
                    let (joined, _) = prev.join(&rs, false);
                    *prev = joined;
                } else {
                    return_by_tag[slot] = Some(rs);
                }
            }
            if let Err(err) = res {
                self.active_funcs.remove(&entry);
                return Err(err);
            }
            let next_list = res.unwrap();
            let is_bl_call = self.read_insn_u16(pc).is_ok_and(|w| w & 0xf800 == 0xf000);
            for (idx, (next_pc, next_st)) in next_list.iter().enumerate() {
                let next_pc = *next_pc;
                if allow_split && split_slot.is_none() {
                    for (&s, val) in &next_st.stack {
                        if s >= entry_sp {
                            continue;
                        }
                        match val.as_exact() {
                            Some(0) => {
                                saw_zero_slot.insert(s);
                                if saw_one_slot.contains(&s) {
                                    split_slot = Some(s);
                                    break;
                                }
                            }
                            Some(1) => {
                                saw_one_slot.insert(s);
                                if saw_zero_slot.contains(&s) {
                                    split_slot = Some(s);
                                    break;
                                }
                            }
                            _ => {}
                        }
                    }
                }
                let tag = match split_slot.and_then(|s| next_st.stack.get(&s)) {
                    Some(v) if v.as_exact() == Some(0) => 1,
                    Some(v) if v.as_exact() == Some(1) => 2,
                    _ if is_bl_call && next_list.len() > 1 && idx < 2 => (idx + 1) as u8,
                    _ if !allow_split => key.1,
                    _ => 0,
                };
                let next_key = (next_pc, tag);
                if let Some(existing) = states.get(&next_key) {
                    let (joined, changed) = existing.join(next_st, use_widen);
                    if changed {
                        states.insert(next_key, joined);
                        if in_queue.insert(next_key) {
                            queue.push_back(next_key);
                        }
                    }
                } else {
                    states.insert(next_key, next_st.clone());
                    if in_queue.insert(next_key) {
                        queue.push_back(next_key);
                    }
                }
            }
        }

        self.active_funcs.remove(&entry);
        let return_states: Vec<State> = return_by_tag.into_iter().flatten().collect();
        self.func_summaries
            .insert((entry, fp), return_states.clone());
        Ok(return_states)
    }

    fn is_memcpy_entry(&self, entry: u32) -> bool {
        // `subs r2, #1; bcc +2; ldrb r3, [r1, r2]; strb r3, [r0, r2]; b -4; bx lr`
        const MEMCPY: [u16; 6] = [0x3a01, 0xd302, 0x5c8b, 0x5483, 0xe7fa, 0x4770];
        MEMCPY.iter().enumerate().all(
            |(i, &exp)| matches!(self.read_insn_u16(entry + (i as u32) * 2), Ok(w) if w == exp),
        )
    }

    fn is_memclr_entry(&self, entry: u32) -> bool {
        // `movs r2, #0` followed immediately by `__aeabi_memset`.
        matches!(self.read_insn_u16(entry), Ok(0x2200)) && self.is_memset_entry(entry + 2)
    }

    fn is_memset_entry(&self, entry: u32) -> bool {
        // `subs r1, #1; bcc +1; strb r2, [r0, r1]; b -3; bx lr`
        const MEMSET: [u16; 5] = [0x3901, 0xd301, 0x5442, 0xe7fb, 0x4770];
        MEMSET.iter().enumerate().all(
            |(i, &exp)| matches!(self.read_insn_u16(entry + (i as u32) * 2), Ok(w) if w == exp),
        )
    }

    fn is_apply_fields_entry(&self, entry: u32) -> bool {
        // Table-driven RMW helper: `for (clr, off, set) in table[..count] { *(base+off) = (*(base+off) & !clr) | set; }`.
        const APPLY_FIELDS: [u16; 17] = [
            0xb5b0, 0xaf02, 0x230c, 0x4353, 0x2b00, 0xd009, 0x790a, 0x5884, 0x680d, 0x43ac, 0x688d,
            0x4325, 0x5085, 0x3b0c, 0x310c, 0xe7f3, 0xbdb0,
        ];
        APPLY_FIELDS.iter().enumerate().all(
            |(i, &exp)| matches!(self.read_insn_u16(entry + (i as u32) * 2), Ok(w) if w == exp),
        )
    }

    fn handle_apply_fields(&mut self, entry: u32, init: &State) -> Result<State> {
        let base = init.regs[0].as_exact().ok_or_else(|| {
            anyhow::anyhow!(
                "field helper at {entry:#010x} with non-constant base {:?}",
                init.regs[0]
            )
        })?;
        let table = init.regs[1].as_exact().ok_or_else(|| {
            anyhow::anyhow!(
                "field helper at {entry:#010x} with non-constant table {:?}",
                init.regs[1]
            )
        })?;
        let count = init.regs[2].as_exact().ok_or_else(|| {
            anyhow::anyhow!(
                "field helper at {entry:#010x} with non-constant count {:?}",
                init.regs[2]
            )
        })?;
        ensure!(
            count <= 64,
            "field helper at {entry:#010x} count {count} exceeds limit"
        );
        for i in 0..count {
            let row = table
                .checked_add(i * 12)
                .ok_or_else(|| anyhow::anyhow!("field helper table overflow at {entry:#010x}"))?;
            let clr = self
                .read_data(row, 4)
                .ok_or_else(|| anyhow::anyhow!("field helper clr out of bounds at {row:#010x}"))?;
            let off = self.read_data(row + 4, 1).ok_or_else(|| {
                anyhow::anyhow!("field helper off out of bounds at {:#010x}", row + 4)
            })?;
            let set = self.read_data(row + 8, 4).ok_or_else(|| {
                anyhow::anyhow!("field helper set out of bounds at {:#010x}", row + 8)
            })?;
            let addr = base
                .checked_add(off)
                .ok_or_else(|| anyhow::anyhow!("field helper addr overflow at {entry:#010x}"))?;
            let val = Val::RegMod {
                addr,
                mod_mask: clr | set,
                must1: set,
                must0: clr & !set,
            };
            self.check_store_exact(entry, addr, 4, &val)?;
        }
        Ok(init.clone())
    }

    fn handle_memcpy(&mut self, entry: u32, init: &State) -> Result<State> {
        let len_num = init.regs[2].as_num();
        ensure!(
            len_num.hi < u32::MAX,
            "memcpy at {entry:#010x} with unbounded length {:?}",
            init.regs[2]
        );
        let max_len = len_num.hi;
        if max_len == 0 {
            return Ok(init.clone());
        }
        let dst_range = sram_byte_range(&init.regs[0], max_len).ok_or_else(|| {
            anyhow::anyhow!(
                "memcpy at {entry:#010x} destination {:?} (max len {max_len}) escapes SRAM",
                init.regs[0]
            )
        })?;
        let mut out_st = init.clone();
        out_st.stack_invalidate_range(dst_range.0, dst_range.1);

        // Record `.ramcode` copy in `Role::Loader` when copying exact flash code into SRAM.
        if self.role == Role::Loader
            && let (Some(dst), Some(src), Some(len)) = (
                init.regs[0].as_exact(),
                init.regs[1].as_exact(),
                len_num.is_exact(),
            )
            && len <= MAX_RAMCODE_SIZE as u32
            && src >= self.base
            && src.checked_add(len).is_some_and(|e| e <= self.end)
        {
            let off = (src - self.base) as usize;
            let copied = self.bytes[off..off + len as usize].to_vec();
            self.ramcode = Some(Ramcode {
                dest_start: dst,
                bytes: copied,
            });
        }
        Ok(out_st)
    }

    fn handle_memset(&mut self, entry: u32, init: &State) -> Result<State> {
        let len_num = init.regs[1].as_num();
        ensure!(
            len_num.hi < u32::MAX,
            "memset/memclr at {entry:#010x} with unbounded length {:?}",
            init.regs[1]
        );
        let max_len = len_num.hi;
        if max_len == 0 {
            return Ok(init.clone());
        }
        let dst_range = sram_byte_range(&init.regs[0], max_len).ok_or_else(|| {
            anyhow::anyhow!(
                "memset/memclr at {entry:#010x} destination {:?} (max len {max_len}) escapes SRAM",
                init.regs[0]
            )
        })?;
        let mut out_st = init.clone();
        if init.regs[2].as_exact() == Some(0) && len_num.is_exact().is_some() {
            out_st.stack_fill_zero_range(dst_range.0, dst_range.1);
        } else {
            out_st.stack_invalidate_range(dst_range.0, dst_range.1);
        }
        Ok(out_st)
    }

    fn record_return(&self, cur: &State, out: &mut Vec<State>) {
        // Keep up to 2 disjunctive return states so `Option` discriminant/payload stay correlated.
        if let Some(existing) = out
            .iter_mut()
            .find(|s| s.regs[0] == cur.regs[0] && s.stack == cur.stack)
        {
            let (joined, _) = existing.join(cur, false);
            *existing = joined;
        } else if out.len() < 2 {
            out.push(cur.clone());
        } else {
            let (joined, _) = out[0].join(cur, false);
            out[0] = joined;
        }
    }

    fn step_insn(
        &mut self,
        pc: u32,
        mut st: State,
        depth: usize,
        return_states: &mut Vec<State>,
    ) -> Result<Vec<(u32, State)>> {
        let insn = self.read_insn_u16(pc)?;

        // Check 32-bit Thumb instructions (prefix 11101, 11110, 11111).
        if insn & 0xf800 == 0xf000 {
            let hw2 = self.read_insn_u16(pc + 2)?;
            return self.step_insn32(pc, insn, hw2, st, depth, return_states);
        }
        if insn & 0xf800 == 0xe800 || insn & 0xf800 == 0xf800 {
            bail!("unsupported 32-bit Thumb instruction {insn:#06x} at {pc:#010x}");
        }

        let next = pc + 2;

        // 000_xx_xxxxx_xxx_xxx: LSLS/LSRS/ASRS imm5 (and ADD/SUB reg/imm3)
        if insn & 0xf800 == 0x1800 {
            let op = (insn >> 9) & 3;
            let rm_or_imm = ((insn >> 6) & 7) as usize;
            let rn = ((insn >> 3) & 7) as usize;
            let rd = (insn & 7) as usize;
            let rhs = if op >= 2 {
                Val::exact(rm_or_imm as u32)
            } else {
                st.regs[rm_or_imm].clone()
            };
            let res = if op & 1 == 0 {
                st.regs[rn].add(&rhs)
            } else {
                st.regs[rn].sub(&rhs)
            };
            // Propagate `SuccOfSlot(src)` for `adds rd, rn, #1` when `rn` came from `stack[src]`.
            let new_rel = if op == 2 && rm_or_imm == 1 {
                st.reg_eq_slot[rn].map(Rel::SuccOfSlot)
            } else {
                None
            };
            st.kill_reg_rel(rd);
            st.regs[rd] = res;
            st.reg_rel[rd] = new_rel;
            st.last_cmp = None;
            return Ok(vec![(next, st)]);
        }
        if insn & 0xe000 == 0x0000 {
            let op = (insn >> 11) & 3;
            let imm5 = ((insn >> 6) & 0x1f) as u32;
            let rm = ((insn >> 3) & 7) as usize;
            let rd = (insn & 7) as usize;
            let n = st.regs[rm].as_num();
            let res = match op {
                0 => n.shl(imm5),
                1 => n.lsr(if imm5 == 0 { 32 } else { imm5 }),
                2 => n.asr(if imm5 == 0 { 32 } else { imm5 }),
                _ => unreachable!(),
            };
            st.kill_reg_rel(rd);
            st.regs[rd] = Val::Num(res);
            st.last_cmp = None;
            return Ok(vec![(next, st)]);
        }

        // 001_xx_xxx_xxxxxxxx: MOVS/CMP/ADDS/SUBS imm8
        if insn & 0xe000 == 0x2000 {
            let op = (insn >> 11) & 3;
            let rd = ((insn >> 8) & 7) as usize;
            let imm8 = (insn & 0xff) as u32;
            match op {
                0 => {
                    st.kill_reg_rel(rd);
                    st.regs[rd] = Val::exact(imm8);
                    st.last_cmp = None;
                }
                1 => {
                    st.last_cmp = Some(CmpInfo::RegImm {
                        reg: rd as u8,
                        imm: imm8,
                    });
                }
                2 => {
                    let res = st.regs[rd].add(&Val::exact(imm8));
                    st.kill_reg_rel(rd);
                    st.regs[rd] = res;
                    st.last_cmp = None;
                }
                3 => {
                    let res = st.regs[rd].sub(&Val::exact(imm8));
                    st.kill_reg_rel(rd);
                    st.regs[rd] = res;
                    st.last_cmp = None;
                }
                _ => unreachable!(),
            }
            return Ok(vec![(next, st)]);
        }

        // 010000_xxxx_xxx_xxx: Data-processing ALU
        if insn & 0xfc00 == 0x4000 {
            let op = (insn >> 6) & 0xf;
            let rm = ((insn >> 3) & 7) as usize;
            let rdn = (insn & 7) as usize;
            let a = st.regs[rdn].clone();
            let b = st.regs[rm].clone();
            let res = match op {
                0 => a.and(&b),
                1 => Val::Num(a.as_num().xor(b.as_num())),
                2 => {
                    // LSLS
                    if let Some(s) = b.as_exact() {
                        Val::Num(a.as_num().shl(s & 0xff))
                    } else {
                        Val::Num(Num::TOP)
                    }
                }
                3 => {
                    // LSRS
                    if let Some(s) = b.as_exact() {
                        Val::Num(a.as_num().lsr(s & 0xff))
                    } else {
                        Val::Num(Num::TOP)
                    }
                }
                4 => {
                    // ASRS
                    if let Some(s) = b.as_exact() {
                        Val::Num(a.as_num().asr(s & 0xff))
                    } else {
                        Val::Num(Num::TOP)
                    }
                }
                5..=7 => Val::Num(Num::TOP), // ADC, SBC, ROR
                13 => {
                    // MULS
                    if let (Some(x), Some(y)) = (a.as_exact(), b.as_exact()) {
                        Val::exact(x.wrapping_mul(y))
                    } else {
                        Val::Num(Num::TOP)
                    }
                }
                8 => {
                    // TST
                    st.last_cmp = None;
                    return Ok(vec![(next, st)]);
                }
                9 => {
                    // RSBS (NEGS)
                    Val::exact(0).sub(&b)
                }
                10 => {
                    // CMP
                    st.last_cmp = Some(CmpInfo::RegReg {
                        lhs: rdn as u8,
                        rhs: rm as u8,
                    });
                    return Ok(vec![(next, st)]);
                }
                11 => {
                    // CMN
                    st.last_cmp = None;
                    return Ok(vec![(next, st)]);
                }
                12 => a.or(&b),
                14 => a.bic(&b),
                15 => Val::Num(b.as_num().not()),
                _ => unreachable!(),
            };
            st.kill_reg_rel(rdn);
            st.regs[rdn] = res;
            st.last_cmp = None;
            return Ok(vec![(next, st)]);
        }

        // 010001_xx_x_xxxx_xxx: Special data / branch exchange
        if insn & 0xfc00 == 0x4400 {
            let op = (insn >> 8) & 3;
            let rm = ((insn >> 3) & 0xf) as usize;
            let rd = (((insn >> 4) & 8) | (insn & 7)) as usize;
            match op {
                0 => {
                    // ADD high reg
                    if rd == 15 {
                        bail!("unsupported ADD to PC at {pc:#010x}");
                    }
                    st.regs[rd] = st.regs[rd].add(&st.regs[rm]);
                    return Ok(vec![(next, st)]);
                }
                1 => {
                    // CMP high reg
                    st.last_cmp = None;
                    return Ok(vec![(next, st)]);
                }
                2 => {
                    // MOV high reg (includes `nop` = `mov r8, r8`)
                    if rd == 15 {
                        bail!("unsupported MOV to PC at {pc:#010x}");
                    }
                    if rd != rm {
                        st.regs[rd] = st.regs[rm].clone();
                        st.reg_eq_slot[rd] = st.reg_eq_slot[rm];
                        st.reg_rel[rd] = st.reg_rel[rm];
                    }
                    return Ok(vec![(next, st)]);
                }
                3 => {
                    // BX / BLX
                    let is_blx = (insn & 0x0080) != 0;
                    let target_val = st.regs[rm].clone();
                    if is_blx {
                        if let Some(raw) = target_val.as_exact() {
                            let target = raw & !1;
                            if self.in_flash_code(target, 2) || self.in_ramcode(target, 2) {
                                let mut callee = st.clone();
                                callee.regs[14] = Val::ReturnAddr;
                                let rets = self.verify_func(target, callee, depth + 1)?;
                                return Ok(rets
                                    .into_iter()
                                    .map(|mut ret| {
                                        ret.regs[14] = st.regs[14].clone();
                                        (next, ret)
                                    })
                                    .collect());
                            }
                        }
                        bail!("forbidden indirect BLX to {target_val:?} at {pc:#010x}");
                    }
                    // BX
                    if rm == 14 && matches!(target_val, Val::ReturnAddr) {
                        self.record_return(&st, return_states);
                        return Ok(vec![]);
                    }
                    if self.role == Role::Loader && matches!(target_val, Val::AppEntry) {
                        return Ok(vec![]);
                    }
                    if let Some(raw) = target_val.as_exact() {
                        let target = raw & !1;
                        if raw & 1 == 1
                            && (self.in_flash_code(target, 2) || self.in_ramcode(target, 2))
                        {
                            return Ok(vec![(target, st)]);
                        }
                    }
                    bail!("forbidden indirect BX to {target_val:?} (r{rm}) at {pc:#010x}");
                }
                _ => unreachable!(),
            }
        }

        // 01001_xxx_xxxxxxxx: LDR Rt, [PC, #imm8*4]
        if insn & 0xf800 == 0x4800 {
            let rt = ((insn >> 8) & 7) as usize;
            let imm = ((insn & 0xff) as u32) * 4;
            let addr = ((pc + 4) & !3).wrapping_add(imm);
            let val = self.read_data(addr, 4).map(Val::exact).ok_or_else(|| {
                anyhow::anyhow!("literal pool load at {pc:#010x} out of bounds ({addr:#010x})")
            })?;
            st.regs[rt] = val;
            st.kill_reg_rel(rt);
            return Ok(vec![(next, st)]);
        }

        // 0101_xxx_xxx_xxx_xxx: Load/store register offset
        if insn & 0xf000 == 0x5000 {
            let op = (insn >> 9) & 7;
            let rm = ((insn >> 6) & 7) as usize;
            let rn = ((insn >> 3) & 7) as usize;
            let rt = (insn & 7) as usize;
            let addr_val = st.regs[rn].add(&st.regs[rm]);
            let addr_val = if st.reg_rel[rm].is_some() || st.reg_eq_slot[rm].is_some() {
                let bounded_rm = st.bound_val_with_rel(rm, st.regs[rm].clone());
                st.regs[rn].add(&bounded_rm)
            } else if st.reg_rel[rn].is_some() || st.reg_eq_slot[rn].is_some() {
                let bounded_rn = st.bound_val_with_rel(rn, st.regs[rn].clone());
                bounded_rn.add(&st.regs[rm])
            } else {
                addr_val
            };
            match op {
                0 => {
                    // STR
                    let val = st.regs[rt].clone();
                    self.check_store(pc, &addr_val, 4, &val)?;
                    self.apply_stack_store(&mut st, &addr_val, 4, val);
                }
                1 => {
                    // STRH
                    let val = st.regs[rt].clone();
                    self.check_store(pc, &addr_val, 2, &val)?;
                    self.apply_stack_store(&mut st, &addr_val, 2, val);
                }
                2 => {
                    // STRB
                    let val = st.regs[rt].clone();
                    self.check_store(pc, &addr_val, 1, &val)?;
                    self.apply_stack_store(&mut st, &addr_val, 1, val);
                }
                3 => {
                    st.kill_reg_rel(rt);
                    st.regs[rt] = Val::Unknown;
                } // LDRSB
                4 => {
                    st.kill_reg_rel(rt);
                    st.regs[rt] = self.read_val(&st, &addr_val, 4);
                }
                5 => {
                    st.kill_reg_rel(rt);
                    st.regs[rt] = self.read_val(&st, &addr_val, 2);
                }
                6 => {
                    st.kill_reg_rel(rt);
                    st.regs[rt] = self.read_val(&st, &addr_val, 1);
                }
                7 => {
                    st.kill_reg_rel(rt);
                    st.regs[rt] = Val::Unknown;
                } // LDRSH
                _ => unreachable!(),
            }
            return Ok(vec![(next, st)]);
        }

        // 011_x_x_xxxxx_xxx_xxx: Load/store word/byte immediate offset
        if insn & 0xe000 == 0x6000 {
            let is_byte = (insn & 0x1000) != 0;
            let is_load = (insn & 0x0800) != 0;
            let imm5 = ((insn >> 6) & 0x1f) as u32;
            let rn = ((insn >> 3) & 7) as usize;
            let rt = (insn & 7) as usize;
            let width = if is_byte { 1 } else { 4 };
            let off = imm5 * width;
            let addr_val = st.regs[rn].add(&Val::exact(off));
            if is_load {
                st.kill_reg_rel(rt);
                st.regs[rt] = self.read_val(&st, &addr_val, width);
            } else {
                let val = st.regs[rt].clone();
                self.check_store(pc, &addr_val, width, &val)?;
                self.apply_stack_store(&mut st, &addr_val, width, val);
            }
            return Ok(vec![(next, st)]);
        }

        // 1000_x_xxxxx_xxx_xxx: Load/store halfword immediate offset
        if insn & 0xf000 == 0x8000 {
            let is_load = (insn & 0x0800) != 0;
            let imm5 = ((insn >> 6) & 0x1f) as u32;
            let rn = ((insn >> 3) & 7) as usize;
            let rt = (insn & 7) as usize;
            let off = imm5 * 2;
            let addr_val = st.regs[rn].add(&Val::exact(off));
            if is_load {
                st.regs[rt] = self.read_val(&st, &addr_val, 2);
            } else {
                let val = st.regs[rt].clone();
                self.check_store(pc, &addr_val, 2, &val)?;
                self.apply_stack_store(&mut st, &addr_val, 2, val);
            }
            return Ok(vec![(next, st)]);
        }

        // 1001_x_xxx_xxxxxxxx: Load/store SP-relative
        if insn & 0xf000 == 0x9000 {
            let is_load = (insn & 0x0800) != 0;
            let rt = ((insn >> 8) & 7) as usize;
            let off = ((insn & 0xff) as u32) * 4;
            let addr_val = st.regs[13].add(&Val::exact(off));
            if is_load {
                st.kill_reg_rel(rt);
                st.regs[rt] = self.read_val(&st, &addr_val, 4);
                if let Val::Stack { offset: Some(slot) } = addr_val {
                    st.reg_eq_slot[rt] = Some(slot);
                }
            } else {
                let val = st.regs[rt].clone();
                self.check_store(pc, &addr_val, 4, &val)?;
                self.apply_stack_store(&mut st, &addr_val, 4, val.clone());
                if let Val::Stack { offset: Some(slot) } = addr_val
                    && st.reg_eq_slot[rt] != Some(slot)
                {
                    st.update_slot_lt_on_store_reg(slot, rt, &val);
                }
            }
            return Ok(vec![(next, st)]);
        }

        // 1010_x_xxx_xxxxxxxx: ADR / ADD Rd, SP, #imm8*4
        if insn & 0xf000 == 0xa000 {
            let is_sp = (insn & 0x0800) != 0;
            let rd = ((insn >> 8) & 7) as usize;
            let imm = ((insn & 0xff) as u32) * 4;
            st.regs[rd] = if is_sp {
                st.regs[13].add(&Val::exact(imm))
            } else {
                Val::exact(((pc + 4) & !3).wrapping_add(imm))
            };
            return Ok(vec![(next, st)]);
        }

        // 1011_xxxx_xxxxxxxx: Misc 16-bit
        if insn & 0xf000 == 0xb000 {
            // ADD/SUB SP, #imm7*4
            if insn & 0xff00 == 0xb000 {
                let is_sub = (insn & 0x0080) != 0;
                let imm = ((insn & 0x7f) as u32) * 4;
                st.regs[13] = if is_sub {
                    st.regs[13].sub(&Val::exact(imm))
                } else {
                    st.regs[13].add(&Val::exact(imm))
                };
                return Ok(vec![(next, st)]);
            }
            // SXTH/SXTB/UXTH/UXTB
            if insn & 0xff00 == 0xb200 {
                let op = (insn >> 6) & 3;
                let rm = ((insn >> 3) & 7) as usize;
                let rd = (insn & 7) as usize;
                let n = st.regs[rm].as_num();
                let res = match op {
                    0 => {
                        // SXTH
                        if let Some(a) = n.is_exact() {
                            Num::exact(a as i16 as i32 as u32)
                        } else {
                            Num::TOP
                        }
                    }
                    1 => {
                        // SXTB
                        if let Some(a) = n.is_exact() {
                            Num::exact(a as i8 as i32 as u32)
                        } else {
                            Num::TOP
                        }
                    }
                    2 => n.and(Num::exact(0xffff)),
                    3 => n.and(Num::exact(0xff)),
                    _ => unreachable!(),
                };
                st.kill_reg_rel(rd);
                st.regs[rd] = Val::Num(res);
                // If `last_cmp` referenced `rd`, it now compares an older value than `regs[rd]`.
                if let Some(CmpInfo::RegImm { reg, .. }) = st.last_cmp
                    && reg as usize == rd
                {
                    st.last_cmp = None;
                }
                if let Some(CmpInfo::RegReg { lhs, rhs }) = st.last_cmp
                    && (lhs as usize == rd || rhs as usize == rd)
                {
                    st.last_cmp = None;
                }
                return Ok(vec![(next, st)]);
            }
            // PUSH
            if insn & 0xfe00 == 0xb400 {
                let push_lr = (insn & 0x0100) != 0;
                let list = insn & 0xff;
                let mut count = list.count_ones();
                if push_lr {
                    count += 1;
                }
                st.regs[13] = st.regs[13].sub(&Val::exact(count * 4));
                let base_sp = st.regs[13].clone();
                let mut idx = 0u32;
                for r in 0..8 {
                    if list & (1 << r) != 0 {
                        let a = base_sp.add(&Val::exact(idx * 4));
                        let val = st.regs[r].clone();
                        self.check_store(pc, &a, 4, &val)?;
                        self.apply_stack_store(&mut st, &a, 4, val);
                        idx += 1;
                    }
                }
                if push_lr {
                    let a = base_sp.add(&Val::exact(idx * 4));
                    let val = st.regs[14].clone();
                    self.check_store(pc, &a, 4, &val)?;
                    self.apply_stack_store(&mut st, &a, 4, val);
                }
                return Ok(vec![(next, st)]);
            }
            // CPSID / CPSIE
            if insn & 0xffe8 == 0xb660 {
                return Ok(vec![(next, st)]);
            }
            // REV / REV16 / REVSH
            if insn & 0xff00 == 0xba00 {
                let op = (insn >> 6) & 3;
                let rm = ((insn >> 3) & 7) as usize;
                let rd = (insn & 7) as usize;
                st.regs[rd] = match st.regs[rm].as_exact() {
                    Some(v) => Val::exact(match op {
                        0 => v.swap_bytes(),
                        1 => {
                            let lo = (v as u16).swap_bytes() as u32;
                            let hi = ((v >> 16) as u16).swap_bytes() as u32;
                            lo | (hi << 16)
                        }
                        3 => (v as u16).swap_bytes() as i16 as i32 as u32,
                        _ => bail!("invalid REV opcode {insn:#06x} at {pc:#010x}"),
                    }),
                    None => Val::Unknown,
                };
                return Ok(vec![(next, st)]);
            }
            // POP
            if insn & 0xfe00 == 0xbc00 {
                let pop_pc = (insn & 0x0100) != 0;
                let list = insn & 0xff;
                let base_sp = st.regs[13].clone();
                let mut idx = 0u32;
                for r in 0..8 {
                    if list & (1 << r) != 0 {
                        let a = base_sp.add(&Val::exact(idx * 4));
                        st.regs[r] = self.read_val(&st, &a, 4);
                        idx += 1;
                    }
                }
                let mut target_pc: Option<Val> = None;
                if pop_pc {
                    let a = base_sp.add(&Val::exact(idx * 4));
                    target_pc = Some(self.read_val(&st, &a, 4));
                    idx += 1;
                }
                st.regs[13] = st.regs[13].add(&Val::exact(idx * 4));
                if let Some(tval) = target_pc {
                    if matches!(tval, Val::ReturnAddr) {
                        self.record_return(&st, return_states);
                        return Ok(vec![]);
                    }
                    // Allow LLVM Thumbv6M long thunk jumping into copied `.ramcode` in Loader.
                    if self.role == Role::Loader
                        && let Some(raw) = tval.as_exact()
                    {
                        let target = raw & !1;
                        if raw & 1 == 1 && self.in_ramcode(target, 2) {
                            let mut callee = st.clone();
                            callee.regs[14] = Val::ReturnAddr;
                            for ret in self.verify_func(target, callee, depth + 1)? {
                                self.record_return(&ret, return_states);
                            }
                            return Ok(vec![]);
                        }
                    }
                    bail!("forbidden POP PC target {tval:?} at {pc:#010x}");
                }
                return Ok(vec![(next, st)]);
            }
            // Hints (NOP, YIELD, WFE, WFI, SEV)
            if insn & 0xff0f == 0xbf00 {
                return Ok(vec![(next, st)]);
            }
            // UDF / BKPT (treat as trap/unreachable terminator only if UDF)
            if insn & 0xff00 == 0xbe00 {
                bail!("unsupported BKPT at {pc:#010x}");
            }
            bail!("unsupported misc Thumb instruction {insn:#06x} at {pc:#010x}");
        }

        // 1100_x_xxx_xxxxxxxx: STMIA / LDMIA
        if insn & 0xf000 == 0xc000 {
            let is_load = (insn & 0x0800) != 0;
            let rn = ((insn >> 8) & 7) as usize;
            let list = insn & 0xff;
            let base_val = st.regs[rn].clone();
            let mut idx = 0u32;
            for r in 0..8 {
                if list & (1 << r) != 0 {
                    let a = base_val.add(&Val::exact(idx * 4));
                    if is_load {
                        st.regs[r] = self.read_val(&st, &a, 4);
                    } else {
                        let val = st.regs[r].clone();
                        self.check_store(pc, &a, 4, &val)?;
                        self.apply_stack_store(&mut st, &a, 4, val);
                    }
                    idx += 1;
                }
            }
            // Writeback if not overwritten by LDM.
            if !is_load || (list & (1 << rn)) == 0 {
                st.regs[rn] = base_val.add(&Val::exact(idx * 4));
            }
            return Ok(vec![(next, st)]);
        }

        // 1101_xxxx_xxxxxxxx: Conditional branch / UDF / SVC
        if insn & 0xf000 == 0xd000 {
            let cond = ((insn >> 8) & 0xf) as u8;
            if cond == 0x0e {
                // UDF permanently halts/traps execution.
                return Ok(vec![]);
            }
            if cond == 0x0f {
                bail!("forbidden SVC instruction at {pc:#010x}");
            }
            let imm8 = (insn & 0xff) as i8 as i32;
            let target = (pc as i64 + 4 + i64::from(imm8) * 2) as u32;
            ensure!(
                self.in_flash_code(target, 2) || self.in_ramcode(target, 2),
                "conditional branch at {pc:#010x} to {target:#010x} outside allowed code range"
            );
            let mut out = Vec::new();
            if let Some(taken_st) = st.refine(cond) {
                out.push((target, taken_st));
            }
            if let Some(fall_st) = st.refine(cond ^ 1) {
                out.push((next, fall_st));
            }
            return Ok(out);
        }

        // 11100_xxxxxxxxxxx: Unconditional branch B
        if insn & 0xf800 == 0xe000 {
            let raw = (insn & 0x07ff) as i32;
            let imm11 = if raw & 0x400 != 0 { raw | !0x7ff } else { raw };
            let target = (pc as i64 + 4 + i64::from(imm11) * 2) as u32;
            ensure!(
                self.in_flash_code(target, 2) || self.in_ramcode(target, 2),
                "branch at {pc:#010x} to {target:#010x} outside allowed code range"
            );
            return Ok(vec![(target, st)]);
        }

        bail!("unsupported or invalid Thumb instruction {insn:#06x} at {pc:#010x}");
    }

    fn step_insn32(
        &mut self,
        pc: u32,
        hw1: u16,
        hw2: u16,
        st: State,
        depth: usize,
        _return_state: &mut Vec<State>,
    ) -> Result<Vec<(u32, State)>> {
        let next = pc + 4;

        // BL (Thumb-2 32-bit encoding: hw1[15:11]=11110, hw2[15:14]=11, hw2[12]=1)
        if hw1 & 0xf800 == 0xf000 && hw2 & 0xd000 == 0xd000 {
            let s = u32::from((hw1 >> 10) & 1);
            let j1 = u32::from((hw2 >> 13) & 1);
            let j2 = u32::from((hw2 >> 11) & 1);
            let i1 = (!(j1 ^ s)) & 1;
            let i2 = (!(j2 ^ s)) & 1;
            let imm10 = u32::from(hw1 & 0x03ff);
            let imm11 = u32::from(hw2 & 0x07ff);
            let mut off = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
            if s != 0 {
                off |= 0xfe00_0000;
            }
            let target = pc.wrapping_add(4).wrapping_add(off);
            ensure!(
                self.in_flash_code(target, 2) || self.in_ramcode(target, 2),
                "BL at {pc:#010x} to {target:#010x} outside allowed code range"
            );
            let mut callee = st.clone();
            callee.regs[14] = Val::ReturnAddr;
            let rets = self.verify_func(target, callee, depth + 1)?;
            return Ok(rets
                .into_iter()
                .map(|mut ret| {
                    // Restore caller's LR and SP explicitly; preserve mutated stack slots and r0..r3.
                    ret.regs[14] = st.regs[14].clone();
                    ret.regs[13] = st.regs[13].clone();
                    ret.last_cmp = None;
                    (next, ret)
                })
                .collect());
        }

        // DSB / DMB / ISB: hw1 = 0xf3bf, hw2[15:8] = 0x8f
        if hw1 == 0xf3bf && (hw2 & 0xffc0) == 0x8f40 {
            return Ok(vec![(next, st)]);
        }

        // MSR: hw1[15:4] = 0xf38, hw2[15:8] = 0x88
        if (hw1 & 0xfff0) == 0xf380 && (hw2 & 0xff00) == 0x8800 {
            let sysm = hw2 & 0xff;
            if self.role == Role::Loader && sysm == 8 {
                // `msr MSP, rN` allowed in Loader's app-handoff sequence.
                return Ok(vec![(next, st)]);
            }
            bail!("forbidden MSR (sysm={sysm}) at {pc:#010x}");
        }

        // MRS: hw1 = 0xf3ef, hw2[15:12] = 0x8
        if hw1 == 0xf3ef && (hw2 & 0xf000) == 0x8000 {
            let rd = ((hw2 >> 8) & 0xf) as usize;
            let mut out = st;
            if rd < 13 {
                out.regs[rd] = Val::Unknown;
            }
            return Ok(vec![(next, out)]);
        }

        bail!("unsupported 32-bit Thumb instruction {hw1:#06x} {hw2:#06x} at {pc:#010x}");
    }

    fn apply_stack_store(&self, st: &mut State, addr_val: &Val, width: u32, data: Val) {
        match addr_val {
            Val::Stack { offset: Some(off) } => st.stack_write(*off, width, data),
            Val::SramRange { lo, hi } => st.stack_invalidate_range(*lo, hi.saturating_add(width)),
            Val::Num(n) => {
                if let Some(a) = n.is_exact() {
                    if a >= SRAM_BASE && a.saturating_add(width) <= SRAM_END {
                        st.stack_invalidate_range(a, a.saturating_add(width));
                    }
                } else if n.lo >= SRAM_BASE && n.hi.saturating_add(width) <= SRAM_END {
                    st.stack_invalidate_range(n.lo, n.hi.saturating_add(width));
                }
            }
            _ => {}
        }
    }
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

fn sram_byte_range(ptr: &Val, len: u32) -> Option<(u32, u32)> {
    let (start, hi_start) = match ptr {
        Val::Stack { offset: Some(off) } => {
            let s = (SRAM_END as i64).checked_add(i64::from(*off))?;
            let u = u32::try_from(s).ok()?;
            (u, u)
        }
        Val::SramRange { lo, hi } => (*lo, *hi),
        _ => {
            let u = ptr.as_exact()?;
            (u, u)
        }
    };
    let end = hi_start.checked_add(len)?;
    if start >= SRAM_BASE && end <= SRAM_END {
        Some((start, end))
    } else {
        None
    }
}

fn read_width(slice: &[u8], width: u32) -> u32 {
    match width {
        1 => u32::from(slice[0]),
        2 => u32::from(u16::from_le_bytes([slice[0], slice[1]])),
        4 => u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]),
        _ => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FLASH_BASE: u32 = 0x0800_0000;

    fn make_image(base: u32, code: &[u8], pool: &[u32]) -> Vec<u8> {
        let mut out = vec![0u8; CODE_OFFSET + code.len()];
        out[..4].copy_from_slice(&SRAM_END.to_le_bytes());
        let entry = base + CODE_OFFSET as u32 + 1;
        for i in 1..(VECTORS_LEN / 4) {
            out[i * 4..i * 4 + 4].copy_from_slice(&entry.to_le_bytes());
        }
        out[VECTORS_LEN..CODE_OFFSET].copy_from_slice(b"PVAPP001");
        out[CODE_OFFSET..].copy_from_slice(code);
        // Align pool to 4 bytes.
        while !out.len().is_multiple_of(4) {
            out.push(0);
        }
        for w in pool {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
    }

    fn push16(buf: &mut Vec<u8>, insn: u16) {
        buf.extend_from_slice(&insn.to_le_bytes());
    }

    fn ldr_lit(buf: &mut Vec<u8>, rt: u16, pool_idx: usize, total_code_len: usize) {
        // PC-relative offset from current instruction (code starts at 4-byte-aligned CODE_OFFSET).
        let pc = buf.len();
        let aligned_pc4 = (pc + 4) & !3;
        let pool_base = (total_code_len + 3) & !3;
        let target = pool_base + pool_idx * 4;
        assert!(target >= aligned_pc4 && (target - aligned_pc4).is_multiple_of(4));
        let imm8 = ((target - aligned_pc4) / 4) as u16;
        assert!(imm8 <= 0xff);
        push16(buf, 0x4800 | (rt << 8) | imm8);
    }

    #[test]
    fn app_allows_safe_loop_and_gpioa_bsrr_brr_usart_systick() {
        let mut code = Vec::new();
        let len = 18;
        ldr_lit(&mut code, 0, 0, len); // 0x4800_0018 (GPIOA_BSRR)
        push16(&mut code, 0x2102); // movs r1, #2
        push16(&mut code, 0x6001); // str r1, [r0, #0]
        push16(&mut code, 0x6101); // str r1, [r0, #16] -> GPIOA_BRR
        ldr_lit(&mut code, 2, 1, len); // USART1_TDR
        push16(&mut code, 0x6011); // str r1, [r2, #0]
        ldr_lit(&mut code, 3, 2, len); // SysTick
        push16(&mut code, 0x6019); // str r1, [r3, #0]
        push16(&mut code, 0xe7fe); // b .
        assert_eq!(code.len(), len);
        let img = make_image(
            APP_FLASH_BASE,
            &code,
            &[0x4800_0018, USART1_TDR, SYSTICK_BASE],
        );
        verify_binary(Role::App, APP_FLASH_BASE, &img).unwrap();
    }

    #[test]
    fn app_rejects_gpioa_moder_via_literal_pool_and_shift() {
        // Via literal pool
        let mut code = Vec::new();
        ldr_lit(&mut code, 0, 0, 8); // 0x4800_0000
        push16(&mut code, 0x2100); // movs r1, #0
        push16(&mut code, 0x6001); // str r1, [r0, #0]
        push16(&mut code, 0xe7fe);
        let img = make_image(APP_FLASH_BASE, &code, &[GPIOA_BASE]);
        assert!(verify_binary(Role::App, APP_FLASH_BASE, &img).is_err());

        // Via movs r0, #0x48; lsls r0, r0, #24
        let mut code2 = Vec::new();
        push16(&mut code2, 0x2048); // movs r0, #0x48
        push16(&mut code2, 0x0600); // lsls r0, r0, #24
        push16(&mut code2, 0x2100); // movs r1, #0
        push16(&mut code2, 0x6001); // str r1, [r0, #0]
        push16(&mut code2, 0xe7fe);
        let img2 = make_image(APP_FLASH_BASE, &code2, &[]);
        assert!(verify_binary(Role::App, APP_FLASH_BASE, &img2).is_err());
    }

    #[test]
    fn app_rejects_gpioc_moder_gpiod_afrl_and_gpioc_bsrr() {
        for addr in [GPIOC_BASE, GPIOD_BASE + GPIO_AFRL, GPIOC_BASE + GPIO_BSRR] {
            let mut code = Vec::new();
            ldr_lit(&mut code, 0, 0, 8);
            push16(&mut code, 0x2120);
            push16(&mut code, 0x6001);
            push16(&mut code, 0xe7fe);
            let img = make_image(APP_FLASH_BASE, &code, &[addr]);
            assert!(
                verify_binary(Role::App, APP_FLASH_BASE, &img).is_err(),
                "expected app write to {addr:#010x} to be rejected"
            );
        }
    }

    #[test]
    fn app_rejects_option_bytes_keys_optkeyr_and_unknown_store() {
        for forbidden in [OPT_BYTES_START, FLASH_OPTKEYR, OPT_KEY1, OPT_KEY2] {
            let img = make_image(APP_FLASH_BASE, &[0xfe, 0xe7], &[forbidden]);
            assert!(verify_binary(Role::App, APP_FLASH_BASE, &img).is_err());
            assert!(verify_binary(Role::Loader, FLASH_BASE, &img).is_err());
        }

        // Unknown pointer store (r0 is uninitialized/unknown on entry).
        let mut code = Vec::new();
        push16(&mut code, 0x2100);
        push16(&mut code, 0x6001); // str r1, [r0, #0]
        push16(&mut code, 0xe7fe);
        let img = make_image(APP_FLASH_BASE, &code, &[]);
        assert!(verify_binary(Role::App, APP_FLASH_BASE, &img).is_err());
        assert!(verify_binary(Role::Loader, FLASH_BASE, &img).is_err());
    }

    #[test]
    fn app_rejects_indirect_branch_to_unknown_or_external() {
        // bx r0 (unknown)
        let mut code = Vec::new();
        push16(&mut code, 0x4700);
        let img = make_image(APP_FLASH_BASE, &code, &[]);
        assert!(verify_binary(Role::App, APP_FLASH_BASE, &img).is_err());

        // bx r0 where r0 = 0x0800_00c9 (outside app range)
        let mut code2 = Vec::new();
        ldr_lit(&mut code2, 0, 0, 4);
        push16(&mut code2, 0x4700);
        let img2 = make_image(APP_FLASH_BASE, &code2, &[0x0800_00c9]);
        assert!(verify_binary(Role::App, APP_FLASH_BASE, &img2).is_err());
    }

    #[test]
    fn loader_rejects_flash_cr_option_bits() {
        for bad_val in [1u32 << 4, 1 << 5, 1 << 9, 1 << 13, 0x0000_0012] {
            let mut code = Vec::new();
            ldr_lit(&mut code, 0, 0, 8); // FLASH_CR
            ldr_lit(&mut code, 1, 1, 8); // bad_val
            push16(&mut code, 0x6001); // str r1, [r0, #0]
            push16(&mut code, 0xe7fe);
            let img = make_image(FLASH_BASE, &code, &[FLASH_CR, bad_val]);
            assert!(
                verify_binary(Role::Loader, FLASH_BASE, &img).is_err(),
                "expected FLASH_CR={bad_val:#x} to be rejected"
            );
        }
    }

    #[test]
    fn loader_allows_safe_flash_cr_and_swd_preserving_gpioa_moder() {
        let mut code = Vec::new();
        let len = 26;
        // FLASH_CR = 0x42
        ldr_lit(&mut code, 0, 0, len); // 0x4002_2010
        push16(&mut code, 0x2142);
        push16(&mut code, 0x6001);
        // GPIOA_MODER RMW touching only PA1/PA2 (bits 2..5)
        ldr_lit(&mut code, 2, 1, len); // 0x4800_0000
        push16(&mut code, 0x6813); // ldr r3, [r2, #0]
        push16(&mut code, 0x2414); // movs r4, #0x14
        push16(&mut code, 0x4323); // orrs r3, r4
        push16(&mut code, 0x2428); // movs r4, #0x28
        push16(&mut code, 0x43a3); // bics r3, r4
        push16(&mut code, 0x6013); // str r3, [r2, #0]
        // Read-only HSI trim at 0x1fff_f820 is allowed in Loader.
        ldr_lit(&mut code, 5, 2, len); // 0x1fff_f820
        push16(&mut code, 0x682d); // ldr r5, [r5, #0]
        push16(&mut code, 0xe7fe);
        assert_eq!(code.len(), len);
        let img = make_image(FLASH_BASE, &code, &[FLASH_CR, GPIOA_BASE, 0x1fff_f820]);
        verify_binary(Role::Loader, FLASH_BASE, &img).unwrap();
    }

    #[test]
    fn loader_rejects_swd_pin_gpioa_moder_and_pc5_high() {
        // Direct overwrite of GPIOA_MODER
        let mut code = Vec::new();
        ldr_lit(&mut code, 0, 0, 8);
        push16(&mut code, 0x2100);
        push16(&mut code, 0x6001);
        push16(&mut code, 0xe7fe);
        let img = make_image(FLASH_BASE, &code, &[GPIOA_BASE]);
        assert!(verify_binary(Role::Loader, FLASH_BASE, &img).is_err());

        // RMW modifying PA13/PA14 (bits 26..29)
        let mut code2 = Vec::new();
        ldr_lit(&mut code2, 0, 0, 12); // GPIOA_BASE
        push16(&mut code2, 0x6801); // ldr r1, [r0, #0]
        ldr_lit(&mut code2, 2, 1, 12); // 0x0c00_0000
        push16(&mut code2, 0x4391); // bics r1, r2
        push16(&mut code2, 0x6001); // str r1, [r0, #0]
        push16(&mut code2, 0xe7fe);
        let img2 = make_image(FLASH_BASE, &code2, &[GPIOA_BASE, 0x0c00_0000]);
        assert!(verify_binary(Role::Loader, FLASH_BASE, &img2).is_err());

        // GPIOC_BSRR setting PC5 (0x20)
        let mut code3 = Vec::new();
        ldr_lit(&mut code3, 0, 0, 8);
        push16(&mut code3, 0x2120);
        push16(&mut code3, 0x6001);
        push16(&mut code3, 0xe7fe);
        let img3 = make_image(FLASH_BASE, &code3, &[GPIOC_BASE + GPIO_BSRR]);
        assert!(verify_binary(Role::Loader, FLASH_BASE, &img3).is_err());

        // GPIOC_BSRR resetting PC5 (1 << 21) is allowed.
        let mut code4 = Vec::new();
        ldr_lit(&mut code4, 0, 0, 8); // GPIOC_BSRR
        ldr_lit(&mut code4, 1, 1, 8); // 1 << 21
        push16(&mut code4, 0x6001);
        push16(&mut code4, 0xe7fe);
        let img4 = make_image(FLASH_BASE, &code4, &[GPIOC_BASE + GPIO_BSRR, 1 << 21]);
        verify_binary(Role::Loader, FLASH_BASE, &img4).unwrap();
    }

    #[test]
    fn loader_rejects_option_byte_store_via_computed_address() {
        // Compute 0x1fff_f800 from 0x1fff_f820 - 0x20 (evades constant word scan!).
        let mut code = Vec::new();
        ldr_lit(&mut code, 0, 0, 10); // 0x1fff_f820
        push16(&mut code, 0x3820); // subs r0, #0x20
        push16(&mut code, 0x2100); // movs r1, #0
        push16(&mut code, 0x6001); // str r1, [r0, #0]
        push16(&mut code, 0xe7fe);
        let img = make_image(FLASH_BASE, &code, &[0x1fff_f820]);
        assert!(verify_binary(Role::Loader, FLASH_BASE, &img).is_err());
    }

    #[test]
    fn verifies_real_built_firmware_binaries_if_present() {
        let dir = std::path::Path::new(
            "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.100.1/thumbv6m-none-eabi/release",
        );
        if !dir.exists() {
            return;
        }
        for (name, role, base) in [
            ("lcm-a.bin", Role::App, SLOT_A_BASE),
            ("lcm-b.bin", Role::App, SLOT_B_BASE),
            ("lcm-loader.bin", Role::Loader, FLASH_BASE),
        ] {
            let path = dir.join(name);
            if let Ok(bytes) = std::fs::read(&path) {
                verify_binary(role, base, &bytes)
                    .unwrap_or_else(|e| panic!("{name} failed audit: {e:#}"));
            }
        }
    }
}
