//! Abstract value lattice (`Num`, `Val`) and relational machine state (`State`).

use crate::hk32::{SRAM_BASE, SRAM_END};
use std::collections::{BTreeMap, BTreeSet};

pub(super) const MAX_SET_ELEMS: usize = 96;
const MAX_LARGE_SET_ELEMS: usize = 8;

fn fits_one_of(vals: &[u32]) -> bool {
    vals.len() <= MAX_LARGE_SET_ELEMS
        || (vals.len() <= MAX_SET_ELEMS
            && vals
                .first()
                .zip(vals.last())
                .is_some_and(|(&lo, &hi)| hi.saturating_sub(lo) <= 256))
}

fn subword_mask(width: u32) -> u32 {
    match width {
        1 => 0xff,
        2 => 0xffff,
        _ => u32::MAX,
    }
}

fn map_one_of(xs: &[u32], f: impl Fn(u32) -> u32) -> Val {
    let mut v: Vec<u32> = xs.iter().copied().map(f).collect();
    v.sort_unstable();
    v.dedup();
    if v.len() == 1 {
        Val::exact(v[0])
    } else {
        Val::OneOf(v)
    }
}

/// Abstract numeric value combining tristate bits (`must1`/`may1`) and unsigned interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(super) struct Num {
    pub(super) must1: u32,
    pub(super) may1: u32,
    pub(super) lo: u32,
    pub(super) hi: u32,
}

impl Num {
    pub(super) const TOP: Self = Self {
        must1: 0,
        may1: u32::MAX,
        lo: 0,
        hi: u32::MAX,
    };

    pub(super) const fn exact(v: u32) -> Self {
        Self {
            must1: v,
            may1: v,
            lo: v,
            hi: v,
        }
    }

    pub(super) fn normalize(mut self) -> Self {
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
            let msb_mask = u32::MAX.checked_shr(self.hi.leading_zeros()).unwrap_or(0);
            self.may1 &= msb_mask;
            // Tighten must1 common prefix when lo and hi share leading bits.
            let diff = self.lo ^ self.hi;
            let prefix_mask = if diff == 0 {
                u32::MAX
            } else {
                u32::MAX.checked_shl(32 - diff.leading_zeros()).unwrap_or(0)
            };
            self.must1 |= self.lo & prefix_mask;
            self.may1 &= self.lo | !prefix_mask;
            self.may1 |= self.must1;
        }
        self
    }

    pub(super) fn is_exact(self) -> Option<u32> {
        if self.lo == self.hi {
            Some(self.lo)
        } else if self.must1 == self.may1 {
            Some(self.must1)
        } else {
            None
        }
    }

    pub(super) fn join(self, other: Self) -> Self {
        Self {
            must1: self.must1 & other.must1,
            may1: self.may1 | other.may1,
            lo: self.lo.min(other.lo),
            hi: self.hi.max(other.hi),
        }
        .normalize()
    }

    pub(super) fn add(self, rhs: Self) -> Self {
        if let (Some(a), Some(b)) = (self.is_exact(), rhs.is_exact()) {
            return Self::exact(a.wrapping_add(b));
        }
        // If no carry is possible between any two bits, add == or.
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

    pub(super) fn sub(self, rhs: Self) -> Self {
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

    pub(super) fn and(self, rhs: Self) -> Self {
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

    pub(super) fn or(self, rhs: Self) -> Self {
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

    pub(super) fn xor(self, rhs: Self) -> Self {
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

    pub(super) fn bic(self, rhs: Self) -> Self {
        let not_rhs = Self {
            must1: !rhs.may1,
            may1: !rhs.must1,
            lo: 0,
            hi: u32::MAX,
        };
        self.and(not_rhs)
    }

    pub(super) fn not(self) -> Self {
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

    pub(super) fn shl(self, shift: u32) -> Self {
        if shift == 0 {
            return self;
        }
        if shift >= 32 {
            return Self::exact(0);
        }
        if let Some(a) = self.is_exact() {
            return Self::exact(a << shift);
        }
        let (lo, hi) = if self.hi <= (u32::MAX >> shift) {
            (self.lo << shift, self.hi << shift)
        } else {
            (0, u32::MAX)
        };
        Self {
            must1: self.must1 << shift,
            may1: self.may1 << shift,
            lo,
            hi,
        }
        .normalize()
    }

    pub(super) fn lsr(self, shift: u32) -> Self {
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

    pub(super) fn asr(self, shift: u32) -> Self {
        if shift == 0 {
            return self;
        }
        let s = shift.min(31);
        if let Some(a) = self.is_exact() {
            return Self::exact(a.cast_signed().wrapping_shr(s).cast_unsigned());
        }
        Self::TOP
    }
}

/// Abstract value lattice for ARMv6-M registers and stack slots.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub(super) enum Val {
    Num(Num),
    /// Sorted, deduplicated small set of exact values (length `2..=MAX_SET_ELEMS`).
    OneOf(Vec<u32>),
    /// Value derived from reading `addr`, tracking bits modified/set/cleared.
    RegMod {
        addr: u32,
        mod_mask: u32,
        must1: u32,
        must0: u32,
    },
    /// Pointer into SRAM stack frame. `offset` is signed offset from initial MSP (`SRAM_END`).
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
    /// Authenticated app slot entry vector read from `[SLOT_A_BASE + 4]` or `[SLOT_B_BASE + 4]`.
    AppEntry,
    /// Completely unknown scalar or pointer.
    Unknown,
}

impl Val {
    pub(super) const fn exact(v: u32) -> Self {
        Self::Num(Num::exact(v))
    }

    pub(super) fn as_exact(&self) -> Option<u32> {
        match self {
            Self::Num(n) => n.is_exact(),
            Self::Stack { offset: Some(off) } => {
                let addr = i64::from(SRAM_END).checked_add(i64::from(*off))?;
                u32::try_from(addr).ok()
            }
            _ => None,
        }
    }

    pub(super) fn as_num(&self) -> Num {
        match self {
            Self::Num(n) => *n,
            Self::OneOf(vs) => vs
                .iter()
                .copied()
                .map(Num::exact)
                .reduce(Num::join)
                .unwrap_or(Num::TOP),
            Self::Stack { offset: Some(off) } => Num::exact(SRAM_END.wrapping_add_signed(*off)),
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

    #[allow(clippy::too_many_lines)]
    pub(super) fn join(&self, other: &Self) -> Self {
        if self == other {
            return self.clone();
        }
        match (self, other) {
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

    pub(super) fn widen(&self, next: &Self) -> Self {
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

    pub(super) fn add(&self, rhs: &Self) -> Self {
        // Stack/SRAM pointer arithmetic.
        if let Some(res) = pointer_add(self, rhs).or_else(|| pointer_add(rhs, self)) {
            return res;
        }
        // RegMod + disjoint constant (compiler emits `adds r3, r5, #val` after `bics`).
        if let Some(res) = regmod_add(self, rhs).or_else(|| regmod_add(rhs, self)) {
            return res;
        }
        if let (Self::OneOf(xs), Some(b)) = (self, rhs.as_exact()) {
            return map_one_of(xs, |x| x.wrapping_add(b));
        }
        if let (Some(a), Self::OneOf(ys)) = (self.as_exact(), rhs) {
            return map_one_of(ys, |y| a.wrapping_add(y));
        }
        if matches!(self, Self::Unknown) || matches!(rhs, Self::Unknown) {
            return Self::Unknown;
        }
        Self::Num(self.as_num().add(rhs.as_num()))
    }

    pub(super) fn sub(&self, rhs: &Self) -> Self {
        if let Self::Stack { offset: Some(off) } = self
            && let Some(d) = rhs.as_exact()
            && let Ok(d_signed) = i32::try_from(d)
            && let Some(new_off) = off.checked_sub(d_signed)
        {
            return Self::Stack {
                offset: Some(new_off),
            };
        }
        if let (Self::OneOf(xs), Some(b)) = (self, rhs.as_exact()) {
            return map_one_of(xs, |x| x.wrapping_sub(b));
        }
        if matches!(self, Self::Unknown) || matches!(rhs, Self::Unknown) {
            return Self::Unknown;
        }
        Self::Num(self.as_num().sub(rhs.as_num()))
    }

    pub(super) fn or(&self, rhs: &Self) -> Self {
        if let Some(res) = regmod_or(self, rhs).or_else(|| regmod_or(rhs, self)) {
            return res;
        }
        Self::Num(self.as_num().or(rhs.as_num()))
    }

    pub(super) fn bic(&self, rhs: &Self) -> Self {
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

    pub(super) fn and(&self, rhs: &Self) -> Self {
        if let Some(res) = regmod_and(self, rhs).or_else(|| regmod_and(rhs, self)) {
            return res;
        }
        Self::Num(self.as_num().and(rhs.as_num()))
    }
}

fn pointer_add(ptr: &Val, off: &Val) -> Option<Val> {
    match ptr {
        Val::Stack { offset: Some(base) } => {
            if let Some(d) = off.as_exact()
                && let Ok(d_signed) = i32::try_from(d)
                && let Some(new_off) = base.checked_add(d_signed)
                && let Some(addr) = i64::from(SRAM_END).checked_add(i64::from(new_off))
                && (i64::from(SRAM_BASE)..=i64::from(SRAM_END)).contains(&addr)
            {
                return Some(Val::Stack {
                    offset: Some(new_off),
                });
            }
            let n = off.as_num();
            let base_addr = i64::from(SRAM_END).checked_add(i64::from(*base))?;
            let lo = base_addr.checked_add(i64::from(n.lo))?;
            let hi = base_addr.checked_add(i64::from(n.hi))?;
            if lo >= i64::from(SRAM_BASE) && hi <= i64::from(SRAM_END) {
                return Some(Val::SramRange {
                    lo: u32::try_from(lo).ok()?,
                    hi: u32::try_from(hi).ok()?,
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
                    lo: u32::try_from(lo).ok()?,
                    hi: u32::try_from(hi).ok()?,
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

fn regmod_and(rm: &Val, val: &Val) -> Option<Val> {
    if let Val::RegMod {
        addr,
        mod_mask,
        must1,
        must0,
    } = rm
        && let Some(mask) = val.as_exact()
    {
        let cleared = !mask;
        return Some(Val::RegMod {
            addr: *addr,
            mod_mask: mod_mask | cleared,
            must1: must1 & mask,
            must0: must0 | cleared,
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

pub(super) fn sram_byte_range(ptr: &Val, len: u32) -> Option<(u32, u32)> {
    let (start, hi_start) = match ptr {
        Val::Stack { offset: Some(off) } => {
            let s = i64::from(SRAM_END).checked_add(i64::from(*off))?;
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
    (start >= SRAM_BASE && end <= SRAM_END).then_some((start, end))
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) enum CmpInfo {
    RegImm { reg: u8, imm: u32 },
    RegReg { lhs: u8, rhs: u8 },
}

/// Optional sound provenance tracking `reg` relative to a stack slot `slot`
/// holding an upper bound (`val < stack[slot]` or `val == stack[slot] + 1`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Rel {
    /// Register holds a value strictly less than register `reg`.
    LtReg(u8),
    /// Register holds `stack[slot] + 1`.
    SuccOfSlot(i32),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct State {
    pub(super) regs: [Val; 16],
    /// Word-aligned stack slots keyed by signed byte offset from initial MSP (`SRAM_END`).
    pub(super) stack: BTreeMap<i32, Val>,
    pub(super) last_cmp: Option<CmpInfo>,
    /// Sound inductive strict-less-than facts: `(a, b)` means `stack[a] < stack[b]`.
    slot_lt: BTreeSet<(i32, i32)>,
    /// Sound facts `(slot, reg)` meaning `stack[slot] < regs[reg]`.
    slot_lt_reg: BTreeSet<(i32, u8)>,
    /// Stack slot that each register was most recently loaded verbatim from.
    pub(super) reg_eq_slot: [Option<i32>; 16],
    /// Transient per-register provenance for propagating `slot_lt`.
    pub(super) reg_rel: [Option<Rel>; 16],
}

impl State {
    pub(super) fn initial() -> Self {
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

    pub(super) fn join(&self, other: &Self, widen: bool) -> (Self, bool) {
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
        let reg_rel = std::array::from_fn(|i| {
            let r = if self.reg_rel[i] == other.reg_rel[i] {
                self.reg_rel[i]
            } else if let (Some(Rel::LtReg(r)), None) = (self.reg_rel[i], other.reg_rel[i])
                && other.regs[i].as_num().hi < other.regs[usize::from(r)].as_num().lo
            {
                Some(Rel::LtReg(r))
            } else if let (None, Some(Rel::LtReg(r))) = (self.reg_rel[i], other.reg_rel[i])
                && self.regs[i].as_num().hi < self.regs[usize::from(r)].as_num().lo
            {
                Some(Rel::LtReg(r))
            } else {
                None
            };
            if r != self.reg_rel[i] {
                changed = true;
            }
            r
        });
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

    fn clear_succ_of_slot(&mut self, slot: i32) {
        for r in &mut self.reg_rel {
            if matches!(*r, Some(Rel::SuccOfSlot(s)) if s == slot) {
                *r = None;
            }
        }
    }

    fn kill_slot_lt(&mut self, slot: i32) {
        self.slot_lt.retain(|&(a, b)| a != slot && b != slot);
        self.slot_lt_reg.retain(|&(s, _)| s != slot);
        for s in &mut self.reg_eq_slot {
            if *s == Some(slot) {
                *s = None;
            }
        }
        self.clear_succ_of_slot(slot);
    }

    pub(super) fn kill_reg_rel(&mut self, reg: usize) {
        self.reg_eq_slot[reg] = None;
        self.reg_rel[reg] = None;
        self.slot_lt_reg.retain(|&(_, r)| usize::from(r) != reg);
        for r in &mut self.reg_rel {
            if matches!(*r, Some(Rel::LtReg(other)) if usize::from(other) == reg) {
                *r = None;
            }
        }
    }

    /// Clear `last_cmp` if it references `reg`, preventing stale branch refinement
    /// after a non-flag-setting overwrite (e.g. `LDR`, `UXTB`, `POP`, `LDMIA`).
    pub(super) fn clear_cmp_touching(&mut self, reg: usize) {
        let touches = match self.last_cmp {
            Some(CmpInfo::RegImm { reg: r, .. }) => usize::from(r) == reg,
            Some(CmpInfo::RegReg { lhs, rhs }) => {
                usize::from(lhs) == reg || usize::from(rhs) == reg
            }
            None => false,
        };
        if touches {
            self.last_cmp = None;
        }
    }

    /// Record sound `stack[slot] < stack[other]` whenever `val` and `stack[other]` prove it.
    fn update_slot_lt_on_write(&mut self, slot: i32, val: &Val, rel: Option<Rel>) {
        let prev_above_slot: Vec<i32> = self
            .slot_lt
            .iter()
            .filter_map(|&(a, b)| (a == slot).then_some(b))
            .collect();
        let prev_below_slot: Vec<i32> = self
            .slot_lt
            .iter()
            .filter_map(|&(a, b)| (b == slot).then_some(a))
            .collect();
        self.slot_lt.retain(|&(a, b)| a != slot && b != slot);
        self.slot_lt_reg.retain(|&(s, _)| s != slot);
        self.clear_succ_of_slot(slot);
        let vn = val.as_num();
        if let Some(Rel::LtReg(r)) = rel {
            self.slot_lt_reg.insert((slot, r));
        }
        for b in prev_above_slot {
            if let Some(bv) = self.stack.get(&b)
                && vn.hi < bv.as_num().lo
            {
                self.slot_lt.insert((slot, b));
            }
        }
        for a in prev_below_slot {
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

    pub(super) fn update_slot_lt_on_store_reg(&mut self, slot: i32, src_reg: usize, val: &Val) {
        let rel = self.reg_rel[src_reg];
        let promoted: Vec<i32> = self
            .slot_lt_reg
            .iter()
            .filter_map(|&(s, r)| (usize::from(r) == src_reg && s != slot).then_some(s))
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
                if rn.hi < 0x1000
                    && vn.hi < rn.lo
                    && let Ok(r_u8) = u8::try_from(r)
                {
                    self.slot_lt_reg.insert((slot, r_u8));
                }
            }
        }
    }

    pub(super) fn bound_val_with_rel(&self, reg: usize, val: Val) -> Val {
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

    pub(super) fn stack_write(&mut self, offset: i32, width: u32, val: Val) {
        let start = offset;
        let width_i32 = width.cast_signed();
        let end = offset.saturating_add(width_i32);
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
        if offset - aligned + width_i32 <= 4 && matches!(val, Val::Num(_) | Val::OneOf(_)) {
            let shift = (offset - aligned).cast_unsigned() * 8;
            let field_mask = subword_mask(width) << shift;
            let vn = val.as_num();
            let prev = self.stack.get(&aligned).map_or(Num::TOP, Val::as_num);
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

    pub(super) fn stack_invalidate_range(&mut self, lo_addr: u32, hi_addr: u32) {
        let start = i32::try_from(i64::from(lo_addr) - i64::from(SRAM_END)).unwrap_or(i32::MIN);
        let end = i32::try_from(i64::from(hi_addr) - i64::from(SRAM_END)).unwrap_or(i32::MAX);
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

    pub(super) fn stack_fill_zero_range(&mut self, lo_addr: u32, hi_addr: u32) {
        let start = i32::try_from(i64::from(lo_addr) - i64::from(SRAM_END)).unwrap_or(i32::MIN);
        let end = i32::try_from(i64::from(hi_addr) - i64::from(SRAM_END)).unwrap_or(i32::MAX);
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
                let prev = self.stack.get(&slot).map_or(Num::TOP, Val::as_num);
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

    pub(super) fn stack_read(&self, offset: i32, width: u32) -> Val {
        if width == 4 && offset % 4 == 0 {
            return self.stack.get(&offset).cloned().unwrap_or(Val::Unknown);
        }
        let max = subword_mask(width);
        let aligned = offset & !3;
        if (offset - aligned).cast_unsigned() + width <= 4
            && let Some(Val::Num(n)) = self.stack.get(&aligned)
        {
            let shift = (offset - aligned).cast_unsigned() * 8;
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
    #[allow(clippy::too_many_lines)]
    pub(super) fn refine(&self, cond: u8) -> Option<Self> {
        let Some(cmp) = &self.last_cmp else {
            return Some(self.clone());
        };
        // Refine `lhs` from `slot_lt` on `cmp lhs, rhs; bne` when `lhs = stack[src] + 1`
        // and `rhs = stack[bound]` with `(src, bound) ∈ slot_lt`.
        if cond == 1
            && let CmpInfo::RegReg { lhs, rhs } = cmp
            && let Some(Rel::SuccOfSlot(src)) = self.reg_rel[usize::from(*lhs)]
            && let Some(bound) = self.reg_eq_slot[usize::from(*rhs)]
            && self.slot_lt.contains(&(src, bound))
        {
            let mut out = self.clone();
            out.reg_rel[usize::from(*lhs)] = Some(Rel::LtReg(*rhs));
            return Some(out);
        }
        let (reg, imm) = match cmp {
            CmpInfo::RegImm { reg, imm } => (*reg, *imm),
            CmpInfo::RegReg { lhs, rhs } => {
                if let Some(c) = self.regs[usize::from(*rhs)].as_exact() {
                    (*lhs, c)
                } else {
                    return Some(self.clone());
                }
            }
        };
        let reg_idx = usize::from(reg);
        let n = match &self.regs[reg_idx] {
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
                out.regs[reg_idx] = narrowed.clone();
                if let Some(slot) = out.reg_eq_slot[reg_idx] {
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
        out.regs[reg_idx] = narrowed.clone();
        if let Some(slot) = out.reg_eq_slot[reg_idx] {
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

pub(super) fn state_fingerprint(entry: u32, s: &State) -> u64 {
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
