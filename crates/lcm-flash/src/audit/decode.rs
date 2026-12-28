//! ARMv6-M (Thumb-1) instruction transfer, known-helper summaries, and worklist driver.

use super::domain::{
    CmpInfo, MAX_SET_ELEMS, Num, Rel, State, Val, sram_byte_range, state_fingerprint,
};
use super::{Role, policy, read_width};
use crate::hk32::{GPIO_BASE, GPIO_END, SLOT_A_BASE, SLOT_B_BASE, SRAM_BASE, SRAM_END};
use anyhow::{Result, bail, ensure};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const MAX_CALL_DEPTH: usize = 16;
const MAX_BLOCK_VISITS: usize = 320;
const MAX_TOTAL_STEPS: usize = 500_000;
const MAX_RAMCODE_SIZE: usize = 256;

/// Copied `.ramcode` segment tracked in `Role::Loader`.
#[derive(Clone, Debug)]
pub(super) struct Ramcode {
    dest_start: u32,
    bytes: Vec<u8>,
}

pub(super) struct Verifier<'a> {
    pub(super) role: Role,
    pub(super) base: u32,
    pub(super) end: u32,
    pub(super) code_start: u32,
    pub(super) bytes: &'a [u8],
    pub(super) ramcode: Option<Ramcode>,
    pub(super) steps: usize,
    /// Memoized return states (up to 2 disjunctive states to preserve `Option` discriminant correlation).
    pub(super) func_summaries: BTreeMap<(u32, u64), Vec<State>>,
    pub(super) active_funcs: BTreeSet<u32>,
}

impl Verifier<'_> {
    fn in_flash_code(&self, addr: u32, len: u32) -> bool {
        addr >= self.code_start && addr.checked_add(len).is_some_and(|e| e <= self.end)
    }

    fn in_ramcode(&self, addr: u32, len: u32) -> bool {
        if self.role != Role::Loader {
            return false;
        }
        if let Some(rc) = &self.ramcode {
            let rc_len = u32::try_from(rc.bytes.len()).unwrap_or(u32::MAX);
            let rc_end = rc.dest_start.saturating_add(rc_len);
            return addr >= rc.dest_start && addr.checked_add(len).is_some_and(|e| e <= rc_end);
        }
        false
    }

    fn in_allowed_code(&self, addr: u32, len: u32) -> bool {
        self.in_flash_code(addr, len) || self.in_ramcode(addr, len)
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
            let rc_len = u32::try_from(rc.bytes.len()).unwrap_or(u32::MAX);
            let rc_end = rc.dest_start.saturating_add(rc_len);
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
            // Check if reading from `{SLOT_A_BASE + 4, SLOT_B_BASE + 4}`.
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

    /// Enforce safety policy before updating abstract stack contents.
    fn perform_store(
        &self,
        pc: u32,
        st: &mut State,
        addr_val: &Val,
        width: u32,
        reg: usize,
    ) -> Result<()> {
        let val = st.regs[reg].clone();
        policy::check_store(self.role, pc, addr_val, width, &val)?;
        Self::apply_stack_store(st, addr_val, width, val);
        Ok(())
    }

    fn apply_stack_store(st: &mut State, addr_val: &Val, width: u32, data: Val) {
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

    fn matches_insns(&self, entry: u32, pattern: &[u16]) -> bool {
        pattern.iter().enumerate().all(|(i, &exp)| {
            let off = u32::try_from(i).unwrap_or(u32::MAX).saturating_mul(2);
            self.read_insn_u16(entry.wrapping_add(off))
                .is_ok_and(|w| w == exp)
        })
    }

    fn is_memcpy_entry(&self, entry: u32) -> bool {
        // `subs r2, #1; bcc +2; ldrb r3, [r1, r2]; strb r3, [r0, r2]; b -4; bx lr`
        const MEMCPY: [u16; 6] = [0x3a01, 0xd302, 0x5c8b, 0x5483, 0xe7fa, 0x4770];
        self.matches_insns(entry, &MEMCPY)
    }

    fn is_memclr_entry(&self, entry: u32) -> bool {
        // `movs r2, #0` followed immediately by `__aeabi_memset`.
        self.read_insn_u16(entry).is_ok_and(|w| w == 0x2200) && self.is_memset_entry(entry + 2)
    }

    fn is_memset_entry(&self, entry: u32) -> bool {
        // `subs r1, #1; bcc +1; strb r2, [r0, r1]; b -3; bx lr`
        const MEMSET: [u16; 5] = [0x3901, 0xd301, 0x5442, 0xe7fb, 0x4770];
        self.matches_insns(entry, &MEMSET)
    }

    fn is_apply_fields_entry(&self, entry: u32) -> bool {
        // Table-driven RMW helper: `for (clr, off, set) in table[..count] { *(base+off) = (*(base+off) & !clr) | set; }`.
        const APPLY_FIELDS: [u16; 17] = [
            0xb5b0, 0xaf02, 0x230c, 0x4353, 0x2b00, 0xd009, 0x790a, 0x5884, 0x680d, 0x43ac, 0x688d,
            0x4325, 0x5085, 0x3b0c, 0x310c, 0xe7f3, 0xbdb0,
        ];
        self.matches_insns(entry, &APPLY_FIELDS)
    }

    fn handle_apply_fields(&self, entry: u32, init: &State) -> Result<State> {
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
            policy::check_store_exact(self.role, entry, addr, 4, &val)?;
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
            && len <= u32::try_from(MAX_RAMCODE_SIZE).unwrap_or(u32::MAX)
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

    fn handle_memset(entry: u32, init: &State) -> Result<State> {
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

    #[allow(clippy::too_many_lines)]
    pub(super) fn verify_func(
        &mut self,
        entry: u32,
        init: State,
        depth: usize,
    ) -> Result<Vec<State>> {
        ensure!(
            depth <= MAX_CALL_DEPTH,
            "call depth exceeded {MAX_CALL_DEPTH} entering {entry:#010x}"
        );
        ensure!(
            !self.active_funcs.contains(&entry),
            "recursive call to {entry:#010x} is not supported"
        );
        let fp = state_fingerprint(entry, &init);
        if let Some(cached) = self.func_summaries.get(&(entry, fp)) {
            return Ok(cached.clone());
        }

        // Fast, exact summary for known `__aeabi_memcpy`, `__aeabi_memclr`, `__aeabi_memset`, and table helpers.
        if self.is_memcpy_entry(entry) {
            return Ok(vec![self.handle_memcpy(entry, &init)?]);
        }
        if self.is_memclr_entry(entry) {
            let mut memset_init = init;
            memset_init.regs[2] = Val::exact(0);
            return Ok(vec![Self::handle_memset(entry, &memset_init)?]);
        }
        if self.is_memset_entry(entry) {
            return Ok(vec![Self::handle_memset(entry, &init)?]);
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
            let next_list = match res {
                Ok(list) => list,
                Err(err) => {
                    self.active_funcs.remove(&entry);
                    return Err(err);
                }
            };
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
                    _ if is_bl_call && next_list.len() > 1 && idx < 2 => {
                        u8::try_from(idx + 1).unwrap_or(0)
                    }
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

    fn record_return(cur: &State, out: &mut Vec<State>) {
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

    #[allow(clippy::too_many_lines)]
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
            return self.step_insn32(pc, insn, hw2, st, depth);
        }
        if insn & 0xf800 == 0xe800 || insn & 0xf800 == 0xf800 {
            bail!("unsupported 32-bit Thumb instruction {insn:#06x} at {pc:#010x}");
        }

        let next = pc + 2;

        // 000_11_xx_xxx_xxx_xxx: ADD/SUB reg/imm3
        if insn & 0xf800 == 0x1800 {
            let op = (insn >> 9) & 3;
            let rm_or_imm = usize::from((insn >> 6) & 7);
            let rn = usize::from((insn >> 3) & 7);
            let rd = usize::from(insn & 7);
            let rhs = if op >= 2 {
                Val::exact(u32::from((insn >> 6) & 7))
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

        // 000_xx_xxxxx_xxx_xxx: LSLS/LSRS/ASRS imm5
        if insn & 0xe000 == 0x0000 {
            let op = (insn >> 11) & 3;
            let imm5 = u32::from((insn >> 6) & 0x1f);
            let rm = usize::from((insn >> 3) & 7);
            let rd = usize::from(insn & 7);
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
            let rd = usize::from((insn >> 8) & 7);
            let imm8 = u32::from(insn & 0xff);
            match op {
                0 => {
                    st.kill_reg_rel(rd);
                    st.regs[rd] = Val::exact(imm8);
                    st.last_cmp = None;
                }
                1 => {
                    st.last_cmp = Some(CmpInfo::RegImm {
                        reg: u8::try_from(rd).unwrap_or(0),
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
            let rm = usize::from((insn >> 3) & 7);
            let rdn = usize::from(insn & 7);
            let a = st.regs[rdn].clone();
            let b = st.regs[rm].clone();
            let res = match op {
                0 => a.and(&b),
                1 => Val::Num(a.as_num().xor(b.as_num())),
                2 => b
                    .as_exact()
                    .map_or(Val::Num(Num::TOP), |s| Val::Num(a.as_num().shl(s & 0xff))),
                3 => b
                    .as_exact()
                    .map_or(Val::Num(Num::TOP), |s| Val::Num(a.as_num().lsr(s & 0xff))),
                4 => b
                    .as_exact()
                    .map_or(Val::Num(Num::TOP), |s| Val::Num(a.as_num().asr(s & 0xff))),
                5..=7 => Val::Num(Num::TOP), // ADC, SBC, ROR
                8 | 11 => {
                    // TST, CMN
                    st.last_cmp = None;
                    return Ok(vec![(next, st)]);
                }
                9 => Val::exact(0).sub(&b), // RSBS (NEGS)
                10 => {
                    // CMP
                    st.last_cmp = Some(CmpInfo::RegReg {
                        lhs: u8::try_from(rdn).unwrap_or(0),
                        rhs: u8::try_from(rm).unwrap_or(0),
                    });
                    return Ok(vec![(next, st)]);
                }
                12 => a.or(&b),
                13 => {
                    // MULS
                    if let (Some(x), Some(y)) = (a.as_exact(), b.as_exact()) {
                        Val::exact(x.wrapping_mul(y))
                    } else {
                        Val::Num(Num::TOP)
                    }
                }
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
            let rm = usize::from((insn >> 3) & 0xf);
            let rd = usize::from(((insn >> 4) & 8) | (insn & 7));
            match op {
                0 => {
                    // ADD high reg
                    if rd == 15 {
                        bail!("unsupported ADD to PC at {pc:#010x}");
                    }
                    let res = st.regs[rd].add(&st.regs[rm]);
                    st.kill_reg_rel(rd);
                    st.regs[rd] = res;
                    st.clear_cmp_touching(rd);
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
                        let val = st.regs[rm].clone();
                        let eq_slot = st.reg_eq_slot[rm];
                        let rel = st.reg_rel[rm];
                        st.kill_reg_rel(rd);
                        st.regs[rd] = val;
                        st.reg_eq_slot[rd] = eq_slot;
                        st.reg_rel[rd] = rel;
                        st.clear_cmp_touching(rd);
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
                            if self.in_allowed_code(target, 2) {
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
                        Self::record_return(&st, return_states);
                        return Ok(vec![]);
                    }
                    if self.role == Role::Loader && matches!(target_val, Val::AppEntry) {
                        return Ok(vec![]);
                    }
                    if let Some(raw) = target_val.as_exact() {
                        let target = raw & !1;
                        if raw & 1 == 1 && self.in_allowed_code(target, 2) {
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
            let rt = usize::from((insn >> 8) & 7);
            let imm = u32::from(insn & 0xff) * 4;
            let addr = ((pc + 4) & !3).wrapping_add(imm);
            let val = self.read_data(addr, 4).map(Val::exact).ok_or_else(|| {
                anyhow::anyhow!("literal pool load at {pc:#010x} out of bounds ({addr:#010x})")
            })?;
            st.kill_reg_rel(rt);
            st.regs[rt] = val;
            st.clear_cmp_touching(rt);
            return Ok(vec![(next, st)]);
        }

        // 0101_xxx_xxx_xxx_xxx: Load/store register offset
        if insn & 0xf000 == 0x5000 {
            let op = (insn >> 9) & 7;
            let rm = usize::from((insn >> 6) & 7);
            let rn = usize::from((insn >> 3) & 7);
            let rt = usize::from(insn & 7);
            let addr_val = if st.reg_rel[rm].is_some() || st.reg_eq_slot[rm].is_some() {
                let bounded_rm = st.bound_val_with_rel(rm, st.regs[rm].clone());
                st.regs[rn].add(&bounded_rm)
            } else if st.reg_rel[rn].is_some() || st.reg_eq_slot[rn].is_some() {
                let bounded_rn = st.bound_val_with_rel(rn, st.regs[rn].clone());
                bounded_rn.add(&st.regs[rm])
            } else {
                st.regs[rn].add(&st.regs[rm])
            };
            match op {
                0 => self.perform_store(pc, &mut st, &addr_val, 4, rt)?, // STR
                1 => self.perform_store(pc, &mut st, &addr_val, 2, rt)?, // STRH
                2 => self.perform_store(pc, &mut st, &addr_val, 1, rt)?, // STRB
                3 | 7 => {
                    // LDRSB / LDRSH
                    st.kill_reg_rel(rt);
                    st.regs[rt] = Val::Unknown;
                    st.clear_cmp_touching(rt);
                }
                4..=6 => {
                    // LDR / LDRH / LDRB
                    let width = match op {
                        4 => 4,
                        5 => 2,
                        _ => 1,
                    };
                    st.kill_reg_rel(rt);
                    st.regs[rt] = self.read_val(&st, &addr_val, width);
                    st.clear_cmp_touching(rt);
                }
                _ => unreachable!(),
            }
            return Ok(vec![(next, st)]);
        }

        // 011_x_x_xxxxx_xxx_xxx: Load/store word/byte immediate offset
        if insn & 0xe000 == 0x6000 {
            let is_byte = (insn & 0x1000) != 0;
            let is_load = (insn & 0x0800) != 0;
            let imm5 = u32::from((insn >> 6) & 0x1f);
            let rn = usize::from((insn >> 3) & 7);
            let rt = usize::from(insn & 7);
            let width = if is_byte { 1 } else { 4 };
            let addr_val = st.regs[rn].add(&Val::exact(imm5 * width));
            if is_load {
                st.kill_reg_rel(rt);
                st.regs[rt] = self.read_val(&st, &addr_val, width);
                st.clear_cmp_touching(rt);
            } else {
                self.perform_store(pc, &mut st, &addr_val, width, rt)?;
            }
            return Ok(vec![(next, st)]);
        }

        // 1000_x_xxxxx_xxx_xxx: Load/store halfword immediate offset
        if insn & 0xf000 == 0x8000 {
            let is_load = (insn & 0x0800) != 0;
            let imm5 = u32::from((insn >> 6) & 0x1f);
            let rn = usize::from((insn >> 3) & 7);
            let rt = usize::from(insn & 7);
            let addr_val = st.regs[rn].add(&Val::exact(imm5 * 2));
            if is_load {
                st.kill_reg_rel(rt);
                st.regs[rt] = self.read_val(&st, &addr_val, 2);
                st.clear_cmp_touching(rt);
            } else {
                self.perform_store(pc, &mut st, &addr_val, 2, rt)?;
            }
            return Ok(vec![(next, st)]);
        }

        // 1001_x_xxx_xxxxxxxx: Load/store SP-relative
        if insn & 0xf000 == 0x9000 {
            let is_load = (insn & 0x0800) != 0;
            let rt = usize::from((insn >> 8) & 7);
            let off = u32::from(insn & 0xff) * 4;
            let addr_val = st.regs[13].add(&Val::exact(off));
            if is_load {
                st.kill_reg_rel(rt);
                st.regs[rt] = self.read_val(&st, &addr_val, 4);
                if let Val::Stack { offset: Some(slot) } = addr_val {
                    st.reg_eq_slot[rt] = Some(slot);
                }
                st.clear_cmp_touching(rt);
            } else {
                let val = st.regs[rt].clone();
                self.perform_store(pc, &mut st, &addr_val, 4, rt)?;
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
            let rd = usize::from((insn >> 8) & 7);
            let imm = u32::from(insn & 0xff) * 4;
            let val = if is_sp {
                st.regs[13].add(&Val::exact(imm))
            } else {
                Val::exact(((pc + 4) & !3).wrapping_add(imm))
            };
            st.kill_reg_rel(rd);
            st.regs[rd] = val;
            st.clear_cmp_touching(rd);
            return Ok(vec![(next, st)]);
        }

        // 1011_xxxx_xxxxxxxx: Misc 16-bit
        if insn & 0xf000 == 0xb000 {
            return self.step_misc16(pc, insn, st, depth, return_states);
        }

        // 1100_x_xxx_xxxxxxxx: STMIA / LDMIA
        if insn & 0xf000 == 0xc000 {
            let is_load = (insn & 0x0800) != 0;
            let rn = usize::from((insn >> 8) & 7);
            let list = insn & 0xff;
            let base_val = st.regs[rn].clone();
            let mut idx = 0u32;
            for r in 0..8 {
                if list & (1 << r) != 0 {
                    let a = base_val.add(&Val::exact(idx * 4));
                    if is_load {
                        st.kill_reg_rel(r);
                        st.regs[r] = self.read_val(&st, &a, 4);
                        st.clear_cmp_touching(r);
                    } else {
                        self.perform_store(pc, &mut st, &a, 4, r)?;
                    }
                    idx += 1;
                }
            }
            // Writeback if not overwritten by LDM.
            if !is_load || (list & (1 << rn)) == 0 {
                st.kill_reg_rel(rn);
                st.regs[rn] = base_val.add(&Val::exact(idx * 4));
                st.clear_cmp_touching(rn);
            }
            return Ok(vec![(next, st)]);
        }

        // 1101_xxxx_xxxxxxxx: Conditional branch / UDF / SVC
        if insn & 0xf000 == 0xd000 {
            let cond = u8::try_from((insn >> 8) & 0xf).unwrap_or(0);
            if cond == 0x0e {
                // UDF permanently halts/traps execution.
                return Ok(vec![]);
            }
            if cond == 0x0f {
                bail!("forbidden SVC instruction at {pc:#010x}");
            }
            let imm8 = i32::from((insn & 0xff).to_le_bytes()[0].cast_signed());
            let target_i64 = i64::from(pc) + 4 + i64::from(imm8) * 2;
            let target = u32::try_from(target_i64).unwrap_or(u32::MAX);
            ensure!(
                self.in_allowed_code(target, 2),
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
            let raw = i32::from(insn & 0x07ff);
            let imm11 = if raw & 0x400 != 0 { raw | !0x7ff } else { raw };
            let target_i64 = i64::from(pc) + 4 + i64::from(imm11) * 2;
            let target = u32::try_from(target_i64).unwrap_or(u32::MAX);
            ensure!(
                self.in_allowed_code(target, 2),
                "branch at {pc:#010x} to {target:#010x} outside allowed code range"
            );
            return Ok(vec![(target, st)]);
        }

        bail!("unsupported or invalid Thumb instruction {insn:#06x} at {pc:#010x}");
    }

    #[allow(clippy::too_many_lines)]
    fn step_misc16(
        &mut self,
        pc: u32,
        insn: u16,
        mut st: State,
        depth: usize,
        return_states: &mut Vec<State>,
    ) -> Result<Vec<(u32, State)>> {
        let next = pc + 2;

        // ADD/SUB SP, #imm7*4
        if insn & 0xff00 == 0xb000 {
            let is_sub = (insn & 0x0080) != 0;
            let imm = u32::from(insn & 0x7f) * 4;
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
            let rm = usize::from((insn >> 3) & 7);
            let rd = usize::from(insn & 7);
            let n = st.regs[rm].as_num();
            let res = match op {
                0 => n.is_exact().map_or(Num::TOP, |a| {
                    let [b0, b1, _, _] = a.to_le_bytes();
                    Num::exact(i32::from(i16::from_le_bytes([b0, b1])).cast_unsigned())
                }),
                1 => n.is_exact().map_or(Num::TOP, |a| {
                    Num::exact(i32::from(a.to_le_bytes()[0].cast_signed()).cast_unsigned())
                }),
                2 => n.and(Num::exact(0xffff)),
                3 => n.and(Num::exact(0xff)),
                _ => unreachable!(),
            };
            st.kill_reg_rel(rd);
            st.regs[rd] = Val::Num(res);
            st.clear_cmp_touching(rd);
            return Ok(vec![(next, st)]);
        }
        // PUSH
        if insn & 0xfe00 == 0xb400 {
            let push_lr = (insn & 0x0100) != 0;
            let list = insn & 0xff;
            let count = list.count_ones() + u32::from(push_lr);
            st.regs[13] = st.regs[13].sub(&Val::exact(count * 4));
            let base_sp = st.regs[13].clone();
            let mut idx = 0u32;
            for r in 0..8 {
                if list & (1 << r) != 0 {
                    let a = base_sp.add(&Val::exact(idx * 4));
                    self.perform_store(pc, &mut st, &a, 4, r)?;
                    idx += 1;
                }
            }
            if push_lr {
                let a = base_sp.add(&Val::exact(idx * 4));
                self.perform_store(pc, &mut st, &a, 4, 14)?;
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
            let rm = usize::from((insn >> 3) & 7);
            let rd = usize::from(insn & 7);
            let val = match st.regs[rm].as_exact() {
                Some(v) => Val::exact(match op {
                    0 => v.swap_bytes(),
                    1 => {
                        let [b0, b1, b2, b3] = v.to_le_bytes();
                        u32::from_le_bytes([b1, b0, b3, b2])
                    }
                    3 => {
                        let [b0, b1, _, _] = v.to_le_bytes();
                        i32::from(i16::from_be_bytes([b0, b1])).cast_unsigned()
                    }
                    _ => bail!("invalid REV opcode {insn:#06x} at {pc:#010x}"),
                }),
                None => Val::Unknown,
            };
            st.kill_reg_rel(rd);
            st.regs[rd] = val;
            st.clear_cmp_touching(rd);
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
                    st.kill_reg_rel(r);
                    st.regs[r] = self.read_val(&st, &a, 4);
                    st.clear_cmp_touching(r);
                    idx += 1;
                }
            }
            let target_pc = if pop_pc {
                let a = base_sp.add(&Val::exact(idx * 4));
                idx += 1;
                Some(self.read_val(&st, &a, 4))
            } else {
                None
            };
            st.regs[13] = st.regs[13].add(&Val::exact(idx * 4));
            if let Some(tval) = target_pc {
                if matches!(tval, Val::ReturnAddr) {
                    Self::record_return(&st, return_states);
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
                            Self::record_return(&ret, return_states);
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
        if insn & 0xff00 == 0xbe00 {
            bail!("unsupported BKPT at {pc:#010x}");
        }
        bail!("unsupported misc Thumb instruction {insn:#06x} at {pc:#010x}");
    }

    fn step_insn32(
        &mut self,
        pc: u32,
        hw1: u16,
        hw2: u16,
        st: State,
        depth: usize,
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
                self.in_allowed_code(target, 2),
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
            let rd = usize::from((hw2 >> 8) & 0xf);
            let mut out = st;
            if rd < 13 {
                out.kill_reg_rel(rd);
                out.regs[rd] = Val::Unknown;
                out.clear_cmp_touching(rd);
            }
            return Ok(vec![(next, out)]);
        }

        bail!("unsupported 32-bit Thumb instruction {hw1:#06x} {hw2:#06x} at {pc:#010x}");
    }
}
