//! Intra-function stack-depth CFG solver for disassembled ARM Thumb functions.

use std::collections::{HashMap, HashSet, VecDeque};

use super::super::BuildError;
use super::DisassembledCallee;
use super::parse::{
    BranchKind, InstructionKind, ItMask, ItSlot, OpInstruction, ParsedBranch, ParsedInstruction,
    TableBase, TableDispatch, TableDispatchKind,
};

enum BranchEdge<'a> {
    Intra(Option<usize>),
    External {
        entry_address: Option<u64>,
        target_address: Option<u64>,
        name: &'a str,
    },
}

struct CfgNode<'a> {
    edge: Option<BranchEdge<'a>>,
    table_edges: Vec<usize>,
    depth_in: Option<usize>,
    it_active_depth: Option<usize>,
    it_interior: bool,
    relax_count: usize,
}

struct CfgSolver<'a> {
    function_name: &'a str,
    instructions: &'a [ParsedInstruction],
    nodes: Vec<CfgNode<'a>>,
    queue: VecDeque<usize>,
    max_relaxations: usize,
    max_stack: usize,
}

impl<'a> CfgSolver<'a> {
    fn new(
        function_name: &'a str,
        function_address: Option<u64>,
        instructions: &'a [ParsedInstruction],
    ) -> Result<Self, BuildError> {
        let count = instructions.len();
        let mut addr_to_idx = HashMap::with_capacity(count);
        let mut literal_pool_addrs = HashSet::new();
        for (idx, insn) in instructions.iter().enumerate() {
            if let Some(addr) = insn.address {
                addr_to_idx.entry(addr).or_insert(idx);
            }
            if let Some(target) = insn.as_op().and_then(|op| op.literal_pool_target) {
                literal_pool_addrs.insert(target);
            }
        }

        let mut nodes = Vec::with_capacity(count);
        for (idx, insn) in instructions.iter().enumerate() {
            let (edge, table_edges) = match insn.as_op() {
                Some(op) => {
                    let edge = op.branch.as_ref().map(|branch| {
                        classify_branch(function_name, function_address, &addr_to_idx, branch)
                    });
                    let table_edges = match op.table_dispatch {
                        Some(dispatch) => resolve_table_dispatch_targets(
                            function_name,
                            idx,
                            instructions,
                            &addr_to_idx,
                            &literal_pool_addrs,
                            dispatch,
                        )?,
                        None => Vec::new(),
                    };
                    (edge, table_edges)
                }
                None => (None, Vec::new()),
            };
            nodes.push(CfgNode {
                edge,
                table_edges,
                depth_in: None,
                it_active_depth: None,
                it_interior: false,
                relax_count: 0,
            });
        }

        Ok(Self {
            function_name,
            instructions,
            nodes,
            queue: VecDeque::new(),
            max_relaxations: count.saturating_mul(4).max(32),
            max_stack: 0,
        })
    }

    fn relax(&mut self, target: usize, new_depth: usize) -> Result<(), BuildError> {
        let node = &mut self.nodes[target];
        let should_update = node.depth_in.is_none_or(|existing| new_depth > existing);
        if should_update {
            if node.depth_in.is_some() {
                node.relax_count += 1;
                if node.relax_count > self.max_relaxations {
                    return Err(BuildError(format!(
                        "unbounded intra-function stack growth in `{}`",
                        self.function_name
                    )));
                }
            }
            node.depth_in = Some(new_depth);
            self.queue.push_back(target);
        }
        Ok(())
    }

    // Explicit entries must not bypass a register table's address calculation.
    fn check_entry(&self, idx: usize) -> Result<(), BuildError> {
        if let Some(TableDispatch {
            base: TableBase::Register(_),
            ..
        }) = self.instructions[idx]
            .as_op()
            .and_then(|op| op.table_dispatch)
        {
            return Err(BuildError(format!(
                "branch bypasses jump-table base setup in `{}`",
                self.function_name
            )));
        }
        Ok(())
    }

    fn relax_outgoing(&mut self, idx: usize, depth_out: usize) -> Result<(), BuildError> {
        if let Some(BranchEdge::Intra(Some(target_idx))) = self.nodes[idx].edge {
            self.check_entry(target_idx)?;
            self.relax(target_idx, depth_out)?;
        }
        let table_targets = self.nodes[idx].table_edges.len();
        for edge_pos in 0..table_targets {
            let target_idx = self.nodes[idx].table_edges[edge_pos];
            self.check_entry(target_idx)?;
            self.relax(target_idx, depth_out)?;
        }
        Ok(())
    }

    fn step_it_block(
        &mut self,
        idx: usize,
        entry_depth: usize,
        mask: ItMask,
    ) -> Result<(), BuildError> {
        let count = self.instructions.len();
        let mut then_depth = Some(entry_depth);
        let mut else_depth = Some(entry_depth);
        let mut end_idx = idx + 1;

        for (slot_idx, &slot) in mask.slots().iter().enumerate() {
            let cur = idx + 1 + slot_idx;
            if cur >= count || self.instructions[cur].is_data() {
                break;
            }
            self.nodes[cur].it_interior = true;
            end_idx = cur + 1;
            let active = match slot {
                ItSlot::Then => &mut then_depth,
                ItSlot::Else => &mut else_depth,
            };
            let Some(cur_depth) = *active else {
                continue;
            };
            let (push_bytes, pop_bytes, terminates) = match self.instructions[cur].as_op() {
                Some(op) => (
                    op.stack.push,
                    op.stack.pop.saturating_add(op.stack.predicated_pop),
                    op.terminates_block || op.predicated_terminates,
                ),
                None => (0, 0, false),
            };
            let after_push = cur_depth.saturating_add(push_bytes);
            self.max_stack = self.max_stack.max(after_push);
            self.nodes[cur].it_active_depth = Some(
                self.nodes[cur]
                    .it_active_depth
                    .map_or(cur_depth, |prev| prev.max(cur_depth)),
            );
            let after_pop = after_push.saturating_sub(pop_bytes);
            self.relax_outgoing(cur, after_pop)?;
            *active = (!terminates).then_some(after_pop);
        }

        if end_idx < count {
            for depth in [then_depth, else_depth].into_iter().flatten() {
                self.relax(end_idx, depth)?;
            }
        }
        Ok(())
    }

    fn step_op(
        &mut self,
        idx: usize,
        entry_depth: usize,
        op: &OpInstruction,
    ) -> Result<(), BuildError> {
        let after_push = entry_depth.saturating_add(op.stack.push);
        self.max_stack = self.max_stack.max(after_push);
        let depth_out = after_push.saturating_sub(op.stack.pop);
        self.relax_outgoing(idx, depth_out)?;
        if !op.terminates_block && idx + 1 < self.instructions.len() {
            self.relax(idx + 1, depth_out)?;
        }
        Ok(())
    }

    fn solve(mut self, start_idx: usize) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
        self.check_entry(start_idx)?;
        self.nodes[start_idx].depth_in = Some(0);
        self.queue.push_back(start_idx);

        loop {
            while let Some(idx) = self.queue.pop_front() {
                let entry_depth = self.nodes[idx].depth_in.unwrap_or(0);
                match &self.instructions[idx].kind {
                    InstructionKind::ItBlock(mask) => {
                        self.step_it_block(idx, entry_depth, *mask)?;
                    }
                    InstructionKind::Op(op) => {
                        self.step_op(idx, entry_depth, op)?;
                    }
                    InstructionKind::Data(_) => {}
                }
            }

            // Preserve conservative accounting for indirect jump-table blocks or detached
            // basic blocks when analyzing a full function entry (`start_idx == 0`).
            // Mid-function cross-symbol entries must not pull in unreachable prologue blocks.
            if start_idx == 0
                && let Some(unreached) =
                    self.nodes
                        .iter()
                        .zip(self.instructions)
                        .position(|(node, insn)| {
                            node.depth_in.is_none() && !insn.is_data() && !node.it_interior
                        })
            {
                self.nodes[unreached].depth_in = Some(self.max_stack);
                self.queue.push_back(unreached);
            } else {
                break;
            }
        }

        let mut stack_bytes = 0usize;
        let mut callees = Vec::new();
        for (node, insn) in self.nodes.into_iter().zip(self.instructions) {
            let Some(entry_depth) = node.depth_in.into_iter().chain(node.it_active_depth).max()
            else {
                continue;
            };
            let push_bytes = insn.as_op().map_or(0, |op| op.stack.push);
            let live_stack_bytes = entry_depth.saturating_add(push_bytes);
            stack_bytes = stack_bytes.max(live_stack_bytes);
            if let Some(BranchEdge::External {
                entry_address,
                target_address,
                name,
            }) = node.edge
            {
                callees.push(DisassembledCallee {
                    live_stack_bytes,
                    entry_address,
                    target_address,
                    name: name.to_owned(),
                });
            }
        }

        Ok((stack_bytes, callees))
    }
}

pub(super) fn solve_function_stack_cfg_from(
    function_name: &str,
    function_address: Option<u64>,
    instructions: &[ParsedInstruction],
    start_idx: usize,
) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
    if instructions.is_empty() || start_idx >= instructions.len() {
        return Ok((0, Vec::new()));
    }
    CfgSolver::new(function_name, function_address, instructions)?.solve(start_idx)
}

fn register_table_base(prefix: &[ParsedInstruction], dispatch: u64, reg: u8) -> Option<u64> {
    let (setup, before) = prefix.split_last()?;
    let (dst, address) = setup.as_op()?.pc_relative?;
    // Only an immediately preceding, unconditional wide instruction proves the base.
    let predicated = before.iter().rev().take(4).enumerate().any(|(gap, insn)| {
        matches!(insn.kind, InstructionKind::ItBlock(mask) if gap < mask.slots().len())
    });
    (dst == reg && setup.address?.checked_add(4)? == dispatch && !predicated).then_some(address)
}

fn resolve_table_dispatch_targets(
    function_name: &str,
    idx: usize,
    instructions: &[ParsedInstruction],
    addr_to_idx: &HashMap<u64, usize>,
    literal_pool_addrs: &HashSet<u64>,
    dispatch: TableDispatch,
) -> Result<Vec<usize>, BuildError> {
    let tbb_addr = instructions[idx].address.ok_or_else(|| {
        BuildError(format!(
            "missing instruction address for jump table in `{function_name}`"
        ))
    })?;
    // TBB/TBH always branch relative to the unaligned dispatch PC, even
    // when ADDW positioned the table elsewhere among literal pool entries.
    let branch_base = tbb_addr
        .checked_add(4)
        .ok_or_else(|| BuildError("jump-table PC overflow".into()))?;
    let table_base = match dispatch.base {
        TableBase::Pc => branch_base,
        TableBase::Register(reg) => register_table_base(&instructions[..idx], tbb_addr, reg)
            .ok_or_else(|| {
                BuildError(format!(
                    "unproven jump-table base at {tbb_addr:#x} in `{function_name}`"
                ))
            })?,
    };
    let first = *addr_to_idx.get(&table_base).ok_or_else(|| {
        BuildError(format!(
            "missing jump-table data at {table_base:#x} in `{function_name}`"
        ))
    })?;
    let mut table_bytes = Vec::new();
    let mut expected_addr = table_base;
    let mut stopped_at_literal_pool = false;
    for insn in &instructions[first..] {
        let data = insn.data_bytes();
        let Some(addr) = insn.address else {
            break;
        };
        if data.is_empty() || addr != expected_addr {
            break;
        }
        // LLVM's ARM ConstantIslandPass can place a PC-relative literal pool
        // immediately after a `tbb`/`tbh` table with no intervening instruction.
        if literal_pool_addrs.contains(&addr) {
            stopped_at_literal_pool = true;
            break;
        }
        expected_addr = expected_addr
            .checked_add(u64::try_from(data.len()).unwrap_or(0))
            .ok_or_else(|| BuildError("jump-table data address overflow".into()))?;
        table_bytes.extend_from_slice(data);
    }
    if table_bytes.is_empty() {
        return Err(BuildError(format!(
            "missing jump-table data bytes after dispatch at {tbb_addr:#x} in `{function_name}`"
        )));
    }

    // Only inline tables can rule out zero as a real branch offset.
    let deltas = table_deltas(
        dispatch.kind,
        &table_bytes,
        table_base == branch_base,
        stopped_at_literal_pool,
        tbb_addr,
        function_name,
    )?;
    if deltas.is_empty() {
        return Err(BuildError(format!(
            "empty jump table at {tbb_addr:#x} in `{function_name}`"
        )));
    }
    let mut targets = Vec::new();
    for delta in deltas {
        let target_addr = branch_base
            .checked_add(2 * delta)
            .ok_or_else(|| BuildError("jump-table target overflow".into()))?;
        let target_idx = addr_to_idx.get(&target_addr).copied().ok_or_else(|| {
            BuildError(format!(
                "unresolved jump-table target {target_addr:#x} in `{function_name}`"
            ))
        })?;
        if instructions[target_idx].is_data() {
            return Err(BuildError(format!(
                "jump-table target {target_addr:#x} is data in `{function_name}`"
            )));
        }
        if !targets.contains(&target_idx) {
            targets.push(target_idx);
        }
    }
    Ok(targets)
}

fn table_deltas(
    kind: TableDispatchKind,
    table_bytes: &[u8],
    inline: bool,
    stopped_at_literal_pool: bool,
    tbb_addr: u64,
    function_name: &str,
) -> Result<Vec<u64>, BuildError> {
    Ok(match kind {
        TableDispatchKind::Byte => {
            // Before a 4-byte-aligned literal pool, LLVM's ConstantIslandPass may
            // pad a `tbb` table with a 2-byte Thumb `nop` (`0xbf00` -> `[0x00, 0xbf]`).
            let unpadded = if inline && stopped_at_literal_pool {
                match table_bytes {
                    [prefix @ .., 0x00, 0xbf] => prefix,
                    all => all,
                }
            } else {
                table_bytes
            };
            // Odd-length `tbb` tables are zero-padded to maintain 2-byte alignment.
            let active = match unpadded {
                [prefix @ .., 0] if inline => prefix,
                all => all,
            };
            active.iter().map(|&delta| u64::from(delta)).collect()
        }
        TableDispatchKind::Halfword => {
            let (entries, []) = table_bytes.as_chunks::<2>() else {
                return Err(BuildError(format!(
                    "misaligned `tbh` jump table at {tbb_addr:#x} in `{function_name}`"
                )));
            };
            // An odd-length `tbh` table before a 4-byte-aligned literal pool may end
            // with a 2-byte zero or Thumb `nop` (`0xbf00`) alignment halfword.
            let active = if inline && stopped_at_literal_pool {
                match entries {
                    [prefix @ .., [0, 0] | [0x00, 0xbf]] => prefix,
                    all => all,
                }
            } else {
                entries
            };
            active
                .iter()
                .map(|&chunk| u64::from(u16::from_le_bytes(chunk)))
                .collect()
        }
    })
}

fn classify_branch<'a>(
    function_name: &str,
    function_address: Option<u64>,
    addr_to_idx: &HashMap<u64, usize>,
    branch: &'a ParsedBranch,
) -> BranchEdge<'a> {
    let (callee, symbol_offset) = match branch.raw_target.split_once("+0x") {
        Some((name, hex)) => (name, u64::from_str_radix(hex, 16).ok()),
        None => (branch.raw_target.as_str(), None),
    };
    let entry_address = match symbol_offset {
        Some(offset) => branch
            .target_address
            .and_then(|addr| addr.checked_sub(offset)),
        None => branch.target_address,
    };
    if branch.kind == BranchKind::Call {
        return BranchEdge::External {
            entry_address,
            target_address: branch.target_address,
            name: callee,
        };
    }
    if let Some(target_idx) = branch
        .target_address
        .and_then(|addr| addr_to_idx.get(&addr).copied())
    {
        return BranchEdge::Intra(Some(target_idx));
    }
    if callee == function_name
        && symbol_offset.is_some()
        && (entry_address.is_none() || entry_address == function_address)
    {
        return BranchEdge::Intra(None);
    }
    if callee == function_name
        && (branch.target_address.is_none() || branch.target_address == function_address)
    {
        return BranchEdge::Intra(Some(0));
    }
    BranchEdge::External {
        entry_address,
        target_address: branch.target_address,
        name: callee,
    }
}
