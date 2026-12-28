//! Deterministic, fail-closed ARMv6-M (Thumb-1) static write/branch verifier.
//!
//! Submodules:
//! - [`domain`]: abstract value lattice (`Num`, `Val`, `State`) and relational tracking
//! - [`policy`]: forbidden constant scan and role-specific store/SWD/PC5 safety policy
//! - [`decode`]: Thumb-1 instruction transfer, known-helper summaries, and worklist loop

mod decode;
mod domain;
mod policy;

#[cfg(test)]
mod tests;

use crate::image::CODE_OFFSET;
use anyhow::{Result, ensure};
use decode::Verifier;
use domain::State;
use lcm_protocol::recovery::VECTORS_LEN;
use std::collections::{BTreeMap, BTreeSet};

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
    let len_u32 = u32::try_from(bytes.len()).map_err(|_| anyhow::anyhow!("image size overflow"))?;
    let end = base
        .checked_add(len_u32)
        .ok_or_else(|| anyhow::anyhow!("image base/size overflow"))?;
    let code_offset_u32 =
        u32::try_from(CODE_OFFSET).map_err(|_| anyhow::anyhow!("code offset overflow"))?;
    let code_start = base
        .checked_add(code_offset_u32)
        .ok_or_else(|| anyhow::anyhow!("image code start overflow"))?;

    policy::scan_forbidden_words(base, bytes)?;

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
        let _ = ctx.verify_func(entry, State::initial(), 0)?;
    }
    Ok(())
}

pub(super) fn read_u32_le(bytes: &[u8], off: usize) -> Result<u32> {
    let s = bytes
        .get(off..off + 4)
        .ok_or_else(|| anyhow::anyhow!("read out of image bounds at {off:#x}"))?;
    Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

pub(super) fn read_width(slice: &[u8], width: u32) -> u32 {
    match width {
        1 => u32::from(slice[0]),
        2 => u32::from(u16::from_le_bytes([slice[0], slice[1]])),
        4 => u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]),
        _ => 0,
    }
}
