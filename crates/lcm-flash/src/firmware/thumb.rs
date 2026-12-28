//! Minimal ARMv6-M (Thumb-1 and 32-bit `BL`) decoder for [`crate::audit`].
//!
//! Cortex-M0 CPUs run 16-bit Thumb-1 instructions (plus a handful of 32-bit
//! instructions such as `BL`, function call). This decoder only lifts the
//! instruction forms relevant to:
//!
//! - finding PC-relative **literal pools** (constant tables embedded inside
//!   the instruction stream),
//! - finding **basic-block** boundaries (branch targets and call sites),
//! - propagating known register constants and read-modify-write bitmasks, and
//! - checking memory stores (`STR`/`STRH`/`STRB`/`STMIA`) and helper calls.
//!
//! Everything else maps to [`Insn::Other`] with its exact byte length (`2` or
//! `4`). Every match arm cites the ARMv6-M Architecture Reference Manual
//! encoding pattern so raw bit-extraction stays confined to this module.

/// One of the 16 ARM Cortex-M0 CPU registers (`r0..=r15`).
///
/// Thumb-1 instructions mostly encode the "low" registers `r0..=r7` (3 bits);
/// special instructions also reach the "high" registers `r8..=r15` (4 bits),
/// including `SP` (`r13`), `LR` (`r14`, return address), and `PC` (`r15`,
/// program counter).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Reg(u8);

impl Reg {
    /// First argument / scratch register (`r0`).
    pub(crate) const R0: Self = Self(0);
    /// Second argument / scratch register (`r1`).
    pub(crate) const R1: Self = Self(1);
    /// Third argument / scratch register (`r2`).
    pub(crate) const R2: Self = Self(2);
    /// Intra-procedure-call scratch register (`r12`).
    pub(crate) const R12: Self = Self(12);

    /// Decode a 3-bit low register field (`r0..=r7`).
    #[inline]
    pub(crate) const fn low(bits: u16) -> Self {
        #[allow(clippy::cast_possible_truncation)]
        Self((bits & 7) as u8)
    }

    /// Decode a 4-bit full register field (`r0..=r15`).
    #[inline]
    pub(crate) const fn any(bits: u16) -> Self {
        #[allow(clippy::cast_possible_truncation)]
        Self((bits & 0x0f) as u8)
    }

    /// Zero-based register index suitable for indexing a 16-element array.
    #[inline]
    pub(crate) const fn index(self) -> usize {
        self.0 as usize
    }
}

/// Bitmask of low registers (`r0..=r7`) used by `POP`, `LDMIA`, and `STMIA`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LowRegList(u8);

impl LowRegList {
    /// Construct a register list from an 8-bit encoding mask (`bit i == r_i`).
    #[inline]
    pub(crate) const fn from_mask(mask: u8) -> Self {
        Self(mask)
    }

    /// Return whether `reg` is present in this register list.
    #[inline]
    pub(crate) const fn contains(self, reg: Reg) -> bool {
        reg.0 < 8 && (self.0 & (1 << reg.0)) != 0
    }

    /// Number of registers selected in this list.
    #[inline]
    pub(crate) const fn count(self) -> u32 {
        self.0.count_ones()
    }

    /// Iterate over included registers in ascending order (`r0..=r7`).
    pub(crate) fn iter(self) -> impl Iterator<Item = Reg> {
        (0u8..8)
            .filter(move |&idx| (self.0 & (1 << idx)) != 0)
            .map(Reg)
    }
}

/// Shift operation used by immediate shifts (`LSLS`/`LSRS`/`ASRS`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ShiftOp {
    /// Logical shift left (`00000`): shifts in zeros on the right.
    Lsl,
    /// Logical shift right (`00001`): shifts in zeros on the left.
    Lsr,
    /// Arithmetic shift right (`00010`): preserves the sign bit on the left.
    Asr,
}

/// Sign- or zero-extension operation (`SXTH`/`SXTB`/`UXTH`/`UXTB`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ExtendOp {
    /// Sign-extend 16-bit halfword (`SXTH`).
    Sxth,
    /// Sign-extend 8-bit byte (`SXTB`).
    Sxtb,
    /// Zero-extend 16-bit halfword (`UXTH`).
    Uxth,
    /// Zero-extend 8-bit byte (`UXTB`).
    Uxtb,
}

/// Memory access width in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Width {
    /// 8-bit byte access (`STRB`/`LDRB`/`LDRSB`).
    Byte,
    /// 16-bit halfword access (`STRH`/`LDRH`/`LDRSH`).
    Half,
    /// 32-bit word access (`STR`/`LDR`).
    Word,
}

impl Width {
    /// Return the access width in bytes (`1`, `2`, or `4`).
    #[inline]
    pub(crate) const fn bytes(self) -> u32 {
        match self {
            Self::Byte => 1,
            Self::Half => 2,
            Self::Word => 4,
        }
    }
}

/// ARMv6-M data-processing (register) ALU operation (`010000_xxxx`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AluOp {
    /// `ANDS` (`0000`): bitwise AND.
    And,
    /// `EORS` (`0001`): bitwise XOR.
    Eor,
    /// `LSLS` (`0010`): logical shift left by register.
    Lsl,
    /// `LSRS` (`0011`): logical shift right by register.
    Lsr,
    /// `ASRS` (`0100`): arithmetic shift right by register.
    Asr,
    /// `ADCS` (`0101`): add with carry flag.
    Adc,
    /// `SBCS` (`0110`): subtract with carry flag.
    Sbc,
    /// `RORS` (`0111`): rotate right by register.
    Ror,
    /// `TST` (`1000`): bitwise AND, updates flags only.
    Tst,
    /// `RSBS` (`1001`): negate (`0 - Rm`).
    Rsb,
    /// `CMP` (`1010`): compare, updates flags only.
    Cmp,
    /// `CMN` (`1011`): compare negative, updates flags only.
    Cmn,
    /// `ORRS` (`1100`): bitwise OR.
    Orr,
    /// `MULS` (`1101`): 32-bit wrapping multiply.
    Mul,
    /// `BICS` (`1110`): bit clear (`Rdn & !Rm`), common in MMIO register edits.
    Bic,
    /// `MVNS` (`1111`): bitwise NOT (`!Rm`).
    Mvn,
}

impl AluOp {
    const fn from_opcode(op: u16) -> Self {
        match op {
            0 => Self::And,
            1 => Self::Eor,
            2 => Self::Lsl,
            3 => Self::Lsr,
            4 => Self::Asr,
            5 => Self::Adc,
            6 => Self::Sbc,
            7 => Self::Ror,
            8 => Self::Tst,
            9 => Self::Rsb,
            10 => Self::Cmp,
            11 => Self::Cmn,
            12 => Self::Orr,
            13 => Self::Mul,
            14 => Self::Bic,
            _ => Self::Mvn,
        }
    }
}

/// Typed ARMv6-M (Thumb-1 and 32-bit `BL`) instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Insn {
    /// `MOVS Rd, #imm8` (T1): load an 8-bit constant into `rd`.
    MovImm { rd: Reg, imm: u32 },
    /// `ADDS`/`SUBS Rd, Rn, #imm3` (T1) or `ADDS`/`SUBS Rd, #imm8` (T2).
    AddSubImm {
        rd: Reg,
        rn: Reg,
        imm: u32,
        sub: bool,
    },
    /// `ADDS`/`SUBS Rd, Rn, Rm` (T1).
    AddSubReg {
        rd: Reg,
        rn: Reg,
        rm: Reg,
        sub: bool,
    },
    /// `LSLS`/`LSRS`/`ASRS Rd, Rm, #imm5` (T1).
    ShiftImm {
        op: ShiftOp,
        rd: Reg,
        rm: Reg,
        imm: u32,
    },
    /// Register data-processing instruction (A6.2.2).
    AluReg { op: AluOp, rd: Reg, rm: Reg },
    /// `ADD Rdn, Rm` supporting high registers `r8..=r15` (T2).
    AddHigh { rd: Reg, rm: Reg },
    /// `MOV Rd, Rm` supporting high registers `r8..=r15` (T1).
    MovHigh { rd: Reg, rm: Reg },
    /// `LDR Rt, [PC, #imm8*4]` (T1): load a 32-bit constant from a literal pool.
    LdrLiteral { rt: Reg, pool_addr: u32 },
    /// `LDR`/`LDRH`/`LDRB`/`LDRSH`/`LDRSB Rt, [Rn, Rm]` (T1): load from `Rn + Rm`.
    LdrReg {
        rt: Reg,
        rn: Reg,
        rm: Reg,
        width: Width,
    },
    /// `STR`/`STRH`/`STRB Rt, [Rn, Rm]` (T1): store to `Rn + Rm`.
    StrReg {
        rt: Reg,
        rn: Reg,
        rm: Reg,
        width: Width,
    },
    /// `LDR`/`LDRH`/`LDRB Rt, [Rn, #offset]` (T1): load from `Rn + offset`.
    LdrImm {
        rt: Reg,
        rn: Reg,
        offset: u32,
        width: Width,
    },
    /// `STR`/`STRH`/`STRB Rt, [Rn, #offset]` (T1): store to `Rn + offset`.
    StrImm {
        rt: Reg,
        rn: Reg,
        offset: u32,
        width: Width,
    },
    /// `LDR Rt, [SP, #imm8*4]` (T2): load from stack slot (unknown value).
    LdrSp { rt: Reg },
    /// `STR Rt, [SP, #imm8*4]` (T2): store to stack slot.
    StrSp { rt: Reg },
    /// `ADR Rd, label` (T1): compute a PC-relative address.
    Adr { rd: Reg, addr: u32 },
    /// `ADD Rd, SP, #imm8*4` (T1): produces an unknown stack address.
    AddSpImm { rd: Reg },
    /// `SXTH`/`SXTB`/`UXTH`/`UXTB Rd, Rm` (T1).
    Extend { op: ExtendOp, rd: Reg, rm: Reg },
    /// `POP {regs [, PC]}` (T1): restore registers from stack (and optionally return).
    Pop { regs: LowRegList, pop_pc: bool },
    /// `LDMIA Rn!, {regs}` (T1): load multiple consecutive 32-bit words.
    Ldmia { rn: Reg, regs: LowRegList },
    /// `STMIA Rn!, {regs}` (T1): store multiple consecutive 32-bit words.
    Stmia { rn: Reg, regs: LowRegList },
    /// Conditional branch `B<cond> label` (T1, `cond < 0xE`).
    BranchCond { target: Option<u32> },
    /// Unconditional branch `B label` (T2).
    Branch { target: Option<u32> },
    /// 32-bit `BL label` (T1): direct function call.
    BranchLink { target: Option<u32> },
    /// `BX Rm` (return / tail jump) or `BLX Rm` (indirect function call).
    BranchExchange { link: bool },
    /// Instruction ignored by dataflow/store tracking (`NOP`, `CMP`, `PUSH`, etc.).
    Other,
}

/// On Cortex-M0, PC-relative instructions (`LDR literal`, `ADR`) read `PC` as
/// `(current_instruction_addr + 4)` rounded down to a 4-byte boundary.
#[inline]
const fn pc_relative_addr(pc: u32, hw: u16) -> u32 {
    let imm = (hw & 0xff) as u32 * 4;
    (pc.wrapping_add(4) & !3).wrapping_add(imm)
}

/// Return `true` if `hw` is the first halfword of a 32-bit Thumb-2 instruction
/// (A6.1: `hw[15:11]` in `0b11101..=0b11111`).
#[inline]
pub(crate) fn is_thumb32_prefix(hw: u16) -> bool {
    (0b11101..=0b11111).contains(&(hw >> 11))
}

/// Decode the target address of a 32-bit Thumb `BL` instruction (A6.7.13).
///
/// Encoding: `hw1 = 11110_S_imm10`, `hw2 = 11_J1_1_J2_imm11`, with
/// `I1 = !(J1 ^ S)` and `I2 = !(J2 ^ S)`.
#[inline]
pub(crate) fn decode_bl_target(pc: u32, hw1: u16, hw2: u16) -> Option<u32> {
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

/// Decode one ARMv6-M instruction at `pc`, returning `(insn, byte_len)`.
///
/// Pass `hw2 = Some(next_halfword)` whenever at least 4 bytes remain in the
/// code range so 32-bit `BL` instructions decode completely.
pub(crate) fn decode(pc: u32, hw1: u16, hw2: Option<u16>) -> (Insn, usize) {
    if is_thumb32_prefix(hw1) {
        return match hw2 {
            // BL T1 (A6.7.13): 11110_S_imm10 | 11_J1_1_J2_imm11
            Some(hw2) if (hw1 & 0xf800 == 0xf000) && (hw2 & 0xd000 == 0xd000) => (
                Insn::BranchLink {
                    target: decode_bl_target(pc, hw1, hw2),
                },
                4,
            ),
            // Other 32-bit Thumb-2 instruction (e.g. DSB/DMB/ISB/MRS/MSR)
            Some(_) => (Insn::Other, 4),
            // Truncated 32-bit prefix at end of image
            None => (Insn::Other, 2),
        };
    }

    let insn = match hw1 >> 12 {
        // Shift by immediate / ADD / SUB (A6.2.1: 000x_xxxx_xxxx_xxxx)
        0x0 | 0x1 => decode_shift_add_sub(hw1),
        // MOV / CMP / ADD / SUB immediate 8-bit (A6.2.1: 001x_xxxx_xxxx_xxxx)
        0x2 | 0x3 => decode_imm8(hw1),
        // Data-processing / special data / BX / BLX / LDR literal (0100_xxxx)
        0x4 => decode_0100(pc, hw1),
        // Load/Store register offset (A6.2.4: 0101_xxxx_xxxx_xxxx)
        0x5 => decode_load_store_reg(hw1),
        // Load/Store word/byte immediate offset (A6.2.4: 011x_xxxx_xxxx_xxxx)
        0x6 | 0x7 => decode_load_store_imm_word_byte(hw1),
        // Load/Store halfword immediate offset (A6.2.4: 1000_xxxx_xxxx_xxxx)
        0x8 => decode_load_store_imm_half(hw1),
        // SP-relative LDR / STR (A6.2.4: 1001_L_ttt_iiiiiiii)
        0x9 => {
            let rt = Reg::low(hw1 >> 8);
            if hw1 & 0x0800 != 0 {
                Insn::LdrSp { rt }
            } else {
                Insn::StrSp { rt }
            }
        }
        // ADR (1010_0_ddd_iiiiiiii) / ADD Rd, SP, #imm8*4 (1010_1_ddd_iiiiiiii)
        0xa => {
            let rd = Reg::low(hw1 >> 8);
            if hw1 & 0x0800 != 0 {
                Insn::AddSpImm { rd }
            } else {
                Insn::Adr {
                    rd,
                    addr: pc_relative_addr(pc, hw1),
                }
            }
        }
        // Miscellaneous 16-bit (A6.2.5: 1011_xxxx_xxxx_xxxx)
        0xb => decode_misc(hw1),
        // LDMIA / STMIA (A6.7.22 / A6.7.57: 1100_L_nnn_rrrrrrrr)
        0xc => {
            let rn = Reg::low(hw1 >> 8);
            let regs = LowRegList::from_mask(hw1.to_le_bytes()[0]);
            if hw1 & 0x0800 != 0 {
                Insn::Ldmia { rn, regs }
            } else {
                Insn::Stmia { rn, regs }
            }
        }
        // Conditional branch (A6.7.12: 1101_cccc_iiiiiiii, cond < 0xE); 0xE/0xF = UDF/SVC
        0xd => {
            let cond = (hw1 >> 8) & 0xf;
            if cond < 0x0e {
                let imm8 = i32::from(hw1.to_le_bytes()[0].cast_signed());
                let target = u32::try_from(i64::from(pc) + 4 + i64::from(imm8) * 2).ok();
                Insn::BranchCond { target }
            } else {
                Insn::Other
            }
        }
        // Unconditional branch (A6.7.12 T2: 11100_iiiiiiiiiii)
        0xe if hw1 & 0xf800 == 0xe000 => {
            let raw = i32::from(hw1 & 0x07ff);
            let imm11 = if raw & 0x400 != 0 { raw | !0x7ff } else { raw };
            let target = u32::try_from(i64::from(pc) + 4 + i64::from(imm11) * 2).ok();
            Insn::Branch { target }
        }
        _ => Insn::Other,
    };

    (insn, 2)
}

fn decode_shift_add_sub(hw: u16) -> Insn {
    let op = (hw >> 11) & 3;
    let rd = Reg::low(hw);
    let rm = Reg::low(hw >> 3);
    if op == 3 {
        // ADD/SUB register or 3-bit immediate (A6.7.3 / A6.7.65: 00011_I_S_xxx_nnn_ddd)
        let sub = (hw >> 9) & 1 != 0;
        let is_imm = (hw >> 10) & 1 != 0;
        let arg = (hw >> 6) & 7;
        if is_imm {
            Insn::AddSubImm {
                rd,
                rn: rm,
                imm: u32::from(arg),
                sub,
            }
        } else {
            Insn::AddSubReg {
                rd,
                rn: rm,
                rm: Reg::low(arg),
                sub,
            }
        }
    } else {
        // LSLS / LSRS / ASRS immediate (A6.7.29 / A6.7.31 / A6.7.7: 000_oo_iiiii_mmm_ddd)
        let shift_op = match op {
            0 => ShiftOp::Lsl,
            1 => ShiftOp::Lsr,
            _ => ShiftOp::Asr,
        };
        Insn::ShiftImm {
            op: shift_op,
            rd,
            rm,
            imm: u32::from((hw >> 6) & 0x1f),
        }
    }
}

fn decode_imm8(hw: u16) -> Insn {
    let rd = Reg::low(hw >> 8);
    let imm = u32::from(hw & 0xff);
    match (hw >> 11) & 3 {
        // MOVS Rd, #imm8 (A6.7.35 T1: 00100_ddd_iiiiiiii)
        0 => Insn::MovImm { rd, imm },
        // CMP Rn, #imm8 (A6.7.17 T1: 00101_nnn_iiiiiiii) — flags only
        1 => Insn::Other,
        // ADDS Rdn, #imm8 (A6.7.2 T2: 00110_ddd_iiiiiiii)
        2 => Insn::AddSubImm {
            rd,
            rn: rd,
            imm,
            sub: false,
        },
        // SUBS Rdn, #imm8 (A6.7.64 T2: 00111_ddd_iiiiiiii)
        _ => Insn::AddSubImm {
            rd,
            rn: rd,
            imm,
            sub: true,
        },
    }
}

fn decode_0100(pc: u32, hw: u16) -> Insn {
    // LDR Rt, [PC, #imm8*4] (A6.7.24 T1: 01001_ttt_iiiiiiii)
    if hw & 0xf800 == 0x4800 {
        return Insn::LdrLiteral {
            rt: Reg::low(hw >> 8),
            pool_addr: pc_relative_addr(pc, hw),
        };
    }

    // Data-processing register (A6.2.2: 010000_oooo_mmm_ddd)
    if hw & 0xfc00 == 0x4000 {
        return Insn::AluReg {
            op: AluOp::from_opcode((hw >> 6) & 0xf),
            rd: Reg::low(hw),
            rm: Reg::low(hw >> 3),
        };
    }

    // Special data instructions / BX / BLX (A6.2.3: 010001_oo_x_mmmm_xxx)
    let rm = Reg::any(hw >> 3);
    let rd = Reg::any(((hw & 0x80) >> 4) | (hw & 7));
    match (hw >> 8) & 3 {
        // ADD Rdn, Rm (A6.7.4 T2: 01000100_d_mmmm_ddd)
        0 => Insn::AddHigh { rd, rm },
        // CMP Rn, Rm (A6.7.18 T2: 01000101_n_mmmm_nnn) — flags only
        1 => Insn::Other,
        // MOV Rd, Rm (A6.7.36 T1: 01000110_d_mmmm_ddd)
        2 => Insn::MovHigh { rd, rm },
        // BX / BLX Rm (A6.7.14 / A6.7.15: 01000111_L_mmmm_000)
        _ => Insn::BranchExchange {
            link: hw & 0x0080 != 0,
        },
    }
}

fn decode_load_store_reg(hw: u16) -> Insn {
    let rm = Reg::low(hw >> 6);
    let rn = Reg::low(hw >> 3);
    let rt = Reg::low(hw);
    match (hw >> 9) & 7 {
        // STR Rt, [Rn, Rm] (A6.7.60 T1: 0101000)
        0 => Insn::StrReg {
            rt,
            rn,
            rm,
            width: Width::Word,
        },
        // STRH Rt, [Rn, Rm] (A6.7.63 T1: 0101001)
        1 => Insn::StrReg {
            rt,
            rn,
            rm,
            width: Width::Half,
        },
        // STRB Rt, [Rn, Rm] (A6.7.61 T1: 0101010)
        2 => Insn::StrReg {
            rt,
            rn,
            rm,
            width: Width::Byte,
        },
        // LDRSB (0101011) / LDRB (0101110) Rt, [Rn, Rm]
        3 | 6 => Insn::LdrReg {
            rt,
            rn,
            rm,
            width: Width::Byte,
        },
        // LDR Rt, [Rn, Rm] (A6.7.25 T1: 0101100)
        4 => Insn::LdrReg {
            rt,
            rn,
            rm,
            width: Width::Word,
        },
        // LDRH (0101101) / LDRSH (0101111) Rt, [Rn, Rm]
        _ => Insn::LdrReg {
            rt,
            rn,
            rm,
            width: Width::Half,
        },
    }
}

fn decode_load_store_imm_word_byte(hw: u16) -> Insn {
    // 011_B_L_iiiii_nnn_ttt (A6.7.23 / A6.7.26 / A6.7.59 / A6.7.62)
    let width = if hw & 0x1000 != 0 {
        Width::Byte
    } else {
        Width::Word
    };
    let offset = u32::from((hw >> 6) & 0x1f) * width.bytes();
    let rn = Reg::low(hw >> 3);
    let rt = Reg::low(hw);
    if hw & 0x0800 != 0 {
        Insn::LdrImm {
            rt,
            rn,
            offset,
            width,
        }
    } else {
        Insn::StrImm {
            rt,
            rn,
            offset,
            width,
        }
    }
}

fn decode_load_store_imm_half(hw: u16) -> Insn {
    // 1000_L_iiiii_nnn_ttt (A6.7.27 / A6.7.62)
    let offset = u32::from((hw >> 6) & 0x1f) * 2;
    let rn = Reg::low(hw >> 3);
    let rt = Reg::low(hw);
    if hw & 0x0800 != 0 {
        Insn::LdrImm {
            rt,
            rn,
            offset,
            width: Width::Half,
        }
    } else {
        Insn::StrImm {
            rt,
            rn,
            offset,
            width: Width::Half,
        }
    }
}

fn decode_misc(hw: u16) -> Insn {
    // SXTH/SXTB/UXTH/UXTB (A6.2.5: 10110010_oo_mmm_ddd)
    if hw & 0xff00 == 0xb200 {
        let op = match (hw >> 6) & 3 {
            0 => ExtendOp::Sxth,
            1 => ExtendOp::Sxtb,
            2 => ExtendOp::Uxth,
            _ => ExtendOp::Uxtb,
        };
        return Insn::Extend {
            op,
            rd: Reg::low(hw),
            rm: Reg::low(hw >> 3),
        };
    }
    // POP {registers} (A6.7.48 T1: 1011110_P_rrrrrrrr)
    if hw & 0xfe00 == 0xbc00 {
        return Insn::Pop {
            regs: LowRegList::from_mask(hw.to_le_bytes()[0]),
            pop_pc: hw & 0x0100 != 0,
        };
    }
    Insn::Other
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode_bl(pc: u32, target: u32) -> (u16, u16) {
        let off = i64::from(target) - (i64::from(pc) + 4);
        assert_eq!(off % 2, 0);
        let raw = i32::try_from(off).unwrap().cast_unsigned();
        let s = (raw >> 24) & 1;
        let i1 = (raw >> 23) & 1;
        let i2 = (raw >> 22) & 1;
        let j1 = (!(i1 ^ s)) & 1;
        let j2 = (!(i2 ^ s)) & 1;
        let imm10 = (raw >> 12) & 0x03ff;
        let imm11 = (raw >> 1) & 0x07ff;
        let hw1 = 0xf000u16 | ((s as u16) << 10) | (imm10 as u16);
        let hw2 = 0xd000u16 | ((j1 as u16) << 13) | ((j2 as u16) << 11) | (imm11 as u16);
        (hw1, hw2)
    }

    #[test]
    fn decodes_core_alu_and_immediate_forms() {
        assert_eq!(
            decode(0x0800_0010, 0x2048, None),
            (
                Insn::MovImm {
                    rd: Reg::R0,
                    imm: 0x48,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x0600, None),
            (
                Insn::ShiftImm {
                    op: ShiftOp::Lsl,
                    rd: Reg::R0,
                    rm: Reg::R0,
                    imm: 24,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x3010, None),
            (
                Insn::AddSubImm {
                    rd: Reg::R0,
                    rn: Reg::R0,
                    imm: 0x10,
                    sub: false,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x1e41, None),
            (
                Insn::AddSubImm {
                    rd: Reg::R1,
                    rn: Reg::R0,
                    imm: 1,
                    sub: true,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x1881, None),
            (
                Insn::AddSubReg {
                    rd: Reg::R1,
                    rn: Reg::R0,
                    rm: Reg::R2,
                    sub: false,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x4391, None),
            (
                Insn::AluReg {
                    op: AluOp::Bic,
                    rd: Reg::R1,
                    rm: Reg::R2,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x2800, None),
            (Insn::Other, 2) // CMP r0, #0
        );
    }

    #[test]
    fn decodes_high_regs_and_branches() {
        assert_eq!(
            decode(0x0800_0010, 0x4462, None), // ADD r2, r12
            (
                Insn::AddHigh {
                    rd: Reg::R2,
                    rm: Reg::R12,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x4668, None), // MOV r0, sp
            (
                Insn::MovHigh {
                    rd: Reg::R0,
                    rm: Reg(13),
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x4770, None), // BX lr
            (Insn::BranchExchange { link: false }, 2)
        );
        assert_eq!(
            decode(0x0800_0010, 0x4798, None), // BLX r3
            (Insn::BranchExchange { link: true }, 2)
        );
        assert_eq!(
            decode(0x0800_0010, 0xe7fe, None), // B .
            (
                Insn::Branch {
                    target: Some(0x0800_0010),
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xd002, None), // BEQ +8
            (
                Insn::BranchCond {
                    target: Some(0x0800_0018),
                },
                2
            )
        );
        assert_eq!(decode(0x0800_0010, 0xdf01, None), (Insn::Other, 2)); // SVC #1
    }

    #[test]
    fn decodes_memory_literal_and_adr() {
        assert_eq!(
            decode(0x0800_0012, 0x4801, None), // Align(0x0800_0016, 4) + 4 = 0x0800_0018
            (
                Insn::LdrLiteral {
                    rt: Reg::R0,
                    pool_addr: 0x0800_0018,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0012, 0xa202, None), // ADR r2, [pc, #8]
            (
                Insn::Adr {
                    rd: Reg::R2,
                    addr: 0x0800_001c,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xaa02, None), // ADD r2, sp, #8
            (Insn::AddSpImm { rd: Reg::R2 }, 2)
        );
        assert_eq!(
            decode(0x0800_0010, 0x6181, None), // STR r1, [r0, #0x18]
            (
                Insn::StrImm {
                    rt: Reg::R1,
                    rn: Reg::R0,
                    offset: 0x18,
                    width: Width::Word,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x7081, None), // STRB r1, [r0, #2]
            (
                Insn::StrImm {
                    rt: Reg::R1,
                    rn: Reg::R0,
                    offset: 2,
                    width: Width::Byte,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x8041, None), // STRH r1, [r0, #2]
            (
                Insn::StrImm {
                    rt: Reg::R1,
                    rn: Reg::R0,
                    offset: 2,
                    width: Width::Half,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x5081, None), // STR r1, [r0, r2]
            (
                Insn::StrReg {
                    rt: Reg::R1,
                    rn: Reg::R0,
                    rm: Reg::R2,
                    width: Width::Word,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x5881, None), // LDR r1, [r0, r2]
            (
                Insn::LdrReg {
                    rt: Reg::R1,
                    rn: Reg::R0,
                    rm: Reg::R2,
                    width: Width::Word,
                },
                2
            )
        );
    }

    #[test]
    fn decodes_extend_pop_and_multi() {
        assert_eq!(
            decode(0x0800_0010, 0xb209, None), // SXTH r1, r1
            (
                Insn::Extend {
                    op: ExtendOp::Sxth,
                    rd: Reg::R1,
                    rm: Reg::R1,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xbd10, None), // POP {r4, pc}
            (
                Insn::Pop {
                    regs: LowRegList::from_mask(0x10),
                    pop_pc: true,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xc006, None), // STMIA r0!, {r1, r2}
            (
                Insn::Stmia {
                    rn: Reg::R0,
                    regs: LowRegList::from_mask(0x06),
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xc806, None), // LDMIA r0!, {r1, r2}
            (
                Insn::Ldmia {
                    rn: Reg::R0,
                    regs: LowRegList::from_mask(0x06),
                },
                2
            )
        );
    }

    #[test]
    fn round_trips_forward_and_backward_bl() {
        let pc = 0x0800_0200;
        for target in [0x0800_0400, 0x0800_0080, 0x0800_3ffe, 0x0800_0204] {
            let (hw1, hw2) = encode_bl(pc, target);
            assert!(is_thumb32_prefix(hw1));
            assert_eq!(decode_bl_target(pc, hw1, hw2), Some(target));
            assert_eq!(
                decode(pc, hw1, Some(hw2)),
                (
                    Insn::BranchLink {
                        target: Some(target),
                    },
                    4
                )
            );
        }
        // Truncated prefix at end of image yields length 2.
        assert_eq!(decode(pc, 0xf000, None), (Insn::Other, 2));
        // Non-BL 32-bit Thumb-2 instruction (e.g. DSB SY: 0xf3bf 0x8f4f) yields length 4.
        assert_eq!(decode(pc, 0xf3bf, Some(0x8f4f)), (Insn::Other, 4));
    }
}
