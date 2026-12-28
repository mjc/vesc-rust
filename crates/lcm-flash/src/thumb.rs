//! Minimal ARMv6-M (Thumb-1 and 32-bit `BL`) decoder for [`crate::audit`].
//!
//! Only the instruction forms relevant to constant propagation, literal-pool
//! discovery, basic-block boundaries, and MMIO store checks are decoded into
//! typed variants; everything else maps to [`Insn::Other`] with its exact byte
//! length (`2` or `4`). Every match arm cites the ARMv6-M Architecture
//! Reference Manual encoding pattern so raw bitmasks stay confined to this
//! module.

/// Shift operation used by immediate shifts (`LSLS`/`LSRS`/`ASRS`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ShiftOp {
    /// Logical shift left (`00000`).
    Lsl,
    /// Logical shift right (`00001`).
    Lsr,
    /// Arithmetic shift right (`00010`).
    Asr,
}

/// Sign- or zero-extension operation (`SXTH`/`SXTB`/`UXTH`/`UXTB`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ExtendOp {
    /// Sign-extend halfword (`SXTH`).
    Sxth,
    /// Sign-extend byte (`SXTB`).
    Sxtb,
    /// Zero-extend halfword (`UXTH`).
    Uxth,
    /// Zero-extend byte (`UXTB`).
    Uxtb,
}

/// Memory access width in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Width {
    /// 8-bit byte access.
    Byte,
    /// 16-bit halfword access.
    Half,
    /// 32-bit word access.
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
    /// `ANDS` (`0000`).
    And,
    /// `EORS` (`0001`).
    Eor,
    /// `LSLS` (`0010`).
    Lsl,
    /// `LSRS` (`0011`).
    Lsr,
    /// `ASRS` (`0100`).
    Asr,
    /// `ADCS` (`0101`).
    Adc,
    /// `SBCS` (`0110`).
    Sbc,
    /// `RORS` (`0111`).
    Ror,
    /// `TST` (`1000`, flags only).
    Tst,
    /// `RSBS` (`1001`, negate `Rm`).
    Rsb,
    /// `CMP` (`1010`, flags only).
    Cmp,
    /// `CMN` (`1011`, flags only).
    Cmn,
    /// `ORRS` (`1100`).
    Orr,
    /// `MULS` (`1101`).
    Mul,
    /// `BICS` (`1110`, bit clear `Rdn & !Rm`).
    Bic,
    /// `MVNS` (`1111`, bitwise NOT `Rm`).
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
    /// `MOVS Rd, #imm8` (T1).
    MovImm { rd: usize, imm: u32 },
    /// `ADDS`/`SUBS Rd, Rn, #imm3` (T1) or `ADDS`/`SUBS Rd, #imm8` (T2).
    AddSubImm {
        rd: usize,
        rn: usize,
        imm: u32,
        sub: bool,
    },
    /// `ADDS`/`SUBS Rd, Rn, Rm` (T1).
    AddSubReg {
        rd: usize,
        rn: usize,
        rm: usize,
        sub: bool,
    },
    /// `LSLS`/`LSRS`/`ASRS Rd, Rm, #imm5` (T1).
    ShiftImm {
        op: ShiftOp,
        rd: usize,
        rm: usize,
        imm: u32,
    },
    /// Register data-processing instruction (A6.2.2).
    AluReg { op: AluOp, rd: usize, rm: usize },
    /// `ADD Rdn, Rm` supporting high registers `r8..=r15` (T2).
    AddHigh { rd: usize, rm: usize },
    /// `MOV Rd, Rm` supporting high registers `r8..=r15` (T1).
    MovHigh { rd: usize, rm: usize },
    /// `LDR Rt, [PC, #imm8*4]` (T1); `pool_addr` is `Align(PC+4, 4) + imm`.
    LdrLiteral { rt: usize, pool_addr: u32 },
    /// `LDR`/`LDRH`/`LDRB`/`LDRSH`/`LDRSB Rt, [Rn, Rm]` (T1).
    LdrReg {
        rt: usize,
        rn: usize,
        rm: usize,
        width: Width,
    },
    /// `STR`/`STRH`/`STRB Rt, [Rn, Rm]` (T1).
    StrReg {
        rt: usize,
        rn: usize,
        rm: usize,
        width: Width,
    },
    /// `LDR`/`LDRH`/`LDRB Rt, [Rn, #offset]` (T1); `offset` is scaled by `width`.
    LdrImm {
        rt: usize,
        rn: usize,
        offset: u32,
        width: Width,
    },
    /// `STR`/`STRH`/`STRB Rt, [Rn, #offset]` (T1); `offset` is scaled by `width`.
    StrImm {
        rt: usize,
        rn: usize,
        offset: u32,
        width: Width,
    },
    /// `LDR Rt, [SP, #imm8*4]` (T2).
    LdrSp { rt: usize },
    /// `STR Rt, [SP, #imm8*4]` (T2).
    StrSp { rt: usize },
    /// `ADR Rd, label` (T1); `addr` is `Align(PC+4, 4) + imm8*4`.
    Adr { rd: usize, addr: u32 },
    /// `ADD Rd, SP, #imm8*4` (T1); produces an unknown stack address.
    AddSpImm { rd: usize },
    /// `SXTH`/`SXTB`/`UXTH`/`UXTB Rd, Rm` (T1).
    Extend { op: ExtendOp, rd: usize, rm: usize },
    /// `POP {reg_mask [, PC]}` (T1).
    Pop { reg_mask: u8, pop_pc: bool },
    /// `LDMIA Rn!, {reg_mask}` (T1).
    Ldmia { rn: usize, reg_mask: u8 },
    /// `STMIA Rn!, {reg_mask}` (T1).
    Stmia { rn: usize, reg_mask: u8 },
    /// Conditional branch `B<cond> label` (T1, `cond < 0xE`).
    BranchCond { target: Option<u32> },
    /// Unconditional branch `B label` (T2).
    Branch { target: Option<u32> },
    /// 32-bit `BL label` (T1).
    BranchLink { target: Option<u32> },
    /// `BX Rm` or `BLX Rm` (T1).
    BranchExchange { link: bool },
    /// Instruction ignored by dataflow/store tracking (`NOP`, `CMP`, `PUSH`, etc.).
    Other,
}

/// Return `true` if `hw` is the first halfword of a 32-bit Thumb-2 instruction
/// (A6.1: `hw[15:11]` in `0b11101..=0b11111`).
#[inline]
pub(crate) fn is_thumb32_prefix(hw: u16) -> bool {
    matches!(hw >> 11, 0b11101..=0b11111)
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
            let rt = usize::from((hw1 >> 8) & 7);
            if hw1 & 0x0800 != 0 {
                Insn::LdrSp { rt }
            } else {
                Insn::StrSp { rt }
            }
        }
        // ADR (1010_0_ddd_iiiiiiii) / ADD Rd, SP, #imm8*4 (1010_1_ddd_iiiiiiii)
        0xa => {
            let rd = usize::from((hw1 >> 8) & 7);
            if hw1 & 0x0800 != 0 {
                Insn::AddSpImm { rd }
            } else {
                let imm = u32::from(hw1 & 0xff) * 4;
                Insn::Adr {
                    rd,
                    addr: (pc.wrapping_add(4) & !3).wrapping_add(imm),
                }
            }
        }
        // Miscellaneous 16-bit (A6.2.5: 1011_xxxx_xxxx_xxxx)
        0xb => decode_misc(hw1),
        // LDMIA / STMIA (A6.7.22 / A6.7.57: 1100_L_nnn_rrrrrrrr)
        0xc => {
            let rn = usize::from((hw1 >> 8) & 7);
            let reg_mask = hw1.to_le_bytes()[0];
            if hw1 & 0x0800 != 0 {
                Insn::Ldmia { rn, reg_mask }
            } else {
                Insn::Stmia { rn, reg_mask }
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
    let rd = usize::from(hw & 7);
    let rm = usize::from((hw >> 3) & 7);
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
                rm: usize::from(arg),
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
    let rd = usize::from((hw >> 8) & 7);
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
        let rt = usize::from((hw >> 8) & 7);
        let imm = u32::from(hw & 0xff) * 4;
        return Insn::LdrLiteral {
            rt,
            pool_addr: (pc.wrapping_add(4) & !3).wrapping_add(imm),
        };
    }

    // Data-processing register (A6.2.2: 010000_oooo_mmm_ddd)
    if hw & 0xfc00 == 0x4000 {
        return Insn::AluReg {
            op: AluOp::from_opcode((hw >> 6) & 0xf),
            rd: usize::from(hw & 7),
            rm: usize::from((hw >> 3) & 7),
        };
    }

    // Special data instructions / BX / BLX (A6.2.3: 010001_oo_x_mmmm_xxx)
    let rm = usize::from((hw >> 3) & 0xf);
    let rd = usize::from(((hw & 0x80) >> 4) | (hw & 7));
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
    let rm = usize::from((hw >> 6) & 7);
    let rn = usize::from((hw >> 3) & 7);
    let rt = usize::from(hw & 7);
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
    let rn = usize::from((hw >> 3) & 7);
    let rt = usize::from(hw & 7);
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
    let rn = usize::from((hw >> 3) & 7);
    let rt = usize::from(hw & 7);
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
            rd: usize::from(hw & 7),
            rm: usize::from((hw >> 3) & 7),
        };
    }
    // POP {registers} (A6.7.48 T1: 1011110_P_rrrrrrrr)
    if hw & 0xfe00 == 0xbc00 {
        return Insn::Pop {
            reg_mask: hw.to_le_bytes()[0],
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
            (Insn::MovImm { rd: 0, imm: 0x48 }, 2)
        );
        assert_eq!(
            decode(0x0800_0010, 0x0600, None),
            (
                Insn::ShiftImm {
                    op: ShiftOp::Lsl,
                    rd: 0,
                    rm: 0,
                    imm: 24,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x3010, None),
            (
                Insn::AddSubImm {
                    rd: 0,
                    rn: 0,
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
                    rd: 1,
                    rn: 0,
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
                    rd: 1,
                    rn: 0,
                    rm: 2,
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
                    rd: 1,
                    rm: 2,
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
            (Insn::AddHigh { rd: 2, rm: 12 }, 2)
        );
        assert_eq!(
            decode(0x0800_0010, 0x4668, None), // MOV r0, sp
            (Insn::MovHigh { rd: 0, rm: 13 }, 2)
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
                    rt: 0,
                    pool_addr: 0x0800_0018,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0012, 0xa202, None), // ADR r2, [pc, #8]
            (
                Insn::Adr {
                    rd: 2,
                    addr: 0x0800_001c,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xaa02, None), // ADD r2, sp, #8
            (Insn::AddSpImm { rd: 2 }, 2)
        );
        assert_eq!(
            decode(0x0800_0010, 0x6181, None), // STR r1, [r0, #0x18]
            (
                Insn::StrImm {
                    rt: 1,
                    rn: 0,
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
                    rt: 1,
                    rn: 0,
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
                    rt: 1,
                    rn: 0,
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
                    rt: 1,
                    rn: 0,
                    rm: 2,
                    width: Width::Word,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0x5881, None), // LDR r1, [r0, r2]
            (
                Insn::LdrReg {
                    rt: 1,
                    rn: 0,
                    rm: 2,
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
                    rd: 1,
                    rm: 1,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xbd10, None), // POP {r4, pc}
            (
                Insn::Pop {
                    reg_mask: 0x10,
                    pop_pc: true,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xc006, None), // STMIA r0!, {r1, r2}
            (
                Insn::Stmia {
                    rn: 0,
                    reg_mask: 0x06,
                },
                2
            )
        );
        assert_eq!(
            decode(0x0800_0010, 0xc806, None), // LDMIA r0!, {r1, r2}
            (
                Insn::Ldmia {
                    rn: 0,
                    reg_mask: 0x06,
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
