//! Minimal ARMv6-M (Thumb-1 and 32-bit `BL`) adapter over `yaxpeax-arm` for
//! [`crate::audit`].
//!
//! `yaxpeax-arm` handles all 16-bit Thumb-1 and 32-bit Thumb-2 instruction
//! decoding (including `BL` sign extension and `LSRS #0` / `ASRS #0` shift
//! normalization). This module maps [`yaxpeax_arm::armv7::Instruction`] into
//! the small [`Insn`] enum consumed by `audit.rs`:
//!
//! - PC-relative **literal pools** and `ADR` address calculations,
//! - **basic-block** boundaries (branch targets and call sites),
//! - register constant / read-modify-write ALU and extend operations, and
//! - memory loads/stores (`LDR`/`STR`/`LDMIA`/`STMIA`/`POP`).
//!
//! Everything else maps to [`Insn::Other`] with its decoded byte length (`2` or
//! `4`).

use yaxpeax_arch::{Decoder, U8Reader};
use yaxpeax_arm::armv7::{ConditionCode, InstDecoder, Instruction, Opcode, Operand, Reg as YaxReg};

/// One of the 16 ARM Cortex-M0 CPU registers (`r0..=r15`).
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
    /// Stack pointer (`r13`).
    const SP: u8 = 13;
    /// Program counter (`r15`).
    const PC: u8 = 15;

    #[inline]
    fn from_yax(reg: YaxReg) -> Self {
        Self(reg.number())
    }

    /// Zero-based register index suitable for indexing a 16-element array.
    #[inline]
    pub(crate) const fn index(self) -> usize {
        #[cfg(target_pointer_width = "32")]
        {
            usize::from_le_bytes([self.0, 0, 0, 0])
        }
        #[cfg(target_pointer_width = "64")]
        {
            usize::from_le_bytes([self.0, 0, 0, 0, 0, 0, 0, 0])
        }
    }
}

/// Bitmask of low registers (`r0..=r7`) used by `POP`, `LDMIA`, and `STMIA`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LowRegList(u8);

impl LowRegList {
    /// Construct a register list from the low 8 bits of a Thumb register mask.
    #[inline]
    pub(crate) const fn from_u16(mask: u16) -> Self {
        Self(mask.to_le_bytes()[0])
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
    /// Logical shift left (`0..=31`): shifts in zeros on the right.
    Lsl,
    /// Logical shift right (`1..=32`): shifts in zeros on the left.
    Lsr,
    /// Arithmetic shift right (`1..=32`): preserves the sign bit on the left.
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

/// ARMv6-M data-processing (register) ALU operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AluOp {
    /// `ANDS`: bitwise AND.
    And,
    /// `EORS`: bitwise XOR.
    Eor,
    /// `LSLS`: logical shift left by register.
    Lsl,
    /// `LSRS`: logical shift right by register.
    Lsr,
    /// `ASRS`: arithmetic shift right by register.
    Asr,
    /// `ADCS`: add with carry flag.
    Adc,
    /// `SBCS`: subtract with carry flag.
    Sbc,
    /// `RORS`: rotate right by register.
    Ror,
    /// `TST`: bitwise AND, updates flags only.
    Tst,
    /// `RSBS`: negate (`0 - Rm`).
    Rsb,
    /// `CMN`: compare negative, updates flags only.
    Cmn,
    /// `ORRS`: bitwise OR.
    Orr,
    /// `MULS`: 32-bit wrapping multiply.
    Mul,
    /// `BICS`: bit clear (`Rdn & !Rm`), common in MMIO register edits.
    Bic,
    /// `MVNS`: bitwise NOT (`!Rm`).
    Mvn,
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
    /// `LSLS`/`LSRS`/`ASRS Rd, Rm, #imm` (T1; `yaxpeax-arm` normalizes `#0` to `32` for `LSR`/`ASR`).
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
    /// Unconditional branch `B label` (T2/T4).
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
const fn pc_relative_addr(pc: u32, imm: u32) -> u32 {
    (pc.wrapping_add(4) & !3).wrapping_add(imm)
}

/// Compute a Thumb branch target from `yaxpeax-arm`'s halfword offset.
#[inline]
fn branch_target(pc: u32, halfword_offset: i32, pc_bias: i64) -> Option<u32> {
    u32::try_from(i64::from(pc) + pc_bias + i64::from(halfword_offset) * 2).ok()
}

/// Return `true` if `hw` is the first halfword of a 32-bit Thumb-2 instruction
/// (A6.1: `hw[15:11]` in `0b11101..=0b11111`).
#[inline]
const fn is_thumb32_prefix(hw: u16) -> bool {
    matches!(hw >> 11, 0b11101..=0b11111)
}

/// Decode one ARMv6-M Thumb instruction at `pc` from the leading slice of the
/// code section, returning `(insn, byte_len)`.
pub(crate) fn decode(pc: u32, bytes: &[u8]) -> (Insn, usize) {
    let Some([lo, hi, ..]) = bytes.get(..2) else {
        return (Insn::Other, 2);
    };
    let decoder = InstDecoder::default_thumb();
    let mut reader = U8Reader::new(bytes);
    if let Ok(inst) = decoder.decode(&mut reader) {
        let len = if inst.wide() { 4 } else { 2 };
        (map_instruction(pc, &inst), len)
    } else {
        let hw1 = u16::from_le_bytes([*lo, *hi]);
        let len = if bytes.len() >= 4 && is_thumb32_prefix(hw1) {
            4
        } else {
            2
        };
        (Insn::Other, len)
    }
}

fn map_instruction(pc: u32, inst: &Instruction) -> Insn {
    use Operand::{
        BranchThumbOffset, Imm32, Nothing, Reg as OpReg, RegDerefPreindexOffset,
        RegDerefPreindexReg, RegList, RegWBack,
    };

    if let Some(insn) = map_data_processing(inst.opcode, inst.operands) {
        return insn;
    }

    match (inst.opcode, inst.operands) {
        (Opcode::ADR, [OpReg(rd), Imm32(imm), Nothing, Nothing]) => Insn::Adr {
            rd: Reg::from_yax(rd),
            addr: pc_relative_addr(pc, imm),
        },
        (
            opcode,
            [
                OpReg(rt),
                RegDerefPreindexOffset(rn, imm, true, false),
                Nothing,
                Nothing,
            ],
        ) => map_load_store_imm(pc, opcode, rt, rn, u32::from(imm)),
        (
            opcode,
            [
                OpReg(rt),
                RegDerefPreindexReg(rn, rm, true, false),
                Nothing,
                Nothing,
            ],
        ) => map_load_store_reg(opcode, rt, rn, rm),
        (Opcode::POP, [RegList(mask), Nothing, Nothing, Nothing]) if !inst.wide() => Insn::Pop {
            regs: LowRegList::from_u16(mask),
            pop_pc: (mask & 0x8000) != 0,
        },
        (Opcode::LDM(true, false, _, _), [RegWBack(rn, _), RegList(mask), Nothing, Nothing])
            if !inst.wide() =>
        {
            Insn::Ldmia {
                rn: Reg::from_yax(rn),
                regs: LowRegList::from_u16(mask),
            }
        }
        (Opcode::STM(true, _, _, _), [RegWBack(rn, _), RegList(mask), Nothing, Nothing])
            if !inst.wide() =>
        {
            Insn::Stmia {
                rn: Reg::from_yax(rn),
                regs: LowRegList::from_u16(mask),
            }
        }
        (Opcode::B, [BranchThumbOffset(offset), Nothing, Nothing, Nothing]) => {
            if inst.condition == ConditionCode::AL {
                Insn::Branch {
                    target: branch_target(pc, offset, 4),
                }
            } else {
                // `yaxpeax-arm` pre-biases 16-bit conditional `B` offsets by +1 halfword.
                let pc_bias = if inst.wide() { 4 } else { 2 };
                Insn::BranchCond {
                    target: branch_target(pc, offset, pc_bias),
                }
            }
        }
        (Opcode::BL, [BranchThumbOffset(offset), Nothing, Nothing, Nothing]) => Insn::BranchLink {
            target: branch_target(pc, offset, 4),
        },
        (Opcode::BX, [OpReg(_), Nothing, Nothing, Nothing]) => Insn::BranchExchange { link: false },
        (Opcode::BLX, [OpReg(_), Nothing, Nothing, Nothing]) => Insn::BranchExchange { link: true },
        _ => Insn::Other,
    }
}

fn map_data_processing(opcode: Opcode, ops: [Operand; 4]) -> Option<Insn> {
    use Operand::{Imm12, Imm32, Nothing, Reg as OpReg};

    match (opcode, ops) {
        (Opcode::MOV, [OpReg(rd), Imm32(imm), Nothing, Nothing]) => Some(Insn::MovImm {
            rd: Reg::from_yax(rd),
            imm,
        }),
        (Opcode::MOV, [OpReg(rd), OpReg(rm), Nothing, Nothing]) => Some(Insn::MovHigh {
            rd: Reg::from_yax(rd),
            rm: Reg::from_yax(rm),
        }),
        (Opcode::ADD, [OpReg(rd), OpReg(rn), Imm32(imm), Nothing]) if rn.number() == Reg::SP => {
            let _ = imm;
            Some(Insn::AddSpImm {
                rd: Reg::from_yax(rd),
            })
        }
        (op @ (Opcode::ADD | Opcode::SUB), [OpReg(rd), Imm32(imm), Nothing, Nothing]) => {
            let rd = Reg::from_yax(rd);
            Some(Insn::AddSubImm {
                rd,
                rn: rd,
                imm,
                sub: op == Opcode::SUB,
            })
        }
        (op @ (Opcode::ADD | Opcode::SUB), [OpReg(rd), OpReg(rn), Imm32(imm), Nothing]) => {
            Some(Insn::AddSubImm {
                rd: Reg::from_yax(rd),
                rn: Reg::from_yax(rn),
                imm,
                sub: op == Opcode::SUB,
            })
        }
        (op @ (Opcode::ADD | Opcode::SUB), [OpReg(rd), OpReg(rn), OpReg(rm), Nothing]) => {
            Some(Insn::AddSubReg {
                rd: Reg::from_yax(rd),
                rn: Reg::from_yax(rn),
                rm: Reg::from_yax(rm),
                sub: op == Opcode::SUB,
            })
        }
        (Opcode::ADD, [OpReg(rd), OpReg(rm), Nothing, Nothing]) => Some(Insn::AddHigh {
            rd: Reg::from_yax(rd),
            rm: Reg::from_yax(rm),
        }),
        (
            op @ (Opcode::LSL | Opcode::LSR | Opcode::ASR),
            [OpReg(rd), OpReg(rm), Imm12(imm), Nothing],
        ) => Some(Insn::ShiftImm {
            op: match op {
                Opcode::LSL => ShiftOp::Lsl,
                Opcode::LSR => ShiftOp::Lsr,
                _ => ShiftOp::Asr,
            },
            rd: Reg::from_yax(rd),
            rm: Reg::from_yax(rm),
            imm: u32::from(imm),
        }),
        (Opcode::MUL, [OpReg(rd), OpReg(rm), OpReg(_), Nothing]) => Some(Insn::AluReg {
            op: AluOp::Mul,
            rd: Reg::from_yax(rd),
            rm: Reg::from_yax(rm),
        }),
        (Opcode::RSB, [OpReg(rd), OpReg(rm), Imm12(0), Nothing]) => Some(Insn::AluReg {
            op: AluOp::Rsb,
            rd: Reg::from_yax(rd),
            rm: Reg::from_yax(rm),
        }),
        (opcode, [OpReg(rd), OpReg(rm), Nothing, Nothing]) => {
            if let Some(op) = map_alu_op(opcode) {
                Some(Insn::AluReg {
                    op,
                    rd: Reg::from_yax(rd),
                    rm: Reg::from_yax(rm),
                })
            } else {
                map_extend_op(opcode).map(|op| Insn::Extend {
                    op,
                    rd: Reg::from_yax(rd),
                    rm: Reg::from_yax(rm),
                })
            }
        }
        _ => None,
    }
}

const fn map_alu_op(opcode: Opcode) -> Option<AluOp> {
    match opcode {
        Opcode::AND => Some(AluOp::And),
        Opcode::EOR => Some(AluOp::Eor),
        Opcode::LSL => Some(AluOp::Lsl),
        Opcode::LSR => Some(AluOp::Lsr),
        Opcode::ASR => Some(AluOp::Asr),
        Opcode::ADC => Some(AluOp::Adc),
        Opcode::SBC => Some(AluOp::Sbc),
        Opcode::ROR => Some(AluOp::Ror),
        Opcode::TST => Some(AluOp::Tst),
        Opcode::CMN => Some(AluOp::Cmn),
        Opcode::ORR => Some(AluOp::Orr),
        Opcode::BIC => Some(AluOp::Bic),
        Opcode::MVN => Some(AluOp::Mvn),
        _ => None,
    }
}

const fn map_extend_op(opcode: Opcode) -> Option<ExtendOp> {
    match opcode {
        Opcode::SXTH => Some(ExtendOp::Sxth),
        Opcode::SXTB => Some(ExtendOp::Sxtb),
        Opcode::UXTH => Some(ExtendOp::Uxth),
        Opcode::UXTB => Some(ExtendOp::Uxtb),
        _ => None,
    }
}

fn map_load_store_imm(pc: u32, opcode: Opcode, rt: YaxReg, rn: YaxReg, offset: u32) -> Insn {
    let rt = Reg::from_yax(rt);
    match opcode {
        Opcode::LDR if rn.number() == Reg::PC => Insn::LdrLiteral {
            rt,
            pool_addr: pc_relative_addr(pc, offset),
        },
        Opcode::LDR if rn.number() == Reg::SP => Insn::LdrSp { rt },
        Opcode::STR if rn.number() == Reg::SP => Insn::StrSp { rt },
        Opcode::LDR => Insn::LdrImm {
            rt,
            rn: Reg::from_yax(rn),
            offset,
            width: Width::Word,
        },
        Opcode::LDRH => Insn::LdrImm {
            rt,
            rn: Reg::from_yax(rn),
            offset,
            width: Width::Half,
        },
        Opcode::LDRB => Insn::LdrImm {
            rt,
            rn: Reg::from_yax(rn),
            offset,
            width: Width::Byte,
        },
        Opcode::STR => Insn::StrImm {
            rt,
            rn: Reg::from_yax(rn),
            offset,
            width: Width::Word,
        },
        Opcode::STRH => Insn::StrImm {
            rt,
            rn: Reg::from_yax(rn),
            offset,
            width: Width::Half,
        },
        Opcode::STRB => Insn::StrImm {
            rt,
            rn: Reg::from_yax(rn),
            offset,
            width: Width::Byte,
        },
        _ => Insn::Other,
    }
}

fn map_load_store_reg(opcode: Opcode, rt: YaxReg, rn: YaxReg, rm: YaxReg) -> Insn {
    let (rt, rn, rm) = (Reg::from_yax(rt), Reg::from_yax(rn), Reg::from_yax(rm));
    match opcode {
        Opcode::STR => Insn::StrReg {
            rt,
            rn,
            rm,
            width: Width::Word,
        },
        Opcode::STRH => Insn::StrReg {
            rt,
            rn,
            rm,
            width: Width::Half,
        },
        Opcode::STRB => Insn::StrReg {
            rt,
            rn,
            rm,
            width: Width::Byte,
        },
        Opcode::LDR => Insn::LdrReg {
            rt,
            rn,
            rm,
            width: Width::Word,
        },
        Opcode::LDRH | Opcode::LDRSH => Insn::LdrReg {
            rt,
            rn,
            rm,
            width: Width::Half,
        },
        Opcode::LDRB | Opcode::LDRSB => Insn::LdrReg {
            rt,
            rn,
            rm,
            width: Width::Byte,
        },
        _ => Insn::Other,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode_hw(pc: u32, hw: u16) -> (Insn, usize) {
        decode(pc, &hw.to_le_bytes())
    }

    fn decode_pair(pc: u32, hw1: u16, hw2: u16) -> (Insn, usize) {
        let [a, b] = hw1.to_le_bytes();
        let [c, d] = hw2.to_le_bytes();
        decode(pc, &[a, b, c, d])
    }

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
            decode_hw(0x0800_0010, 0x2048),
            (
                Insn::MovImm {
                    rd: Reg::R0,
                    imm: 0x48,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x0600),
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
            decode_hw(0x0800_0010, 0x0800), // LSRS r0, r0, #0 -> shift by 32
            (
                Insn::ShiftImm {
                    op: ShiftOp::Lsr,
                    rd: Reg::R0,
                    rm: Reg::R0,
                    imm: 32,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x1000), // ASRS r0, r0, #0 -> shift by 32
            (
                Insn::ShiftImm {
                    op: ShiftOp::Asr,
                    rd: Reg::R0,
                    rm: Reg::R0,
                    imm: 32,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x3010),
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
            decode_hw(0x0800_0010, 0x1e41),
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
            decode_hw(0x0800_0010, 0x1881),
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
    }

    #[test]
    fn decodes_register_alu_forms() {
        assert_eq!(
            decode_hw(0x0800_0010, 0x4391),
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
            decode_hw(0x0800_0010, 0x4351), // MULS r1, r2, r1
            (
                Insn::AluReg {
                    op: AluOp::Mul,
                    rd: Reg::R1,
                    rm: Reg::R2,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x4251), // RSBS r1, r2, #0
            (
                Insn::AluReg {
                    op: AluOp::Rsb,
                    rd: Reg::R1,
                    rm: Reg::R2,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x2800),
            (Insn::Other, 2) // CMP r0, #0
        );
    }

    #[test]
    fn decodes_high_regs_and_branches() {
        assert_eq!(
            decode_hw(0x0800_0010, 0x4462), // ADD r2, r12
            (
                Insn::AddHigh {
                    rd: Reg::R2,
                    rm: Reg::R12,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x4668), // MOV r0, sp
            (
                Insn::MovHigh {
                    rd: Reg::R0,
                    rm: Reg(13),
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x4770), // BX lr
            (Insn::BranchExchange { link: false }, 2)
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x4798), // BLX r3
            (Insn::BranchExchange { link: true }, 2)
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xe7fe), // B .
            (
                Insn::Branch {
                    target: Some(0x0800_0010),
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xd002), // BEQ +8
            (
                Insn::BranchCond {
                    target: Some(0x0800_0018),
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xd0fe), // BEQ .
            (
                Insn::BranchCond {
                    target: Some(0x0800_0010),
                },
                2
            )
        );
        assert_eq!(decode_hw(0x0800_0010, 0xdf01), (Insn::Other, 2)); // SVC #1
    }

    #[test]
    fn decodes_memory_literal_and_adr() {
        assert_eq!(
            decode_hw(0x0800_0012, 0x4801), // Align(0x0800_0016, 4) + 4 = 0x0800_0018
            (
                Insn::LdrLiteral {
                    rt: Reg::R0,
                    pool_addr: 0x0800_0018,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0012, 0xa202), // ADR r2, [pc, #8]
            (
                Insn::Adr {
                    rd: Reg::R2,
                    addr: 0x0800_001c,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xaa02), // ADD r2, sp, #8
            (Insn::AddSpImm { rd: Reg::R2 }, 2)
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x6181), // STR r1, [r0, #0x18]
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
            decode_hw(0x0800_0010, 0x7081), // STRB r1, [r0, #2]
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
            decode_hw(0x0800_0010, 0x8041), // STRH r1, [r0, #2]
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
            decode_hw(0x0800_0010, 0x5081), // STR r1, [r0, r2]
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
            decode_hw(0x0800_0010, 0x5881), // LDR r1, [r0, r2]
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
        assert_eq!(
            decode_hw(0x0800_0010, 0x9801), // LDR r0, [sp, #4]
            (Insn::LdrSp { rt: Reg::R0 }, 2)
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0x9001), // STR r0, [sp, #4]
            (Insn::StrSp { rt: Reg::R0 }, 2)
        );
    }

    #[test]
    fn decodes_extend_pop_and_multi() {
        assert_eq!(
            decode_hw(0x0800_0010, 0xb209), // SXTH r1, r1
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
            decode_hw(0x0800_0010, 0xb289), // UXTH r1, r1
            (
                Insn::Extend {
                    op: ExtendOp::Uxth,
                    rd: Reg::R1,
                    rm: Reg::R1,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xb2c9), // UXTB r1, r1
            (
                Insn::Extend {
                    op: ExtendOp::Uxtb,
                    rd: Reg::R1,
                    rm: Reg::R1,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xba09), // REV r1, r1
            (Insn::Other, 2)
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xbd10), // POP {r4, pc}
            (
                Insn::Pop {
                    regs: LowRegList::from_u16(0x10),
                    pop_pc: true,
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xc006), // STMIA r0!, {r1, r2}
            (
                Insn::Stmia {
                    rn: Reg::R0,
                    regs: LowRegList::from_u16(0x06),
                },
                2
            )
        );
        assert_eq!(
            decode_hw(0x0800_0010, 0xc806), // LDMIA r0!, {r1, r2}
            (
                Insn::Ldmia {
                    rn: Reg::R0,
                    regs: LowRegList::from_u16(0x06),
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
            assert_eq!(
                decode_pair(pc, hw1, hw2),
                (
                    Insn::BranchLink {
                        target: Some(target),
                    },
                    4
                )
            );
        }
        // Truncated prefix at end of image yields length 2.
        assert_eq!(decode_hw(pc, 0xf000), (Insn::Other, 2));
        // Non-BL 32-bit Thumb-2 instruction (DSB SY: 0xf3bf 0x8f4f) yields length 4.
        assert_eq!(decode_pair(pc, 0xf3bf, 0x8f4f), (Insn::Other, 4));
    }
}
