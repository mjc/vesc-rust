//! Verify direct VESC_IF dispatch in a Thumb function and its local literal pool.

use vescpkg_rs_sys::{VescIfAbi, VescIfSlot};
use yaxpeax_arch::{Decoder, Reader, U8Reader};
use yaxpeax_arm::armv7::{ConditionCode, InstDecoder, Opcode, Operand, Reg};

#[derive(Clone, Copy)]
pub(super) enum DispatchRule {
    SlotLoadOnly,
    LoadThenBx,
    LoadThenCbz,
    LoadCbzThenBlx,
}

pub(super) fn verify(
    code: &[u8],
    address: u64,
    slot: VescIfSlot,
    rule: DispatchRule,
) -> Result<(), &'static str> {
    use Operand::{Reg as R, RegDerefPreindexOffset as Load};

    // Track the live pointer across frame setup and teardown.
    enum Expect {
        Table,
        Slot(Reg),
        Branch(Reg),
        Call(Reg, usize),
    }
    let decoder = InstDecoder::armv7_thumb();
    let mut reader = U8Reader::new(code);
    let mut end = code.len();
    let mut expect = Expect::Table;
    let mut pos = 0;
    while pos < end {
        let start = pos;
        let inst = decoder
            .decode(&mut reader)
            .map_err(|_| "invalid or truncated instruction")?;
        pos = Reader::<u32, u8>::total_offset(&mut reader) as usize;
        if pos > end || inst.condition != ConditionCode::AL {
            return Err("invalid instruction before dispatch");
        }
        if matches!(inst.opcode, Opcode::PUSH | Opcode::NOP) {
            continue;
        }
        expect = match (expect, inst.opcode, inst.operands) {
            // With frame pointers enabled LLVM can set up r7 before the
            // table load or only on the non-null path before blx.
            (Expect::Table, Opcode::ADD, [R(dst), R(src), Operand::Imm32(_), ..])
                if dst.number() == 7 && src.number() == 13 =>
            {
                Expect::Table
            }
            (call @ Expect::Call(slot_reg, _), Opcode::MOV, [R(dst), R(src), ..])
                if dst.number() == 7 && src.number() == 13 && dst != slot_reg =>
            {
                call
            }
            // A tail call may restore the frame between ldr and bx. A pop
            // into PC transfers control and a pop into the slot loses it.
            (branch @ Expect::Branch(slot_reg), Opcode::POP, [Operand::RegList(regs), ..])
                if matches!(rule, DispatchRule::LoadThenBx)
                    && regs & ((1 << 15) | (1 << slot_reg.number())) == 0 =>
            {
                branch
            }
            // Argument spills and moves before the table load in the CAN wrappers.
            (Expect::Table, Opcode::STRD | Opcode::STRB | Opcode::MOV, _) => Expect::Table,
            (Expect::Table, Opcode::LDR, [R(dest), Load(base, imm, add, false), ..])
                if base.number() == 15 && dest.number() <= 12 =>
            {
                // Thumb literal loads use Align(PC + 4, 4). Stop decoding before data.
                let pc = (address + start as u64 + 4) & !3;
                let literal = if add {
                    pc.checked_add(imm.into())
                } else {
                    pc.checked_sub(imm.into())
                };
                end = literal
                    .and_then(|a| a.checked_sub(address))
                    .and_then(|n| usize::try_from(n).ok())
                    .ok_or("invalid table literal address")?;
                let word = code
                    .get(end..)
                    .and_then(|tail| tail.first_chunk::<4>())
                    .ok_or("table literal outside function")?;
                if u32::from_le_bytes(*word) as usize != VescIfAbi::BASE_ADDR.get() {
                    return Err("incorrect VESC_IF base address");
                }
                Expect::Slot(dest)
            }
            (Expect::Slot(table), Opcode::LDR, [R(dest), Load(base, offset, true, false), ..])
                if base == table
                    && dest.number() <= 12
                    && usize::from(offset) == slot.vesc32_byte_offset() =>
            {
                if matches!(rule, DispatchRule::SlotLoadOnly) {
                    return Ok(());
                }
                Expect::Branch(dest)
            }
            (Expect::Branch(slot_reg), Opcode::BX, [R(reg), ..])
                if reg == slot_reg && matches!(rule, DispatchRule::LoadThenBx) =>
            {
                return Ok(());
            }
            (
                Expect::Branch(slot_reg),
                Opcode::CBZ,
                [R(reg), Operand::BranchThumbOffset(delta), ..],
            ) if reg == slot_reg && !matches!(rule, DispatchRule::LoadThenBx) => {
                // yaxpeax gives a halfword displacement from the following instruction.
                let target = pos
                    .checked_add_signed(delta as isize * 2)
                    .ok_or("invalid null branch")?;
                if target <= pos || target >= end {
                    return Err("null branch outside function");
                }
                if matches!(rule, DispatchRule::LoadThenCbz) {
                    return Ok(());
                }
                Expect::Call(reg, target)
            }
            (Expect::Call(slot_reg, target), Opcode::BLX, [R(reg), ..])
                if reg == slot_reg && target >= pos =>
            {
                return Ok(());
            }
            (Expect::Table, ..) => return Err("expected direct PC-relative VESC_IF load"),
            (Expect::Slot(_), ..) => return Err("expected slot load from VESC_IF"),
            (Expect::Branch(_), ..) => return Err("expected branch on the loaded pointer"),
            (Expect::Call(..), ..) => return Err("expected null check to skip the indirect call"),
        };
    }
    Err("incomplete dispatch before end of code")
}

#[cfg(test)]
mod tests {
    use vescpkg_rs_sys::VescIfSlot;

    use super::{DispatchRule, verify};

    // Real bytes from `vescpkg_rs_sys::raw::sleep_us` at 0x4b84:
    //   4b84: ldr r1, [pc, #0x4]
    //   4b86: ldr.w r2, [r1, #0xa8]
    //   4b8a: bx r2
    //   4b8c: .word 0x1000f800
    const SLEEP_US_ADDR: u64 = 0x4b84;
    const SLEEP_US: &[u8] = &[
        0x01, 0x49, 0xd1, 0xf8, 0xa8, 0x20, 0x10, 0x47, 0x00, 0xf8, 0x00, 0x10,
    ];

    // Real bytes from `vescpkg_rs_sys::raw::system_time_ticks` at 0x4098:
    //   4098: ldr r1, [pc, #0x10]
    //   409a: ldr.w r0, [r1, #0x3b8]
    //   409e: cbz r0, 0x40a8
    //   40a0: push {r7, lr}
    //   40a2: blx r0
    //   40a4: b.w ...
    //   40a8: movs r0, #0x0
    //   40aa: bx lr
    //   40ac: .word 0x1000f800
    const SYSTEM_TIME_TICKS_ADDR: u64 = 0x4098;
    const SYSTEM_TIME_TICKS: &[u8] = &[
        0x04, 0x49, 0xd1, 0xf8, 0xb8, 0x03, 0x18, 0xb1, 0x80, 0xb5, 0x80, 0x47, 0x07, 0xf0, 0xe3,
        0xb8, 0x00, 0x20, 0x70, 0x47, 0x00, 0xf8, 0x00, 0x10,
    ];

    // Real bytes from `vescpkg_rs_sys::raw::can_get_status_msg_id` at 0x42e8.
    const CAN_GET_STATUS_ADDR: u64 = 0x42e8;
    const CAN_GET_STATUS: &[u8] = &[
        0xb0, 0xb5, 0x04, 0x46, 0x06, 0x48, 0xd0, 0xf8, 0x30, 0x21, 0x2a, 0xb1, 0x08, 0x46, 0x90,
        0x47, 0x10, 0xb1, 0x06, 0xf0, 0xbe, 0xff, 0x00, 0xe0, 0x00, 0x20, 0x20, 0x60, 0xb0, 0xbd,
        0x00, 0xbf, 0x00, 0xf8, 0x00, 0x10,
    ];

    fn sleep(code: &[u8]) -> Result<(), &'static str> {
        verify(
            code,
            SLEEP_US_ADDR,
            VescIfSlot::new("sleep_us", 0xa8),
            DispatchRule::LoadThenBx,
        )
    }

    #[test]
    fn tail_call_can_restore_a_frame_without_clobbering_the_slot() {
        // Linux sleep_us: push {r7, lr}; mov r7, sp; ldr; ldr.w r2, [r1, #0xa8];
        // pop.w {r7, lr}; bx r2; .word 0x1000f800
        let framed = [
            0x80, 0xb5, 0x6f, 0x46, 0x02, 0x49, 0xd1, 0xf8, 0xa8, 0x20, 0xbd, 0xe8, 0x80, 0x40,
            0x10, 0x47, 0x00, 0xf8, 0x00, 0x10,
        ];
        sleep(&framed).unwrap();
        for (byte, value) in [
            (12, 0x04), // pop.w {r2, lr} overwrites the slot
            (13, 0x80), // pop.w {r7, pc} returns before bx
            (14, 0x08), // bx r1 instead of r2
        ] {
            let mut bad = framed;
            bad[byte] = value;
            assert!(sleep(&bad).is_err(), "accepted mutation at {byte}");
        }
    }

    #[test]
    fn required_slot_uses_the_loaded_pointer() {
        sleep(SLEEP_US).unwrap();
        let mut r1 = SLEEP_US.to_vec();
        r1[5] = 0x10;
        r1[6] = 0x08;
        sleep(&r1).unwrap();
        for (byte, value) in [
            (0, 9),    // literal outside the symbol
            (8, 1),    // wrong table
            (2, 0xd0), // wrong base register
            (4, 0xa4), // wrong slot
            (6, 0x08), // bx r1 after loading r2
        ] {
            let mut bad = SLEEP_US.to_vec();
            bad[byte] = value;
            assert!(sleep(&bad).is_err(), "accepted mutation at {byte}");
        }
        for len in 0..SLEEP_US.len() {
            assert!(sleep(&SLEEP_US[..len]).is_err());
        }
        for op in [[0x02, 0x46], [0x00, 0xbf], [0x00, 0xb1]] {
            let mut bad = SLEEP_US.to_vec();
            bad[6..8].copy_from_slice(&op); // clobber, nop into literal pool, or cbz
            assert!(sleep(&bad).is_err());
        }
        let mut helper = vec![0x00, 0xf0, 0x00, 0xf8]; // bl before direct load
        helper.extend(SLEEP_US);
        assert!(sleep(&helper).is_err());
    }

    #[test]
    fn frame_setup_preserves_the_checked_pointer() {
        // system_time_ticks with mov r7, sp between the null check and blx.
        let mut ticks = [
            0x05, 0x49, 0xd1, 0xf8, 0xb8, 0x03, 0x20, 0xb1, 0x80, 0xb5, 0x6f, 0x46, 0x80, 0x47,
            0x08, 0xf0, 0xa8, 0xbf, 0x00, 0x20, 0x70, 0x47, 0x00, 0xbf, 0x00, 0xf8, 0x00, 0x10,
        ];
        let check = |code: &[u8]| {
            verify(
                code,
                0x53c0,
                vescpkg_rs_sys::VescIfAbi::SYSTEM_TIME_TICKS,
                DispatchRule::LoadCbzThenBlx,
            )
        };
        check(&ticks).unwrap();
        // Load, check and call r7 instead. The frame setup clobbers it.
        ticks[5] = 0x73;
        ticks[6] = 0x27;
        ticks[12] = 0xb8;
        assert!(check(&ticks).is_err());
        ticks[10..12].copy_from_slice(&[0x00, 0xbf]); // nop
        check(&ticks).unwrap();
    }

    #[test]
    fn optional_slots_check_the_loaded_pointer_before_calling() {
        let ticks = |code: &[u8]| {
            verify(
                code,
                SYSTEM_TIME_TICKS_ADDR,
                VescIfSlot::new("system_time_ticks", 0x3b8),
                DispatchRule::LoadCbzThenBlx,
            )
        };
        ticks(SYSTEM_TIME_TICKS).unwrap();
        for (byte, value) in [(6, 0x19), (6, 0), (10, 0x90)] {
            let mut bad = SYSTEM_TIME_TICKS.to_vec();
            bad[byte] = value;
            assert!(ticks(&bad).is_err());
        }
        let mut bad = SYSTEM_TIME_TICKS.to_vec();
        bad[8..10].copy_from_slice(&[0x10, 0x46]); // mov r0, r2
        assert!(ticks(&bad).is_err());

        let status = |code: &[u8]| {
            verify(
                code,
                CAN_GET_STATUS_ADDR,
                VescIfSlot::new("can_get_status_msg_id", 0x130),
                DispatchRule::LoadThenCbz,
            )
        };
        status(CAN_GET_STATUS).unwrap();
        let mut bad = CAN_GET_STATUS.to_vec();
        bad[10] = 0x28;
        assert!(status(&bad).is_err());
    }
}
