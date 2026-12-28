use super::{Role, verify_binary};
use crate::hk32::{
    APP_FLASH_BASE, FLASH_BASE, FLASH_CR, FLASH_OPTKEYR, GPIO_AFRL, GPIO_BSRR, GPIOA_BASE,
    GPIOC_BASE, GPIOD_BASE, OPT_BYTES_BASE as OPT_BYTES_START, OPT_KEY1, OPT_KEY2, SLOT_A_BASE,
    SLOT_B_BASE, SRAM_END, SYSTICK_BASE, USART1_TDR,
};
use crate::image::{APP_MARKER, CODE_OFFSET};
use lcm_protocol::recovery::VECTORS_LEN;

fn make_image(base: u32, code: &[u8], pool: &[u32]) -> Vec<u8> {
    let mut out = vec![0u8; CODE_OFFSET + code.len()];
    out[..4].copy_from_slice(&SRAM_END.to_le_bytes());
    let entry = base + u32::try_from(CODE_OFFSET).unwrap() + 1;
    for vector in out[4..VECTORS_LEN].as_chunks_mut::<4>().0 {
        vector.copy_from_slice(&entry.to_le_bytes());
    }
    out[VECTORS_LEN..CODE_OFFSET].copy_from_slice(APP_MARKER);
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
    let imm8 = u16::try_from((target - aligned_pc4) / 4).unwrap();
    assert!(imm8 <= 0xff);
    push16(buf, 0x4800 | (rt << 8) | imm8);
}

#[test]
fn app_allows_safe_loop_and_gpioa_bsrr_brr_usart_systick() {
    let mut code = Vec::new();
    let len = 18;
    ldr_lit(&mut code, 0, 0, len); // GPIOA_BSRR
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
        &[GPIOA_BASE + GPIO_BSRR, USART1_TDR, SYSTICK_BASE],
    );
    verify_binary(Role::App, APP_FLASH_BASE, &img).unwrap();
}

#[test]
fn app_rejects_gpioa_moder_via_literal_pool_and_shift() {
    // Via literal pool
    let mut code = Vec::new();
    ldr_lit(&mut code, 0, 0, 8);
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
    ldr_lit(&mut code, 0, 0, len);
    push16(&mut code, 0x2142);
    push16(&mut code, 0x6001);
    // GPIOA_MODER RMW touching only PA1/PA2 (bits 2..5)
    ldr_lit(&mut code, 2, 1, len);
    push16(&mut code, 0x6813); // ldr r3, [r2, #0]
    push16(&mut code, 0x2414); // movs r4, #0x14
    push16(&mut code, 0x4323); // orrs r3, r4
    push16(&mut code, 0x2428); // movs r4, #0x28
    push16(&mut code, 0x43a3); // bics r3, r4
    push16(&mut code, 0x6013); // str r3, [r2, #0]
    // Read-only HSI trim at 0x1fff_f820 is allowed in Loader.
    ldr_lit(&mut code, 5, 2, len);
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
    let candidates = [
        "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.101.0/thumbv6m-none-eabi/release",
        "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.100.1/thumbv6m-none-eabi/release",
    ];
    let Some(dir) = candidates
        .into_iter()
        .map(std::path::Path::new)
        .find(|p| p.exists())
    else {
        return;
    };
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
