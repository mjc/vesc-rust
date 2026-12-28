use super::*;
use crate::chip::{
    CHARGER_ENABLE_PIN, FLASH_BASE, GPIO_AFRL, GPIO_BRR, GPIO_MODER, GPIOA_BASE, GPIOB_BASE,
    GPIOC_BASE, GPIOD_BASE, INITIAL_MSP, SLOT_A_BASE, SLOT_B_BASE,
};
use crate::firmware::dual_slot::{APP_MARKER, CODE_OFFSET, LOADER_MARKER};

fn build_thumb_image(base: u32, marker: Option<&[u8; 8]>, insns: &[u16], pool: &[u32]) -> Vec<u8> {
    let code_off = if marker.is_some() { CODE_OFFSET } else { 16 };
    let mut out = vec![0u8; code_off];
    out[..4].copy_from_slice(&INITIAL_MSP.to_le_bytes());
    let entry = base + u32::try_from(code_off).unwrap() + 1;
    let vec_count = if marker.is_some() {
        MAX_VECTOR_SLOTS
    } else {
        4
    };
    for i in 1..vec_count {
        out[i * 4..i * 4 + 4].copy_from_slice(&entry.to_le_bytes());
    }
    if let Some(m) = marker {
        out[VECTORS_LEN..VECTORS_LEN + 8].copy_from_slice(m);
    }
    for &hw in insns {
        out.extend_from_slice(&hw.to_le_bytes());
    }
    while !out.len().is_multiple_of(4) {
        out.extend_from_slice(&0x46c0u16.to_le_bytes());
    }
    for &w in pool {
        out.extend_from_slice(&w.to_le_bytes());
    }
    out
}

/// Small Thumb-1 assembler helpers for readable startup fixtures.
const fn ldr_lit(rt: u16, imm_words: u16) -> u16 {
    0x4800 | ((rt & 7) << 8) | (imm_words & 0xff)
}
const fn ldr_imm(rt: u16, rn: u16, byte_off: u32) -> u16 {
    0x6800 | ((((byte_off / 4) & 0x1f) as u16) << 6) | ((rn & 7) << 3) | (rt & 7)
}
const fn str_imm(rt: u16, rn: u16, byte_off: u32) -> u16 {
    0x6000 | ((((byte_off / 4) & 0x1f) as u16) << 6) | ((rn & 7) << 3) | (rt & 7)
}
const fn movs_imm(rd: u16, imm8: u16) -> u16 {
    0x2000 | ((rd & 7) << 8) | (imm8 & 0xff)
}
const fn orrs(rd: u16, rm: u16) -> u16 {
    0x4300 | ((rm & 7) << 3) | (rd & 7)
}
const fn bics(rd: u16, rm: u16) -> u16 {
    0x4380 | ((rm & 7) << 3) | (rd & 7)
}

fn patch_literal_refs(
    code: &mut [u16],
    code_off: usize,
    pool_off: usize,
    refs: &[(usize, u16, usize)],
) {
    for &(idx, rt, pool_idx) in refs {
        let pc = FLASH_BASE + u32::try_from(code_off + idx * 2).unwrap();
        let target = FLASH_BASE + u32::try_from(pool_off + pool_idx * 4).unwrap();
        let imm_words = u16::try_from((target - ((pc + 4) & !3)) / 4).unwrap();
        code[idx] = ldr_lit(rt, imm_words);
    }
}

/// Build a realistic GCC-style HK32F030MF4P6 standalone startup binary:
/// RCC clocks, GPIOA/C/D init (preserving PA13/PA14 and PD5 SWDIO), USART1,
/// and `SysTick` setup, plus an optional trailing fault instruction sequence.
fn build_gcc_startup_fixture(extra_insns: &[u16], extra_pool: &[u32]) -> Vec<u8> {
    const USART1_BASE: u32 = 0x4001_3800;
    const SYSTICK_BASE: u32 = 0xe000_e010;
    const CODE_OFF: usize = 16;

    let mut code = vec![
        // RCC_AHBENR (offset 0x14): enable GPIOA/B/C/D clocks
        0u16, // ldr r0, =RCC_BASE
        ldr_imm(1, 0, 0x14),
        0, // ldr r2, =0x001e_0000
        orrs(1, 2),
        str_imm(1, 0, 0x14),
        // RCC_APB2ENR (offset 0x18): enable USART1 clock
        ldr_imm(1, 0, 0x18),
        0, // ldr r2, =0x0000_4000
        orrs(1, 2),
        str_imm(1, 0, 0x18),
        // GPIOA: safe RMW on MODER for PA2/PA3 (leaves PA13/PA14 SWD untouched)
        0, // ldr r0, =GPIOA_BASE
        ldr_imm(1, 0, GPIO_MODER),
        movs_imm(2, 0xf0),
        bics(1, 2),
        movs_imm(2, 0xa0),
        orrs(1, 2),
        str_imm(1, 0, GPIO_MODER),
        // GPIOC: output mode on PC5 (charging) and clear via BRR
        0, // ldr r0, =GPIOC_BASE
        movs_imm(1, 0x04),
        0x0209, // lsls r1, r1, #8 (0x0400 -> PC5 output)
        str_imm(1, 0, GPIO_MODER),
        movs_imm(1, u16::try_from(CHARGER_ENABLE_PIN.bit()).unwrap()),
        str_imm(1, 0, GPIO_BRR),
        // GPIOD: safe RMW on MODER for PD1/PD6 (preserves PD5 SWDIO)
        0, // ldr r0, =GPIOD_BASE
        ldr_imm(1, 0, GPIO_MODER),
        0, // ldr r2, =0x0000_300c
        bics(1, 2),
        str_imm(1, 0, GPIO_MODER),
        // USART1: BRR (0x0c) and CR1 (0x00)
        0, // ldr r0, =USART1_BASE
        movs_imm(1, 0x68),
        str_imm(1, 0, 0x0c),
        movs_imm(1, 0x0d), // UE | TE | RE
        str_imm(1, 0, 0x00),
        // SysTick: LOAD (0x04), VAL (0x08), CTRL (0x00)
        0, // ldr r0, =SYSTICK_BASE
        0, // ldr r1, =47_999
        str_imm(1, 0, 0x04),
        movs_imm(1, 0),
        str_imm(1, 0, 0x08),
        movs_imm(1, 0x07), // ENABLE | TICKINT | CLKSOURCE
        str_imm(1, 0, 0x00),
    ];

    let mut pool = vec![
        RCC_BASE,
        0x001e_0000,
        0x0000_4000,
        GPIOA_BASE,
        GPIOC_BASE,
        GPIOD_BASE,
        0x0000_300c,
        USART1_BASE,
        SYSTICK_BASE,
        47_999,
    ];
    let mut pool_refs: Vec<(usize, u16, usize)> = vec![
        (0, 0, 0),
        (2, 2, 1),
        (6, 2, 2),
        (9, 0, 3),
        (16, 0, 4),
        (22, 0, 5),
        (24, 2, 6),
        (27, 0, 7),
        (32, 0, 8),
        (33, 1, 9),
    ];

    let extra_start = code.len();
    code.extend_from_slice(extra_insns);
    code.push(0xe7fe); // b .
    if !code.len().is_multiple_of(2) {
        code.push(0x46c0); // nop padding to 4-byte align literal pool
    }
    let pool_off = CODE_OFF + code.len() * 2;
    let extra_pool_base = pool.len();
    pool.extend_from_slice(extra_pool);

    for (rel, &hw) in code[extra_start..].iter().enumerate() {
        if hw & 0xf8ff == 0x48ff {
            pool_refs.push((extra_start + rel, (hw >> 8) & 7, extra_pool_base));
        } else if hw & 0xf8ff == 0x48fe {
            pool_refs.push((extra_start + rel, (hw >> 8) & 7, extra_pool_base + 1));
        }
    }
    patch_literal_refs(&mut code, CODE_OFF, pool_off, &pool_refs);

    build_thumb_image(FLASH_BASE, None, &code, &pool)
}

#[test]
fn app_allows_gpioa_bsrr_brr_and_usart_tx() {
    // movs r0, #0x48; lsls r0, r0, #24; movs r1, #2; str r1, [r0, #0x18]; str r1, [r0, #0x28]; b .
    let img = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x2048, 0x0600, 0x2102, 0x6181, 0x6281, 0xe7fe],
        &[],
    );
    verify_binary(Policy::App, SLOT_A_BASE, &img).unwrap();
}

#[test]
fn app_rejects_gpioa_moder_via_literal_and_shift() {
    // Shift: movs r0, #0x48; lsls r0, #24; movs r1, #0x14; str r1, [r0, #0]; b .
    let shift = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x2048, 0x0600, 0x2114, 0x6001, 0xe7fe],
        &[],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &shift),
        Err(AuditError::ForbiddenAppGpioConfigWrite {
            addr: GPIOA_BASE,
            ..
        })
    ));

    // Literal pool: ldr r0, [pc, #4]; movs r1, #0x14; str r1, [r0, #0]; b .
    let lit = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x2114, 0x6001, 0xe7fe],
        &[GPIOA_BASE],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &lit),
        Err(AuditError::ForbiddenAppGpioConfigWrite {
            addr: GPIOA_BASE,
            ..
        })
    ));
}

#[test]
fn app_rejects_gpioc_bsrr_gpiod_afrl_and_flash_ctrl() {
    // GPIOC_BSRR setting PC5 (0x20, charge MOSFET) must still be rejected:
    // ldr r0, [pc, #4]; movs r1, #0x20; str r1, [r0, #0x18]; b .
    let pc5 = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x2120, 0x6181, 0xe7fe],
        &[GPIOC_BASE],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &pc5),
        Err(AuditError::ForbiddenAppGpiocBsrrWrite { .. })
    ));

    // GPIOC_BSRR setting PC6/PC7 (0xc0, front/rear lights) is allowed:
    let lights = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x21c0, 0x6181, 0xe7fe],
        &[GPIOC_BASE],
    );
    verify_binary(Policy::App, SLOT_A_BASE, &lights).unwrap();

    // GPIOD_AFRL: ldr r0, [pc, #4]; movs r1, #1; str r1, [r0, #0x20]; b .
    let afrl = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x2101, 0x6201, 0xe7fe],
        &[GPIOD_BASE],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &afrl),
        Err(AuditError::ForbiddenAppGpioConfigWrite { .. })
    ));

    // FLASH_CTRL constant in app
    let flash = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x2101, 0x6001, 0xe7fe],
        &[FLASH_CTRL_BASE],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &flash),
        Err(AuditError::ForbiddenAppPeripheralConstant {
            peripheral: AppPeripheral::FlashCtrl,
            value: FLASH_CTRL_BASE,
            ..
        })
    ));
}

#[test]
fn standalone_rejects_option_bytes_keys_optkeyr_and_flash_cr_option_bits() {
    // Raw C-style binary referencing STM32F4 Option Byte unlock key via literal pool.
    let key_img = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[STM32F4_OPT_KEY1]);
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &key_img),
        Err(AuditError::ForbiddenOptUnlockKeyConstant {
            value: STM32F4_OPT_KEY1,
            ..
        })
    ));
    // HK32 OPT_KEY1 (= FLASH_KEY1) is rejected in App images.
    let hk_key_img = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4800, 0xe7fe],
        &[OPT_KEY1],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &hk_key_img),
        Err(AuditError::ForbiddenOptUnlockKeyConstant {
            value: OPT_KEY1,
            ..
        })
    ));

    // FLASH_OPTKEYR literal
    let optkeyr = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[FLASH_OPTKEYR]);
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &optkeyr),
        Err(AuditError::ForbiddenOptKeyRegConstant {
            value: FLASH_OPTKEYR,
            ..
        })
    ));

    // Option Bytes address literal
    let optaddr = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[OPT_BYTES_BASE]);
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &optaddr),
        Err(AuditError::ForbiddenOptionBytesConstant {
            value: OPT_BYTES_BASE,
            ..
        })
    ));

    // Computed Option Bytes write without literal:
    // ldr r0, [pc, #8] (0x1fff_f7f0); adds r0, #0x10; movs r1, #0xcc; strh r1, [r0, #0]; b .
    let computed = build_thumb_image(
        FLASH_BASE,
        None,
        &[0x4802, 0x3010, 0x21cc, 0x8001, 0xe7fe, 0x46c0],
        &[OPT_BYTES_BASE - 0x10],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &computed),
        Err(AuditError::ForbiddenOptionBytesWrite {
            addr: OPT_BYTES_BASE,
            ..
        })
    ));

    // FLASH_CR write with OPTPG (0x10):
    // ldr r0, [pc, #4]; movs r1, #0x10; str r1, [r0, #0x10]; b .
    let flash_cr = build_thumb_image(
        FLASH_BASE,
        None,
        &[0x4801, 0x2110, 0x6101, 0xe7fe],
        &[FLASH_CTRL_BASE],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &flash_cr),
        Err(AuditError::ForbiddenFlashCrOptionBits {
            bits: FlashCrOptionBits::OPTPG,
            ..
        })
    ));
}

#[test]
fn standalone_allows_normal_gpio_and_rejects_swd_pin_reconfiguration() {
    // Safe GPIOD RMW for PD1/PD6 (preserves PD5 SWDIO):
    // ldr r0, [pc, #8]; ldr r1, [r0, #0]; ldr r2, [pc, #8]; bics r1, r2; str r1, [r0, #0]; b .
    let safe_pd1 = build_thumb_image(
        FLASH_BASE,
        None,
        &[0x4802, 0x6801, 0x4a02, 0x4391, 0x6001, 0xe7fe],
        &[GPIOD_BASE, 0x0000_300c],
    );
    verify_binary(Policy::Standalone, FLASH_BASE, &safe_pd1).unwrap();

    // Unsafe GPIOD RMW clearing PD5 (SWDIO, bits 11:10 = 0x0c00):
    let bad_pd5 = build_thumb_image(
        FLASH_BASE,
        None,
        &[0x4802, 0x6801, 0x4a02, 0x4391, 0x6001, 0xe7fe],
        &[GPIOD_BASE, 0x0000_0c00],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &bad_pd5),
        Err(AuditError::ForbiddenSwdReadModifyWrite {
            pin_name: "PD5 (SWDIO)",
            register: GpioRegister::Moder,
            ..
        })
    ));

    // Unsafe GPIOB direct MODER overwrite clearing PB5 (SWCLK):
    let bad_swclk = build_thumb_image(
        FLASH_BASE,
        None,
        &[0x4801, 0x2100, 0x6001, 0xe7fe],
        &[GPIOB_BASE],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &bad_swclk),
        Err(AuditError::ForbiddenSwdWrite {
            pin_name: "PB5 (SWCLK)",
            register: GpioRegister::Moder,
            value: 0,
            ..
        })
    ));

    // Safe HSI trim read constant 0x1FFF_F820 is allowed in standalone
    let hsi_trim = build_thumb_image(
        FLASH_BASE,
        Some(LOADER_MARKER),
        &[0x4801, 0x6801, 0xe7fe, 0x46c0],
        &[0x1fff_f820],
    );
    verify_binary(Policy::Standalone, FLASH_BASE, &hsi_trim).unwrap();
}

#[test]
fn standalone_gcc_startup_fixture_passes_and_rejects_swd_or_option_bytes() {
    let ok = build_gcc_startup_fixture(&[], &[]);
    verify_binary(Policy::Standalone, FLASH_BASE, &ok)
        .expect("normal RCC + GPIOA/C/D + USART1 + SysTick startup must pass");

    // Touching PB5 (SWCLK) via GPIOB_MODER RMW must fail.
    let swclk_violation = build_gcc_startup_fixture(
        &[
            0x48ff, // ldr r0, =GPIOB_BASE
            ldr_imm(1, 0, GPIO_MODER),
            0x4afe, // ldr r2, =HK32_SWD_MOD_MASK
            bics(1, 2),
            str_imm(1, 0, GPIO_MODER),
        ],
        &[GPIOB_BASE, HK32_SWD_MOD_MASK],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &swclk_violation),
        Err(AuditError::ForbiddenSwdReadModifyWrite {
            pin_name: "PB5 (SWCLK)",
            register: GpioRegister::Moder,
            ..
        })
    ));

    // Touching PD5 (SWDIO) via GPIOD_AFRL remap must fail.
    let swdio_violation = build_gcc_startup_fixture(
        &[
            0x48ff, // ldr r0, =GPIOD_BASE
            0x49fe, // ldr r1, =HK32_SWD_AFRL_MASK
            str_imm(1, 0, GPIO_AFRL),
        ],
        &[GPIOD_BASE, HK32_SWD_AFRL_MASK],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &swdio_violation),
        Err(AuditError::ForbiddenSwdWrite {
            pin_name: "PD5 (SWDIO)",
            register: GpioRegister::AfrL,
            ..
        })
    ));

    // Setting FLASH_CR.OPTWRE (bit 9) must fail.
    let bad_optwre = build_gcc_startup_fixture(
        &[
            0x48ff, // ldr r0, =FLASH_CTRL_BASE
            ldr_imm(1, 0, 0x10),
            0x4afe, // ldr r2, =1 << 9 (OPTWRE)
            orrs(1, 2),
            str_imm(1, 0, 0x10),
        ],
        &[FLASH_CTRL_BASE, FlashCrOptionBits::OPTWRE.bits()],
    );
    assert!(matches!(
        verify_binary(Policy::Standalone, FLASH_BASE, &bad_optwre),
        Err(AuditError::ForbiddenFlashCrOptionBits {
            bits: FlashCrOptionBits::OPTWRE,
            ..
        })
    ));
}

#[test]
fn app_allows_iwdg_reload_only() {
    // Allowed: ldr r0, =IWDG_KR; ldr r1, =0xAAAA; str r1, [r0, #0]; b .
    let ok = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x4902, 0x6001, 0xe7fe],
        &[IWDG_KR, IWDG_KEY_RELOAD],
    );
    verify_binary(Policy::App, SLOT_A_BASE, &ok).unwrap();

    // Rejected: unlocking IWDG (0x5555) from an app.
    let unlock = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x4902, 0x6001, 0xe7fe],
        &[IWDG_KR, 0x5555],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &unlock),
        Err(AuditError::ForbiddenAppIwdgWrite { addr: IWDG_KR, .. })
    ));

    // Rejected: writing IWDG_PR (+0x04) from an app.
    let pr = build_thumb_image(
        SLOT_A_BASE,
        Some(APP_MARKER),
        &[0x4801, 0x2106, 0x6041, 0xe7fe],
        &[IWDG_KR],
    );
    assert!(matches!(
        verify_binary(Policy::App, SLOT_A_BASE, &pr),
        Err(AuditError::ForbiddenAppIwdgWrite { .. })
    ));
}

#[test]
fn iomux_and_opt_keys_enforced_across_policies() {
    // IOMUX constants and stores are forbidden in BOTH Standalone and App policies.
    let iomux_const = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[IOMUX_BASE]);
    for policy in [Policy::Standalone, Policy::App] {
        assert_eq!(
            verify_binary(policy, FLASH_BASE, &iomux_const),
            Err(AuditError::ForbiddenAppPeripheralConstant {
                peripheral: AppPeripheral::Iomux,
                addr: FLASH_BASE + 20,
                value: IOMUX_BASE,
            })
        );
    }

    let iomux_store = build_thumb_image(
        FLASH_BASE,
        None,
        &[0x4802, 0x3010, 0x2101, 0x6001, 0xe7fe, 0x46c0],
        &[IOMUX_BASE - 0x10],
    );
    for policy in [Policy::Standalone, Policy::App] {
        assert!(matches!(
            verify_binary(policy, FLASH_BASE, &iomux_store),
            Err(AuditError::ForbiddenAppPeripheralWrite {
                peripheral: AppPeripheral::Iomux,
                addr: IOMUX_BASE,
                ..
            })
        ));
    }

    assert_eq!(AppPeripheral::Syscfg.to_string(), "SYSCFG");
    assert_eq!(AppPeripheral::Iomux.to_string(), "IOMUX");

    // HK32 main-flash / option-byte keys are allowed in Standalone (for main
    // flash writes in lcm-loader) but forbidden in App.
    for key in [OPT_KEY1, OPT_KEY2] {
        let img = build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[key]);
        verify_binary(Policy::Standalone, FLASH_BASE, &img)
            .expect("standalone loader must be allowed to hold HK32 flash unlock keys");
        assert!(matches!(
            verify_binary(Policy::App, SLOT_A_BASE, &build_thumb_image(SLOT_A_BASE, Some(APP_MARKER), &[0x4800, 0xe7fe], &[key])),
            Err(AuditError::ForbiddenOptUnlockKeyConstant { value, .. }) if value == key
        ));
    }

    // STM32F4 option-byte keys are forbidden in both policies.
    for key in [STM32F4_OPT_KEY1, STM32F4_OPT_KEY2] {
        assert!(matches!(
            verify_binary(Policy::Standalone, FLASH_BASE, &build_thumb_image(FLASH_BASE, None, &[0x4800, 0xe7fe], &[key])),
            Err(AuditError::ForbiddenOptUnlockKeyConstant { value, .. }) if value == key
        ));
        assert!(matches!(
            verify_binary(Policy::App, SLOT_A_BASE, &build_thumb_image(SLOT_A_BASE, Some(APP_MARKER), &[0x4800, 0xe7fe], &[key])),
            Err(AuditError::ForbiddenOptUnlockKeyConstant { value, .. }) if value == key
        ));
    }
}

#[test]
fn verifies_real_built_firmware_binaries_if_present() {
    let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir.parent().and_then(|p| p.parent()).unwrap();
    let candidates = [
        root.join("target/devenv-rust-1.101.0/thumbv6m-none-eabi/release"),
        root.join("target/devenv-rust-1.100.1/thumbv6m-none-eabi/release"),
        std::path::PathBuf::from(
            "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.101.0/thumbv6m-none-eabi/release",
        ),
        std::path::PathBuf::from(
            "/Users/mjc/.t3/worktrees/vesc-rust-poc/t3-95a23e88-0b4d3ef7590c4fc5/target/devenv-rust-1.100.1/thumbv6m-none-eabi/release",
        ),
    ];
    for dir in candidates {
        let loader_p = dir.join("lcm-loader.bin");
        let a_p = dir.join("lcm-a.bin");
        let b_p = dir.join("lcm-b.bin");
        if loader_p.exists() && a_p.exists() && b_p.exists() {
            let loader = std::fs::read(&loader_p).unwrap();
            let a = std::fs::read(&a_p).unwrap();
            let b = std::fs::read(&b_p).unwrap();
            verify_binary(Policy::Standalone, FLASH_BASE, &loader)
                .expect("real lcm-loader.bin must pass Standalone audit");
            verify_binary(Policy::App, SLOT_A_BASE, &a)
                .expect("real lcm-a.bin must pass App audit");
            verify_binary(Policy::App, SLOT_B_BASE, &b)
                .expect("real lcm-b.bin must pass App audit");
        }
    }
}
