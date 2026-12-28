//! Cortex-M0 hardware emulation tests for the linked LCM loader and app binaries.
//!
//! Runs the real `thumbv6m-none-eabi` binaries (`lcm-loader.bin`, `lcm-a.bin`,
//! `lcm-b.bin`) on Unicorn's ARM Cortex-M0 CPU model with simulated HK32F030M
//! flash, SysTick, UART, GPIO (`GPIOx_LCKR`), and `IWDG`/`RCC_CSR` peripherals.
#![cfg(not(target_os = "none"))]
#![forbid(unsafe_code)]

use std::{
    collections::{HashMap, HashSet, VecDeque},
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

use hk32f030m::{
    FLASH_BASE, FLASH_CTRL_BASE, FLASH_SIZE, GPIO_BASE, GPIO_BRR, GPIO_BSRR, GPIO_IDR, GPIO_LCKR,
    GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE, INITIAL_MSP, IWDG_BASE, IWDG_KEY_RELOAD,
    IWDG_KEY_START, LOADER_PROTECTED, RCC_BASE, SRAM_BASE, USART1_BASE,
    regs::{flash, rcc, usart1},
};
use lcm_protocol::recovery::{
    CONFIRM_LEN, DONE_PAGE_INDEX, FRAME_PREFIX, KEY_OFFSET, Key, LOADER_SIZE, REQUEST_LEN,
    SLOT_SIZE, SendStep, Sender, Slots, package_slot,
};
use unicorn_engine::{
    RegisterARM, Unicorn,
    unicorn_const::{Arch, ArmCpuModel, HookType, Mode, Prot},
};
use vesc_protocol::{SHORT_FRAME_OVERHEAD, seal_short_frame};

const ROM: u64 = FLASH_BASE as u64;
const RAM: u64 = SRAM_BASE as u64;
const IWDG: u64 = IWDG_BASE as u64;
const RCC_CR: u64 = (RCC_BASE + rcc::CR) as u64;
const RCC_CSR: u64 = (RCC_BASE + rcc::CSR) as u64;
const FLASH: u64 = FLASH_CTRL_BASE as u64;
const UART: u64 = USART1_BASE as u64;
const GPIO: u64 = GPIO_BASE as u64;
const TICK: u64 = 0xe000_e010;

const TEST_KEY: Key = [0x42; 32];

fn vesc_packet(payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; payload.len() + SHORT_FRAME_OVERHEAD];
    out[2..2 + payload.len()].copy_from_slice(payload);
    assert!(seal_short_frame(&mut out));
    out
}

fn load_or_build_binaries() -> (Vec<u8>, Vec<u8>, Vec<u8>) {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .expect("workspace root");

    let primary_dir = env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .map(|p| {
            if p.is_absolute() {
                p
            } else {
                workspace_root.join(p)
            }
        })
        .unwrap_or_else(|| workspace_root.join("target"))
        .join("thumbv6m-none-eabi/release");

    if let Some(bins) = try_read_bins(&primary_dir) {
        return bins;
    }

    // Build into an isolated cache directory so parallel `cargo test` runs never
    // contend on the main Cargo target directory lock.
    let cache_target = workspace_root.join("target/lcm-emu-cache");
    let status = Command::new("cargo")
        .current_dir(workspace_root)
        .args([
            "build",
            "--locked",
            "-p",
            "lcm-fw",
            "--target",
            "thumbv6m-none-eabi",
            "--release",
            "--no-default-features",
            "--features",
            "pintv",
            "--bin",
            "lcm-loader",
            "--bin",
            "lcm-a",
            "--bin",
            "lcm-b",
            "--target-dir",
        ])
        .arg(&cache_target)
        .status()
        .expect("run cargo build for lcm-fw");
    assert!(status.success(), "cargo build lcm-fw failed");

    let release_dir = cache_target.join("thumbv6m-none-eabi/release");
    for name in ["lcm-loader", "lcm-a", "lcm-b"] {
        let elf = release_dir.join(name);
        let bin = release_dir.join(format!("{name}.bin"));
        let status = Command::new("rust-objcopy")
            .args(["-O", "binary"])
            .arg(&elf)
            .arg(&bin)
            .status()
            .expect("run rust-objcopy");
        assert!(status.success(), "rust-objcopy failed for {name}");
    }

    try_read_bins(&release_dir).expect("built lcm binaries should exist")
}

fn try_read_bins(dir: &Path) -> Option<(Vec<u8>, Vec<u8>, Vec<u8>)> {
    let loader = fs::read(dir.join("lcm-loader.bin")).ok()?;
    let a = fs::read(dir.join("lcm-a.bin")).ok()?;
    let b = fs::read(dir.join("lcm-b.bin")).ok()?;
    Some((loader, a, b))
}

fn build_factory_image(loader: &[u8], version: u32, app_a: &[u8]) -> [u8; FLASH_SIZE] {
    let slot_a = package_slot(&TEST_KEY, 0, version, app_a).expect("package slot 0");
    let mut flash = [0xffu8; FLASH_SIZE];
    flash[..loader.len()].copy_from_slice(loader);
    flash[KEY_OFFSET..LOADER_SIZE].copy_from_slice(&TEST_KEY);
    flash[LOADER_SIZE..LOADER_SIZE + SLOT_SIZE].copy_from_slice(&slot_a);
    flash
}

struct RunConfig<'a> {
    expected_slot: u8,
    update_images: Option<&'a Slots>,
    cut_at_halfword: Option<usize>,
    protected: bool,
    iwdg_reset: bool,
    hold_ms: Option<u32>,
    expect_iwdg: bool,
}

struct EmuState {
    expected_slot: u8,
    cut_at_halfword: Option<usize>,
    held_ticks: u32,
    ticks: u32,
    polls: usize,
    writes: usize,
    confirms: usize,
    min_sp: u64,
    app_min_sp: u64,
    iwdg_enabled: bool,
    iwdg_pets: usize,
    csr_cleared: bool,
    on: bool,
    off: bool,
    leds: Vec<u64>,
    tx: Vec<u8>,
    rx: VecDeque<u8>,
    lckr: HashMap<u64, Vec<u32>>,
    lckr_read: HashSet<u64>,
    update_slots: Option<Slots>,
    sender: Sender,
    sender_confirmed: bool,
}

fn put_u32(uc: &mut Unicorn<'_, EmuState>, addr: u64, value: u32) {
    uc.mem_write(addr, &value.to_le_bytes())
        .expect("write simulated register");
}

fn read_u32(uc: &Unicorn<'_, EmuState>, addr: u64) -> u32 {
    let mut buf = [0u8; 4];
    uc.mem_read(addr, &mut buf)
        .expect("read simulated register");
    u32::from_le_bytes(buf)
}

fn run_emulation(flash_in: &[u8; FLASH_SIZE], cfg: RunConfig<'_>) -> [u8; FLASH_SIZE] {
    let sp = u32::from_le_bytes(flash_in[0..4].try_into().unwrap());
    let pc = u32::from_le_bytes(flash_in[4..8].try_into().unwrap());
    assert_eq!(sp, INITIAL_MSP);

    let held_ticks = cfg
        .hold_ms
        .unwrap_or(if cfg.update_images.is_some() { 4000 } else { 1 });

    let mut lckr = HashMap::new();
    for port in [GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE] {
        lckr.insert(u64::from(port + GPIO_LCKR), Vec::new());
    }

    let state = EmuState {
        expected_slot: cfg.expected_slot,
        cut_at_halfword: cfg.cut_at_halfword,
        held_ticks,
        ticks: 0,
        polls: 0,
        writes: 0,
        confirms: 0,
        min_sp: u64::from(sp),
        app_min_sp: u64::from(sp),
        iwdg_enabled: false,
        iwdg_pets: 0,
        csr_cleared: false,
        on: false,
        off: false,
        leds: Vec::new(),
        tx: Vec::new(),
        rx: VecDeque::new(),
        lckr,
        lckr_read: HashSet::new(),
        update_slots: cfg.update_images.copied(),
        sender: Sender::default(),
        sender_confirmed: false,
    };

    let mut cpu =
        Unicorn::new_with_data(Arch::ARM, Mode::MCLASS | Mode::THUMB, state).expect("init unicorn");
    cpu.ctl_set_cpu_model(ArmCpuModel::CORTEX_M0 as i32)
        .expect("set Cortex-M0 model");

    for (start, size) in [
        (ROM, 16_384u64),
        (RAM, 4_096),
        (0x1fff_f000, 4_096),
        (0x4000_3000, 4_096),
        (0x4001_2000, 8_192),
        (0x4002_1000, 8_192),
        (GPIO, 4_096),
        (0xe000_e000, 4_096),
    ] {
        cpu.mem_map(start, size, Prot::ALL).expect("map region");
    }

    cpu.mem_write(ROM, flash_in).expect("load flash image");
    cpu.reg_write(RegisterARM::SP, u64::from(sp))
        .expect("init SP");

    put_u32(&mut cpu, RCC_CR, 3);
    if cfg.iwdg_reset {
        put_u32(&mut cpu, RCC_CSR, rcc::CSR_IWDGRSTF);
    }
    put_u32(
        &mut cpu,
        FLASH + u64::from(flash::WRPR),
        if cfg.protected {
            LOADER_PROTECTED
        } else {
            u32::MAX
        },
    );

    cpu.add_mem_hook(
        HookType::MEM_READ,
        0x4000_0000,
        0xe000_ffff,
        |uc, _mem_type, addr, _size, _value| {
            let st = uc.get_data_mut();
            if addr == TICK {
                st.ticks += 1;
                let flag = if st.rx.is_empty() || st.ticks % 12 == 0 {
                    0x10005
                } else {
                    5
                };
                put_u32(uc, addr, flag);
            } else if addr == u64::from(GPIOC_BASE + GPIO_IDR) {
                let idr = if st.ticks < st.held_ticks || st.polls > 25 {
                    0
                } else {
                    8
                };
                put_u32(uc, addr, idr);
            } else if addr == UART + u64::from(usart1::ISR) {
                let sr = usart1::ISR_TXE
                    | if st.rx.is_empty() {
                        0
                    } else {
                        usart1::ISR_RXNE
                    };
                put_u32(uc, addr, sr);
            } else if addr == UART + u64::from(usart1::RDR) {
                let byte = st.rx.pop_front().unwrap_or(0);
                put_u32(uc, addr, u32::from(byte));
            } else if addr == FLASH + u64::from(flash::SR) || addr == FLASH + u64::from(flash::CR) {
                put_u32(uc, addr, 0);
            } else if let Some(seq) = st.lckr.get(&addr).cloned() {
                st.lckr_read.insert(addr);
                let locked = seq == [0x0001_ffff, 0x0000_ffff, 0x0001_ffff];
                put_u32(uc, addr, if locked { 0x0001_ffff } else { 0 });
            }
            true
        },
    )
    .expect("add read hook");

    cpu.add_mem_hook(
        HookType::MEM_WRITE,
        0,
        u64::from(u32::MAX),
        |uc, _mem_type, addr, size, value| {
            let pc_now = uc.reg_read(RegisterARM::PC).expect("read PC");
            let sp_now = uc.reg_read(RegisterARM::SP).expect("read SP");
            let val32 = value as u32;
            let expected = uc.get_data().expected_slot;
            let slot_start = ROM + 8192 + 4096 * u64::from(expected);
            let slot_end = slot_start + 4096;

            if (RAM..RAM + 4096).contains(&addr) {
                let st = uc.get_data_mut();
                st.min_sp = st.min_sp.min(sp_now);
                if (ROM + 8192..ROM + 16_384).contains(&pc_now) {
                    st.app_min_sp = st.app_min_sp.min(sp_now);
                }
                assert!(
                    addr + size as u64 <= RAM + 2048 && st.min_sp >= RAM + 256,
                    "stack/RAM overflow: addr={addr:#x} min_sp={:#x}",
                    st.min_sp
                );
            } else if addr == RCC_CSR && (val32 & rcc::CSR_RMVF != 0) {
                uc.get_data_mut().csr_cleared = true;
            } else if addr == IWDG {
                let st = uc.get_data_mut();
                if (ROM..ROM + 8192).contains(&pc_now) && val32 == IWDG_KEY_START {
                    st.iwdg_enabled = true;
                } else if (ROM + 8192..ROM + 16_384).contains(&pc_now) {
                    assert_eq!(
                        val32, IWDG_KEY_RELOAD,
                        "app wrote unexpected IWDG key {val32:#x}"
                    );
                    st.iwdg_pets += 1;
                }
            } else if addr == FLASH + u64::from(flash::CR)
                && val32 == (flash::CR_PER | flash::CR_STRT)
            {
                let dest = u64::from(read_u32(uc, FLASH + u64::from(flash::AR)));
                assert!(
                    (slot_start..slot_end).contains(&dest),
                    "flash erase outside inactive slot {expected}: {dest:#x}"
                );
                uc.mem_write(dest, &[0xff; 128]).expect("erase page");
            } else if (ROM..ROM + 16_384).contains(&addr) {
                assert!(
                    (slot_start..slot_end).contains(&addr),
                    "flash write outside inactive slot {expected}: {addr:#x}"
                );
                assert!(
                    (RAM..RAM + 256).contains(&pc_now),
                    "flash write not executing from .ramcode: pc={pc_now:#x}"
                );
                assert_eq!(
                    read_u32(uc, FLASH + u64::from(flash::CR)),
                    flash::CR_PG,
                    "FLASH_CR.PG not set"
                );
                assert_eq!(size, 2, "HK32 flash writes must be halfwords");
                let st = uc.get_data_mut();
                st.writes += 1;
                if st.cut_at_halfword == Some(st.writes) {
                    uc.emu_stop().expect("stop on torn cut");
                }
            } else if addr == u64::from(GPIOA_BASE + GPIO_BSRR) && val32 == 6 {
                uc.get_data_mut().on = true;
            } else if uc.get_data().lckr.contains_key(&addr) {
                assert!(
                    (ROM..ROM + 8192).contains(&pc_now),
                    "GPIOx_LCKR written outside loader: pc={pc_now:#x}"
                );
                uc.get_data_mut().lckr.get_mut(&addr).unwrap().push(val32);
            } else if (addr == u64::from(GPIOA_BASE + GPIO_BSRR)
                || addr == u64::from(GPIOA_BASE + GPIO_BRR))
                && val32 == 2
            {
                if (ROM + 8192..ROM + 16_384).contains(&pc_now) {
                    uc.get_data_mut().leds.push(addr);
                }
            } else if addr == u64::from(GPIOA_BASE + GPIO_BRR) && val32 == 4 {
                let st = uc.get_data_mut();
                assert_eq!(st.polls, 56, "unexpected poll count at shutdown");
                st.off = true;
                uc.emu_stop().expect("stop on power off");
            } else if addr == UART + u64::from(usart1::TDR) {
                let st = uc.get_data_mut();
                st.tx.push(val32 as u8);
                if st.tx.len() < 2 || st.tx.len() != usize::from(st.tx[1]) + 5 {
                    return true;
                }
                let frame = std::mem::take(&mut st.tx);
                assert_eq!(vesc_packet(&frame[2..frame.len() - 3]), frame);
                if frame[2..5] == [36, 101, 24] {
                    let offset = pc_now - ROM;
                    let app_lo = 8192 + u64::from(expected) * 4096;
                    assert!(
                        (app_lo..app_lo + 4096).contains(&offset),
                        "Refloat poll from wrong slot: offset={offset:#x}, expected slot {expected}"
                    );
                    st.polls += 1;
                    let reply_pkt =
                        vesc_packet(&[36, 101, 24, 11, 0, 0, 0, 0, 0, 0, 2, 88, 90, 15, 50]);
                    st.rx.extend(reply_pkt);
                } else {
                    assert_eq!(&frame[2..7], &FRAME_PREFIX);
                    let slots = st
                        .update_slots
                        .as_ref()
                        .expect("maintenance frame without update slots");
                    if frame[8] == DONE_PAGE_INDEX {
                        assert_eq!(frame.len(), CONFIRM_LEN);
                        let confirm: [u8; CONFIRM_LEN] = frame.try_into().unwrap();
                        if !st.sender_confirmed {
                            assert!(st.sender.confirm(&TEST_KEY, slots, &confirm));
                            st.sender_confirmed = true;
                        }
                        st.confirms += 1;
                    } else {
                        assert_eq!(frame.len(), REQUEST_LEN);
                        let req: [u8; REQUEST_LEN] = frame.try_into().unwrap();
                        match st
                            .sender
                            .respond(&TEST_KEY, slots, &req)
                            .expect("sender response")
                        {
                            SendStep::Write(resp) => st.rx.extend(resp),
                            SendStep::Ignore => {}
                        }
                    }
                }
            }
            true
        },
    )
    .expect("add write hook");

    cpu.emu_start(u64::from(pc), 0, 0, 30_000_000)
        .expect("emulate Cortex-M0 firmware");

    let mut out = [0u8; FLASH_SIZE];
    cpu.mem_read(ROM, &mut out).expect("read final flash");

    let st = cpu.get_data();
    let total_stack = u64::from(sp) - st.min_sp;
    let app_stack = u64::from(sp) - st.app_min_sp;
    assert!(
        total_stack <= 1792,
        "observed stack {total_stack} B exceeded 1792 B limit"
    );
    assert!(
        app_stack <= 1024,
        "observed app stack {app_stack} B exceeded 1024 B limit"
    );

    if let Some(cut) = cfg.cut_at_halfword {
        assert_eq!(st.writes, cut);
    } else {
        assert!(
            st.on && st.off,
            "expected full latch-on and guarded power-off"
        );
        assert!(st.csr_cleared, "loader must clear RCC_CSR reset flags");
        assert_eq!(
            st.iwdg_enabled, cfg.expect_iwdg,
            "unexpected IWDG arming state"
        );
        assert!(st.iwdg_pets >= st.polls, "app must pet IWDG every loop");
        for (reg, seq) in &st.lckr {
            assert_eq!(
                seq.as_slice(),
                &[0x0001_ffff, 0x0000_ffff, 0x0001_ffff],
                "GPIOx_LCKR sequence mismatch at {reg:#x}"
            );
            assert!(
                st.lckr_read.contains(reg),
                "GPIOx_LCKR readback missing at {reg:#x}"
            );
        }
        let expected_leds: Vec<u64> = (0..st.polls)
            .map(|i| GPIO + if (i % 20) < 10 { 40 } else { 24 })
            .collect();
        assert_eq!(&st.leds[..st.leds.len() - 1], expected_leds.as_slice());
        assert_eq!(*st.leds.last().unwrap(), GPIO + 24);
        let expect_install = cfg.update_images.is_some() && cfg.protected;
        assert_eq!(st.writes, if expect_install { 2048 } else { 0 });
        assert_eq!(st.confirms, if expect_install { 3 } else { 0 });
        assert_eq!(st.sender_confirmed, expect_install);
    }

    out
}

#[test]
fn lcm_loader_and_app_update_fallback_and_wraparound_in_cortex_m0_emulator() {
    let (loader, app_a, app_b) = load_or_build_binaries();
    let original = build_factory_image(&loader, 1, &app_a);

    // 1. Single-slot boot: boots slot 0 without IWDG (no fallback slot yet).
    let initial = run_emulation(
        &original,
        RunConfig {
            expected_slot: 0,
            update_images: None,
            cut_at_halfword: None,
            protected: true,
            iwdg_reset: false,
            hold_ms: None,
            expect_iwdg: false,
        },
    );
    assert_eq!(initial, original);

    // 2. Unprotected WRPR refuses maintenance writes and boots slot 0 cleanly.
    let v2_slots: Slots = [
        package_slot(&TEST_KEY, 0, 2, &app_a).unwrap(),
        package_slot(&TEST_KEY, 1, 2, &app_b).unwrap(),
    ];
    let unprotected = run_emulation(
        &original,
        RunConfig {
            expected_slot: 0,
            update_images: Some(&v2_slots),
            cut_at_halfword: None,
            protected: false,
            iwdg_reset: false,
            hold_ms: None,
            expect_iwdg: false,
        },
    );
    assert_eq!(unprotected, original);

    // 3. Torn update cut at halfword 2001 leaves slot 0 intact on reboot.
    let torn = run_emulation(
        &original,
        RunConfig {
            expected_slot: 1,
            update_images: Some(&v2_slots),
            cut_at_halfword: Some(2001),
            protected: true,
            iwdg_reset: false,
            hold_ms: None,
            expect_iwdg: false,
        },
    );
    assert_eq!(
        run_emulation(
            &torn,
            RunConfig {
                expected_slot: 0,
                update_images: None,
                cut_at_halfword: None,
                protected: true,
                iwdg_reset: false,
                hold_ms: None,
                expect_iwdg: false,
            },
        ),
        torn
    );

    // 4. Retry completes v2 into slot 1; both slots valid -> IWDG armed.
    let after_v2 = run_emulation(
        &torn,
        RunConfig {
            expected_slot: 1,
            update_images: Some(&v2_slots),
            cut_at_halfword: None,
            protected: true,
            iwdg_reset: false,
            hold_ms: None,
            expect_iwdg: true,
        },
    );
    assert_eq!(
        run_emulation(
            &after_v2,
            RunConfig {
                expected_slot: 1,
                update_images: None,
                cut_at_halfword: None,
                protected: true,
                iwdg_reset: false,
                hold_ms: None,
                expect_iwdg: true,
            },
        ),
        after_v2
    );

    // 5. Update slot 0 to v3; reboot selects slot 0 with IWDG armed.
    let v3_slots: Slots = [
        package_slot(&TEST_KEY, 0, 3, &app_a).unwrap(),
        package_slot(&TEST_KEY, 1, 3, &app_b).unwrap(),
    ];
    let after_v3 = run_emulation(
        &after_v2,
        RunConfig {
            expected_slot: 0,
            update_images: Some(&v3_slots),
            cut_at_halfword: None,
            protected: true,
            iwdg_reset: false,
            hold_ms: None,
            expect_iwdg: true,
        },
    );
    assert_eq!(
        run_emulation(
            &after_v3,
            RunConfig {
                expected_slot: 0,
                update_images: None,
                cut_at_halfword: None,
                protected: true,
                iwdg_reset: false,
                hold_ms: None,
                expect_iwdg: true,
            },
        ),
        after_v3
    );

    // 6. IWDG crash reset automatically falls back to older slot 1 (v2) without IWDG.
    assert_eq!(
        run_emulation(
            &after_v3,
            RunConfig {
                expected_slot: 1,
                update_images: None,
                cut_at_halfword: None,
                protected: true,
                iwdg_reset: true,
                hold_ms: None,
                expect_iwdg: false,
            },
        ),
        after_v3
    );

    // 7. Holding the button for 2000 ms falls back to older slot 1 (v2) without IWDG.
    assert_eq!(
        run_emulation(
            &after_v3,
            RunConfig {
                expected_slot: 1,
                update_images: None,
                cut_at_halfword: None,
                protected: true,
                iwdg_reset: false,
                hold_ms: Some(2000),
                expect_iwdg: false,
            },
        ),
        after_v3
    );

    // 8. RFC 1982 version wraparound: u32::MAX -> 1 updates slot 1 and selects it on reboot.
    let max_flash = build_factory_image(&loader, u32::MAX, &app_a);
    let wrap_slots: Slots = [
        package_slot(&TEST_KEY, 0, 1, &app_a).unwrap(),
        package_slot(&TEST_KEY, 1, 1, &app_b).unwrap(),
    ];
    let wrapped = run_emulation(
        &max_flash,
        RunConfig {
            expected_slot: 1,
            update_images: Some(&wrap_slots),
            cut_at_halfword: None,
            protected: true,
            iwdg_reset: false,
            hold_ms: None,
            expect_iwdg: true,
        },
    );
    assert_eq!(
        run_emulation(
            &wrapped,
            RunConfig {
                expected_slot: 1,
                update_images: None,
                cut_at_halfword: None,
                protected: true,
                iwdg_reset: false,
                hold_ms: None,
                expect_iwdg: true,
            },
        ),
        wrapped
    );
}
