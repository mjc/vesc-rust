use super::swd::{
    STLINK_USB_VID, check_identity, load_and_validate_target, parse_and_validate_selector, plan,
    prepare_plan, select_unique_stlink, stlink_selectors, test_consts, validate_flash_algorithm,
    validate_staged_chunks, validate_staged_loader, validate_target,
};
use super::uart::{transfer, update as uart_update};
use super::*;
use crate::chip::{
    EEPROM_START as HK32_EEPROM_START, LOADER_PROTECTED, OBR_OPTERR, OBR_RDPRT1, OBR_RDPRT2,
    OPT_BYTES_WORD_END as HK32_OPT_BYTES_WORD_END, SYSTEM_MEM_START as HK32_SYSTEM_MEM_START,
};
use crate::firmware::dual_slot::{APP_MARKER, test_image};
use lcm_protocol::recovery::{
    CONFIRM_LEN, FRAME_START, ImageVersion, Key, PAGE_SIZE, PageIndex, ProvisionedKey, REQUEST_LEN,
    RESPONSE_LEN, SLOT_SIZE, SlotId, Slots, Step, Storage, Transfer, package_slot, reply, selected,
};
use probe_rs::config::{MemoryRegion, NvmRegion, Registry};
use probe_rs::probe::list::{Accessibility, ProbeListItem};
use probe_rs::probe::stlink::StLinkFactory;
use probe_rs::probe::{
    DebugProbe, DebugProbeError, DebugProbeInfo, DebugProbeSelector, ProbeFactory,
};
use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::time::Duration;

const OPT_BYTES_END: u64 = HK32_OPT_BYTES_WORD_END as u64;
const EEPROM_START: u64 = HK32_EEPROM_START as u64;
const SYSTEM_MEM_START: u64 = HK32_SYSTEM_MEM_START as u64;
const TEST_KEY: Key = [0x11; 32];

// --- Mock FlashDevice workflow tests ---

struct Fake {
    bytes: Vec<u8>,
    protection: u32,
    option_bytes: OptionBytes,
    mutate_ob_on_program: Option<OptionBytes>,
    halted: bool,
    writes: usize,
    resets: usize,
    reads: usize,
    corrupt_at: Option<usize>,
}

impl Default for Fake {
    fn default() -> Self {
        Self {
            bytes: vec![0x45; FLASH_SIZE],
            protection: u32::MAX,
            option_bytes: OptionBytes {
                obr: 0,
                words: [0x00ff_55aa, 0, 0, 0, 0, 0],
            },
            mutate_ob_on_program: None,
            halted: false,
            writes: 0,
            resets: 0,
            reads: 0,
            corrupt_at: None,
        }
    }
}

impl FlashDevice for Fake {
    fn read_flash(&mut self) -> Result<Vec<u8>> {
        self.reads += 1;
        if self.corrupt_at == Some(self.reads) {
            self.bytes[FLASH_SIZE - 1] ^= 1;
        }
        Ok(self.bytes.clone())
    }
    fn halt(&mut self) -> Result<()> {
        self.halted = true;
        Ok(())
    }
    fn protection(&mut self) -> Result<u32> {
        assert!(self.halted, "halt before protection and backup checks");
        Ok(self.protection)
    }
    fn option_bytes(&mut self) -> Result<OptionBytes> {
        assert!(self.halted, "halt before Option Byte checks");
        Ok(self.option_bytes)
    }
    fn reset_after_verify(&mut self) -> Result<()> {
        self.resets += 1;
        Ok(())
    }
    fn program(&mut self, image: &[u8]) -> Result<()> {
        self.writes += 1;
        self.bytes.copy_from_slice(image);
        if let Some(next_ob) = self.mutate_ob_on_program {
            self.option_bytes = next_ob;
        }
        Ok(())
    }
}

#[test]
fn backup_is_stable_private_and_never_clobbered() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("board.bin");
    let mut device = Fake {
        corrupt_at: Some(2),
        ..Fake::default()
    };
    assert!(backup(&mut device, &path).is_err());
    assert!(!path.exists());
    backup(&mut device, &path)?;
    assert_eq!(std::fs::read(&path)?, device.bytes);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(path.metadata()?.permissions().mode() & 0o077, 0);
    }
    let old = device.bytes.clone();
    device.bytes[10] ^= 1;
    assert!(backup(&mut device, &path).is_err());
    assert_eq!(std::fs::read(&path)?, old);
    assert_eq!(device.writes, 0);
    Ok(())
}

#[test]
fn refuses_changed_source_protection_and_short_inputs() {
    let mut device = Fake::default();
    let before = device.bytes.clone();
    let after = vec![2; FLASH_SIZE];
    for wrp in [0, LOADER_PROTECTED, 0xffff_fffe] {
        device.protection = wrp;
        assert!(write_flash(&mut device, &before, &after).is_err());
    }
    device.protection = u32::MAX;
    assert!(write_flash(&mut device, &before, &after[..FLASH_SIZE - 1]).is_err());
    assert!(write_flash(&mut device, &before[..FLASH_SIZE - 1], &after).is_err());
    device.bytes[FLASH_SIZE - 1] ^= 1;
    assert!(write_flash(&mut device, &before, &after).is_err());
    assert_eq!(device.writes, 0);
}

#[test]
fn reads_the_whole_chip_back_and_rejects_a_mismatch() -> Result<()> {
    let mut device = Fake::default();
    let before = device.bytes.clone();
    let after = vec![2; FLASH_SIZE];
    write_flash(&mut device, &before, &after)?;
    assert_eq!(device.writes, 1);
    assert_eq!(device.resets, 1);
    assert_eq!(device.bytes, after);
    assert!(device.reads >= 2);
    device.corrupt_at = Some(device.reads + 2);
    assert!(write_flash(&mut device, &after, &before).is_err());
    assert_eq!(device.writes, 2);
    assert_eq!(device.resets, 1);
    Ok(())
}

#[test]
fn refuses_locked_or_corrupt_option_bytes_and_blocks_reset_on_mutation() {
    let before = vec![0x45; FLASH_SIZE];
    let after = vec![2; FLASH_SIZE];
    let bad_cases = [
        OptionBytes {
            obr: OBR_RDPRT1,
            words: [0x00ff_55aa, 0, 0, 0, 0, 0],
        },
        OptionBytes {
            obr: OBR_RDPRT2,
            words: [0x00ff_55aa, 0, 0, 0, 0, 0],
        },
        OptionBytes {
            obr: OBR_OPTERR,
            words: [0x00ff_55aa, 0, 0, 0, 0, 0],
        },
        OptionBytes {
            obr: 0,
            words: [0x0033_33cc, 0, 0, 0, 0, 0],
        },
        OptionBytes {
            obr: 0,
            words: [0xffff_ffff, 0, 0, 0, 0, 0],
        },
    ];
    for bad in bad_cases {
        let mut device = Fake {
            option_bytes: bad,
            ..Fake::default()
        };
        assert!(
            write_flash(&mut device, &before, &after).is_err(),
            "expected {bad:?} to be rejected before flashing"
        );
        assert_eq!(device.writes, 0);
        assert_eq!(device.resets, 0);
    }

    // Post-flash Option Byte mutation must abort before reset_after_verify().
    let mut device = Fake {
        mutate_ob_on_program: Some(OptionBytes {
            obr: 0,
            words: [0x00ff_55aa, 0, 0, 0, 0, 1],
        }),
        ..Fake::default()
    };
    assert!(write_flash(&mut device, &before, &after).is_err());
    assert_eq!(device.writes, 1);
    assert_eq!(device.resets, 0);
}

// --- SWD transport tests ---

#[test]
fn rejects_wrong_core_or_visible_device_id() {
    assert!(check_identity(0x410c_c200, Some(0x1000_0003)).is_ok());
    assert!(check_identity(0x410c_c200, None).is_ok());
    assert!(check_identity(0x410f_c241, None).is_err());
    assert!(check_identity(0x410c_c200, Some(0x1000_0fff)).is_err());
}

#[derive(Debug)]
struct OtherFactory;

impl std::fmt::Display for OtherFactory {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("OTHER")
    }
}

impl ProbeFactory for OtherFactory {
    fn open(
        &self,
        _selector: &DebugProbeSelector,
    ) -> std::result::Result<Box<dyn DebugProbe>, DebugProbeError> {
        unreachable!("offline tests must never open probes")
    }

    fn list_probes(&self) -> Vec<ProbeListItem> {
        Vec::new()
    }
}

fn stlink_item(
    pid: u16,
    serial: Option<&str>,
    interface: Option<u8>,
    accessibility: Accessibility,
) -> ProbeListItem {
    ProbeListItem {
        info: DebugProbeInfo::new(
            "STLink Test",
            STLINK_USB_VID,
            pid,
            serial.map(str::to_owned),
            &StLinkFactory,
            interface,
            false,
        ),
        accessibility,
    }
}

#[test]
fn main_flash_algorithm_matches_alcm_pyocd_pack() {
    // pyOCD 0.34.3 and 0.35.1 both select Flash/HK32F030MXX_16.FLM
    // from HKMicroChip.HK32F030xMxx_DFP.1.0.17.pack. Compare the raw
    // PackFlashAlgo.algo_data and offsets before host-specific relocation.
    let target = load_and_validate_target().unwrap();
    let algo = validate_flash_algorithm(&target).unwrap();
    assert_eq!(
        digest(&algo.instructions),
        "b0eaa9897d56a1925ab4d4cca1cb3c4294f2d6b53d219a363fd9a4daef9ff6ef"
    );
    assert_eq!(algo.pc_init, Some(0x01));
    assert_eq!(algo.pc_uninit, Some(0x51));
    assert_eq!(algo.pc_erase_all, Some(0x63));
    assert_eq!(algo.pc_erase_sector, 0xfd);
    assert_eq!(algo.pc_program_page, 0x191);
    assert_eq!(algo.data_section_offset, 0x308);
}

#[test]
fn plan_accepts_exact_16k_image() {
    let image = vec![0x5a; test_consts::FLASH_LEN];
    plan(&image).unwrap();
}

#[test]
fn plan_rejects_empty_short_and_long_images() {
    assert!(plan(&[]).is_err());
    assert!(plan(&vec![0u8; test_consts::FLASH_LEN - 1]).is_err());
    assert!(plan(&vec![0u8; test_consts::FLASH_LEN + 1]).is_err());
}

#[test]
fn prepare_plan_stages_only_ordinary_flash() {
    let image: Vec<u8> = (0..test_consts::FLASH_LEN)
        .map(|i| u8::try_from(i & 0xff).unwrap())
        .collect();
    let (_target, core_index, loader) = prepare_plan(&image).unwrap();
    assert_eq!(core_index, 0);

    let chunks: Vec<(u64, &[u8])> = loader.data().collect();
    assert_eq!(chunks.len(), 1);
    assert_eq!(chunks[0].0, test_consts::FLASH_BASE);
    assert_eq!(chunks[0].1, image.as_slice());

    assert!(loader.has_data_for_address(test_consts::FLASH_BASE));
    assert!(loader.has_data_for_address(test_consts::FLASH_END - 1));
    assert!(!loader.has_data_for_address(test_consts::FLASH_BASE - 1));
    assert!(!loader.has_data_for_address(test_consts::FLASH_END));
    assert!(!loader.has_data_for_address(0x1fff_f800)); // option bytes
    assert!(!loader.has_data_for_address(0x0c00_0000)); // EEPROM
    assert!(!loader.has_data_for_address(test_consts::SRAM_BASE));
}

#[test]
fn validate_target_rejects_corrupted_geometry() {
    let base = load_and_validate_target().unwrap();

    // Wrong flash end.
    let mut wrong_flash = base.clone();
    for region in &mut wrong_flash.memory_map {
        if let MemoryRegion::Nvm(nvm) = region
            && nvm.name.as_deref() == Some(test_consts::FLASH_NAME)
        {
            nvm.range = test_consts::FLASH_BASE..0x0800_8000;
        }
    }
    assert!(validate_target(&wrong_flash).is_err());

    // Overlapping extra NVM region.
    let mut extra_nvm = base.clone();
    extra_nvm.memory_map.push(MemoryRegion::Nvm(NvmRegion {
        name: Some("DUP".to_owned()),
        range: (test_consts::FLASH_BASE + 0x100)..(test_consts::FLASH_BASE + 0x200),
        cores: vec![test_consts::CORE_NAME.to_owned()],
        is_alias: false,
        access: None,
    }));
    assert!(validate_target(&extra_nvm).is_err());

    // Wrong SRAM end.
    let mut wrong_ram = base.clone();
    for region in &mut wrong_ram.memory_map {
        if let MemoryRegion::Ram(ram) = region {
            ram.range = test_consts::SRAM_BASE..0x2000_0400;
        }
    }
    assert!(validate_target(&wrong_ram).is_err());

    // Wrong sector size.
    let mut wrong_sector = base.clone();
    for algo in &mut wrong_sector.flash_algorithms {
        if algo.name == test_consts::FLASH_ALGO_NAME {
            algo.flash_properties.sectors[0].size = 0x400;
        }
    }
    assert!(validate_target(&wrong_sector).is_err());

    // Wrong page size.
    let mut wrong_page = base.clone();
    for algo in &mut wrong_page.flash_algorithms {
        if algo.name == test_consts::FLASH_ALGO_NAME {
            algo.flash_properties.page_size = 0x100;
        }
    }
    assert!(validate_target(&wrong_page).is_err());

    // Non-default flash algorithm.
    let mut non_default = base.clone();
    for algo in &mut non_default.flash_algorithms {
        if algo.name == test_consts::FLASH_ALGO_NAME {
            algo.default = false;
        }
    }
    assert!(validate_target(&non_default).is_err());

    // Missing ordinary flash algorithm.
    let mut missing_algo = base.clone();
    missing_algo
        .flash_algorithms
        .retain(|algo| algo.name != test_consts::FLASH_ALGO_NAME);
    assert!(validate_target(&missing_algo).is_err());

    // Extra algorithm intersecting ordinary flash.
    let mut overlap_algo = base.clone();
    let mut dup = overlap_algo
        .flash_algorithms
        .iter()
        .find(|algo| algo.name == test_consts::FLASH_ALGO_NAME)
        .unwrap()
        .clone();
    dup.name = "other_algo".to_owned();
    overlap_algo.flash_algorithms.push(dup);
    assert!(validate_target(&overlap_algo).is_err());

    // Re-introducing an Option Byte flash algorithm must fail validate_target.
    let mut opt_algo = base.clone();
    let mut opt = opt_algo.flash_algorithms[0].clone();
    opt.name = "hk32f030mxx_opt".to_owned();
    opt.default = false;
    opt.flash_properties.address_range = test_consts::OPT_BYTES_START..OPT_BYTES_END;
    opt_algo.flash_algorithms.push(opt);
    assert!(validate_target(&opt_algo).is_err());

    // Re-introducing an Option Byte NVM region must fail validate_target.
    let mut opt_nvm = base;
    opt_nvm.memory_map.push(MemoryRegion::Nvm(NvmRegion {
        name: Some("OPT".to_owned()),
        range: test_consts::OPT_BYTES_START..OPT_BYTES_END,
        cores: vec![test_consts::CORE_NAME.to_owned()],
        is_alias: false,
        access: None,
    }));
    assert!(validate_target(&opt_nvm).is_err());
}

#[test]
fn validate_staged_loader_rejects_wrong_address_and_length() {
    let target = load_and_validate_target().unwrap();
    let full = vec![0x33; test_consts::FLASH_LEN];

    let mut short = target.flash_loader();
    short
        .add_data(test_consts::FLASH_BASE, &full[..test_consts::FLASH_LEN - 1])
        .unwrap();
    assert!(validate_staged_loader(&short, &full).is_err());

    let mut shifted = target.flash_loader();
    shifted
        .add_data(
            test_consts::FLASH_BASE + 1,
            &full[..test_consts::FLASH_LEN - 1],
        )
        .unwrap();
    assert!(validate_staged_loader(&shifted, &full).is_err());

    // The stripped target refuses Option Bytes and EEPROM inside probe-rs itself.
    let mut opt_stripped = target.flash_loader();
    assert!(
        opt_stripped
            .add_data(test_consts::OPT_BYTES_START, &[0xff; 2])
            .is_err()
    );
    let mut eeprom_stripped = target.flash_loader();
    assert!(eeprom_stripped.add_data(EEPROM_START, &[0x00; 4]).is_err());

    // Even on an unstripped raw target definition, validate_staged_loader
    // must explicitly reject Option Bytes, System Memory, EEPROM, and peripherals.
    let raw_target = Registry::from_builtin_families()
        .get_target_by_name(test_consts::TARGET_NAME)
        .unwrap();
    let mut opt = raw_target.flash_loader();
    opt.add_data(test_consts::OPT_BYTES_START, &[0xff; 2])
        .unwrap();
    let err = validate_staged_loader(&opt, &full).unwrap_err().to_string();
    assert!(err.contains("Option Bytes"), "unexpected error: {err}");

    let err = validate_staged_chunks(&[(SYSTEM_MEM_START, &[0x00; 4])], &full)
        .unwrap_err()
        .to_string();
    assert!(err.contains("System Memory"), "unexpected error: {err}");

    let mut eeprom = raw_target.flash_loader();
    eeprom.add_data(EEPROM_START, &[0x00; 4]).unwrap();
    let err = validate_staged_loader(&eeprom, &full)
        .unwrap_err()
        .to_string();
    assert!(err.contains("EEPROM"), "unexpected error: {err}");

    let err = validate_staged_chunks(&[(0x4002_2008, &[0x00; 4])], &full)
        .unwrap_err()
        .to_string();
    assert!(err.contains("peripheral space"), "unexpected error: {err}");
}

#[test]
fn parse_selector_accepts_explicit_stlink_with_serial() {
    for raw in [
        "0483:3748:55FF6D064985525241432087",
        "0483:374b:003100223334510935363738",
        "0483:374e:004100223334510935363738",
    ] {
        let parsed = parse_and_validate_selector(raw).unwrap();
        assert_eq!(parsed.vendor_id, STLINK_USB_VID);
        assert!(parsed.interface.is_none());
        assert!(
            parsed
                .serial_number
                .as_deref()
                .is_some_and(|s| !s.is_empty())
        );
    }
}

#[test]
fn parse_selector_rejects_invalid_and_ambiguous_selectors() {
    for bad in [
        "",
        "   ",
        " 0483:3748:ABC",
        "0483:3748:ABC ",
        "0483:3748",
        "0483:3748:",
        "0483:3748:   ",
        "0483:3748: ABC",
        "0483:3748:ABC ",
        "0483:3748-0:ABC",
        "1366:0101:ABC",
        "0483:5740:ABC",
        "zzzz:3748:ABC",
    ] {
        assert!(
            parse_and_validate_selector(bad).is_err(),
            "expected selector {bad:?} to be rejected"
        );
    }
}

#[test]
fn stlink_selectors_filters_non_stlink_probes() {
    let probes = vec![
        DebugProbeInfo::new(
            "Other Probe",
            STLINK_USB_VID,
            0x3748,
            Some("OTHER1".to_owned()),
            &OtherFactory,
            None,
            false,
        ),
        DebugProbeInfo::new(
            "STLink V2",
            STLINK_USB_VID,
            0x3748,
            Some("SN1234".to_owned()),
            &StLinkFactory,
            None,
            false,
        ),
        DebugProbeInfo::new(
            "STLink NoSerial",
            STLINK_USB_VID,
            0x374b,
            None,
            &StLinkFactory,
            None,
            false,
        ),
    ];

    assert_eq!(
        stlink_selectors(&probes),
        vec!["0483:3748:SN1234".to_owned(), "0483:374b".to_owned()]
    );
}

#[test]
fn select_unique_stlink_requires_single_accessible_unique_serial() {
    let sel = parse_and_validate_selector("0483:3748:SN01").unwrap();

    // No probes.
    assert!(select_unique_stlink(&sel, &[]).is_err());

    // Non-ST-Link probe with identical VID:PID:serial is ignored.
    let other_only = vec![ProbeListItem {
        info: DebugProbeInfo::new(
            "Impostor",
            STLINK_USB_VID,
            0x3748,
            Some("SN01".to_owned()),
            &OtherFactory,
            None,
            false,
        ),
        accessibility: Accessibility::Accessible,
    }];
    assert!(select_unique_stlink(&sel, &other_only).is_err());

    // Permission denied.
    let denied = vec![stlink_item(
        0x3748,
        Some("SN01"),
        None,
        Accessibility::PermissionDenied,
    )];
    assert!(select_unique_stlink(&sel, &denied).is_err());

    // Duplicate serial with same PID.
    let dup_same_pid = vec![
        stlink_item(0x3748, Some("SN01"), None, Accessibility::Accessible),
        stlink_item(0x3748, Some("SN01"), None, Accessibility::Accessible),
    ];
    assert!(select_unique_stlink(&sel, &dup_same_pid).is_err());

    // Duplicate serial across different ST-Link PIDs.
    let dup_diff_pid = vec![
        stlink_item(0x3748, Some("SN01"), None, Accessibility::Accessible),
        stlink_item(0x374b, Some("SN01"), None, Accessibility::Accessible),
    ];
    assert!(select_unique_stlink(&sel, &dup_diff_pid).is_err());

    // Raw ASCII serial must not fuzzy-match hex-encoded selector.
    let hex_sel = parse_and_validate_selector("0483:3748:4142").unwrap();
    let raw_ascii = vec![stlink_item(
        0x3748,
        Some("AB"),
        None,
        Accessibility::Accessible,
    )];
    assert!(select_unique_stlink(&hex_sel, &raw_ascii).is_err());

    // Probe with unexpected interface is rejected.
    let with_iface = vec![stlink_item(
        0x3748,
        Some("SN01"),
        Some(0),
        Accessibility::Accessible,
    )];
    assert!(select_unique_stlink(&sel, &with_iface).is_err());

    // Unique match among multiple ST-Links succeeds with exact index.
    let multi = vec![
        stlink_item(0x3748, Some("SN00"), None, Accessibility::Accessible),
        stlink_item(0x3748, Some("SN01"), None, Accessibility::Accessible),
        stlink_item(0x374b, Some("SN02"), None, Accessibility::Accessible),
    ];
    assert_eq!(select_unique_stlink(&sel, &multi).unwrap(), 1);
}

// --- UART transport tests ---

fn test_key() -> ProvisionedKey {
    ProvisionedKey::try_new(TEST_KEY).unwrap()
}

fn make_slot(slot: SlotId, version: u32) -> [u8; SLOT_SIZE] {
    let body = test_image(slot.base(), *APP_MARKER, 256);
    package_slot(
        &test_key(),
        slot,
        ImageVersion::try_new(version).unwrap(),
        &body,
    )
    .unwrap()
}

fn make_images(version: u32) -> Slots {
    [make_slot(SlotId::A, version), make_slot(SlotId::B, version)]
}

struct MemFlash {
    slots: Slots,
}

impl Storage for MemFlash {
    fn slots(&self) -> &Slots {
        &self.slots
    }
    fn replace(&mut self, slot: SlotId, page: PageIndex, data: &[u8; PAGE_SIZE]) -> bool {
        self.slots[slot.index()][page.byte_range()].copy_from_slice(data);
        true
    }
}

enum Chunk {
    Byte(u8),
    Timeout,
    End,
}

struct ScriptedPort {
    rx: VecDeque<Chunk>,
    tx: Vec<u8>,
}

impl Read for ScriptedPort {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        match self.rx.pop_front() {
            Some(Chunk::Byte(byte)) => {
                buf[0] = byte;
                Ok(1)
            }
            Some(Chunk::End) => Ok(0),
            Some(Chunk::Timeout) | None => {
                std::thread::sleep(Duration::from_millis(5));
                Err(std::io::Error::from(ErrorKind::TimedOut))
            }
        }
    }
}

impl Write for ScriptedPort {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.tx.extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn update_rejects_unprovisioned_key() {
    assert!(ProvisionedKey::try_new([0; 32]).is_none());
    assert!(ProvisionedKey::try_new([0xaa; 32]).is_none());
    assert!(ProvisionedKey::try_new([0xff; 32]).is_none());
}

#[test]
fn transfer_ignores_noise_partial_timeouts_and_unconfirmed_done() {
    let images = make_images(2);
    let mut bad_frame = [0u8; REQUEST_LEN];
    bad_frame[0] = FRAME_START;

    let mut rx = VecDeque::new();
    rx.push_back(Chunk::Byte(0xaa));
    for byte in bad_frame {
        rx.push_back(Chunk::Byte(byte));
    }
    rx.push_back(Chunk::Byte(FRAME_START));
    rx.push_back(Chunk::Timeout);

    // Simulate an already-installed version before any frame was sent.
    let mut already_installed = MemFlash {
        slots: make_images(1),
    };
    let key = test_key();
    let mut session = Transfer::start(&TEST_KEY, &already_installed.slots).unwrap();
    loop {
        let poll = session.request();
        let resp = reply(&key, &images, &poll).unwrap().unwrap();
        match session.accept(&TEST_KEY, &mut already_installed, &resp) {
            Step::Next | Step::Retry => {}
            Step::Installed(_) => break,
            Step::Failed => panic!("fixture install failed"),
        }
    }
    let done_poll = session.request();
    assert_eq!(reply(&key, &images, &done_poll), Ok(None));
    for byte in done_poll {
        rx.push_back(Chunk::Byte(byte));
    }

    let port = ScriptedPort { rx, tx: Vec::new() };
    let err = transfer(port, &key, &images, Duration::from_millis(40)).unwrap_err();
    assert!(err.to_string().contains("timeout"));
}

#[test]
fn resyncs_from_any_partial_v2_poll_without_waiting_for_idle() {
    let key = test_key();
    let previous = make_images(2);
    let target = make_images(3);
    let poll = Transfer::start(&TEST_KEY, &previous).unwrap().request();
    assert_eq!(poll[9], FRAME_START);
    let expected = reply(&key, &target, &poll).unwrap().unwrap();
    for offset in 1..REQUEST_LEN {
        let rx = poll[offset..]
            .iter()
            .chain(&poll)
            .chain(&poll)
            .copied()
            .map(Chunk::Byte)
            .chain([Chunk::End])
            .collect();
        let mut port = ScriptedPort { rx, tx: Vec::new() };
        // The stream ends after the two full polls, before a DONE.
        assert!(transfer(&mut port, &key, &target, Duration::from_secs(2)).is_err());
        assert_eq!(port.tx.len(), 2 * RESPONSE_LEN, "offset {offset}");
        assert!(
            port.tx
                .as_chunks::<RESPONSE_LEN>()
                .0
                .iter()
                .all(|frame| *frame == expected)
        );
    }
}

#[test]
fn manifest_then_stale_done_cannot_complete_an_update() {
    let key = test_key();
    let images = make_images(2);
    let mut flash = MemFlash {
        slots: make_images(1),
    };
    let mut loader = Transfer::start(&TEST_KEY, &flash.slots).unwrap();
    let first = loader.request();
    let mut polls = Vec::new();
    loop {
        let poll = loader.request();
        polls.push(poll);
        let response = reply(&key, &images, &poll).unwrap().unwrap();
        match loader.accept(&TEST_KEY, &mut flash, &response) {
            Step::Next => (),
            Step::Installed(_) => break,
            _ => panic!("fixture must install"),
        }
    }
    let done = loader.confirm(&TEST_KEY).unwrap();
    let done_poll = loader.request();
    let other = Transfer::start(&TEST_KEY, &[[0xff; SLOT_SIZE]; 2])
        .unwrap()
        .request();
    assert_ne!(first[7], other[7]);
    let run = |chunks: Vec<Vec<u8>>| {
        let rx = chunks
            .into_iter()
            .flatten()
            .map(Chunk::Byte)
            .chain([Chunk::End])
            .collect();
        let mut port = ScriptedPort { rx, tx: Vec::new() };
        let result = transfer(&mut port, &key, &images, Duration::from_secs(5));
        (result, port.tx.len())
    };
    for start in [first, other] {
        let (result, written) = run(vec![start.to_vec(), done.to_vec()]);
        assert_eq!(written, RESPONSE_LEN);
        assert!(result.is_err());
    }
    // Unauthenticated 16-byte DONE must not complete even after all pages.
    let mut unauth = polls.iter().map(|p| p.to_vec()).collect::<Vec<_>>();
    unauth.push(done_poll.to_vec());
    let (result, written) = run(unauth);
    assert_eq!(written, 32 * RESPONSE_LEN);
    assert!(result.is_err());
    // Wrong-slot CONFIRM must not complete even after all pages.
    let mut wrong_slot = done;
    wrong_slot[7] ^= 1;
    let crc = lcm_protocol::crc(&wrong_slot[2..CONFIRM_LEN - 3]);
    wrong_slot[CONFIRM_LEN - 3..CONFIRM_LEN - 1].copy_from_slice(&crc.to_be_bytes());
    let mut bad_confirm = polls.iter().map(|p| p.to_vec()).collect::<Vec<_>>();
    bad_confirm.push(wrong_slot.to_vec());
    let (result, written) = run(bad_confirm);
    assert_eq!(written, 32 * RESPONSE_LEN);
    assert!(result.is_err());
    // A lost response can require an identical page retransmission.
    polls.insert(2, polls[1]);
    let mut valid = polls.iter().map(|p| p.to_vec()).collect::<Vec<_>>();
    valid.push(done.to_vec());
    let (result, written) = run(valid);
    result.unwrap();
    assert_eq!(written, 33 * RESPONSE_LEN);
}

#[test]
fn resyncs_from_partial_confirm_and_wraps_u32_max_to_one() {
    let key = test_key();
    let initial = make_images(u32::MAX);
    let target = make_images(1);
    let mut flash = MemFlash { slots: initial };
    let mut loader = Transfer::start(&TEST_KEY, &flash.slots).unwrap();
    let mut polls = Vec::new();
    loop {
        let poll = loader.request();
        polls.push(poll);
        let response = reply(&key, &target, &poll).unwrap().unwrap();
        match loader.accept(&TEST_KEY, &mut flash, &response) {
            Step::Next => (),
            Step::Installed(_) => break,
            _ => panic!("wraparound fixture must install"),
        }
    }
    assert_eq!(selected(&TEST_KEY, &flash.slots), Some((1, 1)));
    let confirm = loader.confirm(&TEST_KEY).unwrap();
    // Inject a partial corrupted CONFIRM (and a stray START_BYTE) right
    // before the real authenticated CONFIRM frame.
    let mut forged = confirm;
    forged[13] ^= 1;
    let mut rx = VecDeque::new();
    for poll in &polls {
        rx.extend(poll.iter().copied().map(Chunk::Byte));
    }
    rx.extend(forged[..CONFIRM_LEN - 7].iter().copied().map(Chunk::Byte));
    rx.push_back(Chunk::Byte(FRAME_START));
    rx.extend(confirm.iter().copied().map(Chunk::Byte));
    rx.push_back(Chunk::End);
    let mut port = ScriptedPort { rx, tx: Vec::new() };
    transfer(&mut port, &key, &target, Duration::from_secs(5)).unwrap();
    assert_eq!(port.tx.len(), 32 * RESPONSE_LEN);
}

#[test]
fn transfer_reports_non_increasing_version() {
    let key = test_key();
    let initial = make_images(3);
    let older = make_images(2);
    let session = Transfer::start(&TEST_KEY, &initial).unwrap();
    let mut rx = VecDeque::new();
    for byte in session.request() {
        rx.push_back(Chunk::Byte(byte));
    }
    let port = ScriptedPort { rx, tx: Vec::new() };
    let err = transfer(port, &key, &older, Duration::from_secs(1)).unwrap_err();
    assert!(err.to_string().contains("non-increasing"));
}

#[cfg(unix)]
#[test]
fn update_completes_over_unix_socket() {
    use std::os::unix::net::UnixListener;

    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("uart");
    let listener = UnixListener::bind(&path).unwrap();

    let initial = make_images(1);
    let target = make_images(2);
    let loader_thread = std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let mut flash = MemFlash { slots: initial };
        let mut session = Transfer::start(&TEST_KEY, &flash.slots).unwrap();
        let mut response = [0u8; RESPONSE_LEN];
        loop {
            stream.write_all(&session.request()).unwrap();
            stream.flush().unwrap();
            stream.read_exact(&mut response).unwrap();
            match session.accept(&TEST_KEY, &mut flash, &response) {
                Step::Next | Step::Retry => {}
                Step::Installed(confirm) => {
                    stream.write_all(&confirm.encode()).unwrap();
                    stream.flush().unwrap();
                    return selected(&TEST_KEY, &flash.slots);
                }
                Step::Failed => panic!("transfer failed"),
            }
        }
    });

    let endpoint = format!("unix:{}", path.display());
    let key = ProvisionedKey::try_new(TEST_KEY).unwrap();
    uart_update(&endpoint, &key, &target).unwrap();
    assert_eq!(loader_thread.join().unwrap(), Some((1, 2)));
}
