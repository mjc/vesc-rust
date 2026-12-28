use super::*;
use crate::hk32::{
    EEPROM_START as HK32_EEPROM_START, OPT_BYTES_WORD_END as HK32_OPT_BYTES_WORD_END,
    SYSTEM_MEM_START as HK32_SYSTEM_MEM_START,
};
use probe_rs::probe::{DebugProbe, DebugProbeError, ProbeFactory};

const OPT_BYTES_END: u64 = HK32_OPT_BYTES_WORD_END as u64;
const EEPROM_START: u64 = HK32_EEPROM_START as u64;
const SYSTEM_MEM_START: u64 = HK32_SYSTEM_MEM_START as u64;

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
        crate::bench::digest(&algo.instructions),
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
    let image = vec![0x5a; FLASH_LEN];
    plan(&image).unwrap();
}

#[test]
fn plan_rejects_empty_short_and_long_images() {
    assert!(plan(&[]).is_err());
    assert!(plan(&vec![0u8; FLASH_LEN - 1]).is_err());
    assert!(plan(&vec![0u8; FLASH_LEN + 1]).is_err());
}

#[test]
fn prepare_plan_stages_only_ordinary_flash() {
    let image: Vec<u8> = (0..FLASH_LEN)
        .map(|i| u8::try_from(i & 0xff).unwrap())
        .collect();
    let (_target, core_index, loader) = prepare_plan(&image).unwrap();
    assert_eq!(core_index, 0);

    let chunks: Vec<(u64, &[u8])> = loader.data().collect();
    assert_eq!(chunks.len(), 1);
    assert_eq!(chunks[0].0, FLASH_BASE);
    assert_eq!(chunks[0].1, image.as_slice());

    assert!(loader.has_data_for_address(FLASH_BASE));
    assert!(loader.has_data_for_address(FLASH_END - 1));
    assert!(!loader.has_data_for_address(FLASH_BASE - 1));
    assert!(!loader.has_data_for_address(FLASH_END));
    assert!(!loader.has_data_for_address(0x1fff_f800)); // option bytes
    assert!(!loader.has_data_for_address(0x0c00_0000)); // EEPROM
    assert!(!loader.has_data_for_address(SRAM_BASE));
}

#[test]
fn validate_target_rejects_corrupted_geometry() {
    let base = load_and_validate_target().unwrap();

    // Wrong flash end.
    let mut wrong_flash = base.clone();
    for region in &mut wrong_flash.memory_map {
        if let MemoryRegion::Nvm(nvm) = region
            && nvm.name.as_deref() == Some(FLASH_NAME)
        {
            nvm.range = FLASH_BASE..0x0800_8000;
        }
    }
    assert!(validate_target(&wrong_flash).is_err());

    // Overlapping extra NVM region.
    let mut extra_nvm = base.clone();
    extra_nvm.memory_map.push(MemoryRegion::Nvm(NvmRegion {
        name: Some("DUP".to_owned()),
        range: (FLASH_BASE + 0x100)..(FLASH_BASE + 0x200),
        cores: vec![CORE_NAME.to_owned()],
        is_alias: false,
        access: None,
    }));
    assert!(validate_target(&extra_nvm).is_err());

    // Wrong SRAM end.
    let mut wrong_ram = base.clone();
    for region in &mut wrong_ram.memory_map {
        if let MemoryRegion::Ram(ram) = region {
            ram.range = SRAM_BASE..0x2000_0400;
        }
    }
    assert!(validate_target(&wrong_ram).is_err());

    // Wrong sector size.
    let mut wrong_sector = base.clone();
    for algo in &mut wrong_sector.flash_algorithms {
        if algo.name == FLASH_ALGO_NAME {
            algo.flash_properties.sectors[0].size = 0x400;
        }
    }
    assert!(validate_target(&wrong_sector).is_err());

    // Wrong page size.
    let mut wrong_page = base.clone();
    for algo in &mut wrong_page.flash_algorithms {
        if algo.name == FLASH_ALGO_NAME {
            algo.flash_properties.page_size = 0x100;
        }
    }
    assert!(validate_target(&wrong_page).is_err());

    // Non-default flash algorithm.
    let mut non_default = base.clone();
    for algo in &mut non_default.flash_algorithms {
        if algo.name == FLASH_ALGO_NAME {
            algo.default = false;
        }
    }
    assert!(validate_target(&non_default).is_err());

    // Missing ordinary flash algorithm.
    let mut missing_algo = base.clone();
    missing_algo
        .flash_algorithms
        .retain(|algo| algo.name != FLASH_ALGO_NAME);
    assert!(validate_target(&missing_algo).is_err());

    // Extra algorithm intersecting ordinary flash.
    let mut overlap_algo = base.clone();
    let mut dup = overlap_algo
        .flash_algorithms
        .iter()
        .find(|algo| algo.name == FLASH_ALGO_NAME)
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
    opt.flash_properties.address_range = OPT_BYTES_START..OPT_BYTES_END;
    opt_algo.flash_algorithms.push(opt);
    assert!(validate_target(&opt_algo).is_err());

    // Re-introducing an Option Byte NVM region must fail validate_target.
    let mut opt_nvm = base;
    opt_nvm.memory_map.push(MemoryRegion::Nvm(NvmRegion {
        name: Some("OPT".to_owned()),
        range: OPT_BYTES_START..OPT_BYTES_END,
        cores: vec![CORE_NAME.to_owned()],
        is_alias: false,
        access: None,
    }));
    assert!(validate_target(&opt_nvm).is_err());
}

#[test]
fn validate_staged_loader_rejects_wrong_address_and_length() {
    let target = load_and_validate_target().unwrap();
    let full = vec![0x33; FLASH_LEN];

    let mut short = target.flash_loader();
    short.add_data(FLASH_BASE, &full[..FLASH_LEN - 1]).unwrap();
    assert!(validate_staged_loader(&short, &full).is_err());

    let mut shifted = target.flash_loader();
    shifted
        .add_data(FLASH_BASE + 1, &full[..FLASH_LEN - 1])
        .unwrap();
    assert!(validate_staged_loader(&shifted, &full).is_err());

    // The stripped target refuses Option Bytes and EEPROM inside probe-rs itself.
    let mut opt_stripped = target.flash_loader();
    assert!(opt_stripped.add_data(OPT_BYTES_START, &[0xff; 2]).is_err());
    let mut eeprom_stripped = target.flash_loader();
    assert!(eeprom_stripped.add_data(EEPROM_START, &[0x00; 4]).is_err());

    // Even on an unstripped raw target definition, validate_staged_loader
    // must explicitly reject Option Bytes, System Memory, EEPROM, and peripherals.
    let raw_target = Registry::from_builtin_families()
        .get_target_by_name(TARGET_NAME)
        .unwrap();
    let mut opt = raw_target.flash_loader();
    opt.add_data(OPT_BYTES_START, &[0xff; 2]).unwrap();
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
