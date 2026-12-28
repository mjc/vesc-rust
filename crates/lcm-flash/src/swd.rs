//! ST-Link SWD transport for the HK32F030MF4P6 target.

use crate::bench::OptionBytes;
use crate::hk32::{
    EEPROM_END as HK32_EEPROM_END, EEPROM_START as HK32_EEPROM_START,
    FLASH_BASE as HK32_FLASH_BASE, FLASH_OBR_ADDR, FLASH_SIZE as FLASH_LEN,
    FLASH_WRPR_ADDR as HK32_FLASH_WRPR_ADDR, OPT_BYTES_BASE,
    OPT_BYTES_WORD_END as HK32_OPT_BYTES_WORD_END, PERIPH_START as HK32_PERIPH_START,
    SRAM_BASE as HK32_SRAM_BASE, SRAM_END as HK32_SRAM_END, SYSTEM_MEM_END as HK32_SYSTEM_MEM_END,
    SYSTEM_MEM_START as HK32_SYSTEM_MEM_START, overlaps_u64,
};
use std::time::Duration;

use anyhow::{Context, Result, bail, ensure};
use probe_rs::config::{
    CoreType, MemoryRange, MemoryRegion, NvmRegion, RamRegion, RawFlashAlgorithm, Registry,
};
use probe_rs::flashing::{DownloadOptions, FlashAlgorithm, FlashLoader};
use probe_rs::probe::list::{Accessibility, Lister, ProbeListItem};
use probe_rs::probe::stlink::StLinkFactory;
use probe_rs::probe::{DebugProbeInfo, DebugProbeSelector, WireProtocol};
use probe_rs::{MemoryInterface, Permissions, Session, Target};

const TARGET_NAME: &str = "HK32F030MF4P6";
const CORE_NAME: &str = "main";
const FLASH_NAME: &str = "FLASH";
const FLASH_ALGO_NAME: &str = "hk32f030mxx_16";
const FLASH_BASE: u64 = HK32_FLASH_BASE as u64;
const FLASH_END: u64 = FLASH_BASE + FLASH_LEN as u64;
const FLASH_PAGE_SIZE: u32 = 0x80;
const FLASH_SECTOR_SIZE: u64 = 0x80;
const FLASH_ERASED_BYTE: u8 = 0xaa;
const SRAM_NAME: &str = "SRAM";
const SRAM_BASE: u64 = HK32_SRAM_BASE as u64;
const SRAM_END: u64 = HK32_SRAM_END as u64;
const FLASH_WRPR_ADDR: u64 = HK32_FLASH_WRPR_ADDR as u64;
const OPT_BYTES_START: u64 = OPT_BYTES_BASE as u64;
const OPT_BYTES_END: u64 = HK32_OPT_BYTES_WORD_END as u64;
const SYSTEM_MEM_START: u64 = HK32_SYSTEM_MEM_START as u64;
const SYSTEM_MEM_END: u64 = HK32_SYSTEM_MEM_END as u64;
const EEPROM_START: u64 = HK32_EEPROM_START as u64;
const EEPROM_END: u64 = HK32_EEPROM_END as u64;
const PERIPH_START: u64 = HK32_PERIPH_START as u64;

const FORBIDDEN_NVM_RANGES: [(&str, u64, u64); 2] = [
    ("Option Byte", OPT_BYTES_START, OPT_BYTES_END),
    ("EEPROM", EEPROM_START, EEPROM_END),
];

fn overlaps_forbidden_nvm(start: u64, end: u64) -> Option<&'static str> {
    FORBIDDEN_NVM_RANGES
        .iter()
        .find_map(|&(label, lo, hi)| overlaps_u64(start, end, lo, hi).then_some(label))
}

/// Conservative SWD clock supported by ST-Link V2 (`Hz400000`) and capped on V3.
const SWD_SPEED_KHZ: u32 = 400;
const HALT_TIMEOUT: Duration = Duration::from_millis(500);

const STLINK_USB_VID: u16 = 0x0483;
const STLINK_USB_PIDS: &[u16] = &[
    0x3742, // V2-1 (no MSD)
    0x3748, // V2
    0x374a, // V2-1 (audio)
    0x374b, // V2-1
    0x374e, // V3
    0x374f, // V3 (bridge)
    0x3752, // V2-1 (unproven)
    0x3753, // V3 (2VCP)
    0x3754, // V3 (without mass storage)
    0x3757, // V3PWR (bridge and power, no MSD)
];

/// Lists selector strings for currently attached ST-Link probes only.
pub fn list() -> Vec<String> {
    let probes = Lister::new().list_all();
    stlink_selectors(&probes)
}

/// Validates HK32F030MF4P6 geometry, assembles `hk32f030mxx_16`, and stages an
/// exact 16,384-byte ordinary flash image at `0x08000000` without hardware access.
pub fn plan(image: &[u8]) -> Result<()> {
    prepare_plan(image).map(|_| ())
}

/// Active SWD session bound to a single ST-Link probe and HK32F030MF4P6 target.
pub struct StLink {
    session: Session,
    core_index: usize,
}

impl StLink {
    /// Connects over SWD to the single accessible ST-Link matching `selector`.
    ///
    /// `selector` must be `VID:PID:SERIAL` for a known ST-Link VID/PID with an
    /// explicit, nonempty serial number unique among attached ST-Link probes and
    /// no USB interface suffix. No unlock or erase-all permission is granted.
    pub fn connect(selector: &str) -> Result<Self> {
        let parsed = parse_and_validate_selector(selector)?;
        eprintln!(
            "Keep bench power stable through reset. If power depends on the button, hold it until the command exits."
        );
        let probes = Lister::new().list_with_access(None);
        let index = select_unique_stlink(&parsed, &probes)?;
        let info = &probes[index].info;

        let mut probe = info
            .open()
            .with_context(|| format!("open ST-Link probe {parsed}"))?;
        probe
            .select_protocol(WireProtocol::Swd)
            .context("select SWD protocol")?;
        if probe.protocol() != Some(WireProtocol::Swd) {
            bail!("probe did not switch to SWD protocol");
        }

        let actual_speed_khz = probe
            .set_speed(SWD_SPEED_KHZ)
            .with_context(|| format!("set conservative SWD speed <= {SWD_SPEED_KHZ} kHz"))?;
        if actual_speed_khz > SWD_SPEED_KHZ {
            bail!(
                "probe selected SWD speed {actual_speed_khz} kHz above limit {SWD_SPEED_KHZ} kHz"
            );
        }

        let target = load_and_validate_target()?;
        let core_index = target
            .core_index_by_name(CORE_NAME)
            .with_context(|| format!("target {TARGET_NAME} missing core {CORE_NAME}"))?;

        match probe.get_target_voltage() {
            Ok(Some(v)) if v < 1.4 => {
                eprintln!(
                    "Warning: ST-Link reports low target voltage ({v:.2} V). Check power and VAPP."
                );
            }
            Ok(Some(v)) => eprintln!("ST-Link reports target voltage {v:.2} V."),
            Ok(None) => eprintln!("ST-Link target voltage unavailable."),
            Err(err) => eprintln!("Cannot read ST-Link target voltage: {err}"),
        }

        let mut session = probe
            .attach_with_registry(target, Permissions::new(), &Registry::new())
            .with_context(|| format!("attach to {TARGET_NAME} over SWD"))?;

        {
            let mut core = session.core(core_index)?;
            let cpuid = core.read_word_32(0xe000_ed00)?;
            check_identity(cpuid, None)?;
            let apb2 = core.read_word_32(0x4002_1018)?;
            if apb2 & (1 << 22) != 0 {
                let id = core.read_word_32(0x4001_5800)?;
                check_identity(cpuid, Some(id))?;
                eprintln!("Cortex-M0, DBGMCU_IDCODE {id:#010x}");
            } else {
                eprintln!(
                    "Cortex-M0. Debug clock off, device ID unavailable. Confirm the board marking manually."
                );
            }
        }
        Ok(Self {
            session,
            core_index,
        })
    }
}

// The ST-Link serial identifies the probe, not the board. CPUID excludes
// other cores. The HK32F030M DFP 1.0.17 SVD gives DEV_ID 3 (shared by
// multiple parts). Never change target clock gates just to read that ID.
fn check_identity(cpuid: u32, id: Option<u32>) -> Result<()> {
    ensure!(
        cpuid & 0xff00_fff0 == 0x4100_c200,
        "expected ARM Cortex-M0, got CPUID {cpuid:#010x}"
    );
    if let Some(raw) = id {
        ensure!(raw & 0xfff == 3, "unexpected DBGMCU_IDCODE {raw:#010x}");
    }
    Ok(())
}

impl crate::Device for StLink {
    fn halt(&mut self) -> Result<()> {
        self.session.core(self.core_index)?.halt(HALT_TIMEOUT)?;
        Ok(())
    }

    fn read_flash(&mut self) -> Result<Vec<u8>> {
        let mut buf = vec![0u8; FLASH_LEN];
        let mut core = self
            .session
            .core(self.core_index)
            .with_context(|| format!("access {TARGET_NAME} core {CORE_NAME}"))?;
        core.read(FLASH_BASE, &mut buf)
            .with_context(|| format!("read {FLASH_LEN} bytes from {FLASH_BASE:#010x}"))?;
        Ok(buf)
    }

    fn protection(&mut self) -> Result<u32> {
        let mut core = self
            .session
            .core(self.core_index)
            .with_context(|| format!("access {TARGET_NAME} core {CORE_NAME}"))?;
        core.read_word_32(FLASH_WRPR_ADDR)
            .with_context(|| format!("read FLASH_WRPR at {FLASH_WRPR_ADDR:#010x}"))
    }

    fn option_bytes(&mut self) -> Result<OptionBytes> {
        let mut core = self
            .session
            .core(self.core_index)
            .with_context(|| format!("access {TARGET_NAME} core {CORE_NAME}"))?;
        let obr = core
            .read_word_32(u64::from(FLASH_OBR_ADDR))
            .with_context(|| format!("read FLASH_OBR at {FLASH_OBR_ADDR:#010x}"))?;
        let mut words = [0u32; 6];
        for (i, word) in words.iter_mut().enumerate() {
            let addr = OPT_BYTES_START + (i as u64) * 4;
            *word = core
                .read_word_32(addr)
                .with_context(|| format!("read Option Bytes word at {addr:#010x}"))?;
        }
        Ok(OptionBytes { obr, words })
    }

    fn program(&mut self, image: &[u8]) -> Result<()> {
        let (_target, _core_index, loader) = prepare_plan(image)?;
        validate_target(self.session.target())
            .context("verify attached session target geometry before programming")?;

        let mut options = DownloadOptions::new();
        options.do_chip_erase = false;
        options.skip_erase = false;
        options.keep_unwritten_bytes = false;
        // Finish each page before reusing SRAM over SWD.
        options.disable_double_buffering = true;
        options.verify = true;
        options.dry_run = false;
        options.preferred_algos = vec![FLASH_ALGO_NAME.to_owned()];

        let result = loader
            .commit(&mut self.session, options)
            .with_context(|| format!("program {TARGET_NAME} ordinary flash"));

        ensure_halted(&mut self.session, self.core_index);

        result
    }

    fn reset_after_verify(&mut self) -> Result<()> {
        // Drop can release the halt. Leave PC at the verified reset vector
        // instead of the SRAM programming algorithm's breakpoint.
        self.session
            .core(self.core_index)?
            .reset_and_halt(HALT_TIMEOUT)?;
        eprintln!("Reset after verification. The target may run on detach.");
        Ok(())
    }
}

fn ensure_halted(session: &mut Session, core_index: usize) {
    let result = session.core(core_index).and_then(|mut core| {
        if core.core_halted()? {
            Ok(())
        } else {
            core.halt(HALT_TIMEOUT).map(|_| ())
        }
    });
    if let Err(err) = result {
        eprintln!("warning: could not halt core for readback: {err}");
    }
}

fn stlink_selectors(probes: &[DebugProbeInfo]) -> Vec<String> {
    probes
        .iter()
        .filter(|info| info.is_probe_type::<StLinkFactory>())
        .map(|info| DebugProbeSelector::from(info).to_string())
        .collect()
}

fn parse_and_validate_selector(selector: &str) -> Result<DebugProbeSelector> {
    if selector.is_empty() || selector != selector.trim() {
        bail!("invalid ST-Link selector {selector:?}: must be nonempty with no outer whitespace");
    }

    let parsed: DebugProbeSelector = selector
        .parse()
        .with_context(|| format!("parse ST-Link selector {selector:?}"))?;

    if parsed.vendor_id != STLINK_USB_VID || !STLINK_USB_PIDS.contains(&parsed.product_id) {
        bail!(
            "selector {:04x}:{:04x} is not a supported ST-Link USB VID:PID",
            parsed.vendor_id,
            parsed.product_id
        );
    }

    if parsed.interface.is_some() {
        bail!("ST-Link selector {selector:?} must not specify a USB interface");
    }

    match parsed.serial_number.as_deref() {
        Some(serial) if !serial.trim().is_empty() && serial == serial.trim() => Ok(parsed),
        Some(_) => bail!("ST-Link selector {selector:?} must have a nonempty trimmed serial"),
        None => bail!("ST-Link selector {selector:?} must include an explicit serial number"),
    }
}

fn select_unique_stlink(selector: &DebugProbeSelector, probes: &[ProbeListItem]) -> Result<usize> {
    let expected_serial = selector
        .serial_number
        .as_deref()
        .filter(|s| !s.trim().is_empty() && *s == s.trim())
        .context("ST-Link selector must include an explicit nonempty serial number")?;

    if selector.interface.is_some() {
        bail!("ST-Link selector must not specify a USB interface");
    }

    let mut same_serial = probes.iter().enumerate().filter(|(_, item)| {
        item.info.is_probe_type::<StLinkFactory>()
            && item.info.serial_number.as_deref() == Some(expected_serial)
    });
    let (index, item) = same_serial
        .next()
        .context("no ST-Link found with the supplied serial")?;
    ensure!(
        same_serial.next().is_none(),
        "duplicate ST-Link serial, disconnect the other probe"
    );
    ensure!(
        item.info.vendor_id == selector.vendor_id
            && item.info.product_id == selector.product_id
            && item.info.interface.is_none(),
        "ST-Link did not match the full selector"
    );
    ensure!(
        item.accessibility == Accessibility::Accessible,
        "ST-Link {selector} is inaccessible"
    );
    Ok(index)
}

fn prepare_plan(image: &[u8]) -> Result<(Target, usize, FlashLoader)> {
    if image.len() != FLASH_LEN {
        bail!(
            "firmware image must be exactly {FLASH_LEN} bytes for {TARGET_NAME}, got {} bytes",
            image.len()
        );
    }

    let target = load_and_validate_target()?;
    let core_index = target
        .core_index_by_name(CORE_NAME)
        .with_context(|| format!("target {TARGET_NAME} missing core {CORE_NAME}"))?;

    let mut loader = target.flash_loader();
    loader
        .add_data(FLASH_BASE, image)
        .with_context(|| format!("stage {FLASH_LEN} bytes at {FLASH_BASE:#010x}"))?;
    validate_staged_loader(&loader, image)?;

    Ok((target, core_index, loader))
}

fn load_and_validate_target() -> Result<Target> {
    let registry = Registry::from_builtin_families();
    let mut target = registry
        .get_target_by_name(TARGET_NAME)
        .with_context(|| format!("load builtin target {TARGET_NAME}"))?;
    // probe-rs 0.32's built-in HK32F030MF4P6 definition includes
    // hk32f030mxx_opt (0x1ffff800..0x1ffff818) and hk32f030mxx_eeprom.
    // Strip all Option Byte and EEPROM algorithms and NVM regions before any
    // session or FlashLoader is ever created, then assert none remain.
    target.flash_algorithms.retain(|algo| {
        let r = &algo.flash_properties.address_range;
        overlaps_forbidden_nvm(r.start, r.end).is_none()
    });
    target.memory_map.retain(|region| match region {
        MemoryRegion::Nvm(nvm) => overlaps_forbidden_nvm(nvm.range.start, nvm.range.end).is_none(),
        _ => true,
    });
    validate_target(&target)?;
    Ok(target)
}

fn validate_target(target: &Target) -> Result<()> {
    if target.name != TARGET_NAME {
        bail!("expected target {TARGET_NAME}, got {}", target.name);
    }

    if target.cores.len() != 1 {
        bail!(
            "expected 1 core on {TARGET_NAME}, got {}",
            target.cores.len()
        );
    }
    let core = &target.cores[0];
    if core.name != CORE_NAME || core.core_type != CoreType::Armv6m {
        bail!(
            "unexpected core definition on {TARGET_NAME}: name={}, type={:?}",
            core.name,
            core.core_type
        );
    }

    validate_flash_region(target)?;
    // Explicitly reject any target definition that exposes Option Bytes or EEPROM
    // flash algorithms or NVM regions (e.g. from a future target-gen regeneration).
    for algo in &target.flash_algorithms {
        let r = &algo.flash_properties.address_range;
        if let Some(label) = overlaps_forbidden_nvm(r.start, r.end) {
            bail!(
                "target {} exposes an {label} flash algorithm {} ({:#x}..{:#x})",
                target.name,
                algo.name,
                r.start,
                r.end
            );
        }
    }
    for region in &target.memory_map {
        if let MemoryRegion::Nvm(nvm) = region
            && let Some(label) = overlaps_forbidden_nvm(nvm.range.start, nvm.range.end)
        {
            bail!(
                "target {} exposes an {label} NVM region {:?} ({:#x}..{:#x})",
                target.name,
                nvm.name,
                nvm.range.start,
                nvm.range.end
            );
        }
    }
    let ram_region = validate_ram_region(target)?;
    let raw_algo = validate_flash_algorithm(target)?;
    let assembled = FlashAlgorithm::assemble_from_raw(raw_algo, ram_region, target)
        .with_context(|| format!("assemble flash algorithm {FLASH_ALGO_NAME}"))?;
    validate_assembled_algorithm(&assembled)?;

    Ok(())
}

fn validate_flash_region(target: &Target) -> Result<&NvmRegion> {
    let flash_range = FLASH_BASE..FLASH_END;
    let overlapping: Vec<&NvmRegion> = target
        .memory_map
        .iter()
        .filter_map(MemoryRegion::as_nvm_region)
        .filter(|region| region.range.intersects_range(&flash_range))
        .collect();

    let [flash] = overlapping.as_slice() else {
        bail!(
            "expected exactly one NVM region covering {FLASH_BASE:#010x}..{FLASH_END:#010x}, found {}",
            overlapping.len()
        );
    };

    if flash.name.as_deref() != Some(FLASH_NAME)
        || flash.range != flash_range
        || flash.cores != [CORE_NAME]
        || flash.is_alias
        || !flash.access().boot
    {
        bail!("unexpected ordinary flash region geometry on {TARGET_NAME}: {flash:?}");
    }

    Ok(flash)
}

fn validate_ram_region(target: &Target) -> Result<&RamRegion> {
    let ram_regions: Vec<&RamRegion> = target
        .memory_map
        .iter()
        .filter_map(MemoryRegion::as_ram_region)
        .collect();

    let [ram] = ram_regions.as_slice() else {
        bail!(
            "expected exactly one RAM region on {TARGET_NAME}, found {}",
            ram_regions.len()
        );
    };

    if ram.name.as_deref() != Some(SRAM_NAME)
        || ram.range != (SRAM_BASE..SRAM_END)
        || ram.cores != [CORE_NAME]
        || ram.is_alias
    {
        bail!("unexpected SRAM region geometry on {TARGET_NAME}: {ram:?}");
    }

    Ok(ram)
}

fn validate_flash_algorithm(target: &Target) -> Result<&RawFlashAlgorithm> {
    let flash_range = FLASH_BASE..FLASH_END;
    let overlapping: Vec<&RawFlashAlgorithm> = target
        .flash_algorithms
        .iter()
        .filter(|algo| {
            algo.flash_properties
                .address_range
                .intersects_range(&flash_range)
        })
        .collect();

    let [algo] = overlapping.as_slice() else {
        bail!(
            "expected exactly one flash algorithm covering {FLASH_BASE:#010x}..{FLASH_END:#010x}, found {}",
            overlapping.len()
        );
    };

    let props = &algo.flash_properties;
    if algo.name != FLASH_ALGO_NAME
        || !algo.default
        || !(algo.cores.is_empty() || algo.cores == [CORE_NAME])
        || props.address_range != flash_range
        || props.page_size != FLASH_PAGE_SIZE
        || props.erased_byte_value != FLASH_ERASED_BYTE
        || props.sectors.len() != 1
        || props.sectors[0].address != 0
        || props.sectors[0].size != FLASH_SECTOR_SIZE
    {
        bail!("unexpected {FLASH_ALGO_NAME} flash algorithm geometry: {algo:?}");
    }

    Ok(algo)
}

fn validate_assembled_algorithm(assembled: &FlashAlgorithm) -> Result<()> {
    let ram = SRAM_BASE..SRAM_END;
    ensure!(
        ram.contains(&assembled.load_address)
            && assembled.stack_top <= SRAM_END
            && assembled
                .stack_top
                .checked_sub(assembled.stack_size)
                .is_some_and(|bottom| bottom >= assembled.load_address),
        "programmer or stack outside HK32 SRAM"
    );
    ensure!(
        !assembled.page_buffers.is_empty()
            && assembled
                .page_buffers
                .iter()
                .all(|&start| (SRAM_BASE..=SRAM_END - u64::from(FLASH_PAGE_SIZE)).contains(&start)),
        "no usable programmer buffers in SRAM"
    );
    let pages = (FLASH_BASE..FLASH_END).step_by(FLASH_PAGE_SIZE as usize);
    ensure!(
        assembled
            .iter_pages()
            .map(|p| (p.base_address, p.size))
            .eq(pages.clone().map(|start| (start, FLASH_PAGE_SIZE)))
            && assembled
                .iter_sectors()
                .map(|s| (s.base_address, s.size))
                .eq(pages.map(|start| (start, FLASH_SECTOR_SIZE))),
        "unexpected page or sector layout"
    );
    Ok(())
}

fn validate_staged_loader(loader: &FlashLoader, image: &[u8]) -> Result<()> {
    let chunks: Vec<(u64, &[u8])> = loader.data().collect();
    validate_staged_chunks(&chunks, image)
}

fn validate_staged_chunks(chunks: &[(u64, &[u8])], image: &[u8]) -> Result<()> {
    const REJECTED: [(&str, u64, u64); 3] = [
        ("Option Bytes", OPT_BYTES_START, OPT_BYTES_END),
        ("System Memory", SYSTEM_MEM_START, SYSTEM_MEM_END),
        ("EEPROM", EEPROM_START, EEPROM_END),
    ];
    for &(addr, data) in chunks {
        let end = addr
            .checked_add(data.len() as u64)
            .context("staged chunk address overflow")?;
        for (label, lo, hi) in REJECTED {
            ensure!(
                !overlaps_u64(addr, end, lo, hi),
                "refusing to stage write overlapping {label} ({addr:#010x}..{end:#010x})"
            );
        }
        ensure!(
            end <= PERIPH_START,
            "refusing to stage write overlapping peripheral space ({addr:#010x}..{end:#010x})"
        );
        ensure!(
            addr >= FLASH_BASE && end <= FLASH_END,
            "staged chunk {addr:#010x}..{end:#010x} outside main flash ({FLASH_BASE:#010x}..{FLASH_END:#010x})"
        );
    }
    ensure!(
        image.len() == FLASH_LEN && chunks == [(FLASH_BASE, image)],
        "expected one complete main flash image and no other staged writes"
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_wrong_core_or_visible_device_id() {
        assert!(check_identity(0x410c_c200, Some(0x1000_0003)).is_ok());
        assert!(check_identity(0x410c_c200, None).is_ok());
        assert!(check_identity(0x410f_c241, None).is_err());
        assert!(check_identity(0x410c_c200, Some(0x1000_0fff)).is_err());
    }

    use probe_rs::probe::{DebugProbe, DebugProbeError, ProbeFactory};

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
}
