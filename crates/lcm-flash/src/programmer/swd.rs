//! ST-Link SWD transport for the HK32F030MF4P6 target via `probe-rs`.

use crate::chip::{
    FLASH_BASE as HK32_FLASH_BASE, FLASH_OBR_ADDR, FLASH_SIZE as FLASH_LEN,
    FLASH_WRPR_ADDR as HK32_FLASH_WRPR_ADDR, MemoryArea, OptionBytes, SRAM_BASE as HK32_SRAM_BASE,
    SRAM_END as HK32_SRAM_END, classify_range,
};
use anyhow::{Context, Result, bail, ensure};
use probe_rs::config::{
    CoreType, MemoryRange, MemoryRegion, NvmRegion, RamRegion, RawFlashAlgorithm, Registry,
};
use probe_rs::flashing::{DownloadOptions, FlashAlgorithm, FlashLoader};
use probe_rs::probe::list::{Accessibility, Lister, ProbeListItem};
use probe_rs::probe::stlink::StLinkFactory;
use probe_rs::probe::{DebugProbeInfo, DebugProbeSelector, WireProtocol};
use probe_rs::{MemoryInterface, Permissions, Session, Target};
use std::time::Duration;

const fn widen_u32(value: u32) -> u64 {
    let [b0, b1, b2, b3] = value.to_le_bytes();
    u64::from_le_bytes([b0, b1, b2, b3, 0, 0, 0, 0])
}

const TARGET_NAME: &str = "HK32F030MF4P6";
const CORE_NAME: &str = "main";
const FLASH_NAME: &str = "FLASH";
const FLASH_ALGO_NAME: &str = "hk32f030mxx_16";
const FLASH_BASE: u64 = widen_u32(HK32_FLASH_BASE);
const FLASH_END: u64 = FLASH_BASE + widen_u32(hk32f030m::memory::FLASH_SIZE_U32);
const FLASH_PAGE_SIZE: u32 = 0x80;
const FLASH_SECTOR_SIZE: u64 = 0x80;
const FLASH_ERASED_BYTE: u8 = 0xaa;
const SRAM_NAME: &str = "SRAM";
const SRAM_BASE: u64 = widen_u32(HK32_SRAM_BASE);
const SRAM_END: u64 = widen_u32(HK32_SRAM_END);
const FLASH_WRPR_ADDR: u64 = widen_u32(HK32_FLASH_WRPR_ADDR);
const OPT_BYTES_START: u64 = widen_u32(crate::chip::OPT_BYTES_BASE);

const _: () = assert!(FLASH_LEN == 16_384 && hk32f030m::memory::FLASH_SIZE_U32 == 16_384);
const _: () = assert!(FLASH_PAGE_SIZE == 128 && hk32f030m::memory::PAGE_SIZE == 128);

fn overlaps_forbidden_nvm(start: u64, end: u64) -> Option<&'static str> {
    match classify_range(start, end) {
        MemoryArea::OptionBytes => Some("Option Byte"),
        MemoryArea::Eeprom => Some("EEPROM"),
        _ => None,
    }
}

/// Conservative SWD clock supported by ST-Link V2 (`Hz400000`) and capped on V3.
const SWD_SPEED_KHZ: u32 = 400;
const HALT_TIMEOUT: Duration = Duration::from_millis(500);

pub(super) const STLINK_USB_VID: u16 = 0x0483;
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
#[must_use]
pub fn list() -> Vec<String> {
    let probes = Lister::new().list_all();
    stlink_selectors(&probes)
}

/// Validates HK32F030MF4P6 geometry, assembles `hk32f030mxx_16`, and stages an
/// exact 16,384-byte ordinary flash image at `0x08000000` without hardware access.
///
/// # Errors
///
/// Returns an error if `image` is not 16 KiB, target geometry fails checks, or
/// staged writes escape main flash.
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
    ///
    /// # Errors
    ///
    /// Returns an error if `selector` is invalid, no unique accessible probe
    /// matches, SWD configuration fails, or the target fails core/ID checks.
    pub fn connect(selector: &str) -> Result<Self> {
        let parsed = parse_and_validate_selector(selector)?;
        eprintln!(
            "Keep bench power stable through reset. If power depends on the button, hold it until the command exits."
        );
        let probes = Lister::new().list_with_access(None);
        let index = select_unique_stlink(&parsed, &probes)?;
        let info = &probes[index].info;

        let mut probe = info.open().with_context(|| {
            format!(
                "open ST-Link probe {parsed}; probe-rs requires ST-Link V2 firmware >= J26 or V3 >= J3 (older V2 clones may need a firmware update, and no other tool may hold the probe)"
            )
        })?;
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
            .with_context(|| {
                format!(
                    "attach to {TARGET_NAME} over SWD; hold bench power through reset and check SWD wiring (PD5 SWDIO, PB5 SWCLK, GND, VDD)"
                )
            })?;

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
pub(super) fn check_identity(cpuid: u32, id: Option<u32>) -> Result<()> {
    ensure!(
        cpuid & 0xff00_fff0 == 0x4100_c200,
        "expected ARM Cortex-M0, got CPUID {cpuid:#010x}"
    );
    if let Some(raw) = id {
        ensure!(raw & 0xfff == 3, "unexpected DBGMCU_IDCODE {raw:#010x}");
    }
    Ok(())
}

impl super::FlashDevice for StLink {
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
            let addr =
                OPT_BYTES_START + u64::try_from(i).context("option byte index overflow")? * 4;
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

pub(super) fn stlink_selectors(probes: &[DebugProbeInfo]) -> Vec<String> {
    probes
        .iter()
        .filter(|info| info.is_probe_type::<StLinkFactory>())
        .map(|info| DebugProbeSelector::from(info).to_string())
        .collect()
}

pub(super) fn parse_and_validate_selector(selector: &str) -> Result<DebugProbeSelector> {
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

pub(super) fn select_unique_stlink(
    selector: &DebugProbeSelector,
    probes: &[ProbeListItem],
) -> Result<usize> {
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

pub(super) fn prepare_plan(image: &[u8]) -> Result<(Target, usize, FlashLoader)> {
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

pub(super) fn load_and_validate_target() -> Result<Target> {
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

pub(super) fn validate_target(target: &Target) -> Result<()> {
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

pub(super) fn validate_flash_algorithm(target: &Target) -> Result<&RawFlashAlgorithm> {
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
    let pages = (FLASH_BASE..FLASH_END).step_by(hk32f030m::memory::PAGE_SIZE);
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

pub(super) fn validate_staged_loader(loader: &FlashLoader, image: &[u8]) -> Result<()> {
    let chunks: Vec<(u64, &[u8])> = loader.data().collect();
    validate_staged_chunks(&chunks, image)
}

pub(super) fn validate_staged_chunks(chunks: &[(u64, &[u8])], image: &[u8]) -> Result<()> {
    for &(addr, data) in chunks {
        let len = u64::try_from(data.len()).context("staged chunk length overflow")?;
        let end = addr
            .checked_add(len)
            .context("staged chunk address overflow")?;
        match classify_range(addr, end) {
            MemoryArea::MainFlash => {}
            MemoryArea::OutsideFlash => bail!(
                "staged chunk {addr:#010x}..{end:#010x} is {}",
                MemoryArea::OutsideFlash
            ),
            area => {
                bail!("refusing to stage write overlapping {area} ({addr:#010x}..{end:#010x})")
            }
        }
    }
    ensure!(
        image.len() == FLASH_LEN && chunks == [(FLASH_BASE, image)],
        "expected one complete main flash image and no other staged writes"
    );
    Ok(())
}

#[cfg(test)]
pub(super) mod test_consts {
    pub(crate) const TARGET_NAME: &str = super::TARGET_NAME;
    pub(crate) const CORE_NAME: &str = super::CORE_NAME;
    pub(crate) const FLASH_NAME: &str = super::FLASH_NAME;
    pub(crate) const FLASH_ALGO_NAME: &str = super::FLASH_ALGO_NAME;
    pub(crate) const FLASH_BASE: u64 = super::FLASH_BASE;
    pub(crate) const FLASH_END: u64 = super::FLASH_END;
    pub(crate) const FLASH_LEN: usize = super::FLASH_LEN;
    pub(crate) const SRAM_BASE: u64 = super::SRAM_BASE;
    pub(crate) const OPT_BYTES_START: u64 = super::OPT_BYTES_START;
}
