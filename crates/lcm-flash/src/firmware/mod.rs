//! Firmware loading, dual-slot bundle packaging, and static Thumb-1 safety
//! verification for `HK32F030MF4P6` images.

pub mod audit;
pub mod dual_slot;
mod thumb;

use crate::chip::{
    FLASH_BASE, FLASH_END, FLASH_SIZE, MemoryArea, SRAM_BASE, SRAM_END, classify_range,
};
use anyhow::{Context, Result, bail, ensure};
use ihex::Record;
use std::{fs, path::Path};
use vesc_protocol::LeReader;

/// Loaded 16 KiB main-flash image padded with `0xff` and the byte length of the
/// populated prefix.
pub struct LoadedImage {
    /// Complete 16 KiB main-flash buffer (`0xff`-padded).
    pub bytes: [u8; FLASH_SIZE],
    /// Length in bytes of the populated prefix (`1..=FLASH_SIZE`).
    pub used_len: usize,
}

/// Load a standalone HK32F030M firmware from a raw `.bin` or Intel `.hex` file.
///
/// # Errors
///
/// Returns an error if the file cannot be read, is empty, exceeds main flash,
/// contains invalid Intel HEX, or targets any region outside main flash.
pub fn load_main_flash(path: &Path) -> Result<LoadedImage> {
    let raw = fs::read(path).with_context(|| format!("read {}", path.display()))?;
    ensure!(!raw.is_empty(), "{} is empty", path.display());
    let is_hex = path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("hex") || e.eq_ignore_ascii_case("ihex"))
        || raw.first() == Some(&b':');
    if is_hex {
        let text = std::str::from_utf8(&raw)
            .with_context(|| format!("{} is not valid UTF-8 Intel HEX", path.display()))?;
        parse_intel_hex(text)
    } else {
        load_raw_bin(&raw)
    }
}

/// Pad a `1..=16384`-byte raw binary to a full 16 KiB main-flash image.
///
/// # Errors
///
/// Returns an error if `raw` is empty or larger than [`FLASH_SIZE`].
pub fn load_raw_bin(raw: &[u8]) -> Result<LoadedImage> {
    ensure!(
        !raw.is_empty() && raw.len() <= FLASH_SIZE,
        "binary image size {} bytes must be within 1..={FLASH_SIZE}",
        raw.len()
    );
    let mut bytes = [0xffu8; FLASH_SIZE];
    bytes[..raw.len()].copy_from_slice(raw);
    Ok(LoadedImage {
        bytes,
        used_len: raw.len(),
    })
}

/// Parse Intel HEX using the [`ihex`] crate and enforce that every byte and
/// start address falls strictly inside HK32F030MF4P6 main flash.
///
/// # Errors
///
/// Returns an error on malformed records, records after EOF, missing EOF,
/// overlapping bytes, empty images, or any address targeting Option Bytes,
/// System Memory, EEPROM, peripherals, or outside main flash.
pub fn parse_intel_hex(text: &str) -> Result<LoadedImage> {
    let mut bytes = [0xffu8; FLASH_SIZE];
    let mut written = [false; FLASH_SIZE];
    let mut upper_base: u64 = 0;
    let mut saw_eof = false;
    let mut max_end: usize = 0;

    for (line_idx, raw_line) in text.lines().enumerate() {
        let line_no = line_idx + 1;
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        ensure!(
            !saw_eof,
            "Intel HEX line {line_no}: unexpected record after EOF"
        );
        let record = Record::from_record_string(line)
            .with_context(|| format!("Intel HEX line {line_no}: {line:?}"))?;

        match record {
            Record::Data { offset, value } => {
                if value.is_empty() {
                    continue;
                }
                let start = upper_base
                    .checked_add(u64::from(offset))
                    .context("Intel HEX address overflow")?;
                let seg_len =
                    u64::try_from(value.len()).context("Intel HEX segment length overflow")?;
                let end = start
                    .checked_add(seg_len)
                    .context("Intel HEX segment end overflow")?;
                check_flash_range(line_no, start, end)?;
                let rel = usize::try_from(start - u64::from(FLASH_BASE))
                    .context("Intel HEX flash offset overflow")?;
                for (i, &b) in value.iter().enumerate() {
                    if written[rel + i] {
                        let off = u64::try_from(i).context("Intel HEX byte offset overflow")?;
                        bail!(
                            "Intel HEX line {line_no}: overlapping byte at {:#010x}",
                            start + off
                        );
                    }
                    bytes[rel + i] = b;
                    written[rel + i] = true;
                }
                max_end = max_end.max(rel + value.len());
            }
            Record::EndOfFile => {
                saw_eof = true;
            }
            Record::ExtendedSegmentAddress(seg) => {
                upper_base = u64::from(seg) << 4;
            }
            Record::ExtendedLinearAddress(hi) => {
                upper_base = u64::from(hi) << 16;
            }
            Record::StartLinearAddress(entry) => {
                let target = u64::from(entry & !1);
                check_flash_range(line_no, target, target + 2)?;
            }
            Record::StartSegmentAddress { .. } => {
                bail!("Intel HEX line {line_no}: unsupported Start Segment Address record (0x03)");
            }
        }
    }

    ensure!(saw_eof, "Intel HEX missing EOF record (:00000001FF)");
    ensure!(max_end > 0, "Intel HEX contains no flash data");
    Ok(LoadedImage {
        bytes,
        used_len: max_end,
    })
}

fn check_flash_range(line_no: usize, start: u64, end: u64) -> Result<()> {
    match classify_range(start, end) {
        MemoryArea::MainFlash => Ok(()),
        MemoryArea::OutsideFlash => bail!(
            "Intel HEX line {line_no}: address {start:#010x}..{end:#010x} is {}",
            MemoryArea::OutsideFlash
        ),
        area => {
            bail!("Intel HEX line {line_no}: address {start:#010x}..{end:#010x} targets {area}")
        }
    }
}

/// Basic Cortex-M0 vector table check for any standalone HK32F030M firmware
/// (regular C/ALCM firmware or Rust loader).
///
/// # Errors
///
/// Returns an error if the image is shorter than 8 bytes, the initial stack
/// pointer is not word-aligned inside SRAM, or the reset vector is not a Thumb
/// address inside main flash.
pub fn validate_standalone_vectors(image: &[u8]) -> Result<()> {
    let mut reader = LeReader::new(image);
    let sp = reader
        .read_u32()
        .ok()
        .context("standalone firmware image is too short for a Cortex-M0 vector table")?;
    let reset = reader
        .read_u32()
        .ok()
        .context("standalone firmware image is too short for a Cortex-M0 vector table")?;
    ensure!(
        (SRAM_BASE + 4..=SRAM_END).contains(&sp) && sp.is_multiple_of(4),
        "invalid initial stack pointer {sp:#010x} (expected word-aligned inside {SRAM_BASE:#010x}..={SRAM_END:#010x})"
    );
    let target = reset & !1;
    ensure!(
        reset & 1 == 1 && (FLASH_BASE + 8..FLASH_END).contains(&target),
        "invalid Reset vector {reset:#010x} (expected Thumb address inside {FLASH_BASE:#010x}..{FLASH_END:#010x})"
    );
    Ok(())
}

#[cfg(test)]
mod tests;
