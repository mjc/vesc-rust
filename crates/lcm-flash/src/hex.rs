//! Raw `.bin` and Intel `.hex` image loader with strict main-flash bounds checking.
//!
//! Rejects any data byte or start address outside `HK32F030MF4P6` main flash
//! (`0x0800_0000..0x0800_4000`), calling out Option Bytes, System Memory,
//! EEPROM, and peripheral register space explicitly.

use crate::hk32::{
    EEPROM_END, EEPROM_START, FLASH_BASE, FLASH_END, FLASH_SIZE, OPT_BYTES_BASE,
    OPT_BYTES_WORD_END, PERIPH_START, SRAM_BASE, SRAM_END, SYSTEM_MEM_END, SYSTEM_MEM_START,
    overlaps_u64,
};
use anyhow::{Context, Result, bail, ensure};
use std::{fs, path::Path};

/// Loaded 16 KiB main-flash image padded with `0xff` and the byte length of the
/// populated prefix.
pub struct LoadedImage {
    pub bytes: [u8; FLASH_SIZE],
    pub used_len: usize,
}

/// Load a standalone HK32F030M firmware from a raw `.bin` or Intel `.hex` file.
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

fn decode_hex_record(line_no: usize, line: &str) -> Result<(u64, u8, Vec<u8>)> {
    let hex = line
        .strip_prefix(':')
        .with_context(|| format!("Intel HEX line {line_no}: missing leading ':'"))?;
    ensure!(
        hex.len() >= 10 && hex.len().is_multiple_of(2),
        "Intel HEX line {line_no}: malformed record length"
    );

    let mut rec = Vec::with_capacity(hex.len() / 2);
    for chunk in hex.as_bytes().as_chunks::<2>().0 {
        let s = std::str::from_utf8(chunk)
            .with_context(|| format!("Intel HEX line {line_no}: non-ASCII hex"))?;
        let byte = u8::from_str_radix(s, 16)
            .with_context(|| format!("Intel HEX line {line_no}: invalid hex byte {s:?}"))?;
        rec.push(byte);
    }
    let checksum: u8 = rec.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    ensure!(
        checksum == 0,
        "Intel HEX line {line_no}: bad record checksum"
    );

    let count = usize::from(rec[0]);
    ensure!(
        rec.len() == count + 5,
        "Intel HEX line {line_no}: byte count {count} does not match record length"
    );
    let addr16 = u64::from(u16::from_be_bytes([rec[1], rec[2]]));
    let rec_type = rec[3];
    Ok((addr16, rec_type, rec[4..4 + count].to_vec()))
}

/// Parse Intel HEX and enforce that every byte falls inside main flash only.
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
        let (addr16, rec_type, data) = decode_hex_record(line_no, line)?;
        let count = data.len();

        match rec_type {
            0x00 => {
                if count == 0 {
                    continue;
                }
                let start = upper_base
                    .checked_add(addr16)
                    .context("Intel HEX address overflow")?;
                let end = start
                    .checked_add(count as u64)
                    .context("Intel HEX segment end overflow")?;
                check_flash_range(line_no, start, end)?;
                let rel = usize::try_from(start - u64::from(FLASH_BASE))
                    .context("Intel HEX flash offset overflow")?;
                for (i, &b) in data.iter().enumerate() {
                    ensure!(
                        !written[rel + i],
                        "Intel HEX line {line_no}: overlapping byte at {:#010x}",
                        start + i as u64
                    );
                    bytes[rel + i] = b;
                    written[rel + i] = true;
                }
                max_end = max_end.max(rel + count);
            }
            0x01 => {
                ensure!(
                    count == 0,
                    "Intel HEX line {line_no}: EOF record must have 0 data bytes"
                );
                saw_eof = true;
            }
            0x02 => {
                ensure!(
                    count == 2,
                    "Intel HEX line {line_no}: extended segment address must be 2 bytes"
                );
                upper_base = u64::from(u16::from_be_bytes([data[0], data[1]])) << 4;
            }
            0x04 => {
                ensure!(
                    count == 2,
                    "Intel HEX line {line_no}: extended linear address must be 2 bytes"
                );
                upper_base = u64::from(u16::from_be_bytes([data[0], data[1]])) << 16;
            }
            0x05 => {
                ensure!(
                    count == 4,
                    "Intel HEX line {line_no}: start linear address must be 4 bytes"
                );
                let entry = u64::from(u32::from_be_bytes([data[0], data[1], data[2], data[3]]));
                check_flash_range(line_no, entry & !1, (entry & !1) + 2)?;
            }
            other => bail!("Intel HEX line {line_no}: unsupported record type {other:#04x}"),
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
    if overlaps_u64(
        start,
        end,
        u64::from(OPT_BYTES_BASE),
        u64::from(OPT_BYTES_WORD_END),
    ) {
        bail!(
            "Intel HEX line {line_no}: address {start:#010x}..{end:#010x} targets HK32 Option Bytes ({OPT_BYTES_BASE:#010x}..{OPT_BYTES_WORD_END:#010x})"
        );
    }
    if overlaps_u64(
        start,
        end,
        u64::from(SYSTEM_MEM_START),
        u64::from(SYSTEM_MEM_END),
    ) {
        bail!(
            "Intel HEX line {line_no}: address {start:#010x}..{end:#010x} targets System Memory ({SYSTEM_MEM_START:#010x}..{SYSTEM_MEM_END:#010x})"
        );
    }
    if overlaps_u64(start, end, u64::from(EEPROM_START), u64::from(EEPROM_END)) {
        bail!(
            "Intel HEX line {line_no}: address {start:#010x}..{end:#010x} targets EEPROM ({EEPROM_START:#010x}..{EEPROM_END:#010x})"
        );
    }
    if end > u64::from(PERIPH_START) {
        bail!(
            "Intel HEX line {line_no}: address {start:#010x}..{end:#010x} targets peripheral register space (>= {PERIPH_START:#010x})"
        );
    }
    ensure!(
        start >= u64::from(FLASH_BASE) && end <= u64::from(FLASH_END),
        "Intel HEX line {line_no}: address {start:#010x}..{end:#010x} is outside HK32 main flash ({FLASH_BASE:#010x}..{FLASH_END:#010x})"
    );
    Ok(())
}

/// Basic Cortex-M0 vector table check for any standalone HK32F030M firmware
/// (regular C/ALCM firmware or Rust loader).
pub fn validate_standalone_vectors(image: &[u8]) -> Result<()> {
    ensure!(
        image.len() >= 8,
        "standalone firmware image is too short for a Cortex-M0 vector table"
    );
    let sp = u32::from_le_bytes(image[0..4].try_into().unwrap());
    let reset = u32::from_le_bytes(image[4..8].try_into().unwrap());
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
mod tests {
    use super::*;

    fn hex_record(addr: u16, rec_type: u8, data: &[u8]) -> String {
        let mut bytes = vec![u8::try_from(data.len()).unwrap()];
        bytes.extend_from_slice(&addr.to_be_bytes());
        bytes.push(rec_type);
        bytes.extend_from_slice(data);
        let sum = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        bytes.push(sum.wrapping_neg());
        let mut out = String::from(":");
        for b in bytes {
            use std::fmt::Write as _;
            let _ = write!(out, "{b:02X}");
        }
        out
    }

    #[test]
    fn parses_main_flash_intel_hex_and_pads_rest_with_ff() -> Result<()> {
        let mut payload = Vec::new();
        payload.extend_from_slice(&SRAM_END.to_le_bytes());
        payload.extend_from_slice(&(FLASH_BASE + 9).to_le_bytes());
        payload.extend_from_slice(&[0xfe, 0xe7]);
        let doc = [
            hex_record(0, 0x04, &0x0800u16.to_be_bytes()),
            hex_record(0, 0x00, &payload),
            hex_record(0, 0x01, &[]),
        ]
        .join("\n");
        let loaded = parse_intel_hex(&doc)?;
        assert_eq!(loaded.used_len, payload.len());
        assert_eq!(&loaded.bytes[..payload.len()], payload.as_slice());
        assert!(loaded.bytes[payload.len()..].iter().all(|&b| b == 0xff));
        validate_standalone_vectors(&loaded.bytes)?;
        Ok(())
    }

    #[test]
    fn rejects_option_bytes_system_memory_eeprom_and_peripherals_in_hex() {
        for (upper, addr, expected) in [
            (0x1fffu16, 0xf800u16, "Option Bytes"),
            (0x1fffu16, 0xe000u16, "System Memory"),
            (0x0c00u16, 0x0000u16, "EEPROM"),
            (0x4002u16, 0x2008u16, "peripheral"),
            (0x0800u16, 0x4000u16, "outside HK32 main flash"),
        ] {
            let doc = [
                hex_record(0, 0x04, &upper.to_be_bytes()),
                hex_record(addr, 0x00, &[0xaa, 0x55]),
                hex_record(0, 0x01, &[]),
            ]
            .join("\n");
            let err = parse_intel_hex(&doc).err().expect("must reject");
            assert!(
                err.to_string().contains(expected),
                "expected {expected:?} in {err:#}"
            );
        }
    }
}
