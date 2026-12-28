//! SWD workflow independent of the connected probe.
use crate::hk32::{
    FLASH_SIZE as SIZE, LOADER_PROTECTED, OBR_OPTERR, OBR_RDPRT1, OBR_RDPRT2, OPT_BYTES_BASE,
    RDP_UNLOCKED_HALFWORD,
};
use anyhow::{Context, Result, ensure};
use sha2::{Digest, Sha256};
use std::{fmt, fs, io::Write, path::Path};

/// Decoded snapshot of the `FLASH_WRPR` write-protection register.
///
/// Each bit covers a flash write-protection group where `1` means writable and
/// `0` means write-protected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WriteProtection(pub u32);

impl WriteProtection {
    /// Returns the raw `FLASH_WRPR` register value.
    #[allow(dead_code)]
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }

    /// Whether all main flash is writable (`FLASH_WRPR == 0xffff_ffff`).
    #[must_use]
    pub const fn is_unprotected(self) -> bool {
        self.0 == u32::MAX
    }

    /// Whether only the 8 KiB loader region is write-protected (`0xffff_0000`).
    #[must_use]
    pub const fn is_loader_only(self) -> bool {
        self.0 == LOADER_PROTECTED
    }
}

impl From<u32> for WriteProtection {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

impl fmt::Display for WriteProtection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let status = if self.is_unprotected() {
            "main flash unprotected (UART updates remain disabled)"
        } else if self.is_loader_only() {
            "8 KiB loader protected (matches UART update requirement)"
        } else {
            "unexpected protection layout (SWD writes and UART updates blocked)"
        };
        write!(f, "FLASH_WRPR = {:#010x} ({status})", self.0)
    }
}

#[inline]
#[allow(clippy::cast_possible_truncation, dead_code)]
const fn option_byte(word: u32, shift: u32) -> u8 {
    ((word >> shift) & 0xff) as u8
}

#[allow(dead_code)]
const fn wrp_byte_status(byte: u8) -> &'static str {
    match byte {
        0xff => "unprotected",
        0x00 => "protected",
        _ => "partial",
    }
}

/// Snapshot of `FLASH_OBR` and the 6 HK32F030M Option Byte words at `0x1FFF_F800..0x1FFF_F818`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OptionBytes {
    pub obr: u32,
    pub words: [u32; 6],
}

#[allow(dead_code)] // Re-exported/called once lib.rs and main.rs consume the decoded Option Bytes API.
impl OptionBytes {
    /// Raw `OB0` word (`0x1FFF_F800`: `RDP` / `nRDP` / `USER` / `nUSER`).
    #[must_use]
    pub const fn ob0(self) -> u32 {
        self.words[0]
    }

    /// Raw `OB1` word (`0x1FFF_F804`: `DATA0` / `nDATA0` / `DATA1` / `nDATA1`).
    #[must_use]
    pub const fn ob1(self) -> u32 {
        self.words[1]
    }

    /// Raw `OB2` word (`0x1FFF_F808`: `WRP0` / `nWRP0` / `WRP1` / `nWRP1`).
    #[must_use]
    pub const fn ob2(self) -> u32 {
        self.words[2]
    }

    /// Raw `OB3` word (`0x1FFF_F80C`: `WRP2` / `nWRP2` / `WRP3` / `nWRP3`).
    #[must_use]
    pub const fn ob3(self) -> u32 {
        self.words[3]
    }

    /// Raw `OB4` word (`0x1FFF_F810`).
    #[must_use]
    pub const fn ob4(self) -> u32 {
        self.words[4]
    }

    /// Raw `OB5` word (`0x1FFF_F814`).
    #[must_use]
    pub const fn ob5(self) -> u32 {
        self.words[5]
    }

    /// Whether `FLASH_OBR.OPTERR` is set.
    #[must_use]
    pub const fn opterr(self) -> bool {
        (self.obr & OBR_OPTERR) != 0
    }

    /// Whether `FLASH_OBR.RDPRT1` is set.
    #[must_use]
    pub const fn rdprt1(self) -> bool {
        (self.obr & OBR_RDPRT1) != 0
    }

    /// Whether `FLASH_OBR.RDPRT2` is set.
    #[must_use]
    pub const fn rdprt2(self) -> bool {
        (self.obr & OBR_RDPRT2) != 0
    }

    /// Raw RDP halfword from `OB0` (`0x1FFF_F800`).
    #[must_use]
    pub const fn rdp_halfword(self) -> u32 {
        self.words[0] & 0xffff
    }

    /// Decoded `RDP` byte from `OB0` bits `7:0`.
    #[must_use]
    pub const fn rdp_byte(self) -> u8 {
        option_byte(self.words[0], 0)
    }

    /// Decoded `USER` option byte from `OB0` bits `23:16`.
    #[must_use]
    pub const fn user_byte(self) -> u8 {
        option_byte(self.words[0], 16)
    }

    /// Whether `USER.IWDG_SW` (bit `1 << 0`) selects software watchdog mode (`true`)
    /// rather than hardware watchdog mode (`false`).
    #[must_use]
    pub const fn iwdg_sw(self) -> bool {
        (self.user_byte() & (1 << 0)) != 0
    }

    /// Decoded `[DATA0, DATA1]` bytes from `OB1` (`0x1FFF_F804`).
    #[must_use]
    pub const fn data_bytes(self) -> [u8; 2] {
        [
            option_byte(self.words[1], 0),
            option_byte(self.words[1], 16),
        ]
    }

    /// Decoded `[WRP0, WRP1, WRP2, WRP3]` bytes from `OB2` and `OB3`.
    #[must_use]
    pub const fn wrp_bytes(self) -> [u8; 4] {
        [
            option_byte(self.words[2], 0),
            option_byte(self.words[2], 16),
            option_byte(self.words[3], 0),
            option_byte(self.words[3], 16),
        ]
    }

    /// Format raw register hex and plain-English status for `FLASH_OBR` and `OB0..OB5`.
    #[must_use]
    pub fn format_summary(&self) -> String {
        use fmt::Write as _;

        let obr_status = if self.opterr() {
            "OPTERR load error"
        } else if self.rdprt2() {
            "permanent RDP2"
        } else if self.rdprt1() {
            "RDP1 read-protected"
        } else {
            "OK"
        };
        let rdp_status = if self.rdprt2() {
            "permanent RDP2"
        } else if self.rdprt1() {
            "RDP1 read-protected"
        } else if self.rdp_halfword() == RDP_UNLOCKED_HALFWORD {
            "unlocked RDP0"
        } else {
            "non-canonical/locked RDP"
        };
        let iwdg_mode = if self.iwdg_sw() {
            "software"
        } else {
            "hardware"
        };
        let [data0, data1] = self.data_bytes();
        let [wrp0, wrp1, wrp2, wrp3] = self.wrp_bytes();

        let mut out = String::new();
        let _ = writeln!(
            out,
            "FLASH_OBR = {:#010x} (OPTERR={}, RDPRT1={}, RDPRT2={}; {obr_status})",
            self.obr,
            self.opterr(),
            self.rdprt1(),
            self.rdprt2(),
        );
        let _ = writeln!(
            out,
            "OB0 ({:#010x}) = {:#010x} (RDP={:#04x}, halfword={:#06x} {rdp_status}, USER={:#04x}, IWDG_SW={iwdg_mode})",
            OPT_BYTES_BASE,
            self.ob0(),
            self.rdp_byte(),
            self.rdp_halfword(),
            self.user_byte(),
        );
        let _ = writeln!(
            out,
            "OB1 ({:#010x}) = {:#010x} (DATA0={data0:#04x}, DATA1={data1:#04x})",
            OPT_BYTES_BASE + 0x04,
            self.ob1(),
        );
        let _ = writeln!(
            out,
            "OB2 ({:#010x}) = {:#010x} (WRP0={wrp0:#04x} {}, WRP1={wrp1:#04x} {})",
            OPT_BYTES_BASE + 0x08,
            self.ob2(),
            wrp_byte_status(wrp0),
            wrp_byte_status(wrp1),
        );
        let _ = writeln!(
            out,
            "OB3 ({:#010x}) = {:#010x} (WRP2={wrp2:#04x} {}, WRP3={wrp3:#04x} {})",
            OPT_BYTES_BASE + 0x0c,
            self.ob3(),
            wrp_byte_status(wrp2),
            wrp_byte_status(wrp3),
        );
        let _ = writeln!(
            out,
            "OB4 ({:#010x}) = {:#010x} (reserved/vendor word)",
            OPT_BYTES_BASE + 0x10,
            self.ob4(),
        );
        let _ = write!(
            out,
            "OB5 ({:#010x}) = {:#010x} (reserved/vendor word)",
            OPT_BYTES_BASE + 0x14,
            self.ob5(),
        );
        out
    }

    /// Verify the chip is at unlocked RDP0 with no option-byte load errors.
    pub fn verify_unlocked(self) -> Result<()> {
        ensure!(
            !self.rdprt2(),
            "permanent RDP2 protection is set (FLASH_OBR = {:#010x})",
            self.obr
        );
        ensure!(
            !self.rdprt1(),
            "RDP1 read protection is set; refusing silent mass-erase (FLASH_OBR = {:#010x})",
            self.obr
        );
        ensure!(
            !self.opterr(),
            "FLASH_OBR reports OPTERR option-byte load error (FLASH_OBR = {:#010x})",
            self.obr
        );
        ensure!(
            self.rdp_halfword() == RDP_UNLOCKED_HALFWORD,
            "Option Bytes RDP word at {OPT_BYTES_BASE:#010x} is not unlocked {RDP_UNLOCKED_HALFWORD:#06x} (got {:#010x})",
            self.words[0]
        );
        Ok(())
    }
}

pub trait Device {
    fn read_flash(&mut self) -> Result<Vec<u8>>;
    fn protection(&mut self) -> Result<u32>;
    fn option_bytes(&mut self) -> Result<OptionBytes>;
    fn halt(&mut self) -> Result<()>;
    fn program(&mut self, image: &[u8]) -> Result<()>;
    fn reset_after_verify(&mut self) -> Result<()>;
}

pub fn digest(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

pub fn save(path: &Path, bytes: &[u8]) -> Result<()> {
    ensure!(bytes.len() == SIZE, "expected a full 16 KiB image");
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut file = tempfile::NamedTempFile::new_in(parent)?;
    file.write_all(bytes)?;
    file.as_file().sync_all()?;
    ensure!(fs::read(file.path())? == bytes, "file readback differs");
    file.persist_noclobber(path)
        .map_err(|e| e.error)
        .with_context(|| format!("cannot create new private file {}", path.display()))?;
    Ok(())
}

pub fn backup(device: &mut impl Device, path: &Path) -> Result<()> {
    let bytes = device.read_flash()?;
    ensure!(
        device.read_flash()? == bytes,
        "unstable flash reads, backup cancelled"
    );
    save(path, &bytes)?;
    println!("Saved 16 KiB of main flash. SHA-256 {}", digest(&bytes));
    Ok(())
}

pub fn verify(device: &mut impl Device, expected: &[u8]) -> Result<()> {
    ensure!(expected.len() == SIZE, "expected a 16 KiB image");
    ensure!(
        device.read_flash()? == expected,
        "main flash differs from the supplied image"
    );
    Ok(())
}

pub fn replace(device: &mut impl Device, expected: &[u8], new: &[u8]) -> Result<()> {
    ensure!(new.len() == SIZE, "expected a full 16 KiB replacement");
    ensure!(expected.len() == SIZE, "expected a 16 KiB backup");
    // Freeze firmware before the last comparison. No application code may
    // run between checking the saved bytes and starting the erase.
    device
        .halt()
        .context("cannot halt target before erase checks")?;
    let before_ob = device
        .option_bytes()
        .context("cannot read Option Bytes before erase")?;
    before_ob
        .verify_unlocked()
        .context("refusing to flash with unsafe Option Bytes")?;
    ensure!(
        WriteProtection::from(device.protection()?).is_unprotected(),
        "main flash is write protected. No option bytes will be changed"
    );
    verify(device, expected).context("current backup must match before erase")?;
    if expected == new {
        println!("Already verified. No writes needed.");
        return Ok(());
    }
    device
        .program(new)
        .context("programming failed. Keep the spare isolated and retain the backup")?;
    verify(device, new).context("post-write readback failed")?;
    let after_ob = device
        .option_bytes()
        .context("cannot re-read Option Bytes after flashing")?;
    after_ob
        .verify_unlocked()
        .context("Option Bytes invalid after flashing; refusing to release reset")?;
    ensure!(
        after_ob == before_ob,
        "Option Bytes or FLASH_OBR changed during flashing; refusing to release reset"
    );
    device
        .reset_after_verify()
        .context("flash verified, target reset failed")?;
    println!("Verified all 16 KiB. SHA-256 {}", digest(new));
    Ok(())
}
#[cfg(test)]
mod tests;
