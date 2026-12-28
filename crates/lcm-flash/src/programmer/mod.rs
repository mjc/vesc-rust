//! Guarded flash-programming workflows and hardware transports (SWD, UART, BLE).

pub mod ble;
pub mod swd;
pub mod uart;

use crate::chip::{FLASH_SIZE, OptionBytes, WriteProtection};
use anyhow::{Context, Result, ensure};
use sha2::{Digest, Sha256};
use std::{fs, io::Write, path::Path};

/// Hardware-independent interface to an HK32F030MF4P6 target's main flash.
pub trait FlashDevice {
    /// Read all 16 KiB of main flash.
    ///
    /// # Errors
    ///
    /// Returns an error if the probe or transport cannot read main flash.
    fn read_flash(&mut self) -> Result<Vec<u8>>;
    /// Read the raw `FLASH_WRPR` write-protection register.
    ///
    /// # Errors
    ///
    /// Returns an error if `FLASH_WRPR` cannot be read.
    fn protection(&mut self) -> Result<u32>;
    /// Read `FLASH_OBR` and all 6 Option Byte words (`OB0..OB5`).
    ///
    /// # Errors
    ///
    /// Returns an error if `FLASH_OBR` or any Option Byte word cannot be read.
    fn option_bytes(&mut self) -> Result<OptionBytes>;
    /// Halt the Cortex-M0 core so memory contents cannot change during checks.
    ///
    /// # Errors
    ///
    /// Returns an error if the core fails to halt before the timeout.
    fn halt(&mut self) -> Result<()>;
    /// Erase and program all 16 KiB of main flash without touching Option Bytes.
    ///
    /// # Errors
    ///
    /// Returns an error if staging, erasing, programming, or verification fails.
    fn program(&mut self, image: &[u8]) -> Result<()>;
    /// Reset and halt the core after post-write verification succeeds.
    ///
    /// # Errors
    ///
    /// Returns an error if the reset fails.
    fn reset_after_verify(&mut self) -> Result<()>;
}

/// Compute the lowercase hex SHA-256 digest of `bytes`.
#[must_use]
pub fn digest(bytes: &[u8]) -> String {
    hex::encode(Sha256::digest(bytes))
}

/// Atomically write a full 16 KiB image to a new owner-only file without
/// clobbering any existing file.
///
/// # Errors
///
/// Returns an error if `bytes` is not [`FLASH_SIZE`] bytes, I/O fails, readback
/// differs, or `path` already exists.
pub fn save(path: &Path, bytes: &[u8]) -> Result<()> {
    ensure!(bytes.len() == FLASH_SIZE, "expected a full 16 KiB image");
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

/// Halt the target, take two matching reads of main flash, and save to a new
/// private file at `path`.
///
/// # Errors
///
/// Returns an error if halting fails, the two reads differ, or saving fails.
pub fn backup(device: &mut impl FlashDevice, path: &Path) -> Result<()> {
    device.halt().context("cannot halt target before backup")?;
    let bytes = device.read_flash()?;
    ensure!(
        device.read_flash()? == bytes,
        "unstable flash reads, backup cancelled"
    );
    save(path, &bytes)?;
    println!("Saved 16 KiB of main flash. SHA-256 {}", digest(&bytes));
    Ok(())
}

/// Compare all 16 KiB of main flash against `expected`.
///
/// # Errors
///
/// Returns an error if `expected` is not [`FLASH_SIZE`] bytes or flash differs.
pub fn verify(device: &mut impl FlashDevice, expected: &[u8]) -> Result<()> {
    ensure!(expected.len() == FLASH_SIZE, "expected a 16 KiB image");
    ensure!(
        device.read_flash()? == expected,
        "main flash differs from the supplied image"
    );
    Ok(())
}

/// Guarded full main-flash replacement requiring a matching pre-erase backup,
/// unlocked Option Bytes, unprotected `FLASH_WRPR`, and post-write verification.
///
/// # Errors
///
/// Returns an error if any size, Option Byte, protection, pre-erase match,
/// programming, readback, post-write Option Byte stability, or reset check fails.
pub fn write_flash(device: &mut impl FlashDevice, expected: &[u8], new: &[u8]) -> Result<()> {
    replace_checked(device, Some(expected), new)
}

/// Replace main flash without requiring a pre-erase image match (for recovering
/// a chip whose previous flash write was interrupted mid-erase). All Option
/// Byte, write-protection, and post-write 16 KiB readback checks still apply.
///
/// # Errors
///
/// Returns an error if any size, Option Byte, protection, programming, readback,
/// post-write Option Byte stability, or reset check fails.
pub fn recover_flash(device: &mut impl FlashDevice, new: &[u8]) -> Result<()> {
    replace_checked(device, None, new)
}

fn replace_checked(
    device: &mut impl FlashDevice,
    expected: Option<&[u8]>,
    new: &[u8],
) -> Result<()> {
    ensure!(
        new.len() == FLASH_SIZE,
        "expected a full 16 KiB replacement"
    );
    if let Some(expected) = expected {
        ensure!(expected.len() == FLASH_SIZE, "expected a 16 KiB backup");
    }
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
    if let Some(expected) = expected {
        verify(device, expected).context("current backup must match before erase")?;
        if expected == new {
            println!("Already verified. No writes needed.");
            return Ok(());
        }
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
