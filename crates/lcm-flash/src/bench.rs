//! SWD workflow independent of the connected probe.
use anyhow::{Context, Result, ensure};
use sha2::{Digest, Sha256};
use std::{fs, io::Write, path::Path};

pub const SIZE: usize = 16384;
pub const LOADER_PROTECTED: u32 = 0xffff_0000;

pub trait Device {
    fn read_flash(&mut self) -> Result<Vec<u8>>;
    fn protection(&mut self) -> Result<u32>;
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
    ensure!(
        device.protection()? == u32::MAX,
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
    device
        .reset_after_verify()
        .context("flash verified, target reset failed")?;
    println!("Verified all 16 KiB. SHA-256 {}", digest(new));
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;

    struct Fake {
        bytes: Vec<u8>,
        protection: u32,
        halted: bool,
        writes: usize,
        resets: usize,
        reads: usize,
        corrupt_at: Option<usize>,
    }
    impl Default for Fake {
        fn default() -> Self {
            Self {
                bytes: vec![0x45; SIZE],
                protection: u32::MAX,
                halted: false,
                writes: 0,
                resets: 0,
                reads: 0,
                corrupt_at: None,
            }
        }
    }
    impl Device for Fake {
        fn read_flash(&mut self) -> Result<Vec<u8>> {
            self.reads += 1;
            if self.corrupt_at == Some(self.reads) {
                self.bytes[SIZE - 1] ^= 1;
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
        fn reset_after_verify(&mut self) -> Result<()> {
            self.resets += 1;
            Ok(())
        }
        fn program(&mut self, image: &[u8]) -> Result<()> {
            self.writes += 1;
            self.bytes.copy_from_slice(image);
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
        let after = vec![2; SIZE];
        for wrp in [0, LOADER_PROTECTED, 0xffff_fffe] {
            device.protection = wrp;
            assert!(replace(&mut device, &before, &after).is_err());
        }
        device.protection = u32::MAX;
        assert!(replace(&mut device, &before, &after[..SIZE - 1]).is_err());
        assert!(replace(&mut device, &before[..SIZE - 1], &after).is_err());
        device.bytes[SIZE - 1] ^= 1;
        assert!(replace(&mut device, &before, &after).is_err());
        assert_eq!(device.writes, 0);
    }

    #[test]
    fn reads_the_whole_chip_back_and_rejects_a_mismatch() -> Result<()> {
        let mut device = Fake::default();
        let before = device.bytes.clone();
        let after = vec![2; SIZE];
        replace(&mut device, &before, &after)?;
        assert_eq!(device.writes, 1);
        assert_eq!(device.resets, 1);
        assert_eq!(device.bytes, after);
        assert!(device.reads >= 2);
        device.corrupt_at = Some(device.reads + 2);
        assert!(replace(&mut device, &after, &before).is_err());
        assert_eq!(device.writes, 2);
        assert_eq!(device.resets, 1);
        Ok(())
    }
}
