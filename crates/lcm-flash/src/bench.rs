//! SWD workflow independent of the connected probe.
use crate::hk32::{
    FLASH_SIZE as SIZE, OBR_OPTERR, OBR_RDPRT1, OBR_RDPRT2, OPT_BYTES_BASE, RDP_UNLOCKED_HALFWORD,
};
use anyhow::{Context, Result, ensure};
use sha2::{Digest, Sha256};
use std::{fs, io::Write, path::Path};

/// Snapshot of `FLASH_OBR` and the 6 HK32F030M Option Byte words at `0x1FFF_F800..0x1FFF_F818`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OptionBytes {
    pub obr: u32,
    pub words: [u32; 6],
}

impl OptionBytes {
    /// Whether `FLASH_OBR.OPTERR` is set.
    pub const fn opterr(self) -> bool {
        (self.obr & OBR_OPTERR) != 0
    }

    /// Whether `FLASH_OBR.RDPRT1` is set.
    pub const fn rdprt1(self) -> bool {
        (self.obr & OBR_RDPRT1) != 0
    }

    /// Whether `FLASH_OBR.RDPRT2` is set.
    pub const fn rdprt2(self) -> bool {
        (self.obr & OBR_RDPRT2) != 0
    }

    /// Raw RDP halfword from `OB0` (`0x1FFF_F800`).
    pub const fn rdp_halfword(self) -> u32 {
        self.words[0] & 0xffff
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
mod tests {
    use super::*;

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
                bytes: vec![0x45; SIZE],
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
        let after = vec![2; SIZE];
        for wrp in [0, crate::hk32::LOADER_PROTECTED, 0xffff_fffe] {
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

    #[test]
    fn refuses_locked_or_corrupt_option_bytes_and_blocks_reset_on_mutation() {
        let before = vec![0x45; SIZE];
        let after = vec![2; SIZE];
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
                replace(&mut device, &before, &after).is_err(),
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
        assert!(replace(&mut device, &before, &after).is_err());
        assert_eq!(device.writes, 1);
        assert_eq!(device.resets, 0);
    }
}
