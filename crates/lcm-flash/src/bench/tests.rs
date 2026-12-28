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

#[test]
fn write_protection_classifies_and_formats_register_values() {
    let open = WriteProtection::from(u32::MAX);
    assert_eq!(open.raw(), u32::MAX);
    assert!(open.is_unprotected());
    assert!(!open.is_loader_only());
    assert!(open.to_string().contains("0xffffffff"));
    assert!(open.to_string().contains("unprotected"));

    let loader = WriteProtection(LOADER_PROTECTED);
    assert_eq!(loader.raw(), LOADER_PROTECTED);
    assert!(!loader.is_unprotected());
    assert!(loader.is_loader_only());
    assert!(loader.to_string().contains("0xffff0000"));
    assert!(loader.to_string().contains("loader protected"));

    let other = WriteProtection(0xffff_fffe);
    assert!(!other.is_unprotected());
    assert!(!other.is_loader_only());
    assert!(other.to_string().contains("unexpected"));
}

#[test]
fn option_bytes_decodes_fields_and_formats_summary() {
    let ob = OptionBytes {
        obr: 0,
        words: [
            0x00ff_55aa, // RDP=0xaa (unlocked), USER=0xff (IWDG_SW=1)
            0xed12_cb34, // DATA0=0x34, DATA1=0x12
            0xaa55_ff00, // WRP0=0x00 (protected), WRP1=0x55 (partial)
            0x00ff_00ff, // WRP2=0xff (unprotected), WRP3=0xff (unprotected)
            0xdead_beef,
            0xcafe_babe,
        ],
    };
    assert_eq!(ob.ob0(), 0x00ff_55aa);
    assert_eq!(ob.ob1(), 0xed12_cb34);
    assert_eq!(ob.ob2(), 0xaa55_ff00);
    assert_eq!(ob.ob3(), 0x00ff_00ff);
    assert_eq!(ob.ob4(), 0xdead_beef);
    assert_eq!(ob.ob5(), 0xcafe_babe);
    assert_eq!(ob.rdp_byte(), 0xaa);
    assert_eq!(ob.user_byte(), 0xff);
    assert!(ob.iwdg_sw());
    assert_eq!(ob.data_bytes(), [0x34, 0x12]);
    assert_eq!(ob.wrp_bytes(), [0x00, 0x55, 0xff, 0xff]);

    let summary = ob.format_summary();
    for needle in [
        "FLASH_OBR = 0x00000000",
        "RDP0 (unlocked)",
        "OB0 (0x1ffff800) = 0x00ff55aa",
        "unlocked (RDP0)",
        "USER = 0xff [ok]",
        "IWDG_SW (software)",
        "OB1 (0x1ffff804) = 0xed12cb34",
        "DATA0 = 0x34 [ok], DATA1 = 0x12 [ok]",
        "OB2 (0x1ffff808) = 0xaa55ff00",
        "WRP0 = 0x00 protected [ok]",
        "WRP1 = 0x55 partial [ok]",
        "OB3 (0x1ffff80c) = 0x00ff00ff",
        "WRP2 = 0xff unprotected [ok]",
        "WRP3 = 0xff unprotected [ok]",
        "OB4 (0x1ffff810) = 0xdeadbeef",
        "disabled (default IWDG reload)",
        "OB5 (0x1ffff814) = 0xcafebabe",
        "CPU debug clock enabled",
    ] {
        assert!(
            summary.contains(needle),
            "missing {needle:?} in:\n{summary}"
        );
    }

    let hw_wdg = OptionBytes {
        obr: OBR_RDPRT1 | OBR_OPTERR,
        words: [
            0x01fe_33cc, // USER=0xfe (IWDG_SW=0)
            0xaa55_55aa,
            0xff00_ff00,
            0x00ff_00ff,
            0x5b1e_0abc,
            0x12de_369c,
        ],
    };
    assert_eq!(hw_wdg.user_byte(), 0xfe);
    assert!(!hw_wdg.iwdg_sw());
    let hw_summary = hw_wdg.format_summary();
    for needle in [
        "RDP1 (read-protected)",
        "OPTERR",
        "IWDG_HW (hardware always-on)",
        "first 8 KiB protected",
        "enabled (custom hardware IWDG reload)",
        "IWDG_RL_IV = 0xabc",
        "LSI follows LSION in Stop/Standby",
        "CPU debug clock disabled",
    ] {
        assert!(
            hw_summary.contains(needle),
            "missing {needle:?} in:\n{hw_summary}"
        );
    }
}
