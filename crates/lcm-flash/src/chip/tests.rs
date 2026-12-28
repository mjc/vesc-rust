use super::*;

#[test]
fn classifies_hk32_memory_areas_and_boundaries() {
    assert_eq!(
        classify_range(u64::from(FLASH_BASE), u64::from(FLASH_END)),
        MemoryArea::MainFlash
    );
    assert_eq!(
        classify_range(u64::from(FLASH_BASE) - 1, u64::from(FLASH_BASE) + 1),
        MemoryArea::OutsideFlash
    );
    assert_eq!(
        classify_range(u64::from(FLASH_END) - 1, u64::from(FLASH_END) + 1),
        MemoryArea::OutsideFlash
    );
    assert_eq!(
        classify_range(u64::from(SRAM_BASE), u64::from(SRAM_END)),
        MemoryArea::OutsideFlash
    );
    // Option Bytes sit inside the broader System Memory address window and must win priority.
    assert_eq!(
        classify_range(u64::from(OPT_BYTES_BASE), u64::from(OPT_BYTES_WORD_END)),
        MemoryArea::OptionBytes
    );
    assert_eq!(
        classify_range(
            u64::from(OPT_BYTES_WORD_END) - 1,
            u64::from(OPT_BYTES_WORD_END) + 1
        ),
        MemoryArea::OptionBytes
    );
    assert_eq!(
        classify_range(
            u64::from(OPT_BYTES_WORD_END),
            u64::from(OPT_BYTES_WORD_END) + 4
        ),
        MemoryArea::SystemMemory
    );
    assert_eq!(
        classify_range(u64::from(SYSTEM_MEM_START), u64::from(OPT_BYTES_BASE)),
        MemoryArea::SystemMemory
    );
    assert_eq!(
        classify_range(u64::from(SYSTEM_MEM_START), u64::from(SYSTEM_MEM_END)),
        MemoryArea::OptionBytes
    );
    assert_eq!(
        classify_range(u64::from(EEPROM_START), u64::from(EEPROM_END)),
        MemoryArea::Eeprom
    );
    assert_eq!(
        classify_range(u64::from(EEPROM_START) - 1, u64::from(EEPROM_START) + 1),
        MemoryArea::Eeprom
    );
    assert_eq!(
        classify_range(u64::from(PERIPH_START) - 1, u64::from(PERIPH_START) + 1),
        MemoryArea::Peripherals
    );
    assert_eq!(
        classify_range(u64::from(PERIPH_START), u64::from(PERIPH_START) + 4),
        MemoryArea::Peripherals
    );

    assert!(MemoryArea::OptionBytes.to_string().contains("Option Bytes"));
    assert!(
        MemoryArea::SystemMemory
            .to_string()
            .contains("System Memory")
    );
    assert!(MemoryArea::Eeprom.to_string().contains("EEPROM"));
    assert!(
        MemoryArea::Peripherals
            .to_string()
            .contains("peripheral space")
    );
    assert!(
        MemoryArea::OutsideFlash
            .to_string()
            .contains("outside HK32 main flash")
    );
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
