use super::*;
use crate::hk32::{
    EEPROM_END, EEPROM_START, FLASH_BASE, FLASH_END, MemoryArea, OPT_BYTES_BASE,
    OPT_BYTES_WORD_END, PERIPH_START, SRAM_BASE, SRAM_END, SYSTEM_MEM_END, SYSTEM_MEM_START,
    classify_range,
};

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
