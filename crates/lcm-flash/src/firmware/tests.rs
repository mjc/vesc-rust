use super::*;
use crate::chip::{FLASH_BASE, INITIAL_MSP, LOADER_SIZE, SRAM_END};
use crate::firmware::dual_slot::{
    APP_MARKER, CODE_OFFSET, LOADER_MARKER, create_bundle, package, test_image, validate_bundle,
};
use lcm_protocol::recovery::{
    APP_BODY_SIZE, ImageVersion, KEY_OFFSET, MANIFEST_HEADER_LEN, ProvisionedKey, SLOT_SIZE,
    SLOTS_BASE, VECTORS_LEN, provisioned, slot_base,
};

const TEST_KEY: [u8; 32] = [0x42; 32];
const SLOT_B_OFFSET: usize = LOADER_SIZE + SLOT_SIZE;

fn ver(n: u32) -> ImageVersion {
    ImageVersion::try_new(n).unwrap()
}

fn test_key() -> ProvisionedKey {
    ProvisionedKey::try_new(TEST_KEY).unwrap()
}

fn hex_record(addr: u16, rec_type: u8, data: &[u8]) -> String {
    let mut bytes = vec![u8::try_from(data.len()).unwrap()];
    bytes.extend_from_slice(&addr.to_be_bytes());
    bytes.push(rec_type);
    bytes.extend_from_slice(data);
    let sum = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    bytes.push(sum.wrapping_neg());
    format!(":{}", hex::encode_upper(&bytes))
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
fn rejects_overlapping_bytes_missing_eof_and_record_after_eof() {
    let overlap = [
        hex_record(0, 0x04, &0x0800u16.to_be_bytes()),
        hex_record(0x0000, 0x00, &[0x01, 0x02]),
        hex_record(0x0001, 0x00, &[0x03, 0x04]),
        hex_record(0, 0x01, &[]),
    ]
    .join("\n");
    assert!(
        parse_intel_hex(&overlap)
            .err()
            .unwrap()
            .to_string()
            .contains("overlapping")
    );

    let missing_eof = [
        hex_record(0, 0x04, &0x0800u16.to_be_bytes()),
        hex_record(0x0000, 0x00, &[0x01, 0x02]),
    ]
    .join("\n");
    assert!(
        parse_intel_hex(&missing_eof)
            .err()
            .unwrap()
            .to_string()
            .contains("EOF")
    );

    let after_eof = [
        hex_record(0, 0x04, &0x0800u16.to_be_bytes()),
        hex_record(0, 0x01, &[]),
        hex_record(0x0000, 0x00, &[0x01]),
    ]
    .join("\n");
    assert!(
        parse_intel_hex(&after_eof)
            .err()
            .unwrap()
            .to_string()
            .contains("after EOF")
    );
}

#[test]
fn bundle_round_trips_and_validates_layout() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 512);
    let a = test_image(SLOTS_BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 288);

    let image = create_bundle(&loader, ver(7), &a, &b).unwrap();
    assert_eq!(image.len(), FLASH_SIZE);
    assert_eq!(&image[..loader.len()], loader.as_slice());
    assert!(image[loader.len()..KEY_OFFSET].iter().all(|&x| x == 0xff));
    assert!(image[SLOT_B_OFFSET..FLASH_SIZE].iter().all(|&x| x == 0xff));

    let key = validate_bundle(&image).unwrap();
    assert!(provisioned(key.as_bytes()));
    let expected = package(&key, ver(7), &a, &b).unwrap();
    assert_eq!(&image[LOADER_SIZE..SLOT_B_OFFSET], &expected[0]);
    assert!(
        image[LOADER_SIZE + a.len()..LOADER_SIZE + APP_BODY_SIZE]
            .iter()
            .all(|&x| x == 0xff)
    );
    assert!(
        image[LOADER_SIZE + APP_BODY_SIZE + MANIFEST_HEADER_LEN..SLOT_B_OFFSET - 2]
            .iter()
            .all(|&x| x == 0xff)
    );
}

#[test]
fn bundle_rejects_bad_loader_and_version() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 256);
    let a = test_image(SLOTS_BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 256);
    let code_off = u32::try_from(CODE_OFFSET).unwrap();

    assert!(ImageVersion::try_new(0).is_none());
    assert!(create_bundle(&loader[..CODE_OFFSET], ver(1), &a, &b).is_err());
    assert!(
        create_bundle(
            &test_image(FLASH_BASE, *LOADER_MARKER, KEY_OFFSET + 1),
            ver(1),
            &a,
            &b
        )
        .is_err()
    );
    assert!(create_bundle(&test_image(FLASH_BASE, *APP_MARKER, 256), ver(1), &a, &b).is_err());

    let mut bad_msp = loader.clone();
    bad_msp[..4].copy_from_slice(&(INITIAL_MSP + 4).to_le_bytes());
    assert!(create_bundle(&bad_msp, ver(1), &a, &b).is_err());

    let mut non_thumb = loader.clone();
    non_thumb[4..8].copy_from_slice(&(FLASH_BASE + code_off).to_le_bytes());
    assert!(create_bundle(&non_thumb, ver(1), &a, &b).is_err());

    let mut in_marker = loader.clone();
    in_marker[4..8].copy_from_slice(&(FLASH_BASE + code_off - 1).to_le_bytes());
    assert!(create_bundle(&in_marker, ver(1), &a, &b).is_err());

    let mut past_end = loader.clone();
    past_end[4..8]
        .copy_from_slice(&(FLASH_BASE + u32::try_from(loader.len()).unwrap() + 1).to_le_bytes());
    assert!(create_bundle(&past_end, ver(1), &a, &b).is_err());

    let mut bad_fault = loader;
    bad_fault[8..12].copy_from_slice(&0u32.to_le_bytes());
    assert!(create_bundle(&bad_fault, ver(1), &a, &b).is_err());
}

#[test]
fn package_rejects_swapped_slots_bad_marker_and_key() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 256);
    let a = test_image(SLOTS_BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 256);
    let code_off = u32::try_from(CODE_OFFSET).unwrap();

    assert!(ProvisionedKey::try_new([0; 32]).is_none());
    assert!(ProvisionedKey::try_new([0xff; 32]).is_none());
    assert!(ImageVersion::try_new(0).is_none());
    let key = test_key();
    assert!(package(&key, ver(1), &b, &a).is_err());
    assert!(package(&key, ver(1), &loader, &b).is_err());
    assert!(
        package(
            &key,
            ver(1),
            &a,
            &test_image(slot_base(1), *APP_MARKER, APP_BODY_SIZE + 1)
        )
        .is_err()
    );
    assert!(package(&key, ver(1), &a[..CODE_OFFSET], &b).is_err());

    let mut bad_fault = b.clone();
    bad_fault[8..12].copy_from_slice(&(SLOTS_BASE + code_off + 1).to_le_bytes());
    assert!(package(&key, ver(1), &a, &bad_fault).is_err());
}

#[test]
fn validate_rejects_noncanonical_slot_a_or_dirty_slot_b() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 256);
    let a = test_image(SLOTS_BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 256);
    let good = create_bundle(&loader, ver(1), &a, &b).unwrap();
    let key = validate_bundle(&good).unwrap();

    assert!(validate_bundle(&good[..FLASH_SIZE - 1]).is_err());
    assert!(validate_bundle(&[good.as_slice(), &[0xff]].concat()).is_err());

    let mut bad_key = good.clone();
    bad_key[KEY_OFFSET..LOADER_SIZE].fill(0xff);
    assert!(validate_bundle(&bad_key).is_err());

    let mut bad_marker = good.clone();
    bad_marker[VECTORS_LEN] ^= 1;
    assert!(validate_bundle(&bad_marker).is_err());

    let mut bad_loader_vec = good.clone();
    bad_loader_vec[8..12].copy_from_slice(&0xffff_ffffu32.to_le_bytes());
    assert!(validate_bundle(&bad_loader_vec).is_err());

    let mut dirty_b = good.clone();
    dirty_b[SLOT_B_OFFSET] = 0xfe;
    assert!(validate_bundle(&dirty_b).is_err());

    let mut populated_b = good.clone();
    let slot_b = package(&key, ver(2), &a, &b).unwrap()[1];
    populated_b[SLOT_B_OFFSET..FLASH_SIZE].copy_from_slice(&slot_b);
    assert!(validate_bundle(&populated_b).is_err());

    let mut dirty_manifest_tail = good.clone();
    dirty_manifest_tail[LOADER_SIZE + APP_BODY_SIZE + MANIFEST_HEADER_LEN] = 0xfe;
    assert!(validate_bundle(&dirty_manifest_tail).is_err());

    let mut bad_body = good;
    bad_body[LOADER_SIZE + CODE_OFFSET] ^= 1;
    assert!(validate_bundle(&bad_body).is_err());
}
