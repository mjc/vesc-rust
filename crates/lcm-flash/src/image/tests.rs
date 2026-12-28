use super::*;

const TEST_KEY: Key = [0x42; 32];

#[test]
fn factory_round_trips_and_validates_layout() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 512);
    let a = test_image(BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 288);

    let image = factory(&loader, 7, &a, &b).unwrap();
    assert_eq!(image.len(), FLASH_SIZE);
    assert_eq!(&image[..loader.len()], loader.as_slice());
    assert!(image[loader.len()..KEY_OFFSET].iter().all(|&x| x == 0xff));
    assert!(image[SLOT_B_OFFSET..FLASH_SIZE].iter().all(|&x| x == 0xff));

    let key = validate(&image).unwrap();
    assert!(provisioned(key));
    let expected = package(key, 7, &a, &b).unwrap();
    assert_eq!(&image[LOADER_SIZE..SLOT_B_OFFSET], &expected[0]);
    assert!(
        image[LOADER_SIZE + a.len()..LOADER_SIZE + BODY]
            .iter()
            .all(|&x| x == 0xff)
    );
    assert!(
        image[LOADER_SIZE + BODY + MANIFEST_HEADER_LEN..SLOT_B_OFFSET - 2]
            .iter()
            .all(|&x| x == 0xff)
    );
}

#[test]
fn factory_rejects_bad_loader_and_version() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 256);
    let a = test_image(BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 256);
    let code_off = u32::try_from(CODE_OFFSET).unwrap();

    assert!(factory(&loader, 0, &a, &b).is_err());
    assert!(factory(&loader[..CODE_OFFSET], 1, &a, &b).is_err());
    assert!(
        factory(
            &test_image(FLASH_BASE, *LOADER_MARKER, KEY_OFFSET + 1),
            1,
            &a,
            &b
        )
        .is_err()
    );
    assert!(factory(&test_image(FLASH_BASE, *APP_MARKER, 256), 1, &a, &b).is_err());

    let mut bad_msp = loader.clone();
    bad_msp[..4].copy_from_slice(&(INITIAL_MSP + 4).to_le_bytes());
    assert!(factory(&bad_msp, 1, &a, &b).is_err());

    let mut non_thumb = loader.clone();
    non_thumb[4..8].copy_from_slice(&(FLASH_BASE + code_off).to_le_bytes());
    assert!(factory(&non_thumb, 1, &a, &b).is_err());

    let mut in_marker = loader.clone();
    in_marker[4..8].copy_from_slice(&(FLASH_BASE + code_off - 1).to_le_bytes());
    assert!(factory(&in_marker, 1, &a, &b).is_err());

    let mut past_end = loader.clone();
    past_end[4..8]
        .copy_from_slice(&(FLASH_BASE + u32::try_from(loader.len()).unwrap() + 1).to_le_bytes());
    assert!(factory(&past_end, 1, &a, &b).is_err());

    let mut bad_fault = loader;
    bad_fault[8..12].copy_from_slice(&0u32.to_le_bytes());
    assert!(factory(&bad_fault, 1, &a, &b).is_err());
}

#[test]
fn package_rejects_swapped_slots_bad_marker_and_key() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 256);
    let a = test_image(BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 256);
    let code_off = u32::try_from(CODE_OFFSET).unwrap();

    assert!(package(&[0; 32], 1, &a, &b).is_err());
    assert!(package(&[0xff; 32], 1, &a, &b).is_err());
    assert!(package(&TEST_KEY, 0, &a, &b).is_err());
    assert!(package(&TEST_KEY, 1, &b, &a).is_err());
    assert!(package(&TEST_KEY, 1, &loader, &b).is_err());
    assert!(
        package(
            &TEST_KEY,
            1,
            &a,
            &test_image(slot_base(1), *APP_MARKER, BODY + 1)
        )
        .is_err()
    );
    assert!(package(&TEST_KEY, 1, &a[..CODE_OFFSET], &b).is_err());

    let mut bad_fault = b.clone();
    bad_fault[8..12].copy_from_slice(&(BASE + code_off + 1).to_le_bytes());
    assert!(package(&TEST_KEY, 1, &a, &bad_fault).is_err());
}

#[test]
fn validate_rejects_noncanonical_slot_a_or_dirty_slot_b() {
    let loader = test_image(FLASH_BASE, *LOADER_MARKER, 256);
    let a = test_image(BASE, *APP_MARKER, 256);
    let b = test_image(slot_base(1), *APP_MARKER, 256);
    let good = factory(&loader, 1, &a, &b).unwrap();
    let key = *validate(&good).unwrap();

    assert!(validate(&good[..FLASH_SIZE - 1]).is_err());
    assert!(validate(&[good.as_slice(), &[0xff]].concat()).is_err());

    let mut bad_key = good.clone();
    bad_key[KEY_OFFSET..LOADER_SIZE].fill(0xff);
    assert!(validate(&bad_key).is_err());

    let mut bad_marker = good.clone();
    bad_marker[VECTORS_LEN] ^= 1;
    assert!(validate(&bad_marker).is_err());

    let mut bad_loader_vec = good.clone();
    bad_loader_vec[8..12].copy_from_slice(&0xffff_ffffu32.to_le_bytes());
    assert!(validate(&bad_loader_vec).is_err());

    let mut dirty_b = good.clone();
    dirty_b[SLOT_B_OFFSET] = 0xfe;
    assert!(validate(&dirty_b).is_err());

    let mut populated_b = good.clone();
    let slot_b = package(&key, 2, &a, &b).unwrap()[1];
    populated_b[SLOT_B_OFFSET..FLASH_SIZE].copy_from_slice(&slot_b);
    assert!(validate(&populated_b).is_err());

    let mut dirty_manifest_tail = good.clone();
    dirty_manifest_tail[LOADER_SIZE + BODY + MANIFEST_HEADER_LEN] = 0xfe;
    assert!(validate(&dirty_manifest_tail).is_err());

    let mut bad_body = good;
    bad_body[LOADER_SIZE + CODE_OFFSET] ^= 1;
    assert!(validate(&bad_body).is_err());
}
