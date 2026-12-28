//! Offline LCM factory image creation, validation, and slot packaging.
use crate::audit::{self, Policy};
use crate::hk32::{FLASH_BASE, FLASH_SIZE, INITIAL_MSP, LOADER_SIZE};
use anyhow::{Context, bail, ensure};
use lcm_protocol::recovery::{
    BASE, BODY, KEY_OFFSET, Key, MANIFEST_HEADER_LEN, PAGE, SLOT, Slots, VECTORS_LEN, image,
    provisioned, selected, slot_base,
};

const SLOT_B_OFFSET: usize = LOADER_SIZE + SLOT;
pub const MARKER_LEN: usize = 8;
pub const CODE_OFFSET: usize = VECTORS_LEN + MARKER_LEN;
const MIN_IMAGE_LEN: usize = CODE_OFFSET + 2;
pub const LOADER_MARKER: &[u8; MARKER_LEN] = b"PVLDR001";
pub const APP_MARKER: &[u8; MARKER_LEN] = b"PVAPP001";

const _: () = assert!(KEY_OFFSET == LOADER_SIZE - 32);
#[allow(clippy::cast_possible_truncation)]
const _: () = assert!(BASE == FLASH_BASE + LOADER_SIZE as u32);
const _: () = assert!(FLASH_SIZE == 16_384);
const _: () = assert!(BODY == SLOT - PAGE);

fn read_u32_le(bytes: &[u8], offset: usize) -> anyhow::Result<u32> {
    let slice = bytes
        .get(offset..offset + 4)
        .context("unexpected end of image")?;
    let word: [u8; 4] = slice.try_into().context("invalid vector word length")?;
    Ok(u32::from_le_bytes(word))
}

fn validate_vectors_and_marker(
    bytes: &[u8],
    base: u32,
    code_limit: usize,
    marker: [u8; MARKER_LEN],
    label: &str,
) -> anyhow::Result<()> {
    ensure!(
        code_limit >= MIN_IMAGE_LEN && code_limit <= bytes.len(),
        "{label} size is out of bounds"
    );
    ensure!(
        bytes.get(VECTORS_LEN..CODE_OFFSET) == Some(marker.as_slice()),
        "wrong {label} marker"
    );
    ensure!(
        read_u32_le(bytes, 0)? == INITIAL_MSP,
        "invalid {label} initial stack pointer"
    );
    let code_offset_u32 = u32::try_from(CODE_OFFSET).context("code offset overflow")?;
    let code_start = base
        .checked_add(code_offset_u32)
        .context("image base overflow")?;
    let code_end_off = u32::try_from(code_limit - 2).context("image limit overflow")?;
    let code_end = base
        .checked_add(code_end_off)
        .context("image limit overflow")?;
    for index in 1..(VECTORS_LEN / 4) {
        let vector = read_u32_le(bytes, index * 4)?;
        let target = vector & !1;
        ensure!(
            vector & 1 == 1 && (code_start..=code_end).contains(&target),
            "invalid {label} vector entry {index}"
        );
    }
    Ok(())
}

pub fn validate_loader(loader: &[u8]) -> anyhow::Result<()> {
    ensure!(
        (MIN_IMAGE_LEN..=KEY_OFFSET).contains(&loader.len()),
        "loader size {} is out of bounds",
        loader.len()
    );
    validate_vectors_and_marker(loader, FLASH_BASE, loader.len(), *LOADER_MARKER, "loader")?;
    audit::verify_binary(Policy::Standalone, FLASH_BASE, loader)
}

fn validate_app(slot: u8, app: &[u8]) -> anyhow::Result<()> {
    ensure!(slot <= 1, "invalid app slot {slot}");
    let label = match slot {
        0 => "slot 0 app",
        _ => "slot 1 app",
    };
    ensure!(
        (MIN_IMAGE_LEN..=BODY).contains(&app.len()),
        "{label} size {} is out of bounds",
        app.len()
    );
    validate_vectors_and_marker(app, slot_base(slot), app.len(), *APP_MARKER, label)?;
    audit::verify_binary(Policy::App, slot_base(slot), app)
}

fn package_slot(key: &Key, slot: u8, version: u32, app: &[u8]) -> anyhow::Result<[u8; SLOT]> {
    validate_app(slot, app)?;
    image(key, slot, version, app).ok_or_else(|| anyhow::anyhow!("invalid slot {slot} image"))
}

/// Package slot-specific LCM applications signed with the device key.
pub fn package(key: &Key, version: u32, a: &[u8], b: &[u8]) -> anyhow::Result<Slots> {
    ensure!(provisioned(key), "device key is unprovisioned");
    ensure!(version != 0, "image version must be non-zero");
    Ok([
        package_slot(key, 0, version, a)?,
        package_slot(key, 1, version, b)?,
    ])
}

/// Build a 16 KiB factory flash image with a fresh device key, slot A, and erased slot B.
pub fn factory(loader: &[u8], version: u32, a: &[u8], b: &[u8]) -> anyhow::Result<Vec<u8>> {
    validate_loader(loader)?;

    let mut key = [0u8; 32];
    getrandom::fill(&mut key).map_err(|_| anyhow::anyhow!("device key generation failed"))?;
    let images = package(&key, version, a, b)?;

    let mut out = vec![0xffu8; FLASH_SIZE];
    out[..loader.len()].copy_from_slice(loader);
    out[KEY_OFFSET..LOADER_SIZE].copy_from_slice(&key);
    out[LOADER_SIZE..SLOT_B_OFFSET].copy_from_slice(&images[0]);
    Ok(out)
}

/// Validate a 16 KiB factory image and return its embedded device key.
pub fn validate(factory: &[u8]) -> anyhow::Result<&Key> {
    ensure!(factory.len() == FLASH_SIZE, "invalid factory image size");
    validate_vectors_and_marker(
        &factory[..KEY_OFFSET],
        FLASH_BASE,
        KEY_OFFSET,
        *LOADER_MARKER,
        "factory loader",
    )?;
    audit::verify_binary(Policy::Standalone, FLASH_BASE, &factory[..KEY_OFFSET])?;
    let key: &Key = factory[KEY_OFFSET..LOADER_SIZE]
        .try_into()
        .context("invalid factory key length")?;
    ensure!(provisioned(key), "factory device key is unprovisioned");

    let slot_a: &[u8; SLOT] = factory[LOADER_SIZE..SLOT_B_OFFSET]
        .try_into()
        .context("invalid factory slot A length")?;
    let slot_b: &[u8; SLOT] = factory[SLOT_B_OFFSET..FLASH_SIZE]
        .try_into()
        .context("invalid factory slot B length")?;
    ensure!(
        slot_b.iter().all(|&byte| byte == 0xff),
        "factory slot B is not erased"
    );

    let slots: Slots = [*slot_a, *slot_b];
    match selected(key, &slots) {
        Some((0, _)) => {}
        _ => bail!("factory slot A verification failed"),
    }

    let size =
        usize::try_from(read_u32_le(slot_a, BODY + 16)?).context("invalid factory slot A size")?;
    ensure!(
        (MIN_IMAGE_LEN..=BODY).contains(&size),
        "factory slot A size is out of bounds"
    );
    validate_vectors_and_marker(&slot_a[..size], BASE, size, *APP_MARKER, "factory slot A")?;
    audit::verify_binary(Policy::App, BASE, &slot_a[..size])?;
    ensure!(
        slot_a[size..BODY].iter().all(|&byte| byte == 0xff),
        "factory slot A padding is not erased"
    );
    ensure!(
        slot_a[BODY + MANIFEST_HEADER_LEN..SLOT - 2]
            .iter()
            .all(|&byte| byte == 0xff),
        "factory slot A manifest tail is not erased"
    );
    Ok(key)
}

#[cfg(test)]
pub(crate) fn test_image(base: u32, marker: [u8; MARKER_LEN], len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    out[..4].copy_from_slice(&INITIAL_MSP.to_le_bytes());
    let entry = base + u32::try_from(CODE_OFFSET).unwrap() + 1;
    for vector in out[4..VECTORS_LEN].as_chunks_mut::<4>().0 {
        vector.copy_from_slice(&entry.to_le_bytes());
    }
    out[VECTORS_LEN..CODE_OFFSET].copy_from_slice(&marker);
    out[CODE_OFFSET..CODE_OFFSET + 2].copy_from_slice(&[0xfe, 0xe7]);
    out
}

#[cfg(test)]
mod tests;
