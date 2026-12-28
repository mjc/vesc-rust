//! Offline 16 KiB dual-slot A/B bundle creation, validation, and slot packaging.

use crate::chip::{FLASH_BASE, FLASH_SIZE, INITIAL_MSP, LOADER_SIZE};
use crate::firmware::audit::{self, Policy};
use anyhow::{Context, Result, bail, ensure};
use lcm_protocol::recovery::{
    APP_BODY_SIZE, BootCandidates, ImageVersion, KEY_OFFSET, Key, LOADER_SIZE_U32,
    MANIFEST_HEADER_LEN, PAGE_SIZE, ProvisionedKey, SLOT_SIZE, SLOTS_BASE, SlotId, SlotView, Slots,
    VECTORS_LEN, inspect_slots, package_slot,
};
pub use lcm_protocol::recovery::{APP_MARKER, LOADER_MARKER};
use vesc_protocol::LeReader;

const SLOT_B_OFFSET: usize = LOADER_SIZE + SLOT_SIZE;
/// Byte length of the loader/app identity marker immediately following the vector table.
pub const MARKER_LEN: usize = LOADER_MARKER.len();
/// Byte offset where executable Thumb code begins after the vectors and marker.
pub const CODE_OFFSET: usize = VECTORS_LEN + MARKER_LEN;
const MIN_IMAGE_LEN: usize = CODE_OFFSET + 2;

const _: () = assert!(KEY_OFFSET == LOADER_SIZE - 32);
const _: () = assert!(SLOTS_BASE == FLASH_BASE + LOADER_SIZE_U32);
const _: () = assert!(LOADER_SIZE == 8192 && LOADER_SIZE_U32 == 8192);
const _: () = assert!(FLASH_SIZE == 16_384);
const _: () = assert!(APP_BODY_SIZE == SLOT_SIZE - PAGE_SIZE);

fn validate_vectors_and_marker(
    bytes: &[u8],
    base: u32,
    code_limit: usize,
    marker: [u8; MARKER_LEN],
    label: &str,
) -> Result<()> {
    ensure!(
        code_limit >= MIN_IMAGE_LEN && code_limit <= bytes.len(),
        "{label} size is out of bounds"
    );
    ensure!(
        bytes.get(VECTORS_LEN..CODE_OFFSET) == Some(marker.as_slice()),
        "wrong {label} marker"
    );
    let mut reader = LeReader::new(bytes);
    ensure!(
        reader.read_u32().ok().context("unexpected end of image")? == INITIAL_MSP,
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
        let vector = reader.read_u32().ok().context("unexpected end of image")?;
        let target = vector & !1;
        ensure!(
            vector & 1 == 1 && (code_start..=code_end).contains(&target),
            "invalid {label} vector entry {index}"
        );
    }
    Ok(())
}

/// Validate a dual-slot loader binary against vector bounds, marker, and safety policy.
///
/// # Errors
///
/// Returns an error if the loader size, marker, vector table, or Thumb-1 audit fails.
pub fn validate_loader(loader: &[u8]) -> Result<()> {
    ensure!(
        (MIN_IMAGE_LEN..=KEY_OFFSET).contains(&loader.len()),
        "loader size {} is out of bounds",
        loader.len()
    );
    validate_vectors_and_marker(loader, FLASH_BASE, loader.len(), *LOADER_MARKER, "loader")?;
    audit::verify_binary(Policy::Standalone, FLASH_BASE, loader)?;
    Ok(())
}

fn validate_app(slot: SlotId, app: &[u8]) -> Result<()> {
    let label = match slot {
        SlotId::A => "slot 0 app",
        SlotId::B => "slot 1 app",
    };
    ensure!(
        (MIN_IMAGE_LEN..=APP_BODY_SIZE).contains(&app.len()),
        "{label} size {} is out of bounds",
        app.len()
    );
    validate_vectors_and_marker(app, slot.base(), app.len(), *APP_MARKER, label)?;
    audit::verify_binary(Policy::App, slot.base(), app)?;
    Ok(())
}

fn build_slot(
    key: &ProvisionedKey,
    slot: SlotId,
    version: ImageVersion,
    app: &[u8],
) -> Result<[u8; SLOT_SIZE]> {
    validate_app(slot, app)?;
    package_slot(key.as_bytes(), slot.as_u8(), version.get(), app)
        .ok_or_else(|| anyhow::anyhow!("invalid slot {} image", slot.as_u8()))
}

/// Package slot-specific LCM applications signed with the device key.
///
/// # Errors
///
/// Returns an error if the key is unprovisioned, `version` is zero, or either
/// application image fails validation or static audit.
pub fn package(key: &ProvisionedKey, version: ImageVersion, a: &[u8], b: &[u8]) -> Result<Slots> {
    Ok([
        build_slot(key, SlotId::A, version, a)?,
        build_slot(key, SlotId::B, version, b)?,
    ])
}

/// Build a 16 KiB dual-slot bundle with a fresh device key, slot A, and erased slot B.
///
/// # Errors
///
/// Returns an error if the loader or apps fail validation, `version` is zero,
/// or random key generation fails.
pub fn create_bundle(loader: &[u8], version: ImageVersion, a: &[u8], b: &[u8]) -> Result<Vec<u8>> {
    validate_loader(loader)?;

    let mut raw = [0u8; 32];
    getrandom::fill(&mut raw).map_err(|_| anyhow::anyhow!("device key generation failed"))?;
    let key = ProvisionedKey::try_new(raw).context("generated key was unprovisioned")?;
    let images = package(&key, version, a, b)?;

    let mut out = vec![0xffu8; FLASH_SIZE];
    out[..loader.len()].copy_from_slice(loader);
    out[KEY_OFFSET..LOADER_SIZE].copy_from_slice(key.as_bytes());
    out[LOADER_SIZE..SLOT_B_OFFSET].copy_from_slice(&images[0]);
    Ok(out)
}

/// Validate a 16 KiB dual-slot bundle and return its embedded device key.
///
/// # Errors
///
/// Returns an error if the bundle size, loader, key, slot B erasure, slot A
/// verification, padding, or manifest tail checks fail.
pub fn validate_bundle(bundle: &[u8]) -> Result<ProvisionedKey> {
    ensure!(bundle.len() == FLASH_SIZE, "invalid bundle image size");
    validate_vectors_and_marker(
        &bundle[..KEY_OFFSET],
        FLASH_BASE,
        KEY_OFFSET,
        *LOADER_MARKER,
        "bundle loader",
    )?;
    audit::verify_binary(Policy::Standalone, FLASH_BASE, &bundle[..KEY_OFFSET])?;
    let raw_key: Key = bundle[KEY_OFFSET..LOADER_SIZE]
        .try_into()
        .context("invalid bundle key length")?;
    let key = ProvisionedKey::try_new(raw_key).context("bundle device key is unprovisioned")?;

    let slot_a: &[u8; SLOT_SIZE] = bundle[LOADER_SIZE..SLOT_B_OFFSET]
        .try_into()
        .context("invalid bundle slot A length")?;
    let slot_b: &[u8; SLOT_SIZE] = bundle[SLOT_B_OFFSET..FLASH_SIZE]
        .try_into()
        .context("invalid bundle slot B length")?;
    ensure!(
        slot_b.iter().all(|&byte| byte == 0xff),
        "bundle slot B is not erased"
    );

    let slots: Slots = [*slot_a, *slot_b];
    match inspect_slots(key.as_bytes(), &slots) {
        BootCandidates::One(verified) if verified.id() == SlotId::A => {}
        _ => bail!("bundle slot A verification failed"),
    }

    let slot_a_view = SlotView::from_slot(slot_a);
    let size = usize::try_from(
        LeReader::new(&slot_a_view.manifest().fields()[16..])
            .read_u32()
            .ok()
            .context("unexpected end of image")?,
    )
    .context("invalid bundle slot A size")?;
    ensure!(
        (MIN_IMAGE_LEN..=APP_BODY_SIZE).contains(&size),
        "bundle slot A size is out of bounds"
    );
    validate_vectors_and_marker(
        &slot_a_view.body()[..size],
        SLOTS_BASE,
        size,
        *APP_MARKER,
        "bundle slot A",
    )?;
    audit::verify_binary(Policy::App, SLOTS_BASE, &slot_a_view.body()[..size])?;
    ensure!(
        slot_a_view.body()[size..].iter().all(|&byte| byte == 0xff),
        "bundle slot A padding is not erased"
    );
    ensure!(
        slot_a_view.manifest_page()[MANIFEST_HEADER_LEN..PAGE_SIZE - 2]
            .iter()
            .all(|&byte| byte == 0xff),
        "bundle slot A manifest tail is not erased"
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
