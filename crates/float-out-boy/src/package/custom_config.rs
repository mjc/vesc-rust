use super::FloatOutBoyShared;
use super::state::validate_custom_config_candidate;
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_XML, FLOAT_OUT_BOY_DEFAULT_CONFIG,
};
use vescpkg_rs::ConfigXml;

// Wire offsets pinned by `FloatOutBoyMetadataSchema` (`disabled` = 249, `is_default` = 281).
const METADATA_DISABLED_OFFSET: usize = 249;
const METADATA_IS_DEFAULT_OFFSET: usize = 281;

/// Word count for a serialized config image packed as little-endian `u32` words.
pub(crate) const CONFIG_SEQLOCK_WORDS: usize = 71;

const _: () = assert!(CONFIG_SEQLOCK_WORDS == FLOAT_OUT_BOY_CONFIG_LEN.div_ceil(4));

/// Pack `bytes` into `dst` as little-endian `u32` words, zero-padding any trailing bytes.
pub(in crate::package) fn pack_bytes_le(bytes: &[u8], dst: &mut [u32]) {
    let mut iter = bytes.iter().copied();
    for word in dst {
        let b0 = iter.next().unwrap_or(0);
        let b1 = iter.next().unwrap_or(0);
        let b2 = iter.next().unwrap_or(0);
        let b3 = iter.next().unwrap_or(0);
        *word = u32::from_le_bytes([b0, b1, b2, b3]);
    }
}

/// Unpack little-endian `u32` words from `src` into `dst`.
pub(crate) fn unpack_bytes_le(src: &[u32], dst: &mut [u8]) {
    let mut out = dst.iter_mut();
    for &word in src {
        for byte in word.to_le_bytes() {
            if let Some(slot) = out.next() {
                *slot = byte;
            }
        }
    }
}

/// Fill a default active config buffer with default config bytes.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn pack_default_config_words(dst: &mut [u32; CONFIG_SEQLOCK_WORDS]) {
    pack_bytes_le(&FLOAT_OUT_BOY_DEFAULT_CONFIG, dst);
}

/// Float Out Boy's typed custom-config callback set.
///
/// C map: `get_cfg`, `set_cfg`, and `get_cfg_xml` are implemented at
/// `third_party/float-out-boy/src/main.c:2334-2396` and registered at `:2455`.
pub struct FloatOutBoyCustomConfig;

#[cfg_attr(target_arch = "arm", inline(never))]
fn validate_pending_config_bytes(bytes: &[u8], mode: crate::protocol::FloatOutBoyMode) -> bool {
    validate_custom_config_candidate(bytes, mode).is_some()
}

fn clear_packed_byte(words: &mut [u32; CONFIG_SEQLOCK_WORDS], offset: usize) {
    if let Some(word) = words.get_mut(offset / 4) {
        let mut bytes = word.to_le_bytes();
        if let Some(slot) = bytes.get_mut(offset % 4) {
            *slot = 0;
        }
        *word = u32::from_le_bytes(bytes);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn stage_pending_config(
    bytes: &[u8],
    mode: crate::protocol::FloatOutBoyMode,
    is_running: bool,
    dst: &mut [u32; CONFIG_SEQLOCK_WORDS],
) -> Result<(), ()> {
    if !validate_pending_config_bytes(bytes, mode) {
        return Err(());
    }
    pack_bytes_le(bytes, dst);
    if is_running {
        clear_packed_byte(dst, METADATA_DISABLED_OFFSET);
    }
    clear_packed_byte(dst, METADATA_IS_DEFAULT_OFFSET);
    Ok(())
}

// C map: this trait is the typed equivalent of `get_cfg`, `set_cfg`, and
// `get_cfg_xml` in `third_party/float-out-boy/src/main.c:2334-2396`.
impl vescpkg_rs::CustomConfigHandler<FloatOutBoyShared> for FloatOutBoyCustomConfig {
    const LEN: usize = FLOAT_OUT_BOY_CONFIG_LEN;
    type Error = ();

    // C map: `get_cfg` serializes `data_float_out_boy_config` for the default request.
    fn default_config() -> &'static [u8] {
        &FLOAT_OUT_BOY_DEFAULT_CONFIG
    }

    // C map: `get_cfg` serializes active `d->float_conf` for the current request,
    // preferring an unapplied `pending_config` so immediate readback never sees
    // stale bytes before `Main` publishes the update into `active_config`.
    fn write_current_config(
        shared: &FloatOutBoyShared,
        out: &mut [u8],
        _fw: &vescpkg_rs::Firmware,
        _lock: &mut vescpkg_rs::NoSlowIo,
    ) -> usize {
        let Some(dst) = out.get_mut(..FLOAT_OUT_BOY_CONFIG_LEN) else {
            return 0;
        };
        if shared
            .pending_config
            .with_unapplied(|_seq, words| unpack_bytes_le(words, dst))
            .is_some()
        {
            return FLOAT_OUT_BOY_CONFIG_LEN;
        }
        if shared
            .active_config
            .read_with(|words| unpack_bytes_le(words, dst))
            .is_some()
        {
            FLOAT_OUT_BOY_CONFIG_LEN
        } else {
            0
        }
    }

    // C map: `set_cfg` validates/sanitizes lock-free and hands the candidate to
    // `Main` through `pending_config` so BLE/USB threads never block on locks or EEPROM.
    fn set_config(
        shared: &FloatOutBoyShared,
        bytes: &[u8],
        _fw: &vescpkg_rs::Firmware,
        _lock: &mut vescpkg_rs::NoSlowIo,
    ) -> Result<(), Self::Error> {
        let flags = shared.runtime_flags();
        let mut words = [0_u32; CONFIG_SEQLOCK_WORDS];
        stage_pending_config(bytes, flags.mode(), flags.is_running(), &mut words)?;
        let _ = shared.pending_config.stage_ref(&words);
        Ok(())
    }

    // C map: `get_cfg_xml` in upstream returns `data_float_out_boy_config_` directly.
    fn config_xml() -> ConfigXml<'static> {
        runtime_float_out_boy_config_xml()
    }
}

fn runtime_float_out_boy_config_xml() -> ConfigXml<'static> {
    // C map: Float Out Boy returns generated `data_float_out_boy_config_` directly from
    // `third_party/float-out-boy/src/main.c:2388-2396`. VESC calls this function from
    // the loaded native image, so Rust's PC-relative static reference is already
    // a loaded pointer; adding the loader base would double-rebase it.
    ConfigXml::new(&FLOAT_OUT_BOY_CONFIG_XML)
}

#[cfg(test)]
mod tests;
