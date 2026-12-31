use super::FloatOutBoyShared;
use super::state::validate_custom_config_candidate;
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_XML, FLOAT_OUT_BOY_DEFAULT_CONFIG,
};
pub(crate) use vescpkg_rs::unpack_bytes_le;
use vescpkg_rs::{ConfigXml, PackedWords};

// Wire offsets pinned by `FloatOutBoyMetadataSchema` (`disabled` = 249, `is_default` = 281).
const METADATA_DISABLED_OFFSET: usize = 249;
const METADATA_IS_DEFAULT_OFFSET: usize = 281;

/// Word count for a serialized config image packed as little-endian `u32` words.
pub(crate) const CONFIG_SEQLOCK_WORDS: usize = 71;

const _: () = assert!(CONFIG_SEQLOCK_WORDS == FLOAT_OUT_BOY_CONFIG_LEN.div_ceil(4));

/// Fill a default active config buffer with default config bytes.
pub(in crate::package) fn pack_default_config_words(dst: &mut PackedWords<CONFIG_SEQLOCK_WORDS>) {
    dst.pack_from(&FLOAT_OUT_BOY_DEFAULT_CONFIG);
}

/// Pack up to [`RT_TUNE_FULL_MAX_LEN`](super::callbacks::RT_TUNE_FULL_MAX_LEN) bytes into `dst`
/// (`len` word + little-endian payload words, zero-padded tail).
pub(in crate::package) fn pack_rt_tune_full(
    payload: &[u8],
    dst: &mut PackedWords<{ super::callbacks::RT_TUNE_FULL_WORDS }>,
) {
    let Some((len_word, data_words)) = dst.as_words_mut().split_first_mut() else {
        return;
    };
    let clamped_len = payload.len().min(super::callbacks::RT_TUNE_FULL_MAX_LEN);
    *len_word = u32::try_from(clamped_len).unwrap_or(0);

    let slice = payload.get(..clamped_len).unwrap_or(payload);
    vescpkg_rs::pack_bytes_le(slice, data_words);
}

/// Unpack `src` into `dst` and return the byte length.
pub(in crate::package) fn unpack_rt_tune_full(
    src: &PackedWords<{ super::callbacks::RT_TUNE_FULL_WORDS }>,
    dst: &mut [u8; super::callbacks::RT_TUNE_FULL_MAX_LEN],
) -> usize {
    let Some((&raw_len, data_words)) = src.as_words().split_first() else {
        return 0;
    };
    let len = usize::try_from(raw_len)
        .unwrap_or(super::callbacks::RT_TUNE_FULL_MAX_LEN)
        .min(super::callbacks::RT_TUNE_FULL_MAX_LEN);

    unpack_bytes_le(data_words, dst);
    len
}

/// Float Out Boy's typed custom-config callback set.
///
/// C map: `get_cfg`, `set_cfg`, and `get_cfg_xml` are implemented at
/// `third_party/float-out-boy/src/main.c:2334-2396` and registered at `:2455`.
pub struct FloatOutBoyCustomConfig;

// Separate the validator and packer frames so their 480-byte candidate and
// 284-byte packed image never occupy the callback stack at the same time.
#[cfg_attr(target_arch = "arm", inline(never))]
fn validate_pending_config_bytes(bytes: &[u8], mode: crate::protocol::FloatOutBoyMode) -> bool {
    validate_custom_config_candidate(bytes, mode).is_some()
}

fn clear_packed_byte(words: &mut [u32], offset: usize) {
    if let Some(word) = words.get_mut(offset / 4) {
        let mut bytes = word.to_le_bytes();
        if let Some(slot) = bytes.get_mut(offset % 4) {
            *slot = 0;
        }
        *word = u32::from_le_bytes(bytes);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn stage_validated_config(shared: &FloatOutBoyShared, bytes: &[u8], is_running: bool) {
    let mut words = PackedWords::from_bytes_le(bytes);
    if is_running {
        clear_packed_byte(words.as_words_mut(), METADATA_DISABLED_OFFSET);
    }
    clear_packed_byte(words.as_words_mut(), METADATA_IS_DEFAULT_OFFSET);
    let _ = shared.pending_config.stage_ref(&words);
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
            .with_unapplied(|_seq, words| words.unpack_into(dst))
            .is_some()
        {
            return FLOAT_OUT_BOY_CONFIG_LEN;
        }
        if shared
            .active_config
            .read_with(|words| words.unpack_into(dst))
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
        if !validate_pending_config_bytes(bytes, flags.mode()) {
            return Err(());
        }
        stage_validated_config(shared, bytes, flags.is_running());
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
