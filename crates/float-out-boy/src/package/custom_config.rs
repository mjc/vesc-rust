use super::FloatOutBoyShared;
use super::state::{sanitize_custom_config_candidate, validate_custom_config_candidate};
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_XML, FLOAT_OUT_BOY_DEFAULT_CONFIG,
};
use crate::protocol::FloatOutBoyRunState;
use core::sync::atomic::Ordering;
use vescpkg_rs::ConfigXml;

/// Word count for a serialized config image plus its leading `u32` generation word.
pub(in crate::package) const CONFIG_SEQLOCK_WORDS: usize = 72;

const _: () =
    assert!(CONFIG_SEQLOCK_WORDS == 1_usize.saturating_add(FLOAT_OUT_BOY_CONFIG_LEN.div_ceil(4)));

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
pub(in crate::package) fn unpack_bytes_le(src: &[u32], dst: &mut [u8]) {
    let mut out = dst.iter_mut();
    for &word in src {
        for byte in word.to_le_bytes() {
            if let Some(slot) = out.next() {
                *slot = byte;
            }
        }
    }
}

/// Pack a `generation` and 282-byte config image into `dst` (little-endian words, zero-padded tail).
pub(in crate::package) fn pack_config_words(
    generation: u32,
    bytes: &[u8; FLOAT_OUT_BOY_CONFIG_LEN],
    dst: &mut [u32; CONFIG_SEQLOCK_WORDS],
) {
    let Some((gen_word, data_words)) = dst.split_first_mut() else {
        return;
    };
    *gen_word = generation;
    pack_bytes_le(bytes, data_words);
}

/// Unpack `src` into `dst` and return the leading generation word.
pub(in crate::package) fn unpack_config_words(
    src: &[u32; CONFIG_SEQLOCK_WORDS],
    dst: &mut [u8; FLOAT_OUT_BOY_CONFIG_LEN],
) -> u32 {
    let Some((&generation, data_words)) = src.split_first() else {
        return 0;
    };
    unpack_bytes_le(data_words, dst);
    generation
}

/// Return whether `candidate` is strictly ahead of `current` in wrapping `u32` sequence order.
#[inline]
#[must_use]
pub(in crate::package) const fn is_newer_generation(candidate: u32, current: u32) -> bool {
    let delta = candidate.wrapping_sub(current);
    delta != 0 && delta < 0x8000_0000
}

/// Read only the generation word from a packed config buffer.
#[inline]
#[must_use]
pub(in crate::package) fn config_words_generation(src: &[u32; CONFIG_SEQLOCK_WORDS]) -> u32 {
    src.first().copied().unwrap_or(0)
}

/// Fill a default active config buffer (generation `0` + default config bytes).
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn pack_default_config_words(dst: &mut [u32; CONFIG_SEQLOCK_WORDS]) {
    pack_config_words(0, &FLOAT_OUT_BOY_DEFAULT_CONFIG, dst);
}

/// Float Out Boy's typed custom-config callback set.
///
/// C map: `get_cfg`, `set_cfg`, and `get_cfg_xml` are implemented at
/// `third_party/float-out-boy/src/main.c:2334-2396` and registered at `:2455`.
pub struct FloatOutBoyCustomConfig;

#[cfg_attr(target_arch = "arm", inline(never))]
fn stage_pending_config(
    bytes: &[u8],
    mode: crate::protocol::FloatOutBoyMode,
    is_running: bool,
    generation: u32,
    dst: &mut [u32; CONFIG_SEQLOCK_WORDS],
) -> Result<(), ()> {
    let (mut candidate, _bms) = validate_custom_config_candidate(bytes, mode).ok_or(())?;
    sanitize_custom_config_candidate(
        &mut candidate,
        if is_running {
            FloatOutBoyRunState::Running
        } else {
            FloatOutBoyRunState::Ready
        },
    );
    pack_config_words(generation, candidate.as_bytes(), dst);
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
    // preferring a newer queued `pending_config` so immediate readback never sees
    // stale bytes before `Main` applies the update.
    fn write_current_config(
        shared: &FloatOutBoyShared,
        out: &mut [u8],
        _fw: &vescpkg_rs::Firmware,
        _lock: &mut vescpkg_rs::NoSlowIo,
    ) -> usize {
        let Some(dst) = out.get_mut(..FLOAT_OUT_BOY_CONFIG_LEN) else {
            return 0;
        };
        let mut active_gen = 0_u32;
        let Ok(dst_arr) = <&mut [u8; FLOAT_OUT_BOY_CONFIG_LEN]>::try_from(dst) else {
            return 0;
        };
        if shared
            .active_config
            .read_with(|words| {
                active_gen = unpack_config_words(words, dst_arr);
            })
            .is_none()
        {
            return 0;
        }
        if shared.pending_config.sequence() != 0 {
            let _ = shared.pending_config.read_with(|words| {
                let pending_gen = config_words_generation(words);
                if is_newer_generation(pending_gen, active_gen) {
                    let _ = unpack_config_words(words, dst_arr);
                }
            });
        }
        FLOAT_OUT_BOY_CONFIG_LEN
    }

    // C map: `set_cfg` validates/sanitizes lock-free and hands the candidate to
    // `Main` through `pending_config` so BLE/USB threads never block on locks or EEPROM.
    fn set_config(
        shared: &FloatOutBoyShared,
        bytes: &[u8],
        _fw: &vescpkg_rs::Firmware,
        _io: &mut vescpkg_rs::FirmwareEffects,
    ) -> Result<(), Self::Error> {
        let flags = shared.runtime_flags();
        let mut words = [0_u32; CONFIG_SEQLOCK_WORDS];
        stage_pending_config(bytes, flags.mode(), flags.is_running(), 0, &mut words)?;
        shared.pending_config.with_shared_writer(|writer| {
            let next_gen = shared
                .pending_config_gen
                .fetch_add(1, Ordering::Relaxed)
                .wrapping_add(1);
            if let Some(gen_word) = words.first_mut() {
                *gen_word = next_gen;
            }
            writer.write_ref(&words);
        });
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
