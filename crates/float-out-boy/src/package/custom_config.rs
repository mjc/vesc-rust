use super::FloatOutBoyShared;
use super::state::validate_custom_config_candidate;
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_XML, FLOAT_OUT_BOY_DEFAULT_CONFIG,
};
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

/// Float Out Boy's typed custom-config callback set.
///
/// C map: `get_cfg`, `set_cfg`, and `get_cfg_xml` are implemented at
/// `third_party/float-out-boy/src/main.c:2334-2396` and registered at `:2455`.
pub struct FloatOutBoyCustomConfig;

/// The exact wire image accepted by the callback, with its ride-time override.
struct ValidatedConfig<'a> {
    bytes: &'a [u8; FLOAT_OUT_BOY_CONFIG_LEN],
    is_running: bool,
}

impl<'a> ValidatedConfig<'a> {
    // Keep the 480-byte candidate and 284-byte packed image in separate frames.
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn parse(bytes: &'a [u8], flags: super::state::RuntimeFlagsSnapshot) -> Result<Self, ()> {
        let bytes: &[u8; FLOAT_OUT_BOY_CONFIG_LEN] = bytes.try_into().map_err(|_| ())?;
        validate_custom_config_candidate(bytes, flags.mode()).ok_or(())?;
        Ok(Self {
            bytes,
            is_running: flags.is_running(),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn stage(self, shared: &FloatOutBoyShared) {
        let mut words = PackedWords::from_bytes_le(self.bytes);
        words.with_bytes_le_mut(|bytes| {
            if self.is_running
                && let Some(disabled) = bytes.get_mut(METADATA_DISABLED_OFFSET)
            {
                *disabled = 0;
            }
            if let Some(is_default) = bytes.get_mut(METADATA_IS_DEFAULT_OFFSET) {
                *is_default = 0;
            }
        });
        let _ = shared.pending_config.stage_ref(&words);
    }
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
        ValidatedConfig::parse(bytes, shared.runtime_flags())?.stage(shared);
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
