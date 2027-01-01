use super::FloatOutBoyShared;
use super::state::validate_custom_config_candidate;
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_XML, FLOAT_OUT_BOY_DEFAULT_CONFIG,
};
use vescpkg_rs::{ConfigMailbox, ConfigXml, PackedWords};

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

/// The mailbox can only publish images accepted by the callback validator.
/// Its zeroed initial payload is never offered as a pending generation.
pub(super) struct PendingConfigMailbox {
    inner: ConfigMailbox<PackedWords<CONFIG_SEQLOCK_WORDS>>,
}

/// Only the mailbox can issue an acknowledgement for a staged generation.
#[derive(Debug, PartialEq, Eq)]
#[cfg_attr(test, derive(Clone))]
pub(super) struct PendingConfigAck(u32);

/// A stable snapshot whose bytes were validated before publication.
pub(super) struct ValidatedConfigSnapshot<'a>(&'a [u8; FLOAT_OUT_BOY_CONFIG_LEN]);

impl ValidatedConfigSnapshot<'_> {
    pub(super) fn decode_into(
        &self,
        candidate: &mut crate::config::FloatOutBoyConfig,
    ) -> crate::config::BmsConfig {
        candidate.decode_from_bytes(self.0);
        // BmsThresholds has a checked constructor; it must be reconstructed
        // from the compact image even though these values were already checked.
        candidate.bms().monitoring_config()
    }
}

impl PendingConfigMailbox {
    pub(super) fn init_in_place_zeroed() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(PendingConfigMailbox {
            zeroed { inner: ConfigMailbox::init_in_place_zeroed() }
        })
    }

    #[cfg(test)]
    pub(super) fn new_for_test() -> Self {
        Self {
            inner: ConfigMailbox::new(PackedWords::ZERO),
        }
    }

    #[cfg(test)]
    pub(super) fn stage_for_test(
        &self,
        bytes: &[u8; FLOAT_OUT_BOY_CONFIG_LEN],
    ) -> PendingConfigAck {
        validate_custom_config_candidate(bytes, crate::protocol::FloatOutBoyMode::Normal)
            .expect("test image must validate");
        PendingConfigAck(
            ValidatedConfig {
                image: ValidatedConfigSnapshot(bytes),
                is_running: false,
            }
            .stage(self),
        )
    }

    pub(super) fn mark_applied(&self, PendingConfigAck(seq): PendingConfigAck) {
        self.inner.mark_applied(seq);
    }

    pub(super) fn with_unapplied<R>(
        &self,
        f: impl FnOnce(PendingConfigAck, &ValidatedConfigSnapshot<'_>) -> R,
    ) -> Option<R> {
        self.inner
            .with_unapplied(|seq, words| {
                words.with_bytes_le(|bytes| {
                    // The packed representation always contains the full wire image.
                    let raw = bytes.first_chunk::<FLOAT_OUT_BOY_CONFIG_LEN>()?;
                    Some(f(PendingConfigAck(seq), &ValidatedConfigSnapshot(raw)))
                })
            })
            .flatten()
    }
}

/// Float Out Boy's typed custom-config callback set.
///
/// C map: `get_cfg`, `set_cfg`, and `get_cfg_xml` are implemented at
/// `third_party/float-out-boy/src/main.c:2334-2396` and registered at `:2455`.
pub struct FloatOutBoyCustomConfig;

/// The exact wire image accepted by the callback, with its ride-time override.
struct ValidatedConfig<'a> {
    image: ValidatedConfigSnapshot<'a>,
    is_running: bool,
}

impl<'a> ValidatedConfig<'a> {
    // Keep the 480-byte candidate and 284-byte packed image in separate frames.
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn parse(bytes: &'a [u8], flags: super::state::RuntimeFlagsSnapshot) -> Result<Self, ()> {
        let bytes: &[u8; FLOAT_OUT_BOY_CONFIG_LEN] = bytes.try_into().map_err(|_| ())?;
        validate_custom_config_candidate(bytes, flags.mode()).ok_or(())?;
        Ok(Self {
            image: ValidatedConfigSnapshot(bytes),
            is_running: flags.is_running(),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn stage(self, pending: &PendingConfigMailbox) -> u32 {
        let mut words = PackedWords::from_bytes_le(self.image.0);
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
        pending.inner.stage_ref(&words)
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
        let Some(dst) = out.first_chunk_mut::<FLOAT_OUT_BOY_CONFIG_LEN>() else {
            return 0;
        };
        if shared
            .pending_config
            .inner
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
        ValidatedConfig::parse(bytes, shared.runtime_flags())?.stage(&shared.pending_config);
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
