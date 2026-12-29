use super::FloatOutBoyShared;
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_XML, FLOAT_OUT_BOY_DEFAULT_CONFIG,
    FloatOutBoyConfigImage,
};
use vescpkg_rs::ConfigXml;

/// Float Out Boy's typed custom-config callback set.
///
/// C map: `get_cfg`, `set_cfg`, and `get_cfg_xml` are implemented at
/// `third_party/float-out-boy/src/main.c:2334-2396` and registered at `:2455`.
pub struct FloatOutBoyCustomConfig;

// C map: this trait is the typed equivalent of `get_cfg`, `set_cfg`, and
// `get_cfg_xml` in `third_party/float-out-boy/src/main.c:2334-2396`.
impl vescpkg_rs::CustomConfigHandler<FloatOutBoyShared> for FloatOutBoyCustomConfig {
    const LEN: usize = FLOAT_OUT_BOY_CONFIG_LEN;
    type Error = ();

    // C map: `get_cfg` serializes `data_float_out_boy_config` for the default request.
    fn default_config() -> &'static [u8] {
        &FLOAT_OUT_BOY_DEFAULT_CONFIG
    }

    // C map: `get_cfg` serializes active `d->float_conf` for the current request.
    fn write_current_config(
        shared: &FloatOutBoyShared,
        out: &mut [u8],
        _fw: &vescpkg_rs::Firmware,
        lock: &mut vescpkg_rs::NoSlowIo,
    ) -> usize {
        shared.with_state(lock, |state| {
            let bytes = state.serialized_config();
            let Some(dst) = out.get_mut(..bytes.len()) else {
                return 0;
            };
            for (slot, &byte) in dst.iter_mut().zip(bytes) {
                *slot = byte;
            }
            bytes.len()
        })
    }

    // C map: `set_cfg` in upstream validates/sanitizes, stores into `d->float_conf`,
    // and (in C) persists/reconfigures via EEPROM + `configure(d)`.
    fn set_config(
        shared: &FloatOutBoyShared,
        bytes: &[u8],
        fw: &vescpkg_rs::Firmware,
        io: &mut vescpkg_rs::FirmwareEffects,
    ) -> Result<(), Self::Error> {
        // VESC 6.06+ releases motor control during flash. Apply in RAM first and
        // defer persistence until the package has remained safely stopped.
        let mut candidate = FloatOutBoyConfigImage::from_raw_bytes([0; FLOAT_OUT_BOY_CONFIG_LEN]);
        let bms = candidate.parse_into_staging(bytes).ok_or(())?;
        let pending = shared.with_state_mut(io, |state| {
            state.prepare_custom_config(&mut candidate)?;
            let now = fw.clock().now();
            state.apply_settings(&candidate, bms);
            state.refresh_idle_epoch(now);
            let pending = state.begin_active_config_persistence(now);
            if pending.is_none() {
                state.alert_after_configure();
            }
            Ok(pending)
        })?;
        if pending.is_some() {
            finish_config_change(shared, io, pending, || fw.clock().now());
        }
        Ok(())
    }

    // C map: `get_cfg_xml` in upstream returns `data_float_out_boy_config_` directly.
    fn config_xml() -> ConfigXml<'static> {
        runtime_float_out_boy_config_xml()
    }
}

/// Complete an applied change outside the original state phase. A lock command
/// can require migration and an alert even when the image needs no write.
pub(super) fn finish_config_change(
    shared: &FloatOutBoyShared,
    io: &mut vescpkg_rs::FirmwareEffects,
    pending: Option<(FloatOutBoyConfigImage, vescpkg_rs::WriteToken)>,
    now: impl FnOnce() -> vescpkg_rs::SystemInstant,
) {
    let written = pending.map(|(config, token)| {
        let stored = super::state::store_persisted_config(io, &config);
        (token, stored)
    });
    super::state::migrate_legacy_firmware_imu_settings(io);
    shared.with_state_mut(io, |state| {
        if let Some((token, stored)) = written {
            state.finish_config_persistence(token, stored, now());
        }
        state.alert_after_configure();
    });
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
