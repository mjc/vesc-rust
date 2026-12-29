use super::{FloatOutBoyPackageState, FloatOutBoySharedState};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES};
use vescpkg_rs::{EepromWordOffset, PackageStart, StatefulPackageStart};

/// Allocate and install Float Out Boy startup state using firmware memory.
///
/// Upstream uses firmware `malloc(sizeof(Data))` at `third_party/float-out-boy/src/main.c:2419`,
/// reads config in `data_init` at `third_party/float-out-boy/src/main.c:2424`, and stores the same
/// pointer in `info->arg` at `third_party/float-out-boy/src/main.c:2432`. The config prefix is seeded
/// during native-lib initialization so persisted settings are visible immediately; the main thread
/// performs the validated fallback load when that seed is unavailable.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn install_float_out_boy_package_state(
    start: PackageStart<'_>,
) -> Result<StatefulPackageStart<'_, FloatOutBoyPackageState>, vescpkg_rs::PackageStartError> {
    let mut started = start.install_runtime_state_with_shared_in_place(
        FloatOutBoyPackageState::default_in_place(),
        FloatOutBoySharedState::new(),
    )?;
    let buffer = started.take_data_recorder_buffer();
    let _ = started.with_runtime_shared_state(|shared| shared.initialize_data_recorder(buffer));
    // Read before locking so a missing tail word cannot publish a partial image.
    let mut image = [0; FLOAT_OUT_BOY_CONFIG_LEN];
    let loaded = started.with_effects(|effects| {
        let eeprom = effects.eeprom();
        let (signature, payload) = image.split_at_mut(FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES.len());
        eeprom.read_bytes(signature).is_ok()
            && signature == FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES
            && eeprom
                .read_bytes_at(EepromWordOffset::from_index(1), payload)
                .is_ok()
    });
    started.with_runtime_state_mut(|state| {
        if loaded {
            state.seed_startup_config(&image);
        }
    });
    Ok(started)
}

#[cfg(test)]
mod tests;
