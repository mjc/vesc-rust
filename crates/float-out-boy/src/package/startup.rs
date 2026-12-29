use super::{FloatOutBoyAppData, FloatOutBoyImuRead, FloatOutBoyShared};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES};
use vescpkg_rs::{EepromWordOffset, FirmwareEffects, PackageStartContext, PayloadInit};

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_shared_slot(
    payload: &mut PayloadInit<'_, crate::FloatOutBoyPackage>,
    imu_perms: &mut Option<super::channels::ImuChannelPerms>,
) {
    payload.init_shared_in_place(FloatOutBoyShared::init_in_place(imu_perms));
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_imu_slot(
    payload: &mut PayloadInit<'_, crate::FloatOutBoyPackage>,
    perms: super::channels::ImuChannelPerms,
) {
    payload.init_imu_in_place(FloatOutBoyImuRead::init_in_place(perms));
}

/// Initialize Float Out Boy's heap-owned payload domains directly in place.
///
/// Upstream uses firmware `malloc(sizeof(Data))` at `third_party/float-out-boy/src/main.c:2419`,
/// reads config in `data_init` at `third_party/float-out-boy/src/main.c:2424`, and stores the same
/// pointer in `info->arg` at `third_party/float-out-boy/src/main.c:2432`. Initializing in place
/// keeps `FloatOutBoyPackageState` off the startup call stack.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn init_float_out_boy_payload(
    payload: &mut PayloadInit<'_, crate::FloatOutBoyPackage>,
    _io: &mut FirmwareEffects,
) {
    let mut imu_perms = None;
    init_shared_slot(payload, &mut imu_perms);
    if let Some(perms) = imu_perms {
        init_imu_slot(payload, perms);
    }
    payload.write_app_data(FloatOutBoyAppData);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn seed_startup_config_from_eeprom(shared: &FloatOutBoyShared, io: &mut FirmwareEffects) {
    // Read before storing so a missing tail word cannot publish a partial image.
    let mut image = [0; FLOAT_OUT_BOY_CONFIG_LEN];
    let loaded = {
        let eeprom = io.eeprom();
        let (signature, payload) = image.split_at_mut(FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES.len());
        eeprom.read_bytes(signature).is_ok()
            && signature == FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES
            && eeprom
                .read_bytes_at(EepromWordOffset::from_index(1), payload)
                .is_ok()
    };
    if loaded {
        shared.with_state_mut(io, |state| state.seed_startup_config(&image));
    }
}

/// Seed persisted config and initialize the optional data-recorder buffer before workers start.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn seed_float_out_boy_startup(ctx: &mut PackageStartContext<'_, crate::FloatOutBoyPackage>) {
    let shared = ctx.shared();
    seed_startup_config_from_eeprom(shared, ctx.effects());
    let buffer = ctx.take_data_recorder_buffer();
    shared.initialize_data_recorder(buffer, ctx.effects());
}

#[cfg(test)]
mod tests;
