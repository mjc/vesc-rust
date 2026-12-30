use super::state::{AppDataChannelPerms, FloatOutBoyStartTokens, MainWorkerSeed};
use super::{FloatOutBoyAppData, FloatOutBoyImuRead, FloatOutBoyShared};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES};
use vescpkg_rs::{EepromWordOffset, FirmwareEffects, PackageStartContext, PayloadInit};

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_shared_slot(
    payload: &mut PayloadInit<'_, crate::FloatOutBoyPackage>,
) -> (
    FloatOutBoyStartTokens,
    super::imu_callback::ImuChannelPerms,
    AppDataChannelPerms,
) {
    let (init, tokens, imu_perms, app_perms) = FloatOutBoyShared::init_in_place();
    payload.init_shared_in_place(init);
    (tokens, imu_perms, app_perms)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_imu_slot(
    payload: &mut PayloadInit<'_, crate::FloatOutBoyPackage>,
    perms: super::imu_callback::ImuChannelPerms,
) {
    payload.init_imu_in_place(FloatOutBoyImuRead::init_in_place(perms));
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_app_data_slot(
    payload: &mut PayloadInit<'_, crate::FloatOutBoyPackage>,
    perms: AppDataChannelPerms,
) {
    payload.init_app_data_in_place(FloatOutBoyAppData::init_in_place(perms));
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
) -> FloatOutBoyStartTokens {
    let (tokens, imu_perms, app_perms) = init_shared_slot(payload);
    init_imu_slot(payload, imu_perms);
    init_app_data_slot(payload, app_perms);
    tokens
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn seed_startup_config_from_eeprom(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    io: &mut FirmwareEffects,
) -> bool {
    // Read into a stack scratch buffer and stage the payload separately from
    // `finalize_startup_config` so the 282 B buffer never overlaps with LED/BMS
    // validation or snapshot packing on the 1 KiB init stack.
    let mut image = [0; FLOAT_OUT_BOY_CONFIG_LEN];
    let (signature, payload) = image.split_at_mut(FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES.len());
    let loaded = {
        let eeprom = io.eeprom();
        eeprom.read_bytes(signature).is_ok()
            && signature == FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES
            && eeprom
                .read_bytes_at(EepromWordOffset::from_index(1), payload)
                .is_ok()
    };
    if loaded {
        let _ = shared.main_state.with_mut(&mut seed.main_state, |state| {
            let _ = state.stage_startup_config_payload(payload);
        });
    }
    loaded
}

/// Seed persisted config and initialize the optional data-recorder buffer before workers start.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn seed_float_out_boy_startup(
    ctx: &mut PackageStartContext<'_, crate::FloatOutBoyPackage>,
    main_seed: &mut MainWorkerSeed,
) {
    let shared = ctx.shared();
    if seed_startup_config_from_eeprom(shared, main_seed, ctx.effects()) {
        // Validate and publish after `seed_startup_config_from_eeprom` returns so
        // its 282 B EEPROM buffer does not overlap with validation or snapshot packing.
        // `main_to_aux` is published by `FloatOutBoyMainWorker::start` before waking `Aux`.
        let _ = shared
            .main_state
            .with_mut(&mut main_seed.main_state, |state| {
                state.finalize_startup_config();
                shared.publish_pre_worker_snapshots(state, &mut main_seed.tx);
            });
    }
    let buffer = ctx.take_data_recorder_buffer();
    shared.initialize_data_recorder(buffer, ctx.effects());
}

#[cfg(test)]
mod tests;
