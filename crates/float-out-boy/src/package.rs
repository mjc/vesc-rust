//! Float Out Boy package app-data boundary.
//!
//! Float Out Boy `v1.2.1` (`0ef6e99d8701`) anchors:
//! - `third_party/float-out-boy/src/main.c:2143-2295` handles incoming app-data commands.
//! - `third_party/float-out-boy/src/main.c:2334-2403` owns custom config get/set/XML and stop cleanup.
//! - `third_party/float-out-boy/src/main.c:2456-2457` registers custom config and app-data handlers.
//!
//! The Rust state here is still a narrow `FloatOutBoyPackageState`, not upstream's
//! full `Data`; upstream shares `Data *` through `ARG` for app-data, custom
//! config, BMS, threads, and stop cleanup.

mod callbacks;
mod custom_config;
mod imu_callback;
pub(crate) mod motor_control;
mod startup;
mod state;
mod threads;

pub use self::callbacks::FloatOutBoyAppData;
pub use self::custom_config::FloatOutBoyCustomConfig;
pub(crate) use self::custom_config::{
    CONFIG_SEQLOCK_WORDS, unpack_bytes_le as unpack_config_bytes_le,
};
pub use self::imu_callback::FloatOutBoyImuRead;
pub(crate) use self::state::RideData;
#[cfg(test)]
pub(crate) use self::state::bms_runtime::REFLOAT_BMS_POLICY;
pub use self::state::{FloatOutBoyPackageState, FloatOutBoyShared, FloatOutBoyStartTokens};

pub(crate) fn stop(_state: &mut FloatOutBoyPackageState) -> vescpkg_rs::PackageStopDisposition {
    vescpkg_rs::PackageStopDisposition::Drop
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn init_payload(
    payload: &mut vescpkg_rs::PayloadInit<'_, crate::FloatOutBoyPackage>,
    io: &mut vescpkg_rs::FirmwareEffects,
) -> FloatOutBoyStartTokens {
    startup::init_float_out_boy_payload(payload, io)
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn start(
    ctx: &mut vescpkg_rs::PackageStartContext<'_, crate::FloatOutBoyPackage>,
    mut tokens: FloatOutBoyStartTokens,
) -> Result<(), vescpkg_rs::PackageStartError> {
    // C map: package init allocates Data, refreshes motor config, installs stop
    // state, spawns main/aux threads, registers callbacks, and adds loader
    // extensions at `third_party/float-out-boy/src/main.c:2419-2461`.
    // VESC calls native init at `base + 4 | 1` without relocating data words at
    // `third_party/vesc/lispBM/lispif_c_lib.c:1087-1100`, so keep this as direct calls;
    // a function-pointer table would contain image-relative addresses.
    // Best-effort tail: upstream registers IMU, config/app-data, and extensions
    // at `third_party/float-out-boy/src/main.c:2454-2459` without failing init.
    // Callbacks (`CustomConfig`, `AppData`, `Imu`) are registered automatically
    // by `vescpkg-rs` after `start` returns `Ok(())`.
    startup::seed_float_out_boy_startup(ctx, &mut tokens.main_seed);
    threads::spawn_float_out_boy_threads(ctx, tokens)?;
    let _ = crate::extensions::register_float_out_boy_extensions(ctx);
    Ok(())
}

#[cfg(test)]
mod tests;

#[cfg(test)]
pub(crate) mod test_support;
