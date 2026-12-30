//! `LispBM` extensions required by Float Out Boy's package loader.
//!
//! Float Out Boy `v1.2.1` (`0ef6e99d8701`) defines `ext_set_fw_version` in
//! `third_party/float-out-boy/src/main.c:2305-2313`, `ext_bms` in
//! `third_party/float-out-boy/src/main.c:2315-2331`, and registers both names in
//! `third_party/float-out-boy/src/main.c:2458-2459`. The Lisp loader calls them immediately
//! after native load in `third_party/float-out-boy/lisp/package.lisp:4-17`.

use crate::package::FloatOutBoyShared;

#[cfg(test)]
use vescpkg_rs::ExtensionDescriptor;
use vescpkg_rs::{BmsSample, LispArgs, LispValue, NoSlowIo};

fn float_out_boy_bms_sample_from_lisp_args(args: &LispArgs<'_>) -> Option<BmsSample> {
    (args.len() > 5).then_some(())?;
    BmsSample::try_from_telemetry(
        args.get(0)?.decode_number_as_f32()?,
        args.get(1)?.decode_number_as_f32()?,
        args.get(2)?.decode_number_as_i32()?,
        args.get(3)?.decode_number_as_i32()?,
        args.get(4)?.decode_number_as_i32()?,
        args.get(5)?.decode_number_as_f32()?,
    )
}

/// Called from Float Out Boy's Lisp loader and BMS polling loop.
///
/// Upstream returns `d->float_conf.bms.enabled` at
/// `third_party/float-out-boy/src/main.c:2319-2331`.
pub(crate) struct ExtBms;

impl vescpkg_rs::LbmExtension<FloatOutBoyShared> for ExtBms {
    fn call(shared: &FloatOutBoyShared, args: LispArgs<'_>, _lock: &mut NoSlowIo) -> LispValue {
        if !shared.runtime_flags().bms_enabled() {
            return LispValue::boolean(false);
        }
        if let Some(sample) = float_out_boy_bms_sample_from_lisp_args(&args) {
            let _ = shared.bms_sample.stage_ref(&sample);
        }
        LispValue::boolean(true)
    }
}

/// Called from Float Out Boy's Lisp loader to pass firmware version components.
///
/// Upstream stores these components into `Data` at `third_party/float-out-boy/src/main.c:2305-2311`.
/// The Rust port does not retain these components; it stays registered so
/// `package.lisp` receives `true`.
struct ExtSetFwVersion;

impl vescpkg_rs::LbmExtension<FloatOutBoyShared> for ExtSetFwVersion {
    fn call(shared: &FloatOutBoyShared, args: LispArgs<'_>, _lock: &mut NoSlowIo) -> LispValue {
        let _ = (shared, args);
        LispValue::true_value()
    }
}

/// Return the native extension descriptors required by upstream `package.lisp`.
#[cfg(test)]
fn package_extension_descriptors() -> [ExtensionDescriptor<FloatOutBoyShared>; 2] {
    [
        ExtensionDescriptor::stateful::<crate::FloatOutBoyPackage, ExtSetFwVersion>(
            vescpkg_rs::extension_name!("ext-set-fw-version"),
        ),
        ExtensionDescriptor::stateful::<crate::FloatOutBoyPackage, ExtBms>(
            vescpkg_rs::extension_name!("ext-bms"),
        ),
    ]
}

/// Register Float Out Boy's loader extensions with runtime names and handlers.
///
/// Upstream reaches this after custom config and app-data setup in
/// `third_party/float-out-boy/src/main.c:2456-2459`; Rust package init
/// reaches this after payload seeding and runtime thread startup.
///
/// # Errors
///
/// Returns [`vescpkg_rs::PackageStartError`] if the firmware cannot register
/// the package's extension descriptors.
pub fn register_float_out_boy_extensions(
    ctx: &mut vescpkg_rs::PackageStartContext<'_, crate::FloatOutBoyPackage>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    // C map: Float Out Boy registers loader extensions from the loaded package image at
    // `third_party/float-out-boy/src/main.c:2458-2459`; VESC stores that image base in loader
    // metadata before calling init at `third_party/vesc/lispBM/lispif_c_lib.c:1087-1100`.
    let fw_version = ctx
        .register_extension::<ExtSetFwVersion>(vescpkg_rs::extension_name!("ext-set-fw-version"));
    let bms = ctx.register_extension::<ExtBms>(vescpkg_rs::extension_name!("ext-bms"));
    fw_version.and(bms)
}

#[cfg(test)]
mod bms_tests;
#[cfg(test)]
mod tests;
