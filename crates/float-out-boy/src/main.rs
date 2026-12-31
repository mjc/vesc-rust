//! Float Out Boy VESC package payload.
//!
//! This crate owns Float Out Boy-specific ride state, balancing, command, and app-data
//! semantics for the Rust port. Generic loader, lifecycle, firmware, units, and
//! semantic wrapper code lives in `vescpkg-rs`.
//!
//! Device builds stay `no_std`; startup state is allocated directly by firmware.
//!
//! Source map: package initialization mirrors Float Out Boy's `start`/`stop` wiring at
//! `third_party/float-out-boy/src/main.c:2401-2460`.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings)]
#![deny(unsafe_code)]
#![forbid(unused_extern_crates)]
// An embedded package cannot unwind or print a useful panic report. Keep
// explicit crash shortcuts out of the production entrypoint and its modules.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(any(test, not(target_arch = "arm")))]
extern crate std;

#[cfg(test)]
macro_rules! assert_f32_eq {
    ($actual:expr, $expected:expr $(,)?) => {{
        let actual: f32 = $actual;
        let expected: f32 = $expected;
        let tolerance = f32::EPSILON * actual.abs().max(expected.abs()).max(1.0) * 4.0;
        let exactly_equal = !actual.is_nan() && actual.to_bits() == expected.to_bits();
        assert!(
            exactly_equal
                || (actual.is_finite()
                    && expected.is_finite()
                    && (actual - expected).abs() <= tolerance),
            "expected {expected:?}, got {actual:?} (tolerance {tolerance:?})"
        );
    }};
}

#[cfg(test)]
macro_rules! assert_f32_ne {
    ($actual:expr, $expected:expr $(,)?) => {{
        let actual: f32 = $actual;
        let expected: f32 = $expected;
        let tolerance = f32::EPSILON * actual.abs().max(expected.abs()).max(1.0) * 4.0;
        let exactly_equal = !actual.is_nan() && actual.to_bits() == expected.to_bits();
        assert!(
            !exactly_equal
                && (!actual.is_finite()
                    || !expected.is_finite()
                    || (actual - expected).abs() > tolerance),
            "expected values to differ by more than {tolerance:?}, both were near {actual:?}"
        );
    }};
}

mod balance;
mod beeper;
mod config;
mod extensions;
use protocol::{FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRunState};
mod leds;
mod motor_torque;
mod package;
mod protocol;
#[cfg(test)]
mod refloat;

/// VESC package entrypoint for Float Out Boy.
pub struct FloatOutBoyPackage;

impl vescpkg_rs::VescPackage for FloatOutBoyPackage {
    type Shared = crate::package::FloatOutBoyShared;
    type Imu = crate::package::FloatOutBoyImuRead;
    type AppData = crate::package::FloatOutBoyAppData;
    type AppDataReply = vescpkg_rs::AppDataReplyBuffer<511>;
    type CustomConfig = crate::package::FloatOutBoyCustomConfig;
    type StartTokens = crate::package::FloatOutBoyStartTokens;

    fn init_payload(
        payload: &mut vescpkg_rs::PayloadInit<'_, Self>,
        _fw: &vescpkg_rs::Firmware,
        io: &mut vescpkg_rs::FirmwareEffects,
    ) -> Result<Self::StartTokens, vescpkg_rs::PackageStartError> {
        Ok(crate::package::init_payload(payload, io))
    }

    fn start(
        ctx: &mut vescpkg_rs::PackageStartContext<'_, Self>,
        tokens: Self::StartTokens,
    ) -> Result<(), vescpkg_rs::PackageStartError> {
        crate::package::start(ctx, tokens)
    }

    fn stop(
        shared: &mut Self::Shared,
        _imu: &mut Self::Imu,
        _app_data: &mut Self::AppData,
    ) -> vescpkg_rs::PackageStopDisposition {
        #[cfg(not(feature = "alloc"))]
        shared.close_internal_leds();
        let disposition = crate::package::stop(shared.state_mut());
        #[cfg(not(feature = "alloc"))]
        if shared.led_dma.is_claimed() {
            return vescpkg_rs::PackageStopDisposition::Retain;
        }
        disposition
    }
}

vescpkg_rs::vesc_package!(FloatOutBoyPackage);

#[cfg(test)]
mod tests;
