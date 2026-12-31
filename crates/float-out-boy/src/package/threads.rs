//! Worker startup, stack budgets, and messages exchanged between Main and Aux.

use crate::package::state::InternalLedStepOutcome;
use crate::package::state::{FloatOutBoyStartTokens, snapshot_motor_config};
use vescpkg_rs::{SampleRate, SystemInstant};

pub(in crate::package) mod aux_worker;
mod main_inputs;
pub(in crate::package) mod main_worker;

use aux_worker::FloatOutBoyAuxWorker;
use main_worker::FloatOutBoyMainWorker;

/// Zero-sized capability tag for the `Aux` -> `Main` event queue producer.
pub(in crate::package) struct AuxEventProdTag;

/// Discrete event pushed from `FloatOutBoyAuxWorker` to `FloatOutBoyMainWorker`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum AuxEvent {
    ImuRate { rate: SampleRate, at: SystemInstant },
    LedHardware(InternalLedStepOutcome),
}

/// LED commands and current limits published on change. Live currents come from the ride snapshot.
///
/// Full LED hardware/effects configurations are read directly from `active_config`,
/// runtime enable/headlights overrides from `runtime_flags`, and ride frame inputs
/// from `ride_telemetry`.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct AuxLedState {
    pub(in crate::package) replace_seq: u32,
    pub(in crate::package) replace_open: bool,
    pub(in crate::package) effects_seq: u32,
    pub(in crate::package) confirmation_seq: u32,
    pub(in crate::package) confirmation_ticks: u32,
    pub(in crate::package) motor_limits:
        vescpkg_rs::DirectionalCurrentLimits<vescpkg_rs::MotorCurrentLimit>,
    pub(in crate::package) battery_limits:
        vescpkg_rs::DirectionalCurrentLimits<vescpkg_rs::InputCurrent>,
}

// Each area includes 416 B for ChibiOS and interrupt context. Keep room
// above the audited Rust call chains for indirect VESC_IF calls.
const MAIN_WORKER_WORKING_AREA_BYTES: usize = 2_816;
const AUX_WORKER_WORKING_AREA_BYTES: usize = 2_048;
/// Start Float Out Boy runtime threads from loader-owned package state.
///
/// Upstream performs this between loader metadata setup
/// (third_party/float-out-boy/src/main.c:2431-2432) and callback registration
/// (third_party/float-out-boy/src/main.c:2455-2459).
#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn spawn_float_out_boy_threads(
    ctx: &mut vescpkg_rs::PackageStartContext<'_, crate::FloatOutBoyPackage>,
    mut tokens: FloatOutBoyStartTokens,
) -> Result<(), vescpkg_rs::PackageStartError> {
    let firmware = ctx.firmware();
    let telemetry = firmware.telemetry();
    let settings = firmware.settings();
    let orientation = firmware.imu().orientation();
    let shared = ctx.shared();
    let _ = shared
        .main_state
        .with_mut(&mut tokens.main_seed.main_state, |state| {
            state.motor_config = snapshot_motor_config(telemetry, settings);
            state.initialize_balance_filter(orientation);
            shared.publish_initial(state, &mut tokens.main_seed.tx);
        });
    ctx.spawn_worker::<FloatOutBoyMainWorker, MAIN_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB main"),
        tokens.main_seed,
    )?;
    ctx.spawn_worker::<FloatOutBoyAuxWorker, AUX_WORKER_WORKING_AREA_BYTES>(
        vescpkg_rs::thread_name!("FOB aux"),
        tokens.aux_seed,
    )
}

#[cfg(test)]
pub(in crate::package) use tests::{drain_main_inputs_only_for_test, flush_main_inputs_for_test};

#[cfg(test)]
mod tests;
