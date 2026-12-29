//! Keel Ride boots armed with output inactive until the rider mounts.
#![no_std]
#![deny(warnings)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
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
        clippy::unwrap_used,
    )
)]

extern crate alloc;

use keel_core::balance::Observation;
#[cfg(test)]
use keel_core::lifecycle::{Decision, Stop};
use keel_core::lifecycle::{Frame, Handtest, Pads, Protection};
#[cfg(test)]
use keel_core::ride::BoardParams;
use vescpkg_rs::Firmware;
use vescpkg_rs::prelude::*;
#[cfg(test)]
use vescpkg_rs::{Acceleration, AngularVelocity};
use vescpkg_rs::{
    Angle, Current, Ratio, Rpm, SignedRatio, Speed, SystemInstant, Temperature, TickDuration,
    VescSeconds, Voltage,
};
mod bms_guard;
mod braking;
mod config_store;
mod control;
mod feedback;
mod inputs;
mod leds;
mod panel;
use control::{ArmedMode, ControlState, Motion, PanelAccess};
#[cfg(test)]
use control::{AuthorizedCurrent, IdleStage, JobAccess, OutputFailed};
mod rt_plot;
mod sample_handoff;
mod services;
mod session;
mod settings;
mod startup;
mod terminal_cmd;
#[cfg(test)]
mod tests;
mod timing;
mod trace;
mod wire;
mod worker;

#[cfg(test)]
use session::Diagnostics;
pub use session::Session;
pub(crate) use session::{ConfigPersistenceStatus, Job, Output, Reading};
pub(crate) use worker::Worker;

// Refloat e96ddab, src/main.c pid_control, MODE_HANDTEST.
pub(crate) const HANDTEST_CURRENT: Current = Handtest::CURRENT_LIMIT;

/// Keel balance package.
pub struct Keel;
/// Keel app-data panel handler.
pub struct Panel;
pub use config_store::KeelCustomConfig;
pub use sample_handoff::Sample;

/// Shared package state used by firmware callbacks and the Keel worker.
pub struct KeelShared {
    pub(crate) session: vescpkg_rs::PackageMutex<Session>,
}

impl KeelShared {
    pub(crate) fn init_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>
    {
        vescpkg_rs::init_in_place!(KeelShared {
            session: vescpkg_rs::PackageMutex::init_in_place(Session::init_in_place()),
        })
    }

    pub(crate) fn with_session<R>(
        &self,
        token: &mut impl vescpkg_rs::LockToken,
        f: impl FnOnce(&mut Session) -> R,
    ) -> R {
        self.session.with_lock(token, f)
    }
}

impl VescPackage for Keel {
    type Shared = KeelShared;
    type Imu = Sample;
    type AppData = Panel;
    type AppDataReply = vescpkg_rs::AppDataReplyBuffer<511>;
    type CustomConfig = config_store::KeelCustomConfig;
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<Self::StartTokens, PackageStartError> {
        payload.init_shared_in_place(KeelShared::init_in_place());
        payload.write_imu(Sample);
        payload.write_app_data(Panel);
        Ok(())
    }

    fn start(
        ctx: &mut PackageStartContext<'_, Self>,
        _tokens: Self::StartTokens,
    ) -> Result<(), PackageStartError> {
        startup::start_package(ctx)
    }
}

vescpkg_rs::vesc_package!(Keel, library);
