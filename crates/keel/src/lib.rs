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
mod channels;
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
#[derive(Default)]
pub struct Panel {
    pub(crate) lcm_name: [u8; 20],
}

pub use config_store::KeelCustomConfig;
pub use sample_handoff::Sample;

/// Shared package state used by firmware callbacks and the Keel worker.
pub struct KeelShared {
    pub(crate) session: vescpkg_rs::PackageMutex<Session>,
    pub(crate) imu_control_view:
        vescpkg_rs::Seqlock<channels::ImuControlView, channels::ImuCtrlTag>,
    pub(crate) latest_reading:
        vescpkg_rs::Seqlock<channels::ReadingEnvelope, channels::ImuReadingTag>,
    pub(crate) imu_timing: vescpkg_rs::Seqlock<channels::ImuTimingSnapshot, channels::ImuTimingTag>,
    pub(crate) imu_trip: vescpkg_rs::Seqlock<channels::ImuTrip, channels::ImuTripTag>,
    pub(crate) trace_events: vescpkg_rs::SpscQueue<
        channels::TraceEvent,
        { channels::TRACE_QUEUE_CAPACITY },
        channels::TraceProdTag,
        channels::TraceConsTag,
    >,
    pub(crate) telemetry_snapshot:
        vescpkg_rs::Seqlock<channels::TelemetrySnapshot, channels::TelemetryTag>,
    pub(crate) config_snapshot: vescpkg_rs::Seqlock<channels::ConfigSnapshot, channels::ConfigTag>,
    pub(crate) bms_latest: vescpkg_rs::Seqlock<channels::BmsEnvelope, vescpkg_rs::SharedWriter>,
    pub(crate) plot_enabled: vescpkg_rs::AtomicFlag,
    pub(crate) imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
}

impl KeelShared {
    pub(crate) fn init_in_place() -> (
        impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>,
        channels::SampleChannels,
    ) {
        let (imu_control_view, ctrl_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (latest_reading, reading_tx) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        let (imu_timing, timing_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (imu_trip, trip_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (trace_events, trace_tx, trace_rx) = vescpkg_rs::SpscQueue::init_in_place();
        let (telemetry_snapshot, telemetry_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (config_snapshot, config_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let bms_latest = vescpkg_rs::Seqlock::init_in_place_unwritten_shared();
        let init = vescpkg_rs::init_in_place!(KeelShared {
            session: vescpkg_rs::PackageMutex::init_in_place(Session::init_in_place_with_perms(
                channels::MirrorWriters {
                    control: Some(ctrl_tx),
                    telemetry: Some(telemetry_tx),
                    config: Some(config_tx),
                },
                Some(trace_rx),
            )),
            imu_control_view: imu_control_view,
            latest_reading: latest_reading,
            imu_timing: imu_timing,
            imu_trip: imu_trip,
            trace_events: trace_events,
            telemetry_snapshot: telemetry_snapshot,
            config_snapshot: config_snapshot,
            bms_latest: bms_latest,
            plot_enabled: vescpkg_rs::AtomicFlag::new(false),
            imu_signal: vescpkg_rs::FirmwareSemaphore::new()
                .and_then(|semaphore| vescpkg_rs::FallibleArc::try_new(semaphore).ok()),
        });
        let sample_channels = channels::SampleChannels {
            reading: reading_tx,
            timing: timing_tx,
            trip: trip_tx,
            trace: trace_tx,
        };
        (init, sample_channels)
    }

    pub(crate) fn with_session<R>(
        &self,
        token: &mut impl vescpkg_rs::LockToken,
        f: impl FnOnce(&mut Session) -> R,
    ) -> R {
        self.session.with_lock(token, f)
    }

    pub(crate) fn has_pending_sample(&self, consumed: u32) -> bool {
        self.latest_reading
            .read()
            .is_some_and(|env| env.seq != consumed)
    }

    pub(crate) fn record_bms_sample(&self, sample: vescpkg_rs::BmsSample) {
        self.bms_latest.with_shared_writer(|writer| {
            let next_seq = self
                .bms_latest
                .read()
                .map_or(1, |env| env.seq.wrapping_add(1));
            writer.write_ref(&channels::BmsEnvelope {
                seq: next_seq,
                sample,
            });
        });
    }

    pub(crate) fn latest_bms_sample(&self) -> Option<channels::BmsEnvelope> {
        self.bms_latest.read()
    }

    pub(crate) fn sync_imu_control(&self, session: &mut Session) {
        let view = channels::ImuControlView::from_session(
            session.generation,
            session.control,
            session.settings,
            session.trace.frozen(),
            session.command_snapshot(),
        );
        if let Some(perm) = session.mirror_writers.control.as_mut() {
            self.imu_control_view.write_ref(perm, &view);
        }
    }

    pub(crate) fn sync_telemetry(&self, session: &mut Session) {
        let snap = channels::TelemetrySnapshot::from_session(session);
        if let Some(perm) = session.mirror_writers.telemetry.as_mut() {
            self.telemetry_snapshot.write_ref(perm, &snap);
        }
    }

    pub(crate) fn sync_config(&self, session: &mut Session) {
        let snap = channels::ConfigSnapshot::from_session(
            session.settings,
            *session.vesc_tool_config.as_bytes(),
        );
        if let Some(perm) = session.mirror_writers.config.as_mut() {
            self.config_snapshot.write_ref(perm, &snap);
        }
    }

    pub(crate) fn sync_mirrors(&self, session: &mut Session) {
        self.sync_imu_control(session);
        self.sync_telemetry(session);
        self.sync_config(session);
    }

    pub(crate) fn drain_trace_events(&self, session: &mut Session) {
        let Some(mut rx) = session.trace_rx.take() else {
            return;
        };
        while let Some(event) = self.trace_events.pop(&mut rx) {
            if event.config_generation != session.generation {
                continue;
            }
            if let Some(stop) = channels::decode_stop(event.stop_kind, event.stop_limit) {
                let cause = channels::decode_timing_cause(event.cause);
                session.apply_imu_trip(event.config_generation, stop, cause);
            }
            if event.recording {
                session.trace.record_encoded_row(
                    &event.row,
                    SystemInstant::from_ticks(event.acquired_ticks),
                    event.rundown_target,
                );
            }
        }
        session.trace_rx = Some(rx);
    }

    pub(crate) fn sync_from_imu(&self, session: &mut Session) {
        self.drain_trace_events(session);
        if let Some(cb_timing) = self.imu_timing.read()
            && (cb_timing.has_min_callback_gap
                || cb_timing.max_callback != VescSeconds::ZERO
                || cb_timing.max_sensor_period_us != 0)
        {
            session.timing.merge_callback(&cb_timing);
        }
        if let Some(env) = self.latest_reading.read()
            && env.seq != session.sample_count()
        {
            let reading = env.to_reading();
            if session.control.has_live_output()
                && session.control.mode() == Some(ArmedMode::Ride)
                && reading.erpm.abs() > braking::MOVING_ERPM
                && reading.config_generation == session.generation
            {
                session.last_motion = Some(reading.frame.acquired);
            }
            session.sample_handoff.publish_at_sequence(env.seq, reading);
        }
        if let Some(trip) = self.imu_trip.read()
            && trip.seq != session.last_imu_trip_seq
        {
            session.last_imu_trip_seq = trip.seq;
            if let Some(stop) = channels::decode_stop(trip.stop_kind, trip.stop_limit) {
                let cause = channels::decode_timing_cause(trip.cause);
                session.apply_imu_trip(trip.config_generation, stop, cause);
            }
        }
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
        let (shared_init, sample_channels) = KeelShared::init_in_place();
        payload.init_shared_in_place(shared_init);
        payload.init_imu_in_place(Sample::init_in_place(sample_channels));
        payload.write_app_data(Panel::default());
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
