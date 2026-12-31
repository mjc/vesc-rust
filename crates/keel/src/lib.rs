//! Keel Ride boots armed with output inactive until the rider mounts.
#![no_std]
#![deny(warnings)]
#![deny(unsafe_code)]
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

/// Zero-sized startup capability tokens minted during `Keel::init_payload`
/// and handed to `Keel::start`.
pub struct KeelStartTokens {
    pub(crate) worker: channels::WorkerSeed,
}

const _: () = assert!(core::mem::size_of::<KeelStartTokens>() == 0);

/// Keel balance package.
pub struct Keel;
/// Keel app-data panel handler.
pub struct Panel {
    pub(crate) lcm_name: [u8; 20],
    pub(crate) challenge: Option<SystemInstant>,
    pub(crate) cmd_seq: channels::PanelCmdSeq,
    pub(crate) stop_seq: channels::PanelStopSeq,
    pub(crate) cmd_tx: vescpkg_rs::WriterPerm<channels::PanelCmdTag>,
}

impl Panel {
    pub(crate) fn new(cmd_tx: vescpkg_rs::WriterPerm<channels::PanelCmdTag>) -> Self {
        Self {
            lcm_name: [0; 20],
            challenge: None,
            cmd_seq: channels::PanelCmdSeq::ZERO,
            stop_seq: channels::PanelStopSeq::ZERO,
            cmd_tx,
        }
    }
}

pub use config_store::KeelCustomConfig;
pub use sample_handoff::Sample;

#[cfg(not(feature = "alloc"))]
type StatusDmaStorage = vescpkg_rs::leds::DmaBuffer<{ leds::STATUS_LED_DMA_PULSES }>;
#[cfg(feature = "alloc")]
type StatusDmaStorage = ();

#[cfg(not(feature = "alloc"))]
const fn new_status_dma_storage() -> StatusDmaStorage {
    vescpkg_rs::leds::DmaBuffer::new()
}
#[cfg(feature = "alloc")]
const fn new_status_dma_storage() -> StatusDmaStorage {}

/// Shared package state used by firmware callbacks and the Keel worker.
pub struct KeelShared {
    pub(crate) led_dma: StatusDmaStorage,
    pub(crate) session: vescpkg_rs::OwnerCell<Session, channels::WorkerSessionTag>,
    pub(crate) trace: vescpkg_rs::PackageMutex<channels::TraceDomain>,
    pub(crate) trace_frozen: vescpkg_rs::AtomicFlag,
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
    pub(crate) worker_timing:
        vescpkg_rs::Seqlock<channels::WorkerTimingSnapshot, channels::WorkerTimingTag>,
    pub(crate) diagnostics_snapshot:
        vescpkg_rs::Seqlock<channels::DiagnosticsSnapshot, channels::DiagnosticsTag>,
    pub(crate) panel_cmd:
        vescpkg_rs::Seqlock<channels::PanelCommandSnapshot, channels::PanelCmdTag>,
    pub(crate) applied_panel_cmd_seq: vescpkg_rs::AtomicPacked<channels::PanelCmdSeq>,
    pub(crate) applied_panel_stop_seq: vescpkg_rs::AtomicPacked<channels::PanelStopSeq>,
    pub(crate) panel_access_busy: vescpkg_rs::AtomicFlag,
    pub(crate) pending_config: vescpkg_rs::ConfigMailbox<channels::PendingConfigSnapshot>,
    pub(crate) bms_latest: vescpkg_rs::ConfigMailbox<vescpkg_rs::BmsSample>,
    pub(crate) plot_enabled: vescpkg_rs::AtomicFlag,
    pub(crate) imu_signal: Option<vescpkg_rs::FirmwareSemaphore>,
}

impl KeelShared {
    pub(crate) fn init_in_place() -> (
        impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>,
        channels::SampleChannels,
        vescpkg_rs::WriterPerm<channels::PanelCmdTag>,
        channels::WorkerSeed,
    ) {
        let (session, session_perm) =
            vescpkg_rs::OwnerCell::init_in_place(Session::init_in_place());
        let (imu_control_view, ctrl_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (latest_reading, reading_tx) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        let (imu_timing, timing_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (imu_trip, trip_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (trace_events, trace_tx, trace_rx) = vescpkg_rs::SpscQueue::init_in_place();
        let (telemetry_snapshot, telemetry_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (config_snapshot, config_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (worker_timing, worker_timing_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (diagnostics_snapshot, diagnostics_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (panel_cmd, panel_cmd_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let pending_config = vescpkg_rs::ConfigMailbox::init_in_place_zeroed();
        let bms_latest = vescpkg_rs::ConfigMailbox::init_in_place_zeroed();
        let init = vescpkg_rs::init_zeroed_in_place!(KeelShared {
            zeroed {
                trace_frozen: vescpkg_rs::pin_init::zeroed(),
                imu_control_view: imu_control_view,
                latest_reading: latest_reading,
                imu_timing: imu_timing,
                imu_trip: imu_trip,
                trace_events: trace_events,
                telemetry_snapshot: telemetry_snapshot,
                config_snapshot: config_snapshot,
                worker_timing: worker_timing,
                diagnostics_snapshot: diagnostics_snapshot,
                panel_cmd: panel_cmd,
                applied_panel_cmd_seq: vescpkg_rs::pin_init::zeroed(),
                applied_panel_stop_seq: vescpkg_rs::pin_init::zeroed(),
                panel_access_busy: vescpkg_rs::pin_init::zeroed(),
                pending_config: pending_config,
                bms_latest: bms_latest,
                plot_enabled: vescpkg_rs::pin_init::zeroed(),
            },
            session: session,
            led_dma: new_status_dma_storage(),
            trace: vescpkg_rs::PackageMutex::init_in_place(channels::TraceDomain::init_in_place(
                Some(trace_rx),
            )),
            imu_signal: vescpkg_rs::FirmwareSemaphore::new(),
        });
        let sample_channels = channels::SampleChannels {
            reading: reading_tx,
            timing: timing_tx,
            trip: trip_tx,
            trace: trace_tx,
        };
        let worker_seed = channels::WorkerSeed {
            session: session_perm,
            mirrors: channels::MirrorWriters {
                control: ctrl_tx,
                telemetry: telemetry_tx,
                config: config_tx,
                worker_timing: worker_timing_tx,
                diagnostics: diagnostics_tx,
            },
        };
        (init, sample_channels, panel_cmd_tx, worker_seed)
    }

    pub(crate) fn has_pending_sample(
        &self,
        last_ver: vescpkg_rs::SeqlockVersion<channels::ImuReadingTag>,
    ) -> bool {
        let version = self.latest_reading.version();
        version.is_committed() && version != last_ver
    }

    pub(crate) fn record_bms_sample(&self, sample: vescpkg_rs::BmsSample) {
        let _ = self.bms_latest.stage_ref(&sample);
    }

    pub(crate) fn unapplied_bms_sample(&self) -> Option<(u32, vescpkg_rs::BmsSample)> {
        self.bms_latest.read_unapplied()
    }

    pub(crate) fn unapplied_pending_config(
        &self,
    ) -> Option<(u32, channels::PendingConfigSnapshot)> {
        self.pending_config.read_unapplied()
    }

    pub(crate) fn sync_panel_access_busy(&self, control: ControlState) {
        match control.panel_access() {
            PanelAccess::Busy => self.panel_access_busy.set(),
            PanelAccess::Available => self.panel_access_busy.clear(),
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn sync_mirrors(
        &self,
        session: &Session,
        mirrors: &mut channels::MirrorWriters,
        acks: channels::PendingAcks,
    ) {
        let view = channels::ImuControlView::from_session(
            session.generation,
            session.control,
            session.settings,
            session.trace_frozen,
            session.command_snapshot(),
        );
        self.imu_control_view.write_ref(&mut mirrors.control, &view);

        let snap = channels::TelemetrySnapshot::from_session(session);
        self.telemetry_snapshot
            .write_ref(&mut mirrors.telemetry, &snap);

        let config = channels::ConfigSnapshot::from_session(
            session.settings,
            *session.vesc_tool_config.as_bytes(),
        );
        self.config_snapshot.write_ref(&mut mirrors.config, &config);

        let wt = session.timing.snapshot();
        self.worker_timing
            .write_ref(&mut mirrors.worker_timing, &wt);

        let diag = channels::DiagnosticsSnapshot::from_session(session.diagnostics);
        self.diagnostics_snapshot
            .write_ref(&mut mirrors.diagnostics, &diag);

        self.sync_panel_access_busy(session.control);

        if let Some(seq) = acks.pending_config {
            self.pending_config.mark_applied(seq);
        }
        if let Some(seq) = acks.panel_stop {
            self.applied_panel_stop_seq.store(seq);
        }
        if let Some(seq) = acks.panel_cmd {
            self.applied_panel_cmd_seq.store(seq);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn sync_telemetry(&self, session: &Session, mirrors: &mut channels::MirrorWriters) {
        let snap = channels::TelemetrySnapshot::from_session(session);
        self.telemetry_snapshot
            .write_ref(&mut mirrors.telemetry, &snap);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn ingest_panel_updates(
        &self,
        session: &mut Session,
        motor: &impl Output,
    ) -> channels::PendingAcks {
        let mut acks = channels::PendingAcks::default();
        let applied_stop = self.applied_panel_stop_seq.load();
        let applied_cmd = self.applied_panel_cmd_seq.load();
        if let Some(cmd) = self.panel_cmd.read() {
            if cmd.stop_seq != channels::PanelStopSeq::ZERO && cmd.stop_seq != applied_stop {
                session.stop_from_panel(motor, cmd.released_motor);
                acks.panel_stop = Some(cmd.stop_seq);
            }
            if cmd.seq != channels::PanelCmdSeq::ZERO && cmd.seq != applied_cmd {
                let arm_mode = match cmd.kind {
                    channels::PANEL_CMD_ARM_HANDTEST => Some(ArmedMode::Handtest),
                    channels::PANEL_CMD_ARM_RIDE => Some(ArmedMode::Ride),
                    _ => None,
                };
                if let Some(mode) = arm_mode
                    && matches!(session.control, ControlState::Disarmed { .. })
                {
                    session.arm_from_panel(mode);
                }
                acks.panel_cmd = Some(cmd.seq);
            }
        }
        if matches!(session.control.panel_access(), PanelAccess::Available)
            && let Some((seq, pending)) = self.unapplied_pending_config()
        {
            let mut next = settings::KeelSettings::DEFAULT;
            next.copy_from_snapshot(&pending.settings);
            if session
                .apply_pending_settings(next, pending.revision)
                .is_ok()
            {
                acks.pending_config = Some(seq);
            }
        }
        acks
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn try_drain_trace_events(
        &self,
        session: &mut Session,
        token: &mut impl vescpkg_rs::LockToken,
    ) {
        let _ = self.trace.try_with_lock(token, |domain| {
            let (actions, len) = session.trace_actions.take();
            for action in actions.into_iter().take(len).flatten() {
                trace::apply_action(&mut domain.trace, action);
            }
            if let Some(mut rx) = domain.rx.take() {
                while let Some(event) = self.trace_events.pop(&mut rx) {
                    if event.config_generation != session.generation {
                        continue;
                    }
                    if let Some(stop) = channels::decode_stop(event.stop_kind, event.stop_limit) {
                        let cause = channels::decode_timing_cause(event.cause);
                        session.apply_imu_trip(event.config_generation, stop, cause);
                    }
                    if event.recording {
                        domain.trace.record_encoded_row(
                            &event.row,
                            SystemInstant::from_ticks(event.acquired_ticks),
                            event.rundown_target,
                        );
                    }
                }
                domain.rx = Some(rx);
            }
            // Any trip decoded from the trace queue may have emitted a Freeze/CloseRundown action.
            let (post_actions, post_len) = session.trace_actions.take();
            for action in post_actions.into_iter().take(post_len).flatten() {
                trace::apply_action(&mut domain.trace, action);
            }
            let frozen = domain.trace.frozen();
            session.trace_frozen = frozen;
            if frozen {
                self.trace_frozen.set();
            } else {
                self.trace_frozen.clear();
            }
        });
    }

    pub(crate) fn sync_from_imu(
        &self,
        session: &mut Session,
        last_reading_ver: &mut vescpkg_rs::SeqlockVersion<channels::ImuReadingTag>,
        token: &mut impl vescpkg_rs::LockToken,
    ) {
        // Read wait-free trip first so safety stops never wait on shared.trace.
        if let Some(trip) = self.imu_trip.read()
            && trip.seq != session.last_imu_trip_seq
        {
            session.last_imu_trip_seq = trip.seq;
            if let Some(stop) = channels::decode_stop(trip.stop_kind, trip.stop_limit) {
                let cause = channels::decode_timing_cause(trip.cause);
                session.apply_imu_trip(trip.config_generation, stop, cause);
            }
        }
        self.try_drain_trace_events(session, token);
        if let Some(cb_timing) = self.imu_timing.read()
            && (cb_timing.has_min_callback_gap
                || cb_timing.max_callback != VescSeconds::ZERO
                || cb_timing.max_sensor_period_us != 0)
        {
            session.timing.merge_callback(&cb_timing);
        }
        let _ = self
            .latest_reading
            .read_with_if_updated(last_reading_ver, |env| {
                if env.seq != session.sample_count() {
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
            });
    }
}

impl VescPackage for Keel {
    type Shared = KeelShared;
    type Imu = Sample;
    type AppData = Panel;
    type AppDataReply = vescpkg_rs::AppDataReplyBuffer<511>;
    type CustomConfig = config_store::KeelCustomConfig;
    type StartTokens = KeelStartTokens;

    fn stop(
        shared: &mut Self::Shared,
        _imu: &mut Self::Imu,
        _app_data: &mut Self::AppData,
    ) -> vescpkg_rs::PackageStopDisposition {
        #[cfg(not(feature = "alloc"))]
        if shared.led_dma.is_claimed() {
            return vescpkg_rs::PackageStopDisposition::Retain;
        }
        #[cfg(feature = "alloc")]
        let _ = shared;
        vescpkg_rs::PackageStopDisposition::Drop
    }

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<Self::StartTokens, PackageStartError> {
        let (shared_init, sample_channels, panel_cmd_tx, worker_seed) = KeelShared::init_in_place();
        payload.init_shared_in_place(shared_init);
        payload.init_imu_in_place(Sample::init_in_place(sample_channels));
        payload.write_app_data(Panel::new(panel_cmd_tx));
        Ok(KeelStartTokens {
            worker: worker_seed,
        })
    }

    fn start(
        ctx: &mut PackageStartContext<'_, Self>,
        tokens: Self::StartTokens,
    ) -> Result<(), PackageStartError> {
        startup::start_package(ctx, tokens)
    }
}

vescpkg_rs::vesc_package!(Keel, library);
