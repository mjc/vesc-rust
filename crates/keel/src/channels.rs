//! Wait-free channels and flat `SeqlockField` snapshots shared across Keel's
//! IMU callback, worker thread, panel/LCM handler, terminal, config bridge,
//! and BMS `LispBM` extension.

use crate::config_store::{VESC_TOOL_CONFIG_LEN, VESC_TOOL_DEFAULT_CONFIG};
use crate::control::{ArmedMode, Command, ControlState, IdleStage};
use crate::session::{CommandSnapshot, Reading};
use crate::settings::KeelSettings;
use crate::{braking, trace};
use core::sync::atomic::AtomicU32;
use keel_core::balance::{Bounds, Observation};
use keel_core::lifecycle::{BrakeMargin, Frame, Pads, Protection, RollingLimit, Stop};
use vescpkg_rs::{
    Acceleration, Angle, AngularVelocity, ConsumerPerm, Current, FirmwareFault, FirmwareFaultId,
    FirmwareFaultWireCode, ProducerPerm, Ratio, Rpm, SignedRatio, Speed, SystemInstant,
    Temperature, TickDuration, VescSeconds, Voltage, WriterPerm,
};

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct PanelCmdSeq(u32);

impl PanelCmdSeq {
    pub(crate) const ZERO: Self = Self(0);

    pub(crate) const fn next(self) -> Self {
        let next = self.0.wrapping_add(1);
        Self(if next == 0 { 1 } else { next })
    }
}

impl vescpkg_rs::PackU32 for PanelCmdSeq {
    fn pack_u32(self) -> u32 {
        self.0
    }

    fn unpack_u32(bits: u32) -> Self {
        Self(bits)
    }
}

impl vescpkg_rs::SeqlockField for PanelCmdSeq {
    type Storage = AtomicU32;

    fn new_storage(initial: &Self) -> Self::Storage {
        vescpkg_rs::sync::new_packed_storage(initial)
    }

    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        vescpkg_rs::sync::store_packed_relaxed(storage, value);
    }

    fn load_relaxed(storage: &Self::Storage) -> Self {
        vescpkg_rs::sync::load_packed_relaxed(storage)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct PanelStopSeq(u32);

impl PanelStopSeq {
    pub(crate) const ZERO: Self = Self(0);

    pub(crate) const fn next(self) -> Self {
        let next = self.0.wrapping_add(1);
        Self(if next == 0 { 1 } else { next })
    }
}

impl vescpkg_rs::PackU32 for PanelStopSeq {
    fn pack_u32(self) -> u32 {
        self.0
    }

    fn unpack_u32(bits: u32) -> Self {
        Self(bits)
    }
}

impl vescpkg_rs::SeqlockField for PanelStopSeq {
    type Storage = AtomicU32;

    fn new_storage(initial: &Self) -> Self::Storage {
        vescpkg_rs::sync::new_packed_storage(initial)
    }

    fn store_relaxed(storage: &Self::Storage, value: &Self) {
        vescpkg_rs::sync::store_packed_relaxed(storage, value);
    }

    fn load_relaxed(storage: &Self::Storage) -> Self {
        vescpkg_rs::sync::load_packed_relaxed(storage)
    }
}

pub(crate) struct ImuCtrlTag;
pub(crate) struct ImuReadingTag;
pub(crate) struct ImuTimingTag;
pub(crate) struct ImuTripTag;
pub(crate) struct TelemetryTag;
pub(crate) struct ConfigTag;
pub(crate) struct WorkerTimingTag;
pub(crate) struct DiagnosticsTag;
pub(crate) struct PanelCmdTag;
pub(crate) struct WorkerSessionTag;
pub(crate) struct TraceProdTag;
pub(crate) struct TraceConsTag;

/// Zero-sized capability tokens transferred exclusively to `Worker` so mirror
/// snapshots can only be published under exclusive session ownership.
pub(crate) struct MirrorWriters {
    pub(crate) control: WriterPerm<ImuCtrlTag>,
    pub(crate) telemetry: WriterPerm<TelemetryTag>,
    pub(crate) config: WriterPerm<ConfigTag>,
    pub(crate) worker_timing: WriterPerm<WorkerTimingTag>,
    pub(crate) diagnostics: WriterPerm<DiagnosticsTag>,
}

/// Zero-sized startup capability seed transferred to `Worker`.
pub(crate) struct WorkerSeed {
    pub(crate) session: vescpkg_rs::OwnerPerm<WorkerSessionTag>,
    pub(crate) mirrors: MirrorWriters,
}

#[cfg(test)]
impl WorkerSeed {
    pub(crate) fn for_test() -> Self {
        Self {
            session: vescpkg_rs::OwnerCell::<(), WorkerSessionTag>::new_pair(()).1,
            mirrors: MirrorWriters {
                control: vescpkg_rs::Seqlock::<ImuControlView, ImuCtrlTag>::new_pair(
                    ImuControlView::default(),
                )
                .1,
                telemetry: vescpkg_rs::Seqlock::<TelemetrySnapshot, TelemetryTag>::new_pair(
                    TelemetrySnapshot::default(),
                )
                .1,
                config: vescpkg_rs::Seqlock::<ConfigSnapshot, ConfigTag>::new_pair(
                    ConfigSnapshot {
                        initialized: false,
                        settings: SettingsSnapshot::default(),
                        vesc_tool_config: [0; VESC_TOOL_CONFIG_LEN],
                    },
                )
                .1,
                worker_timing:
                    vescpkg_rs::Seqlock::<WorkerTimingSnapshot, WorkerTimingTag>::new_pair(
                        WorkerTimingSnapshot::default(),
                    )
                    .1,
                diagnostics: vescpkg_rs::Seqlock::<DiagnosticsSnapshot, DiagnosticsTag>::new_pair(
                    DiagnosticsSnapshot::default(),
                )
                .1,
            },
        }
    }
}

/// Cold trace domain guarded by `KeelShared.trace: PackageMutex<TraceDomain>`.
pub(crate) struct TraceDomain {
    pub(crate) trace: trace::Trace,
    pub(crate) rx: TraceConsumer,
}

impl TraceDomain {
    pub(crate) fn init_in_place(
        rx: TraceConsumer,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(TraceDomain {
            trace: trace::Trace::default(),
            rx: rx,
        })
    }
}

pub(crate) const PANEL_CMD_STOP: u8 = 1;
pub(crate) const PANEL_CMD_ARM_HANDTEST: u8 = 2;
pub(crate) const PANEL_CMD_ARM_RIDE: u8 = 3;

/// Wait-free panel command published by `Panel` and consumed by `Worker`.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct PanelCommandSnapshot {
    pub(crate) seq: PanelCmdSeq,
    pub(crate) stop_seq: PanelStopSeq,
    pub(crate) kind: u8,
    pub(crate) released_motor: bool,
    pub(crate) time_ticks: u32,
}

/// Worker-side timing metrics published wait-free for `PanelRequest::Timing`.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct WorkerTimingSnapshot {
    pub(crate) stop: u8,
    pub(crate) max_wait: TickDuration,
    pub(crate) max_age: TickDuration,
    pub(crate) late: u32,
    pub(crate) skipped: u32,
    pub(crate) superseded: u32,
    pub(crate) max_worker_gap: TickDuration,
    pub(crate) worker_gaps: u32,
}

/// Diagnostics snapshot published wait-free for `PanelRequest::Diagnostics`.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct DiagnosticsSnapshot {
    pub(crate) speed: Speed,
    pub(crate) equilibrium: Current,
    pub(crate) attitude: Current,
    pub(crate) pushback: Angle,
    pub(crate) margin: Ratio,
    pub(crate) duty: SignedRatio,
    pub(crate) motor_temp: Temperature,
    pub(crate) fet_temp: Temperature,
    pub(crate) grade: f32,
}

impl DiagnosticsSnapshot {
    pub(crate) fn from_session(diagnostics: crate::session::Diagnostics) -> Self {
        Self {
            speed: diagnostics.speed,
            equilibrium: diagnostics.equilibrium,
            attitude: diagnostics.attitude,
            pushback: diagnostics.pushback,
            margin: diagnostics.margin,
            duty: diagnostics.duty,
            motor_temp: diagnostics.motor_temp,
            fet_temp: diagnostics.fet_temp,
            grade: diagnostics.grade,
        }
    }
}

/// Pending configuration edit published wait-free by `PanelRequest::ConfigWrite`
/// or `KeelCustomConfig::set_config` and applied by `Worker` when idle.
#[derive(Clone, Copy, vescpkg_rs::SeqlockField)]
pub(crate) struct PendingConfigSnapshot {
    pub(crate) revision: u32,
    pub(crate) settings: SettingsSnapshot,
    pub(crate) vesc_tool_config: [u8; VESC_TOOL_CONFIG_LEN],
}

/// Sequence numbers committed with `Ordering::Release` after `sync_mirrors`.
#[derive(Clone, Copy, Default)]
pub(crate) struct PendingAcks {
    pub(crate) panel_cmd: Option<PanelCmdSeq>,
    pub(crate) panel_stop: Option<PanelStopSeq>,
    pub(crate) pending_config: Option<u32>,
}

/// Zero-sized capability tokens transferred to `Sample` at package init.
pub(crate) struct SampleChannels {
    pub(crate) reading: WriterPerm<ImuReadingTag>,
    pub(crate) timing: WriterPerm<ImuTimingTag>,
    pub(crate) trip: WriterPerm<ImuTripTag>,
    pub(crate) trace: ProducerPerm<TraceProdTag>,
}

pub(crate) const TRACE_QUEUE_CAPACITY: usize = 16;

pub(crate) const fn encode_pads(pads: Pads) -> u8 {
    match pads {
        Pads::Released => 0,
        Pads::One => 1,
        Pads::Both => 2,
        Pads::Indeterminate => 3,
        Pads::Invalid => 4,
    }
}

pub(crate) const fn decode_pads(code: u8) -> Pads {
    match code {
        0 => Pads::Released,
        1 => Pads::One,
        2 => Pads::Both,
        3 => Pads::Indeterminate,
        _ => Pads::Invalid,
    }
}

pub(crate) const fn encode_rolling_limit(limit: RollingLimit) -> u8 {
    match limit {
        RollingLimit::Invalid => 0,
        RollingLimit::Firmware => 1,
        RollingLimit::OutputDisabled => 2,
        RollingLimit::Calibration => 3,
        RollingLimit::ImuInitializing => 4,
        RollingLimit::Traction => 5,
        RollingLimit::UnderVoltage => 6,
        RollingLimit::OverVoltage => 7,
        RollingLimit::MotorTemperature => 8,
        RollingLimit::FetTemperature => 9,
        RollingLimit::Supply => 10,
        RollingLimit::Bounds => 11,
        RollingLimit::RequestedCurrent => 12,
        RollingLimit::HandtestCurrent => 13,
        RollingLimit::BrakeAuthority => 14,
        RollingLimit::Bms => 15,
        RollingLimit::Unloaded => 16,
        RollingLimit::Duty => 17,
    }
}

pub(crate) const fn decode_rolling_limit(code: u8) -> RollingLimit {
    match code {
        1 => RollingLimit::Firmware,
        2 => RollingLimit::OutputDisabled,
        3 => RollingLimit::Calibration,
        4 => RollingLimit::ImuInitializing,
        5 => RollingLimit::Traction,
        6 => RollingLimit::UnderVoltage,
        7 => RollingLimit::OverVoltage,
        8 => RollingLimit::MotorTemperature,
        9 => RollingLimit::FetTemperature,
        10 => RollingLimit::Supply,
        11 => RollingLimit::Bounds,
        12 => RollingLimit::RequestedCurrent,
        13 => RollingLimit::HandtestCurrent,
        14 => RollingLimit::BrakeAuthority,
        15 => RollingLimit::Bms,
        16 => RollingLimit::Unloaded,
        17 => RollingLimit::Duty,
        _ => RollingLimit::Invalid,
    }
}

pub(crate) const fn encode_opt_rolling_limit(limit: Option<RollingLimit>) -> Option<u8> {
    match limit {
        Some(value) => Some(encode_rolling_limit(value)),
        None => None,
    }
}

pub(crate) const fn decode_opt_rolling_limit(code: Option<u8>) -> Option<RollingLimit> {
    match code {
        Some(value) => Some(decode_rolling_limit(value)),
        None => None,
    }
}

pub(crate) const fn encode_stop(stop: Option<Stop>) -> (u8, u8) {
    match stop {
        None => (0, 0),
        Some(Stop::Timing) => (1, 0),
        Some(Stop::Sensor) => (2, 0),
        Some(Stop::Limit(limit)) => (3, encode_rolling_limit(limit)),
        Some(Stop::Contact) => (4, 0),
        Some(Stop::Attitude) => (5, 0),
        Some(Stop::Speed) => (6, 0),
    }
}

pub(crate) const fn decode_stop(kind: u8, limit: u8) -> Option<Stop> {
    match kind {
        1 => Some(Stop::Timing),
        2 => Some(Stop::Sensor),
        3 => Some(Stop::Limit(decode_rolling_limit(limit))),
        4 => Some(Stop::Contact),
        5 => Some(Stop::Attitude),
        6 => Some(Stop::Speed),
        _ => None,
    }
}

pub(crate) const fn encode_timing_cause(cause: keel_protocol::TimingStopCause) -> u8 {
    cause.id()
}

pub(crate) const fn decode_timing_cause(code: u8) -> keel_protocol::TimingStopCause {
    match code {
        1 => keel_protocol::TimingStopCause::Acquisition,
        2 => keel_protocol::TimingStopCause::Command,
        3 => keel_protocol::TimingStopCause::Skipped,
        4 => keel_protocol::TimingStopCause::Superseded,
        5 => keel_protocol::TimingStopCause::Late,
        6 => keel_protocol::TimingStopCause::Lifecycle,
        _ => keel_protocol::TimingStopCause::None,
    }
}

pub(crate) const fn encode_armed_mode(mode: Option<ArmedMode>) -> u8 {
    match mode {
        None => 0,
        Some(ArmedMode::Handtest) => 1,
        Some(ArmedMode::Ride) => 2,
    }
}

pub(crate) const fn decode_armed_mode(code: u8) -> Option<ArmedMode> {
    match code {
        1 => Some(ArmedMode::Handtest),
        2 => Some(ArmedMode::Ride),
        _ => None,
    }
}

pub(crate) const fn encode_firmware_fault(fault: FirmwareFault) -> u8 {
    match fault {
        FirmwareFault::None => 0,
        FirmwareFault::Unknown => 255,
        FirmwareFault::Active(id) => match id {
            FirmwareFaultId::OverVoltage => 1,
            FirmwareFaultId::UnderVoltage => 2,
            FirmwareFaultId::Drv => 3,
            FirmwareFaultId::AbsoluteOverCurrent => 4,
            FirmwareFaultId::OverTemperatureFet => 5,
            FirmwareFaultId::OverTemperatureMotor => 6,
            FirmwareFaultId::GateDriverOverVoltage => 7,
            FirmwareFaultId::GateDriverUnderVoltage => 8,
            FirmwareFaultId::McuUnderVoltage => 9,
            FirmwareFaultId::BootingFromWatchdogReset => 10,
            FirmwareFaultId::EncoderSpi => 11,
            FirmwareFaultId::EncoderSincosBelowMinAmplitude => 12,
            FirmwareFaultId::EncoderSincosAboveMaxAmplitude => 13,
            FirmwareFaultId::FlashCorruption => 14,
            FirmwareFaultId::HighOffsetCurrentSensor1 => 15,
            FirmwareFaultId::HighOffsetCurrentSensor2 => 16,
            FirmwareFaultId::HighOffsetCurrentSensor3 => 17,
            FirmwareFaultId::UnbalancedCurrents => 18,
            FirmwareFaultId::Brk => 19,
            FirmwareFaultId::ResolverLot => 20,
            FirmwareFaultId::ResolverDos => 21,
            FirmwareFaultId::ResolverLos => 22,
            FirmwareFaultId::FlashCorruptionAppConfig => 23,
            FirmwareFaultId::FlashCorruptionMcConfig => 24,
            FirmwareFaultId::EncoderNoMagnet => 25,
            FirmwareFaultId::EncoderMagnetTooStrong => 26,
            FirmwareFaultId::PhaseFilter => 27,
            FirmwareFaultId::EncoderFault => 28,
            FirmwareFaultId::LowVoltageOutputFault => 29,
            FirmwareFaultId::EncoderSlip => 30,
            FirmwareFaultId::Overspeed => 31,
            FirmwareFaultId::Underspeed => 32,
            FirmwareFaultId::AbsoluteOverspeed => 33,
        },
    }
}

pub(crate) const fn decode_firmware_fault(code: u8) -> FirmwareFault {
    match code {
        0 => FirmwareFault::None,
        1 => FirmwareFault::Active(FirmwareFaultId::OverVoltage),
        2 => FirmwareFault::Active(FirmwareFaultId::UnderVoltage),
        3 => FirmwareFault::Active(FirmwareFaultId::Drv),
        4 => FirmwareFault::Active(FirmwareFaultId::AbsoluteOverCurrent),
        5 => FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet),
        6 => FirmwareFault::Active(FirmwareFaultId::OverTemperatureMotor),
        7 => FirmwareFault::Active(FirmwareFaultId::GateDriverOverVoltage),
        8 => FirmwareFault::Active(FirmwareFaultId::GateDriverUnderVoltage),
        9 => FirmwareFault::Active(FirmwareFaultId::McuUnderVoltage),
        10 => FirmwareFault::Active(FirmwareFaultId::BootingFromWatchdogReset),
        11 => FirmwareFault::Active(FirmwareFaultId::EncoderSpi),
        12 => FirmwareFault::Active(FirmwareFaultId::EncoderSincosBelowMinAmplitude),
        13 => FirmwareFault::Active(FirmwareFaultId::EncoderSincosAboveMaxAmplitude),
        14 => FirmwareFault::Active(FirmwareFaultId::FlashCorruption),
        15 => FirmwareFault::Active(FirmwareFaultId::HighOffsetCurrentSensor1),
        16 => FirmwareFault::Active(FirmwareFaultId::HighOffsetCurrentSensor2),
        17 => FirmwareFault::Active(FirmwareFaultId::HighOffsetCurrentSensor3),
        18 => FirmwareFault::Active(FirmwareFaultId::UnbalancedCurrents),
        19 => FirmwareFault::Active(FirmwareFaultId::Brk),
        20 => FirmwareFault::Active(FirmwareFaultId::ResolverLot),
        21 => FirmwareFault::Active(FirmwareFaultId::ResolverDos),
        22 => FirmwareFault::Active(FirmwareFaultId::ResolverLos),
        23 => FirmwareFault::Active(FirmwareFaultId::FlashCorruptionAppConfig),
        24 => FirmwareFault::Active(FirmwareFaultId::FlashCorruptionMcConfig),
        25 => FirmwareFault::Active(FirmwareFaultId::EncoderNoMagnet),
        26 => FirmwareFault::Active(FirmwareFaultId::EncoderMagnetTooStrong),
        27 => FirmwareFault::Active(FirmwareFaultId::PhaseFilter),
        28 => FirmwareFault::Active(FirmwareFaultId::EncoderFault),
        29 => FirmwareFault::Active(FirmwareFaultId::LowVoltageOutputFault),
        30 => FirmwareFault::Active(FirmwareFaultId::EncoderSlip),
        31 => FirmwareFault::Active(FirmwareFaultId::Overspeed),
        32 => FirmwareFault::Active(FirmwareFaultId::Underspeed),
        33 => FirmwareFault::Active(FirmwareFaultId::AbsoluteOverspeed),
        _ => FirmwareFault::Unknown,
    }
}

pub(crate) const fn encode_persistence(status: keel_protocol::PersistenceState) -> u8 {
    status.id()
}

pub(crate) const fn decode_persistence(code: u8) -> keel_protocol::PersistenceState {
    match code {
        0 => keel_protocol::PersistenceState::Saved,
        1 => keel_protocol::PersistenceState::Pending,
        2 => keel_protocol::PersistenceState::Writing,
        3 => keel_protocol::PersistenceState::WritingWithPending,
        4 => keel_protocol::PersistenceState::Failed,
        _ => keel_protocol::PersistenceState::Unsaved,
    }
}

#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct SettingsSnapshot {
    pub(crate) radius_m: f32,
    pub(crate) kt_nm_per_a: f32,
    pub(crate) mass_kg: f32,
    pub(crate) wheel_inertia_kg_m2: f32,
    pub(crate) posture_gain_deg_per_grade: f32,
    pub(crate) drive_a: f32,
    pub(crate) brake_a: f32,
    pub(crate) discharge_a: f32,
    pub(crate) charge_a: f32,
    pub(crate) min_v: f32,
    pub(crate) max_v: f32,
    pub(crate) resistance_ohm: f32,
    pub(crate) pole_pairs: u16,
    pub(crate) equilibrium_mode: u8,
}

impl SettingsSnapshot {
    pub(crate) const fn from_settings(settings: KeelSettings) -> Self {
        let board = settings.board();
        Self {
            radius_m: board.radius_m(),
            kt_nm_per_a: board.kt_nm_per_a(),
            mass_kg: board.mass_kg(),
            wheel_inertia_kg_m2: board.wheel_inertia_kg_m2(),
            posture_gain_deg_per_grade: board.posture_gain_deg_per_grade(),
            drive_a: settings.drive_a(),
            brake_a: settings.brake_a(),
            discharge_a: settings.discharge_a(),
            charge_a: settings.charge_a(),
            min_v: settings.min_v(),
            max_v: settings.max_v(),
            resistance_ohm: settings.resistance_ohm(),
            pole_pairs: board.pole_pairs(),
            equilibrium_mode: board.mode().id(),
        }
    }
}

/// Session-published control and settings snapshot read wait-free by `Sample::read`.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct ImuControlView {
    pub(crate) initialized: bool,
    pub(crate) generation: u32,
    pub(crate) trace_frozen: bool,
    pub(crate) control_kind: u8,
    pub(crate) armed_mode: u8,
    pub(crate) idle_stage: u8,
    pub(crate) idle_stop_kind: u8,
    pub(crate) idle_stop_limit: u8,
    pub(crate) command_time: u32,
    pub(crate) command_issued_a: f32,
    pub(crate) trace_target_kind: u8,
    pub(crate) trace_target_pitch_rad: f32,
    pub(crate) brake_kind: u8,
    pub(crate) brake_direction: u8,
    pub(crate) brake_stamp: u32,
    pub(crate) brake_refreshed: u32,
    pub(crate) settings: SettingsSnapshot,
}

impl ImuControlView {
    pub(crate) fn from_session(
        generation: u32,
        control: ControlState,
        settings: KeelSettings,
        trace_frozen: bool,
        command_snapshot: Option<CommandSnapshot>,
    ) -> Self {
        let (control_kind, armed_mode, idle_stage, idle_stop_kind, idle_stop_limit) = match control
        {
            ControlState::Disarmed { .. } => (0, 0, 0, 0, 0),
            ControlState::ArmedIdle { mode, stage } => {
                let (stop_kind, stop_limit) = match stage {
                    IdleStage::Stopped(stop) => encode_stop(Some(stop)),
                    IdleStage::Waiting
                    | IdleStage::Ready
                    | IdleStage::Settling
                    | IdleStage::OutputFailed => (0, 0),
                };
                (
                    1,
                    encode_armed_mode(Some(mode)),
                    stage.code(),
                    stop_kind,
                    stop_limit,
                )
            }
            ControlState::Driving { mode, .. } => (2, encode_armed_mode(Some(mode)), 4, 0, 0),
            ControlState::Braking { mode, .. } => (3, encode_armed_mode(Some(mode)), 13, 0, 0),
        };
        let (command_time, command_issued_a, trace_target_kind, trace_target_pitch_rad) =
            match command_snapshot {
                None => (0, 0.0, 0, 0.0),
                Some(snap) => {
                    let (target_kind, target_pitch) = match snap.pitch_target {
                        trace::TraceTarget::Absent => (0, 0.0),
                        trace::TraceTarget::Pitch(angle) => (1, angle.as_radians()),
                        trace::TraceTarget::Brake => (2, 0.0),
                        trace::TraceTarget::Park => (3, 0.0),
                    };
                    (
                        snap.time.as_ticks(),
                        snap.issued.as_amps(),
                        target_kind,
                        target_pitch,
                    )
                }
            };
        let (brake_kind, brake_direction, brake_stamp, brake_refreshed) = match control {
            ControlState::Braking { brake, .. } => brake.snapshot(),
            ControlState::Disarmed { .. }
            | ControlState::ArmedIdle { .. }
            | ControlState::Driving { .. } => (0, 0, 0, 0),
        };
        Self {
            initialized: true,
            generation,
            trace_frozen,
            control_kind,
            armed_mode,
            idle_stage,
            idle_stop_kind,
            idle_stop_limit,
            command_time,
            command_issued_a,
            trace_target_kind,
            trace_target_pitch_rad,
            brake_kind,
            brake_direction,
            brake_stamp,
            brake_refreshed,
            settings: SettingsSnapshot::from_settings(settings),
        }
    }

    pub(crate) const fn effective_generation(&self) -> u32 {
        if self.initialized { self.generation } else { 0 }
    }

    pub(crate) const fn effective_trace_frozen(&self) -> bool {
        self.initialized && self.trace_frozen
    }

    pub(crate) fn copy_effective_settings(&self, out: &mut KeelSettings) {
        if self.initialized {
            out.copy_from_snapshot(&self.settings);
        } else {
            *out = KeelSettings::DEFAULT;
        }
    }

    pub(crate) const fn effective_control_kind(&self) -> u8 {
        if self.initialized {
            self.control_kind
        } else {
            1
        }
    }

    pub(crate) const fn effective_mode(&self) -> Option<ArmedMode> {
        if self.initialized {
            decode_armed_mode(self.armed_mode)
        } else {
            Some(ArmedMode::Ride)
        }
    }

    pub(crate) const fn effective_idle_stage(&self) -> u8 {
        if self.initialized {
            self.idle_stage
        } else {
            IdleStage::Waiting.code()
        }
    }

    pub(crate) const fn has_live_output(&self) -> bool {
        matches!(self.effective_control_kind(), 2 | 3)
    }

    pub(crate) fn command_snapshot(&self) -> Option<CommandSnapshot> {
        if !self.initialized {
            return None;
        }
        match self.control_kind {
            2 | 3 => {
                let pitch_target = match self.trace_target_kind {
                    1 => {
                        trace::TraceTarget::Pitch(Angle::from_radians(self.trace_target_pitch_rad))
                    }
                    2 => trace::TraceTarget::Brake,
                    3 => trace::TraceTarget::Park,
                    _ => trace::TraceTarget::Absent,
                };
                Some(CommandSnapshot {
                    time: SystemInstant::from_ticks(self.command_time),
                    issued: Current::from_amps(self.command_issued_a),
                    pitch_target,
                })
            }
            _ => None,
        }
    }

    pub(crate) fn brake_rundown(&self) -> Option<braking::Rundown> {
        if !self.initialized || self.control_kind != 3 {
            return None;
        }
        braking::Rundown::from_snapshot(
            self.brake_kind,
            self.brake_direction,
            self.brake_stamp,
            self.brake_refreshed,
        )
    }
}

/// IMU-published reading snapshot paired with its monotonic `sample_seq`.
#[derive(Clone, Copy, vescpkg_rs::SeqlockField)]
pub(crate) struct ReadingEnvelope {
    pub(crate) seq: u32,
    pub(crate) pitch: Angle,
    pub(crate) rate: AngularVelocity,
    pub(crate) speed: Speed,
    pub(crate) iq: Current,
    pub(crate) dt: VescSeconds,
    pub(crate) vertical: Acceleration,
    pub(crate) roll: Angle,
    pub(crate) acquired: SystemInstant,
    pub(crate) pads_code: u8,
    pub(crate) protection_kind: u8,
    pub(crate) protection_low_a: f32,
    pub(crate) protection_high_a: f32,
    pub(crate) protection_limit_code: u8,
    pub(crate) adc0: Voltage,
    pub(crate) adc1: Voltage,
    pub(crate) volts: Voltage,
    pub(crate) erpm: Rpm,
    pub(crate) margin: Ratio,
    pub(crate) brake_inhibited: bool,
    pub(crate) brake_limit_code: u8,
    pub(crate) duty: SignedRatio,
    pub(crate) motor_temp: Temperature,
    pub(crate) fet_temp: Temperature,
    pub(crate) drive_current_limit: Current,
    pub(crate) firmware_fault_code: u8,
    pub(crate) config_generation: u32,
}

impl ReadingEnvelope {
    pub(crate) fn from_reading(seq: u32, reading: &Reading) -> Self {
        let frame = reading.frame;
        let sample = frame.sample;
        let (protection_kind, protection_low_a, protection_high_a, protection_limit_code) =
            match frame.protection {
                Protection::Available(bounds) => (0, bounds.low(), bounds.high(), 0),
                Protection::Unloaded => (1, 0.0, 0.0, 0),
                Protection::Blocked(limit) => (2, 0.0, 0.0, encode_rolling_limit(limit)),
            };
        let (brake_inhibited, brake_limit_code) = match reading.brake_margin {
            BrakeMargin::Full => (false, 0),
            BrakeMargin::Inhibited(limit) => (true, encode_rolling_limit(limit)),
        };
        let [adc0, adc1] = reading.adc;
        Self {
            seq,
            pitch: sample.pitch,
            rate: sample.rate,
            speed: sample.speed,
            iq: sample.iq,
            dt: sample.dt,
            vertical: frame.vertical,
            roll: frame.roll,
            acquired: frame.acquired,
            pads_code: encode_pads(frame.pads),
            protection_kind,
            protection_low_a,
            protection_high_a,
            protection_limit_code,
            adc0,
            adc1,
            volts: reading.volts,
            erpm: reading.erpm,
            margin: reading.margin,
            brake_inhibited,
            brake_limit_code,
            duty: reading.duty,
            motor_temp: reading.motor_temp,
            fet_temp: reading.fet_temp,
            drive_current_limit: reading.drive_current_limit,
            firmware_fault_code: encode_firmware_fault(reading.firmware_fault),
            config_generation: reading.config_generation,
        }
    }

    pub(crate) fn to_reading(self) -> Reading {
        let protection = match self.protection_kind {
            0 => Bounds::parse(self.protection_low_a, self.protection_high_a).map_or(
                Protection::Blocked(RollingLimit::Invalid),
                Protection::Available,
            ),
            1 => Protection::Unloaded,
            _ => Protection::Blocked(decode_rolling_limit(self.protection_limit_code)),
        };
        let brake_margin = if self.brake_inhibited {
            BrakeMargin::Inhibited(decode_rolling_limit(self.brake_limit_code))
        } else {
            BrakeMargin::Full
        };
        Reading {
            frame: Frame {
                sample: Observation {
                    pitch: self.pitch,
                    rate: self.rate,
                    speed: self.speed,
                    iq: self.iq,
                    dt: self.dt,
                },
                vertical: self.vertical,
                roll: self.roll,
                acquired: self.acquired,
                pads: decode_pads(self.pads_code),
                protection,
            },
            adc: [self.adc0, self.adc1],
            volts: self.volts,
            erpm: self.erpm,
            margin: self.margin,
            brake_margin,
            duty: self.duty,
            motor_temp: self.motor_temp,
            fet_temp: self.fet_temp,
            drive_current_limit: self.drive_current_limit,
            firmware_fault: decode_firmware_fault(self.firmware_fault_code),
            config_generation: self.config_generation,
        }
    }
}

/// Callback-side timing metrics published wait-free by `Sample::read`.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct ImuTimingSnapshot {
    pub(crate) max_callback: VescSeconds,
    pub(crate) max_callback_gap: TickDuration,
    pub(crate) max_period_error_us: u32,
    pub(crate) period_errors: u32,
    pub(crate) callback_gaps: u32,
    pub(crate) has_min_callback_gap: bool,
    pub(crate) min_callback_gap: TickDuration,
    pub(crate) max_sensor_period_us: u32,
}

/// Safety trip published wait-free when `Sample::read` releases the motor or
/// rejects a sample.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct ImuTrip {
    pub(crate) seq: u32,
    pub(crate) config_generation: u32,
    pub(crate) stop_kind: u8,
    pub(crate) stop_limit: u8,
    pub(crate) cause: u8,
}

/// Encoded trace row queued wait-free from `Sample::read` to `TraceDomain`.
#[derive(Clone, Copy)]
pub(crate) struct TraceEvent {
    pub(crate) row: [u8; trace::ROW_BYTES],
    pub(crate) acquired_ticks: u32,
    pub(crate) config_generation: u32,
    pub(crate) rundown_target: u8,
    pub(crate) recording: bool,
    pub(crate) stop_kind: u8,
    pub(crate) stop_limit: u8,
    pub(crate) cause: u8,
}

/// Session-published telemetry snapshot read wait-free by `KeelTerminal` and
/// `Panel` LCM polling.
#[derive(Clone, Copy, Default, vescpkg_rs::SeqlockField)]
pub(crate) struct TelemetrySnapshot {
    pub(crate) initialized: bool,
    pub(crate) control_kind: u8,
    pub(crate) armed_mode: u8,
    pub(crate) idle_stage: u8,
    pub(crate) idle_stop_kind: u8,
    pub(crate) idle_stop_limit: u8,
    pub(crate) count: u32,
    pub(crate) processed: u32,
    pub(crate) predicted: Current,
    pub(crate) issued: Current,
    pub(crate) observed_hz: u32,
    pub(crate) active_fault_code: FirmwareFaultWireCode,
    pub(crate) fault_events: u32,
    pub(crate) persistence_code: u8,
    pub(crate) config_revision: u32,
    pub(crate) saved_config_revision: Option<u32>,
    pub(crate) max_work: VescSeconds,
    pub(crate) last_limit_code: Option<u8>,
    pub(crate) assist_limit_code: Option<u8>,
}

impl TelemetrySnapshot {
    pub(crate) fn from_session(session: &crate::Session) -> Self {
        let (control_kind, armed_mode, idle_stage, idle_stop_kind, idle_stop_limit) =
            match session.control {
                ControlState::Disarmed { .. } => (0, 0, 0, 0, 0),
                ControlState::ArmedIdle { mode, stage } => {
                    let (stop_kind, stop_limit) = match stage {
                        IdleStage::Stopped(stop) => encode_stop(Some(stop)),
                        IdleStage::Waiting
                        | IdleStage::Ready
                        | IdleStage::Settling
                        | IdleStage::OutputFailed => (0, 0),
                    };
                    (
                        1,
                        encode_armed_mode(Some(mode)),
                        stage.code(),
                        stop_kind,
                        stop_limit,
                    )
                }
                ControlState::Driving { mode, .. } => (2, encode_armed_mode(Some(mode)), 4, 0, 0),
                ControlState::Braking { mode, .. } => (3, encode_armed_mode(Some(mode)), 13, 0, 0),
            };
        let assist_limit = session
            .reading()
            .and_then(|reading| reading.assistance_limit());
        Self {
            initialized: true,
            control_kind,
            armed_mode,
            idle_stage,
            idle_stop_kind,
            idle_stop_limit,
            count: session.sample_count(),
            processed: session.processed,
            predicted: session.predicted,
            issued: session.control.issued(),
            observed_hz: session.observed_hz,
            active_fault_code: session.active_fault_code,
            fault_events: session.fault_events,
            persistence_code: encode_persistence(session.config_persistence_status()),
            config_revision: session.config_revision,
            saved_config_revision: session.saved_config_revision,
            max_work: session.max_work,
            last_limit_code: encode_opt_rolling_limit(session.last_limit),
            assist_limit_code: encode_opt_rolling_limit(assist_limit),
        }
    }

    pub(crate) fn effective_control(&self) -> ControlState {
        if !self.initialized {
            return ControlState::waiting(ArmedMode::Ride);
        }
        match self.control_kind {
            1 => {
                let mode = decode_armed_mode(self.armed_mode).unwrap_or(ArmedMode::Ride);
                let stage = match self.idle_stage {
                    2 => IdleStage::Ready,
                    3 => IdleStage::Settling,
                    11 => IdleStage::OutputFailed,
                    _ => decode_stop(self.idle_stop_kind, self.idle_stop_limit)
                        .map_or(IdleStage::Waiting, IdleStage::Stopped),
                };
                ControlState::ArmedIdle { mode, stage }
            }
            2 => ControlState::Driving {
                mode: decode_armed_mode(self.armed_mode).unwrap_or(ArmedMode::Ride),
                command: Command {
                    time: SystemInstant::from_ticks(0),
                    issued: Current::ZERO,
                },
            },
            3 => ControlState::ArmedIdle {
                mode: decode_armed_mode(self.armed_mode).unwrap_or(ArmedMode::Ride),
                stage: IdleStage::Settling,
            },
            _ => ControlState::Disarmed { challenge: None },
        }
    }

    pub(crate) const fn is_braking(&self) -> bool {
        self.initialized && self.control_kind == 3
    }

    pub(crate) const fn is_driving(&self) -> bool {
        self.initialized && self.control_kind == 2
    }

    pub(crate) const fn effective_mode(&self) -> Option<ArmedMode> {
        if self.initialized {
            decode_armed_mode(self.armed_mode)
        } else {
            Some(ArmedMode::Ride)
        }
    }

    pub(crate) const fn effective_stage(&self) -> u8 {
        if !self.initialized {
            return IdleStage::Waiting.code();
        }
        match self.control_kind {
            1 => self.idle_stage,
            2 => 4,
            3 => 13,
            _ => 0,
        }
    }

    pub(crate) const fn effective_persistence(&self) -> crate::ConfigPersistenceStatus {
        if self.initialized {
            decode_persistence(self.persistence_code)
        } else {
            keel_protocol::PersistenceState::Unsaved
        }
    }

    pub(crate) const fn effective_saved_revision(&self) -> Option<u32> {
        if self.initialized {
            self.saved_config_revision
        } else {
            None
        }
    }

    pub(crate) const fn effective_last_limit(&self) -> Option<RollingLimit> {
        if self.initialized {
            decode_opt_rolling_limit(self.last_limit_code)
        } else {
            None
        }
    }

    pub(crate) const fn effective_assist_limit(&self) -> Option<RollingLimit> {
        if self.initialized {
            decode_opt_rolling_limit(self.assist_limit_code)
        } else {
            None
        }
    }
}

/// Session-published configuration snapshot read wait-free by
/// `KeelCustomConfig::write_current_config` and `KeelTerminal`.
#[derive(Clone, Copy, vescpkg_rs::SeqlockField)]
pub(crate) struct ConfigSnapshot {
    pub(crate) initialized: bool,
    pub(crate) settings: SettingsSnapshot,
    pub(crate) vesc_tool_config: [u8; VESC_TOOL_CONFIG_LEN],
}

impl ConfigSnapshot {
    pub(crate) const fn from_session(
        settings: KeelSettings,
        vesc_tool_config: [u8; VESC_TOOL_CONFIG_LEN],
    ) -> Self {
        Self {
            initialized: true,
            settings: SettingsSnapshot::from_settings(settings),
            vesc_tool_config,
        }
    }

    pub(crate) fn copy_effective_settings(&self, out: &mut KeelSettings) {
        if self.initialized {
            out.copy_from_snapshot(&self.settings);
        } else {
            *out = KeelSettings::DEFAULT;
        }
    }

    pub(crate) const fn effective_vesc_tool_config(&self) -> &[u8; VESC_TOOL_CONFIG_LEN] {
        if self.initialized {
            &self.vesc_tool_config
        } else {
            &VESC_TOOL_DEFAULT_CONFIG
        }
    }
}

/// Convenience alias for the session-owned trace queue consumer permission.
pub(crate) type TraceConsumer = Option<ConsumerPerm<TraceConsTag>>;
