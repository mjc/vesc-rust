use super::wire::{ConfigReply, DiagnosticsReply, PersistenceReply, StatusReply};
mod lcm;
use super::{
    AppDataHandler, AppDataPacket, AppDataReply, ArmedMode, Current, Firmware, FirmwareEffects,
    KeelShared, Pads, Panel, Reading, Speed, SystemInstant, TickDuration, channels, config_store,
    control::IdleStage, settings, timing,
};
#[cfg(test)]
use super::{Output, Session};
use core::sync::atomic::Ordering;
use keel_protocol::ConfigOpcode;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum PanelRequest {
    Status,
    Stop,
    Timing,
    Trace(super::trace::TraceRequest),
    ConfigRead,
    Persistence,
    ConfigWrite {
        mode: keel_protocol::EquilibriumMode,
        payload: keel_protocol::ConfigWritePayload,
    },
    Diagnostics,
    Arm {
        mode: ArmedMode,
        token: SystemInstant,
    },
}

impl PanelRequest {
    pub(super) fn parse(data: &[u8]) -> Option<Self> {
        match keel_protocol::Request::parse(data).ok()? {
            keel_protocol::Request::Status => Some(Self::Status),
            keel_protocol::Request::Stop => Some(Self::Stop),
            keel_protocol::Request::Timing => Some(Self::Timing),
            keel_protocol::Request::Trace(request) => Some(Self::Trace(match request {
                keel_protocol::TraceRequest::Summary => super::trace::TraceRequest::Summary,
                keel_protocol::TraceRequest::Page { id, offset } => {
                    super::trace::TraceRequest::Page {
                        id,
                        start: offset,
                        count: 2,
                    }
                }
                keel_protocol::TraceRequest::Resume { id } => {
                    super::trace::TraceRequest::Resume { id }
                }
                keel_protocol::TraceRequest::Targets { id, offset } => {
                    super::trace::TraceRequest::Targets { id, offset }
                }
            })),
            keel_protocol::Request::ConfigRead => Some(Self::ConfigRead),
            keel_protocol::Request::Persistence => Some(Self::Persistence),
            keel_protocol::Request::ConfigWrite { mode, payload } => {
                Some(Self::ConfigWrite { mode, payload })
            }
            keel_protocol::Request::Diagnostics => Some(Self::Diagnostics),
            keel_protocol::Request::Arm { mode, token } => Some(Self::Arm {
                mode: match mode {
                    keel_protocol::ArmMode::Handtest => ArmedMode::Handtest,
                    keel_protocol::ArmMode::Ride => ArmedMode::Ride,
                },
                token: SystemInstant::from_ticks(token),
            }),
        }
    }
}

pub(super) fn challenge_valid(
    issued_at: Option<SystemInstant>,
    token: SystemInstant,
    now: SystemInstant,
) -> bool {
    issued_at == Some(token)
        && now.wrapping_duration_since(token)
            <= TickDuration::from_ticks(keel_protocol::CHALLENGE_MAX_AGE_TICKS)
}

pub(super) fn check_arm_safety(reading: &Reading, now: SystemInstant) -> bool {
    reading.frame.pads == Pads::Released
        && reading.reject(super::Motion::Idle).is_none()
        && now.wrapping_duration_since(reading.frame.acquired) <= TickDuration::from_ticks(30)
        && reading.erpm.as_revolutions_per_minute().abs() <= 70.0
        && reading.frame.sample.speed.abs() <= Speed::from_meters_per_second(0.1)
        && reading.frame.sample.iq.abs() <= Current::from_amps(0.5)
}

fn next_nonzero_seq(seq: u32) -> u32 {
    let next = seq.wrapping_add(1);
    if next == 0 { 1 } else { next }
}

fn encode_config_reply(
    op: ConfigOpcode,
    accepted: bool,
    settings: settings::KeelSettings,
) -> [u8; 64] {
    let board = settings.board();
    ConfigReply {
        operation: op.id(),
        accepted,
        mode: board.mode().id(),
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
        pole_pairs: board.pole_pairs(),
        reserved: [0; 10],
    }
    .to_wire_bytes()
}

fn encode_persistence_reply(
    accepted: bool,
    status: keel_protocol::PersistenceState,
    generation: u32,
    saved_generation: Option<u32>,
) -> [u8; 64] {
    PersistenceReply {
        accepted,
        status: status.id(),
        generation,
        has_saved_generation: saved_generation.is_some(),
        saved_generation: saved_generation.unwrap_or_default(),
        reserved: [0; 47],
    }
    .to_wire_bytes()
}

#[derive(Clone, Copy)]
struct EffectiveOverlay {
    mode: u8,
    stage: u8,
    pending_stop: bool,
    pending_arm: bool,
}

impl Panel {
    fn effective_overlay(
        &self,
        shared: &KeelShared,
        tel: Option<&channels::TelemetrySnapshot>,
    ) -> EffectiveOverlay {
        let applied_cmd = shared.applied_panel_cmd_seq.load(Ordering::Acquire);
        if self.cmd_seq != 0
            && self.cmd_seq != applied_cmd
            && let Some(cmd) = shared.panel_cmd.read()
        {
            match cmd.kind {
                channels::PANEL_CMD_STOP => {
                    return EffectiveOverlay {
                        mode: 0,
                        stage: 0,
                        pending_stop: true,
                        pending_arm: false,
                    };
                }
                channels::PANEL_CMD_ARM_HANDTEST => {
                    return EffectiveOverlay {
                        mode: ArmedMode::Handtest.mode_code(),
                        stage: IdleStage::Waiting.code(),
                        pending_stop: false,
                        pending_arm: true,
                    };
                }
                channels::PANEL_CMD_ARM_RIDE => {
                    return EffectiveOverlay {
                        mode: ArmedMode::Ride.mode_code(),
                        stage: IdleStage::Waiting.code(),
                        pending_stop: false,
                        pending_arm: true,
                    };
                }
                _ => {}
            }
        }
        let (mode, stage) = tel.map_or(
            (ArmedMode::Ride.mode_code(), IdleStage::Waiting.code()),
            |t| {
                (
                    t.effective_mode().map_or(0, ArmedMode::mode_code),
                    t.effective_stage(),
                )
            },
        );
        EffectiveOverlay {
            mode,
            stage,
            pending_stop: false,
            pending_arm: false,
        }
    }

    fn encode_status(
        shared: &KeelShared,
        tel: Option<&channels::TelemetrySnapshot>,
        overlay: EffectiveOverlay,
        now: SystemInstant,
        accepted: bool,
    ) -> [u8; 64] {
        let reading_env = shared.latest_reading.read();
        let fields =
            reading_env
                .as_ref()
                .map_or((0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0), |env| {
                    let reading = env.to_reading();
                    let sample = reading.frame.sample;
                    (
                        reading.adc[0].as_volts(),
                        reading.adc[1].as_volts(),
                        -sample.pitch.as_degrees(),
                        reading.erpm.as_revolutions_per_minute(),
                        sample.iq.as_amps(),
                        reading.volts.as_volts(),
                        reading.frame.roll.as_degrees(),
                        env.seq,
                        reading.frame.acquired.as_ticks(),
                    )
                });
        let (adc0, adc1, pitch, erpm, iq, volts, roll, reading_seq, acquired_ticks) = fields;
        let count = if reading_env.is_some() {
            reading_seq
        } else {
            tel.map_or(0, |t| t.count)
        };
        let processed = tel.map_or(0, |t| t.processed);
        let max_work_us = tel.map_or(0, |t| {
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(t.max_work.as_seconds() * 1e6)
        });
        let issued = if overlay.pending_stop || overlay.pending_arm {
            0.0
        } else {
            tel.map_or(0.0, |t| t.issued.as_amps())
        };
        let predicted = if overlay.pending_arm {
            0.0
        } else {
            tel.map_or(0.0, |t| t.predicted.as_amps())
        };
        StatusReply {
            accepted,
            mode: overlay.mode,
            stage: overlay.stage,
            time_ticks: now.as_ticks(),
            count,
            processed,
            max_work_us,
            adc0,
            adc1,
            pitch,
            erpm,
            iq,
            issued,
            volts,
            predicted,
            roll,
            acquired_ticks,
        }
        .to_wire_bytes()
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_status(&mut self, shared: &KeelShared, now: SystemInstant) -> [u8; 64] {
        let tel = shared.telemetry_snapshot.read();
        let overlay = self.effective_overlay(shared, tel.as_ref());
        if overlay.mode == 0 {
            self.challenge = Some(now);
        }
        Self::encode_status(shared, tel.as_ref(), overlay, now, true)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_stop(&mut self, shared: &KeelShared, fw: Firmware, now: SystemInstant) -> [u8; 64] {
        let tel = shared.telemetry_snapshot.read();
        let applied_stop = shared.applied_panel_stop_seq.load(Ordering::Acquire);
        let already_pending_stop = self.stop_seq != 0 && self.stop_seq != applied_stop;
        let prev_released_motor = already_pending_stop
            && shared
                .panel_cmd
                .read()
                .is_some_and(|cmd| cmd.released_motor);
        let released_motor = !already_pending_stop
            && (shared.panel_access_busy.is_set()
                || tel
                    .as_ref()
                    .is_some_and(|t| t.is_driving() || t.is_braking()));
        if released_motor {
            fw.motor().release_motor();
        }
        shared.panel_access_busy.clear();
        self.challenge = Some(now);
        self.cmd_seq = next_nonzero_seq(self.cmd_seq);
        self.stop_seq = next_nonzero_seq(self.stop_seq);
        let cmd = channels::PanelCommandSnapshot {
            seq: self.cmd_seq,
            stop_seq: self.stop_seq,
            kind: channels::PANEL_CMD_STOP,
            released_motor: released_motor || prev_released_motor,
            time_ticks: now.as_ticks(),
        };
        shared.panel_cmd.write_ref(&mut self.cmd_tx, &cmd);
        if let Some(sem) = &shared.imu_signal {
            sem.signal();
        }
        let overlay = EffectiveOverlay {
            mode: 0,
            stage: 0,
            pending_stop: true,
            pending_arm: false,
        };
        Self::encode_status(shared, tel.as_ref(), overlay, now, true)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_arm(
        &mut self,
        shared: &KeelShared,
        now: SystemInstant,
        mode: ArmedMode,
        token: SystemInstant,
    ) -> [u8; 64] {
        let tel = shared.telemetry_snapshot.read();
        let overlay = self.effective_overlay(shared, tel.as_ref());
        let is_disarmed = overlay.mode == 0;
        let issued_at = if is_disarmed {
            self.challenge.take()
        } else {
            None
        };
        let reading = shared
            .latest_reading
            .read()
            .map(channels::ReadingEnvelope::to_reading);
        let valid = is_disarmed
            && challenge_valid(issued_at, token, now)
            && reading
                .as_ref()
                .is_some_and(|reading| check_arm_safety(reading, now));
        if valid {
            self.cmd_seq = next_nonzero_seq(self.cmd_seq);
            let kind = match mode {
                ArmedMode::Handtest => channels::PANEL_CMD_ARM_HANDTEST,
                ArmedMode::Ride => channels::PANEL_CMD_ARM_RIDE,
            };
            let prev_released_motor = overlay.pending_stop
                && shared
                    .panel_cmd
                    .read()
                    .is_some_and(|cmd| cmd.released_motor);
            let cmd = channels::PanelCommandSnapshot {
                seq: self.cmd_seq,
                stop_seq: self.stop_seq,
                kind,
                released_motor: prev_released_motor,
                time_ticks: now.as_ticks(),
            };
            shared.panel_cmd.write_ref(&mut self.cmd_tx, &cmd);
            if let Some(sem) = &shared.imu_signal {
                sem.signal();
            }
            let next_overlay = EffectiveOverlay {
                mode: mode.mode_code(),
                stage: IdleStage::Waiting.code(),
                pending_stop: false,
                pending_arm: true,
            };
            Self::encode_status(shared, tel.as_ref(), next_overlay, now, true)
        } else {
            if is_disarmed {
                self.challenge = Some(now);
            }
            Self::encode_status(shared, tel.as_ref(), overlay, now, false)
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_timing(&self, shared: &KeelShared, now: SystemInstant) -> [u8; 64] {
        let tel = shared.telemetry_snapshot.read();
        let overlay = self.effective_overlay(shared, tel.as_ref());
        let reading_env = shared.latest_reading.read();
        let count = reading_env
            .as_ref()
            .map_or_else(|| tel.as_ref().map_or(0, |t| t.count), |env| env.seq);
        let mut worker_timing = shared.worker_timing.read().unwrap_or_default();
        if worker_timing.stop == 0 && overlay.mode != 0 {
            let waiting_boot = overlay.stage == IdleStage::Waiting.code() && reading_env.is_none();
            if !waiting_boot {
                let ctrl = shared.imu_control_view.read();
                let (limit, command) = if !overlay.pending_stop
                    && !overlay.pending_arm
                    && tel
                        .as_ref()
                        .is_some_and(channels::TelemetrySnapshot::is_driving)
                {
                    (
                        TickDuration::from_ticks(100),
                        ctrl.map(|c| SystemInstant::from_ticks(c.command_time)),
                    )
                } else if !overlay.pending_stop
                    && !overlay.pending_arm
                    && tel
                        .as_ref()
                        .is_some_and(channels::TelemetrySnapshot::is_braking)
                {
                    (
                        TickDuration::from_ticks(30),
                        ctrl.map(|c| SystemInstant::from_ticks(c.brake_refreshed)),
                    )
                } else {
                    (TickDuration::from_ticks(30), None)
                };
                if reading_env.is_none_or(|env| now.wrapping_duration_since(env.acquired) > limit) {
                    worker_timing.stop = keel_protocol::TimingStopCause::Acquisition.id();
                } else if command.is_some_and(|cmd| now.wrapping_duration_since(cmd) > limit) {
                    worker_timing.stop = keel_protocol::TimingStopCause::Command.id();
                }
            }
        }
        let cb_timing = shared.imu_timing.read().unwrap_or_default();
        timing::encode_reply(worker_timing, cb_timing, count, overlay.mode != 0)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_trace(
        shared: &KeelShared,
        request: super::trace::TraceRequest,
        io: &mut FirmwareEffects,
    ) -> Option<[u8; 64]> {
        if shared.panel_access_busy.is_set() {
            return None;
        }
        shared.trace.with_lock(io, |domain| {
            let reply = domain.trace.packet(request);
            if domain.trace.frozen() {
                shared.trace_frozen.set();
            } else {
                shared.trace_frozen.clear();
            }
            reply
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_config_read(shared: &KeelShared) -> [u8; 64] {
        let mut settings = settings::KeelSettings::DEFAULT;
        if let Some((_, pending)) = shared.unapplied_pending_config() {
            settings.copy_from_snapshot(&pending.settings);
        } else if let Some(snapshot) = shared.config_snapshot.read() {
            snapshot.copy_effective_settings(&mut settings);
        }
        encode_config_reply(ConfigOpcode::Read, true, settings)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_persistence(shared: &KeelShared) -> [u8; 64] {
        let tel = shared.telemetry_snapshot.read();
        let saved = tel
            .as_ref()
            .and_then(channels::TelemetrySnapshot::effective_saved_revision);
        if let Some((_, pending)) = shared.unapplied_pending_config() {
            let base_status = tel.as_ref().map_or(
                keel_protocol::PersistenceState::Unsaved,
                channels::TelemetrySnapshot::effective_persistence,
            );
            let status = match base_status {
                keel_protocol::PersistenceState::Writing
                | keel_protocol::PersistenceState::WritingWithPending => {
                    keel_protocol::PersistenceState::WritingWithPending
                }
                _ => keel_protocol::PersistenceState::Pending,
            };
            encode_persistence_reply(true, status, pending.revision, saved)
        } else {
            let status = tel.as_ref().map_or(
                keel_protocol::PersistenceState::Unsaved,
                channels::TelemetrySnapshot::effective_persistence,
            );
            let revision = tel.as_ref().map_or(0, |t| t.config_revision);
            encode_persistence_reply(true, status, revision, saved)
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_config_write(
        &mut self,
        shared: &KeelShared,
        mode: keel_protocol::EquilibriumMode,
        payload: keel_protocol::ConfigWritePayload,
    ) -> [u8; 64] {
        let (accepted, reply_settings) = shared.pending_config.stage_with(|slot| {
            let mut base_settings = settings::KeelSettings::DEFAULT;
            let base_revision = if let Some(p) = slot.as_ref() {
                base_settings.copy_from_snapshot(&p.settings);
                p.revision
            } else {
                if let Some(snapshot) = shared.config_snapshot.read() {
                    snapshot.copy_effective_settings(&mut base_settings);
                }
                shared
                    .telemetry_snapshot
                    .read()
                    .map_or(0, |t| t.config_revision)
            };
            if shared.panel_access_busy.is_set() {
                return (false, (false, base_settings));
            }
            let Ok(parsed) =
                settings::KeelSettings::parse_app_data_edit(mode, payload, base_settings)
            else {
                return (false, (false, base_settings));
            };
            let vesc_tool_config = config_store::encode_vesc_tool_config(parsed);
            *slot = Some(channels::PendingConfigSnapshot {
                revision: base_revision.wrapping_add(1),
                settings: channels::SettingsSnapshot::from_settings(parsed),
                vesc_tool_config,
            });
            (true, (true, parsed))
        });
        if accepted {
            let tel = shared.telemetry_snapshot.read();
            if self.effective_overlay(shared, tel.as_ref()).mode == 0 {
                self.challenge = None;
            }
            if let Some(sem) = &shared.imu_signal {
                sem.signal();
            }
        }
        encode_config_reply(ConfigOpcode::Write, accepted, reply_settings)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_diagnostics(&self, shared: &KeelShared, now: SystemInstant) -> [u8; 64] {
        let tel = shared.telemetry_snapshot.read();
        let overlay = self.effective_overlay(shared, tel.as_ref());
        let diagnostics = shared.diagnostics_snapshot.read().unwrap_or_default();
        DiagnosticsReply {
            mode: overlay.mode,
            stage: overlay.stage,
            time_ticks: now.as_ticks(),
            speed: diagnostics.speed.as_meters_per_second(),
            equilibrium: diagnostics.equilibrium.as_amps(),
            attitude: diagnostics.attitude.as_amps(),
            pushback: diagnostics.pushback.as_degrees(),
            margin: diagnostics.margin.as_ratio(),
            duty: diagnostics.duty.as_ratio(),
            motor_c: diagnostics.motor_temp.as_degrees_celsius(),
            fet_c: diagnostics.fet_temp.as_degrees_celsius(),
            grade_x100: diagnostics.grade * 100.,
            reserved: [0; 16],
        }
        .to_wire_bytes()
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn handle_lcm(
        &mut self,
        shared: &KeelShared,
        request: &lcm::Request<'_>,
        reply: &mut AppDataReply<'_>,
        fw: Firmware,
    ) {
        let telemetry = shared.telemetry_snapshot.read();
        let reading = shared.latest_reading.read();
        let response = lcm::handle_request(
            &mut self.lcm_name,
            telemetry.as_ref(),
            reading.as_ref(),
            request,
        );
        match response {
            lcm::Response::Poll(snapshot) => match snapshot {
                Some(snapshot) => {
                    let telemetry = lcm::Telemetry::sample(fw.telemetry());
                    let bytes = snapshot.encode(telemetry);
                    let _ = reply.write_bytes(&bytes);
                }
                None => {
                    let _ = reply.write_bytes(&refloat_protocol::LCM_POLL_APP_HEADER);
                }
            },
            lcm::Response::DeviceInfo(info) => {
                let _ = reply.write_bytes(info.as_slice());
            }
            lcm::Response::LightInfo(bytes) => {
                let _ = reply.write_bytes(&bytes);
            }
        }
    }
}

#[cfg(test)]
struct ValidatedArmRequest {
    mode: ArmedMode,
}

#[cfg(test)]
impl Session {
    fn validate_arm_request(
        &mut self,
        now: SystemInstant,
        mode: ArmedMode,
        token: SystemInstant,
    ) -> Option<ValidatedArmRequest> {
        let super::ControlState::Disarmed {
            challenge: Some(issued_at),
        } = self.control
        else {
            return None;
        };

        // An arm attempt consumes its challenge, including a rejected attempt.
        self.control = super::ControlState::Disarmed { challenge: None };
        if !challenge_valid(Some(issued_at), token, now) {
            return None;
        }

        let reading = self.reading()?;
        if !check_arm_safety(&reading, now) {
            return None;
        }
        Some(ValidatedArmRequest { mode })
    }

    fn arm(&mut self, request: &ValidatedArmRequest) {
        self.arm_from_panel(request.mode);
    }

    pub(crate) fn packet_with_trace(
        &mut self,
        data: &[u8],
        now: SystemInstant,
        motor: &impl Output,
        trace: &mut super::trace::Trace,
    ) -> Option<[u8; 64]> {
        let request = PanelRequest::parse(data)?;
        self.watchdog_at(now, motor);
        let accepted = match request {
            PanelRequest::Status => true,
            PanelRequest::Stop => {
                self.stop(motor);
                true
            }
            PanelRequest::Timing => {
                self.trace_actions.apply_to(trace);
                self.trace_frozen = trace.frozen();
                return Some(
                    self.timing
                        .encode(self.sample_count(), self.control.mode().is_some()),
                );
            }
            PanelRequest::Trace(request) => {
                self.trace_actions.apply_to(trace);
                self.trace_frozen = trace.frozen();
                let reply = match self.control.panel_access() {
                    super::PanelAccess::Available => trace.packet(request),
                    super::PanelAccess::Busy => None,
                };
                self.trace_frozen = trace.frozen();
                return reply;
            }
            PanelRequest::ConfigRead => {
                return Some(encode_config_reply(ConfigOpcode::Read, true, self.settings));
            }
            PanelRequest::Persistence => {
                return Some(encode_persistence_reply(
                    true,
                    self.config_persistence_status(),
                    self.config_revision,
                    self.saved_config_revision,
                ));
            }
            PanelRequest::ConfigWrite { mode, payload } => {
                let accepted = match self.control.panel_access() {
                    super::PanelAccess::Available => {
                        self.apply_app_data_config(mode, payload).is_ok()
                    }
                    super::PanelAccess::Busy => false,
                };
                return Some(encode_config_reply(
                    ConfigOpcode::Write,
                    accepted,
                    self.settings,
                ));
            }
            PanelRequest::Diagnostics => return Some(self.encode_diagnostics(now)),
            PanelRequest::Arm { mode, token } => {
                match self.validate_arm_request(now, mode, token) {
                    Some(request) => {
                        self.arm(&request);
                        true
                    }
                    None => false,
                }
            }
        };
        if let super::ControlState::Disarmed { challenge } = &mut self.control {
            *challenge = Some(now);
        }
        self.trace_actions.apply_to(trace);
        self.trace_frozen = trace.frozen();
        Some(self.encode(now, accepted))
    }

    fn encode(&self, now: SystemInstant, accepted: bool) -> [u8; 64] {
        let fields = self.reading().map_or(
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0),
            |reading| {
                let sample = reading.frame.sample;
                (
                    reading.adc[0].as_volts(),
                    reading.adc[1].as_volts(),
                    -sample.pitch.as_degrees(),
                    reading.erpm.as_revolutions_per_minute(),
                    sample.iq.as_amps(),
                    self.control.issued().as_amps(),
                    reading.volts.as_volts(),
                    self.predicted.as_amps(),
                    reading.frame.roll.as_degrees(),
                    reading.frame.acquired.as_ticks(),
                )
            },
        );
        let (adc0, adc1, pitch, erpm, iq, issued, volts, predicted, roll, acquired_ticks) = fields;
        StatusReply {
            accepted,
            mode: self.mode_code(),
            stage: self.control.stage(),
            time_ticks: now.as_ticks(),
            count: self.sample_count(),
            processed: self.processed,
            max_work_us: vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                self.max_work.as_seconds() * 1e6,
            ),
            adc0,
            adc1,
            pitch,
            erpm,
            iq,
            issued,
            volts,
            predicted,
            roll,
            acquired_ticks,
        }
        .to_wire_bytes()
    }

    pub(crate) fn apply_app_data_config(
        &mut self,
        mode: keel_protocol::EquilibriumMode,
        payload: keel_protocol::ConfigWritePayload,
    ) -> Result<(), settings::ConfigApplyError> {
        let parsed = settings::KeelSettings::parse_app_data_edit(mode, payload, self.settings)
            .map_err(settings::ConfigApplyError::Parse)?;
        self.apply_settings(parsed)
    }

    fn encode_diagnostics(&self, now: SystemInstant) -> [u8; 64] {
        let diagnostics = self.diagnostics;
        DiagnosticsReply {
            mode: self.mode_code(),
            stage: self.control.stage(),
            time_ticks: now.as_ticks(),
            speed: diagnostics.speed.as_meters_per_second(),
            equilibrium: diagnostics.equilibrium.as_amps(),
            attitude: diagnostics.attitude.as_amps(),
            pushback: diagnostics.pushback.as_degrees(),
            margin: diagnostics.margin.as_ratio(),
            duty: diagnostics.duty.as_ratio(),
            motor_c: diagnostics.motor_temp.as_degrees_celsius(),
            fet_c: diagnostics.fet_temp.as_degrees_celsius(),
            grade_x100: diagnostics.grade * 100.,
            reserved: [0; 16],
        }
        .to_wire_bytes()
    }
}

impl AppDataHandler<KeelShared> for Panel {
    fn handle(
        &mut self,
        shared: &KeelShared,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) {
        let bytes = packet.as_bytes();
        if let Some(request) = lcm::Request::parse(bytes) {
            self.handle_lcm(shared, &request, reply, *fw);
            return;
        }
        let Some(request) = PanelRequest::parse(bytes) else {
            return;
        };
        let now = fw.clock().now();
        let response = match request {
            PanelRequest::Status => Some(self.handle_status(shared, now)),
            PanelRequest::Stop => Some(self.handle_stop(shared, *fw, now)),
            PanelRequest::Timing => Some(self.handle_timing(shared, now)),
            PanelRequest::Trace(req) => Self::handle_trace(shared, req, io),
            PanelRequest::ConfigRead => Some(Self::handle_config_read(shared)),
            PanelRequest::Persistence => Some(Self::handle_persistence(shared)),
            PanelRequest::ConfigWrite { mode, payload } => {
                Some(self.handle_config_write(shared, mode, payload))
            }
            PanelRequest::Diagnostics => Some(self.handle_diagnostics(shared, now)),
            PanelRequest::Arm { mode, token } => Some(self.handle_arm(shared, now, mode, token)),
        };
        if let Some(bytes) = response {
            let _ = reply.write_bytes(&bytes);
        }
    }
}

#[cfg(test)]
mod request_tests {
    use super::{super::ArmedMode, PanelRequest, SystemInstant};

    #[test]
    fn parses_supported_requests_and_rejects_malformed_envelopes() {
        assert_eq!(
            PanelRequest::parse(b"KEEL\x02\x00"),
            Some(PanelRequest::Status)
        );
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x01"), None);
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x02"), None);
        assert_eq!(
            PanelRequest::parse(b"KEEL\x02\x04\x78\x56\x34\x12"),
            Some(PanelRequest::Arm {
                mode: ArmedMode::Handtest,
                token: SystemInstant::from_ticks(0x1234_5678),
            })
        );
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x04\x01"), None);
        assert_eq!(
            PanelRequest::parse(b"KEEL\x02\x06"),
            Some(PanelRequest::Trace(
                super::super::trace::TraceRequest::Summary
            ))
        );
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x07\0\0\0\0\0"), None);
        let mut config = [0; 56];
        config[..7].copy_from_slice(b"KEEL\x02\x0b\x00");
        assert_eq!(
            PanelRequest::parse(&config),
            Some(PanelRequest::ConfigWrite {
                mode: keel_protocol::EquilibriumMode::Physical,
                payload: keel_protocol::ConfigWritePayload {
                    reserved_mode: 0,
                    radius_m: 0.0,
                    kt_nm_per_a: 0.0,
                    mass_kg: 0.0,
                    wheel_inertia_kg_m2: 0.0,
                    posture_gain_deg_per_grade: 0.0,
                    drive_a: 0.0,
                    brake_a: 0.0,
                    discharge_a: 0.0,
                    charge_a: 0.0,
                    min_v: 0.0,
                    max_v: 0.0,
                    pole_pairs: 0,
                    reserved: [0; 2],
                }
            })
        );
        assert_eq!(PanelRequest::parse(&config[..55]), None);
        config[6] = 3;
        assert_eq!(PanelRequest::parse(&config), None);
    }
}
