#![forbid(unsafe_code)]
//! Allocation-free terminal reporting for Keel Balance.

use core::ffi::CStr;
use vesc_math::DivConst;
use vescpkg_rs::{
    Current, Firmware, FirmwareEffects, FirmwareFaultWireCode, FirmwareLog, Resistance,
    StatefulTerminalHandler, TerminalArgs, VescSeconds, Voltage,
};

const USAGE: &[u8] = b"keel [status|config|plot on|plot off]";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Command {
    Status,
    Config,
    Plot(PlotAction),
    Usage,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PlotAction {
    Query,
    Enable,
    Disable,
}

fn parse_command(arg: Option<&CStr>, subarg: Option<&CStr>, third: Option<&CStr>) -> Command {
    let (arg, subarg, third) = match (arg.map(CStr::to_bytes), subarg.map(CStr::to_bytes)) {
        (Some(b"keel"), subarg) => (subarg, third.map(CStr::to_bytes), None),
        (arg, subarg) => (arg, subarg, third.map(CStr::to_bytes)),
    };
    match (arg, subarg, third) {
        (None, _, _) | (Some(b"status"), None, None) => Command::Status,
        (Some(b"config"), None, None) => Command::Config,
        (Some(b"plot"), None, None) => Command::Plot(PlotAction::Query),
        (Some(b"plot"), Some(b"on"), None) => Command::Plot(PlotAction::Enable),
        (Some(b"plot"), Some(b"off"), None) => Command::Plot(PlotAction::Disable),
        _ => Command::Usage,
    }
}

pub(crate) struct KeelTerminal;

#[derive(Clone, Copy)]
struct Status {
    control: super::ControlState,
    count: u32,
    observed_hz: u32,
    active_fault_code: FirmwareFaultWireCode,
    fault_events: u32,
    persistence: super::ConfigPersistenceStatus,
    config_revision: u32,
    saved_config_revision: Option<u32>,
    max_work: VescSeconds,
    max_callback: VescSeconds,
    last_limit: Option<keel_core::lifecycle::RollingLimit>,
    assist_limit: Option<keel_core::lifecycle::RollingLimit>,
}

#[derive(Clone, Copy)]
struct ConfigSnapshot {
    board: keel_core::ride::BoardParams,
    resistance: Resistance,
    drive: Current,
    brake: Current,
    discharge: Current,
    charge: Current,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

impl StatefulTerminalHandler<super::KeelShared> for KeelTerminal {
    fn run(
        shared: &super::KeelShared,
        mut args: TerminalArgs<'_>,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) {
        let arg = args.next();
        let subarg = args.next();
        let third = args.next();
        let mut log = FirmwareLog::<320>::new();
        match parse_command(arg, subarg, third) {
            Command::Status => {
                let Some(tel) = shared.telemetry_snapshot.read() else {
                    log.write_bytes(b"busy");
                    let _ = log.flush(io);
                    return;
                };
                let reading_env = shared.latest_reading.read();
                let reading = reading_env.map(crate::channels::ReadingEnvelope::to_reading);
                let max_callback = shared
                    .imu_timing
                    .read()
                    .map_or(VescSeconds::ZERO, |timing| timing.max_callback);
                let (persistence, config_revision) =
                    if let Some((_, pending)) = shared.unapplied_pending_config() {
                        let status = match tel.effective_persistence() {
                            super::ConfigPersistenceStatus::Writing
                            | super::ConfigPersistenceStatus::WritingWithPending => {
                                super::ConfigPersistenceStatus::WritingWithPending
                            }
                            _ => super::ConfigPersistenceStatus::Pending,
                        };
                        (status, pending.revision)
                    } else {
                        (tel.effective_persistence(), tel.config_revision)
                    };
                let snapshot = Status {
                    control: tel.effective_control(),
                    count: reading_env.as_ref().map_or(tel.count, |env| env.seq),
                    observed_hz: tel.observed_hz,
                    active_fault_code: reading.as_ref().map_or(tel.active_fault_code, |r| {
                        r.firmware_fault.active_and_wire_code().1
                    }),
                    fault_events: tel.fault_events,
                    persistence,
                    config_revision,
                    saved_config_revision: tel.effective_saved_revision(),
                    max_work: tel.max_work,
                    max_callback,
                    last_limit: tel.effective_last_limit(),
                    assist_limit: reading
                        .as_ref()
                        .and_then(super::session::Reading::assistance_limit)
                        .or_else(|| tel.effective_assist_limit()),
                };
                let telemetry = fw.telemetry();
                let fault_desc =
                    telemetry.firmware_fault_description_for(snapshot.active_fault_code);
                let abi_rev = fw
                    .capabilities()
                    .revision()
                    .minimum_slot_count()
                    .and_then(|count| u32::try_from(count).ok());
                format_status_line(&mut log, snapshot, fault_desc, abi_rev);
            }
            Command::Config => {
                let mut settings = crate::settings::KeelSettings::DEFAULT;
                if let Some((_, pending)) = shared.unapplied_pending_config() {
                    settings.copy_from_snapshot(&pending.settings);
                } else {
                    let Some(snapshot) = shared.config_snapshot.read() else {
                        log.write_bytes(b"busy");
                        let _ = log.flush(io);
                        return;
                    };
                    snapshot.copy_effective_settings(&mut settings);
                }
                let snapshot = ConfigSnapshot {
                    board: settings.board(),
                    resistance: settings.resistance(),
                    drive: settings.drive_current(),
                    brake: settings.brake_current(),
                    discharge: settings.discharge_current(),
                    charge: settings.charge_current(),
                    min_voltage: settings.min_voltage(),
                    max_voltage: settings.max_voltage(),
                };
                format_config_line(&mut log, snapshot);
            }
            Command::Plot(action) => {
                let enabled = match action {
                    PlotAction::Enable => {
                        shared.plot_enabled.set();
                        true
                    }
                    PlotAction::Disable => {
                        shared.plot_enabled.clear();
                        false
                    }
                    PlotAction::Query => shared.plot_enabled.is_set(),
                };
                format_plot_line(&mut log, enabled);
            }
            Command::Usage => log.write_bytes(USAGE),
        }
        let _ = log.flush(io);
    }
}

fn format_plot_line<const N: usize>(log: &mut FirmwareLog<N>, enabled: bool) {
    log.write_bytes(b"keel plot: ");
    log.write_bytes(if enabled { b"on" } else { b"off" });
}

fn bool_byte(value: bool) -> u8 {
    u8::from(value)
}

fn write_fixed<const N: usize>(log: &mut FirmwareLog<N>, value: f32) {
    if !value.is_finite() {
        log.write_bytes(b"?");
        return;
    }
    let scaled = vesc_protocol::buffer::saturating_trunc_f32_to_u32(value.abs() * 1000.0 + 0.5);
    if value.is_sign_negative() {
        log.write_bytes(b"-");
    }
    let (whole, fractional) = scaled.div_rem_const::<1_000>();
    log.write_u32(whole);
    log.write_bytes(b".");
    if fractional < 100 {
        log.write_bytes(b"0");
    }
    if fractional < 10 {
        log.write_bytes(b"0");
    }
    log.write_u32(fractional);
}

fn format_status_line<const N: usize>(
    log: &mut FirmwareLog<N>,
    s: Status,
    fault_desc: Option<&str>,
    abi_rev: Option<u32>,
) {
    log.write_bytes(b"mode=");
    log.write_bytes(match s.control.mode() {
        None => b"disarmed",
        Some(super::ArmedMode::Handtest) => b"handtest",
        Some(super::ArmedMode::Ride) => b"ride",
    });
    log.write_bytes(b" stage=");
    log.write_u8_decimal(s.control.stage());
    log.write_bytes(b" armed=");
    log.write_u8_decimal(bool_byte(s.control.mode().is_some()));
    log.write_bytes(b" driving=");
    log.write_u8_decimal(bool_byte(s.control.command().is_some()));
    log.write_bytes(b" count=");
    log.write_u32(s.count);
    log.write_bytes(b" observed_hz=");
    log.write_u32(s.observed_hz);
    log.write_bytes(b" active_fault_code=");
    log.write_u8_decimal(s.active_fault_code.wire_code());
    // Reserve space for the counters even with a long firmware fault name.
    if let Some(description) = fault_desc.filter(|name| name.len() <= 14) {
        log.write_bytes(b"(");
        log.write_bytes(description.as_bytes());
        log.write_bytes(b")");
    }
    if let Some(revision) = abi_rev {
        log.write_bytes(b" abi=");
        log.write_u32(revision);
    }
    log.write_bytes(b" fault_events=");
    log.write_u32(s.fault_events);
    log.write_bytes(b" persistence=");
    match s.persistence {
        super::ConfigPersistenceStatus::Saved => log.write_bytes(b"saved"),
        super::ConfigPersistenceStatus::Pending => log.write_bytes(b"pending"),
        super::ConfigPersistenceStatus::Writing => log.write_bytes(b"writing"),
        super::ConfigPersistenceStatus::WritingWithPending => {
            log.write_bytes(b"writing-with-pending");
        }
        super::ConfigPersistenceStatus::Failed => log.write_bytes(b"failed"),
        super::ConfigPersistenceStatus::Unsaved => log.write_bytes(b"unsaved"),
    }
    log.write_bytes(b" config_revision=");
    log.write_u32(s.config_revision);
    log.write_bytes(b" saved_revision=");
    if let Some(revision) = s.saved_config_revision {
        log.write_u32(revision);
    } else {
        log.write_bytes(b"unknown");
    }
    log.write_bytes(b" max_work_us=");
    log.write_u32(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
        s.max_work.as_seconds() * 1e6,
    ));
    log.write_bytes(b" max_callback_us=");
    log.write_u32(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
        s.max_callback.as_seconds() * 1e6,
    ));
    log.write_bytes(b" last_limit=");
    if let Some(limit) = s.last_limit {
        log.write_bytes(limit.name());
    } else {
        log.write_bytes(b"none");
    }
    log.write_bytes(b" assist_limit=");
    if let Some(limit) = s.assist_limit {
        log.write_bytes(limit.name());
    } else {
        log.write_bytes(b"none");
    }
}

fn format_config_line<const N: usize>(log: &mut FirmwareLog<N>, c: ConfigSnapshot) {
    log.write_bytes(b"radius_m=");
    write_fixed(log, c.board.radius_m());
    log.write_bytes(b" kt_nm_per_a=");
    write_fixed(log, c.board.kt_nm_per_a());
    log.write_bytes(b" mass_kg=");
    write_fixed(log, c.board.mass_kg());
    log.write_bytes(b" pole_pairs=");
    log.write_u32(u32::from(c.board.pole_pairs()));
    log.write_bytes(b" resistance_ohm=");
    write_fixed(log, c.resistance.as_ohms());
    log.write_bytes(b" drive_a=");
    write_fixed(log, c.drive.as_amps());
    log.write_bytes(b" brake_a=");
    write_fixed(log, c.brake.as_amps());
    log.write_bytes(b" discharge_a=");
    write_fixed(log, c.discharge.as_amps());
    log.write_bytes(b" charge_a=");
    write_fixed(log, c.charge.as_amps());
    log.write_bytes(b" min_v=");
    write_fixed(log, c.min_voltage.as_volts());
    log.write_bytes(b" max_v=");
    write_fixed(log, c.max_voltage.as_volts());
}

#[cfg(test)]
mod tests;
