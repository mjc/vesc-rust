//! Float Out Boy package callback and loader-state plumbing.
//!
//! C map: package init stores loader ARG/stop handlers and registers app-data
//! callbacks at `third_party/float-out-boy/src/main.c:2419-2461`.

use super::FloatOutBoyShared;
use super::state::{AppDataChannelPerms, lcm, lcm::LcmSyncSnapshot, packet_response};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::{AppDataReplyError, Firmware, FirmwareEffects};

/// Zero-sized capability tag for the `AppData` -> `Main` command queue producer.
pub(in crate::package) struct MainCmdProdTag;

/// Max inline payload length carried by [`MainCommand::Bytes`].
pub(in crate::package) const MAIN_BYTES_CMD_MAX_LEN: usize = 15;

/// Maximum payload length carried by the full-resolution `RtTune` mailbox (94 bytes).
pub(in crate::package) const RT_TUNE_FULL_MAX_LEN: usize = 94;

/// Word count for a packed full-resolution `RtTune` payload:
/// `len` (1) + 24 little-endian payload words (96 bytes, 2 bytes spare).
pub(in crate::package) const RT_TUNE_FULL_WORDS: usize = 25;

const _: () =
    assert!(RT_TUNE_FULL_WORDS == 1_usize.saturating_add(RT_TUNE_FULL_MAX_LEN.div_ceil(4)));

/// Discriminant for [`MainCommand::Bytes`] commands sharing a 15-byte inline buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum MainBytesCmd {
    /// Start, stop, or reconfigure flywheel mode (up to 7 bytes).
    Flywheel,
    /// Apply tiltback/duty pushback tune bytes (up to 6 bytes).
    TuneTilt,
    /// Apply miscellaneous and optional input tune bytes (up to 15 bytes).
    TuneOther,
    /// Apply accel and brake booster nibble bytes (exact 4 bytes).
    Booster,
    /// Update charging state, voltage, and current (up to 8 bytes).
    ChargingState,
    /// Apply a remote move/tilt command (up to 8 bytes).
    Remote,
}
/// Compact command sent from `FloatOutBoyAppData` to the `Main` owner thread
/// through `SpscQueue<MainCommand, 16, MainCmdProdTag, MainConsumerTag>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum MainCommand {
    /// Persist active configuration to EEPROM.
    CfgSave,
    /// Restore persisted configuration from EEPROM.
    CfgRestore,
    /// Toggle package disabled/lock state.
    Lock {
        /// Whether the package should be disabled.
        disabled: bool,
    },
    /// Enter or exit handtest mode.
    Handtest {
        /// Raw first payload byte (`!= 0` enables handtest).
        arg: u8,
    },
    /// Reset tuning parameters to defaults.
    TuneDefaults,
    /// Apply the latest runtime tune payload (`0..=94`) stored in the
    /// `rt_tune_full` mailbox.
    RtTuneFull,
    /// Inline variable-length command payload shared across byte-oriented commands.
    Bytes {
        /// Target command.
        kind: MainBytesCmd,
        /// Inline prefix bytes (`0..=15`).
        payload: vescpkg_rs::InlineBytes<MAIN_BYTES_CMD_MAX_LEN>,
    },
    /// Clear the latched fatal error flag in alert history.
    AlertsClearFatal,
    /// Apply runtime LED enable/headlights override mask and value.
    LightsControl {
        /// Override bitmask (bit 0 = enabled, bit 1 = headlights).
        mask: u8,
        /// Override bit values matching `mask`.
        value: u8,
        /// Wrapping 6-bit acknowledgement sequence echoed via `RuntimeFlagsSnapshot`.
        seq: u8,
    },
}

const _: () = assert!(core::mem::size_of::<MainCommand>() <= 20);

impl MainCommand {
    /// Build a [`MainCommand::Bytes`] copying up to [`MAIN_BYTES_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn bytes(kind: MainBytesCmd, src: &[u8]) -> Self {
        Self::Bytes {
            kind,
            payload: vescpkg_rs::InlineBytes::from_prefix(src),
        }
    }
}

pub struct FloatOutBoyAppData {
    lcm: lcm::LcmState,
    lcm_synced_gen: u8,
    main_cmd_tx: vescpkg_rs::ProducerPerm<MainCmdProdTag>,
    lights_override_mask: u8,
    lights_override_value: u8,
    lights_cmd_seq: u8,
}

impl FloatOutBoyAppData {
    pub(in crate::package) fn init_in_place(
        perms: AppDataChannelPerms,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyAppData {
            lcm: lcm::LcmState::init_in_place(),
            lcm_synced_gen: 0,
            main_cmd_tx: perms.main_cmd_tx,
            lights_override_mask: 0,
            lights_override_value: 0,
            lights_cmd_seq: 0,
        })
    }

    #[inline]
    fn sync_lcm(&mut self, shared: &FloatOutBoyShared) -> LcmSyncSnapshot {
        let sync = shared.lcm_sync.load();
        if sync.config_generation != self.lcm_synced_gen {
            self.lcm_synced_gen = sync.config_generation;
            self.lcm.set_configured_brightness(
                sync.external_leds_enabled,
                [
                    sync.riding_brightness,
                    sync.idle_brightness,
                    sync.status_brightness,
                ],
            );
        }
        sync
    }

    #[inline]
    fn push_main_cmd(&mut self, shared: &FloatOutBoyShared, cmd: MainCommand) -> bool {
        shared
            .main_cmd_queue
            .push(&mut self.main_cmd_tx, cmd)
            .is_ok()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FloatOutBoyCommandHeaderError {
    Truncated(usize),
    InvalidPackageId(u8),
    InvalidLength(usize),
}

fn float_out_boy_command(
    bytes: &[u8],
) -> Result<Option<(FloatOutBoyAppDataCommand, &[u8])>, FloatOutBoyCommandHeaderError> {
    use FloatOutBoyAppDataCommand as Command;

    let [package_id, command, payload @ ..] = bytes else {
        return Err(FloatOutBoyCommandHeaderError::Truncated(bytes.len()));
    };
    if *package_id != FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID {
        return Err(FloatOutBoyCommandHeaderError::InvalidPackageId(*package_id));
    }
    let Ok(command) = Command::try_from(*command) else {
        return Ok(None);
    };
    let valid_length = match command {
        Command::TuneOther => payload.len() >= 12,
        Command::TuneTilt => payload.len() >= 5,
        Command::GetAllData => payload.len() == 1,
        Command::Lock | Command::Handtest => !payload.is_empty(),
        Command::Booster => payload.len() == 4,
        Command::Flywheel => payload.len() >= 6,
        _ => true,
    };
    if !valid_length {
        return Err(FloatOutBoyCommandHeaderError::InvalidLength(bytes.len()));
    }
    Ok(Some((command, payload)))
}

fn log_float_out_boy_command_header_error(
    effects: &vescpkg_rs::FirmwareEffects,
    error: FloatOutBoyCommandHeaderError,
) {
    let mut log = vescpkg_rs::FirmwareLog::<64>::new();
    match error {
        FloatOutBoyCommandHeaderError::Truncated(len) => {
            log.write_bytes(b"Received command data too short: ");
            log.write_bytes(if len == 0 { b"0 bytes." } else { b"1 byte." });
        }
        FloatOutBoyCommandHeaderError::InvalidLength(len) => {
            log.write_bytes(b"Command data length incorrect: ");
            log.write_u32(u32::try_from(len).unwrap_or(u32::MAX));
        }
        FloatOutBoyCommandHeaderError::InvalidPackageId(package_id) => {
            log.write_bytes(b"Invalid Package ID: ");
            log.write_u8_decimal(package_id);
        }
    }
    let _ = log.flush(effects);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum TuneCommand {
    Defaults,
    Runtime,
    Tilt,
    Other,
    Booster,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_rt_tune_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    payload: &[u8],
) -> bool {
    let mut words = vescpkg_rs::PackedWords::ZERO;
    super::custom_config::pack_rt_tune_full(payload, &mut words);
    let _ = shared.rt_tune_full.stage_ref(&words);
    app_data.push_main_cmd(shared, MainCommand::RtTuneFull)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_alerts_list_packet(
    shared: &FloatOutBoyShared,
    telemetry: vescpkg_rs::FirmwareMotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    shared
        .alerts_history
        .read_with(|history| {
            reply
                .write_with_scratch(|scratch| {
                    Ok(super::state::alerts::encode_alerts_list(
                        history, telemetry, payload, scratch,
                    ))
                })
                .is_ok()
        })
        .unwrap_or(false)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lcm_poll_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    telemetry: vescpkg_rs::FirmwareMotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let sync = app_data.sync_lcm(shared);
    let mut ride = core::mem::MaybeUninit::uninit();
    let Some((data, _)) = shared.ride_telemetry.read_into_uninit(&mut ride) else {
        return false;
    };
    if data.ride_state().run_state() != crate::protocol::FloatOutBoyRunState::Running
        && sync.lights_off_when_lifted
        && let Some(imu) = shared
            .imu_to_main
            .read_into_uninit(&mut core::mem::MaybeUninit::uninit())
        && imu.sample_seq != 0
    {
        *data = data.with_pitch(imu.pitch);
    }
    app_data.lcm.encode_poll_reply(
        sync.external_leds_enabled,
        sync.lights_off_when_lifted,
        data,
        payload,
        telemetry,
        reply,
    )
}

fn handle_lcm_light_info_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let sync = app_data.sync_lcm(shared);
    lcm::encode_light_info_reply(sync.external_leds_enabled, app_data.lcm.brightness(), reply)
}

fn handle_lcm_device_info_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let sync = app_data.sync_lcm(shared);
    lcm::encode_device_info_reply(
        sync.external_leds_enabled.then_some(app_data.lcm.name()),
        reply,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lights_control_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let flags = shared.runtime_flags();
    if flags.lights_cmd_ack() == app_data.lights_cmd_seq {
        app_data.lights_override_mask = 0;
        app_data.lights_override_value = 0;
    }
    if let [_, _, _, mask, value, ..] = payload
        && *mask != 0
    {
        let seq = app_data.lights_cmd_seq.wrapping_add(1) & 0x3f;
        // Only accepted commands can be acknowledged by Main. Preserve any
        // older pending bits when a newer request cannot enter the queue.
        if app_data.push_main_cmd(
            shared,
            MainCommand::LightsControl {
                mask: *mask,
                value: *value,
                seq,
            },
        ) {
            let bits = *mask & 3;
            app_data.lights_override_mask |= bits;
            app_data.lights_override_value =
                (app_data.lights_override_value & !bits) | (*value & bits);
            app_data.lights_cmd_seq = seq;
        }
    }
    let enabled = if app_data.lights_override_mask & 1 != 0 {
        app_data.lights_override_value & 1 != 0
    } else {
        flags.lights_enabled()
    };
    let headlights_enabled = if app_data.lights_override_mask & 2 != 0 {
        app_data.lights_override_value & 2 != 0
    } else {
        flags.headlights_enabled()
    };
    reply
        .write_bytes(&super::state::encode_lights_control_response(
            enabled,
            headlights_enabled,
        ))
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_data_recorder_packet(
    shared: &FloatOutBoyShared,
    io: &mut FirmwareEffects,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    reply
        .write_with_scratch(|response| {
            shared
                .prepare_data_recorder_reply(payload, response, io)
                .ok_or(AppDataReplyError::SliceOutOfBounds)
        })
        .is_ok()
}

pub(super) struct AppDataDispatch<'a, N> {
    pub(super) fw: Firmware,
    pub(super) io: &'a mut FirmwareEffects,
    pub(super) telemetry: &'a vescpkg_rs::FirmwareMotorTelemetry,
    pub(super) now: &'a mut N,
}

fn dispatch_main_write_command(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
) -> Option<bool> {
    use FloatOutBoyAppDataCommand as Command;

    let cmd = match command {
        Command::CfgSave => MainCommand::CfgSave,
        Command::CfgRestore => MainCommand::CfgRestore,
        Command::Lock => MainCommand::Lock {
            disabled: *payload.first()? != 0,
        },
        Command::Handtest => MainCommand::Handtest {
            arg: *payload.first()?,
        },
        Command::Flywheel => {
            if !super::state::is_armed_flywheel_payload(payload) {
                return Some(false);
            }
            MainCommand::bytes(MainBytesCmd::Flywheel, payload)
        }
        Command::TuneDefaults => MainCommand::TuneDefaults,
        Command::RtTune => return Some(handle_rt_tune_packet(app_data, shared, payload)),
        Command::TuneTilt => MainCommand::bytes(MainBytesCmd::TuneTilt, payload),
        Command::TuneOther => MainCommand::bytes(MainBytesCmd::TuneOther, payload),
        Command::Booster => {
            if payload.len() != 4 {
                return None;
            }
            MainCommand::bytes(MainBytesCmd::Booster, payload)
        }
        Command::ChargingState => MainCommand::bytes(MainBytesCmd::ChargingState, payload),
        Command::Remote => MainCommand::bytes(MainBytesCmd::Remote, payload),
        Command::AlertsControl => {
            if payload.first() == Some(&1) {
                return Some(app_data.push_main_cmd(shared, MainCommand::AlertsClearFatal));
            }
            return Some(true);
        }
        _ => return None,
    };
    Some(app_data.push_main_cmd(shared, cmd))
}

pub(super) fn dispatch_app_data<N>(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    ctx: &mut AppDataDispatch<'_, N>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    bytes: &[u8],
) -> bool
where
    N: FnMut() -> vescpkg_rs::SystemInstant,
{
    use FloatOutBoyAppDataCommand as Command;

    let (command, payload) = match float_out_boy_command(bytes) {
        Ok(Some(command)) => command,
        Ok(None) => return false,
        Err(error) => {
            log_float_out_boy_command_header_error(ctx.io, error);
            return false;
        }
    };
    if let Some(handled) = dispatch_main_write_command(app_data, shared, command, payload) {
        return handled;
    }
    match command {
        Command::PrintInfo | Command::Experiment => true,
        Command::RealtimeDataInternalIds => packet_response::realtime_ids(reply),
        Command::Info => packet_response::info(shared, ctx.fw, reply, payload),
        Command::GetRtData => packet_response::legacy_realtime(shared, reply),
        Command::RealtimeDataInternal => {
            packet_response::realtime_data(shared, *ctx.telemetry, reply, ctx.now)
        }
        Command::RealtimeData => packet_response::realtime_selected(
            shared,
            ctx.fw,
            *ctx.telemetry,
            reply,
            payload,
            ctx.now,
        ),
        Command::GetAllData => packet_response::all_data(shared, *ctx.telemetry, reply, payload),
        Command::AlertsList => handle_alerts_list_packet(shared, *ctx.telemetry, reply, payload),
        Command::LcmPoll => {
            handle_lcm_poll_packet(app_data, shared, *ctx.telemetry, reply, payload)
        }
        Command::LcmLightInfo => handle_lcm_light_info_packet(app_data, shared, reply),
        Command::LcmLightCtrl => {
            let sync = app_data.sync_lcm(shared);
            app_data
                .lcm
                .apply_light_control(sync.external_leds_enabled, payload);
            true
        }
        Command::LcmDeviceInfo => handle_lcm_device_info_packet(app_data, shared, reply),
        Command::LcmGetBattery => lcm::battery(shared, *ctx.telemetry, reply),
        Command::LightsControl => handle_lights_control_packet(app_data, shared, reply, payload),
        Command::DataRecord => handle_phased_data_recorder_packet(shared, ctx.io, reply, payload),
        Command::CfgSave
        | Command::CfgRestore
        | Command::Lock
        | Command::Handtest
        | Command::Flywheel
        | Command::TuneDefaults
        | Command::RtTune
        | Command::TuneTilt
        | Command::TuneOther
        | Command::Booster
        | Command::ChargingState
        | Command::Remote
        | Command::AlertsControl
        | Command::DataRecordHeader
        | Command::DataRecordData
        | Command::LcmDebug => false,
    }
}

impl vescpkg_rs::AppDataHandler<FloatOutBoyShared> for FloatOutBoyAppData {
    fn handle(
        &mut self,
        shared: &FloatOutBoyShared,
        packet: vescpkg_rs::AppDataPacket<'_>,
        reply: &mut vescpkg_rs::AppDataReply<'_>,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) {
        let telemetry = fw.telemetry();
        let mut now = || fw.clock().now();
        let _ = dispatch_app_data(
            self,
            shared,
            &mut AppDataDispatch {
                fw: *fw,
                io,
                telemetry: &telemetry,
                now: &mut now,
            },
            reply,
            packet.as_bytes(),
        );
    }
}

#[cfg(test)]
mod tests;
