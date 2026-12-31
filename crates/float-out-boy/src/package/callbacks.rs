//! Float Out Boy package callback and loader-state plumbing.
//!
//! C map: package init stores loader ARG/stop handlers and registers app-data
//! callbacks at `third_party/float-out-boy/src/main.c:2419-2461`.

use super::FloatOutBoyShared;
use super::state::{AppDataChannelPerms, lcm, lcm::LcmSyncSnapshot, packet_response};
use super::state::{ChargingStateCommand, FloatOutBoyFlywheelRequest};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::{AppDataReplyError, Firmware, FirmwareEffects, PackedWords};

/// Zero-sized capability tag for the `AppData` -> `Main` command queue producer.
pub(in crate::package) struct MainCmdProdTag;

pub(in crate::package) const RT_TUNE_FULL_MAX_LEN: usize = 94;
// The last two bytes hold payload length and command order in the same snapshot.
pub(super) type PendingTune = PackedWords<{ (RT_TUNE_FULL_MAX_LEN + 2).div_ceil(4) }>;

#[derive(Debug)]
pub(super) struct TiltTune {
    pub(super) core: [u8; 5],
    pub(super) speed_pushback: Option<u8>,
}

impl TiltTune {
    pub(super) fn decode(payload: &[u8]) -> Option<Self> {
        let (&core, tail) = payload.split_first_chunk()?;
        Some(Self {
            core,
            speed_pushback: tail.first().copied(),
        })
    }
}

#[derive(Debug)]
pub(super) struct OtherTune {
    pub(super) core: [u8; 12],
    pub(super) input: Option<InputTune>,
}

#[derive(Debug)]
pub(super) struct InputTune {
    pub(super) input: u8,
    pub(super) flags: Option<u8>,
}

impl OtherTune {
    pub(super) fn decode(payload: &[u8]) -> Option<Self> {
        let (&core, tail) = payload.split_first_chunk()?;
        // The input byte only takes effect when the unused speed byte is present.
        let input = tail
            .split_first_chunk::<2>()
            .map(|(&[input, _], rest)| InputTune {
                input,
                flags: rest.first().copied(),
            });
        Some(Self { core, input })
    }
}

/// Discrete commands stay ordered. Runtime tune packets share one mailbox.
#[derive(Debug)]
pub(in crate::package) enum MainCommand {
    CfgSave,
    CfgRestore,
    Lock { disabled: bool },
    Handtest { enabled: bool },
    Flywheel(FloatOutBoyFlywheelRequest),
    TuneDefaults,
    TuneTilt(TiltTune),
    TuneOther(OtherTune),
    Booster([u8; 4]),
    ChargingState(ChargingStateCommand),
    Remote(i8),
    AlertsClearFatal,
    LightsControl { mask: u8, value: u8, seq: u8 },
}

const _: () = assert!(core::mem::size_of::<MainCommand>() <= 16);

impl MainCommand {
    // A tune may replace another tune across Save, but must stay on the
    // correct side of commands that change tuning or gate it by mode.
    pub(super) fn orders_tune(&self) -> bool {
        matches!(
            self,
            Self::Handtest { .. }
                | Self::Flywheel(_)
                | Self::TuneDefaults
                | Self::Booster(_)
                | Self::TuneTilt(_)
                | Self::TuneOther(_)
        )
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct LcmSyncFlags(u8);

impl LcmSyncFlags {
    const EXTERNAL_LEDS_ENABLED: u8 = 1 << 0;
    const LIGHTS_OFF_WHEN_LIFTED: u8 = 1 << 1;

    fn from_snapshot(sync: LcmSyncSnapshot) -> Self {
        let mut bits = 0;
        if sync.external_leds_enabled {
            bits |= Self::EXTERNAL_LEDS_ENABLED;
        }
        if sync.lights_off_when_lifted {
            bits |= Self::LIGHTS_OFF_WHEN_LIFTED;
        }
        Self(bits)
    }

    const fn external_leds_enabled(self) -> bool {
        self.0 & Self::EXTERNAL_LEDS_ENABLED != 0
    }

    const fn lights_off_when_lifted(self) -> bool {
        self.0 & Self::LIGHTS_OFF_WHEN_LIFTED != 0
    }
}

pub struct FloatOutBoyAppData {
    lcm: lcm::LcmState,
    lcm_flags: LcmSyncFlags,
    main_cmd_tx: vescpkg_rs::ProducerPerm<MainCmdProdTag>,
    lights_override_mask: u8,
    lights_override_value: u8,
    lights_cmd_seq: u8,
    tune_order: u8,
}

impl FloatOutBoyAppData {
    pub(in crate::package) fn init_in_place(
        perms: AppDataChannelPerms,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyAppData {
            lcm: lcm::LcmState::init_in_place(),
            lcm_flags: LcmSyncFlags::default(),
            main_cmd_tx: perms.main_cmd_tx,
            lights_override_mask: 0,
            lights_override_value: 0,
            lights_cmd_seq: 0,
            tune_order: 0,
        })
    }

    #[inline]
    fn sync_lcm(&mut self, shared: &FloatOutBoyShared) -> LcmSyncFlags {
        let sync = shared.lcm_sync.swap(LcmSyncSnapshot::default());
        if sync.pending {
            self.lcm_flags = LcmSyncFlags::from_snapshot(sync);
            self.lcm.set_configured_brightness(
                sync.external_leds_enabled,
                [
                    sync.riding_brightness,
                    sync.idle_brightness,
                    sync.status_brightness,
                ],
            );
        }
        self.lcm_flags
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn stage_runtime_tune(&self, shared: &FloatOutBoyShared, payload: &[u8]) {
        let mut words = PendingTune::ZERO;
        let len = payload.len().min(RT_TUNE_FULL_MAX_LEN);
        words.pack_from(payload.get(..len).unwrap_or(payload));
        words.with_bytes_le_mut(|bytes| {
            // Store length and order in the last word, overwriting any wire extension.
            if let Some([len_byte, edits]) = bytes.last_chunk_mut::<2>() {
                *len_byte = u8::try_from(len).unwrap_or_default();
                *edits = self.tune_order;
            }
        });
        shared.pending_tune.stage_ref(&words);
    }

    #[inline]
    fn push_main_cmd(&mut self, shared: &FloatOutBoyShared, cmd: MainCommand) -> bool {
        let ordered = cmd.orders_tune();
        if shared
            .main_cmd_queue
            .push(&mut self.main_cmd_tx, cmd)
            .is_err()
        {
            return false;
        }
        if ordered {
            self.tune_order = self.tune_order.wrapping_add(1);
        }
        true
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
            log.write_u32(u32::from(package_id));
        }
    }
    let _ = log.flush(effects);
}

#[derive(Debug, Clone, Copy)]
pub(super) enum TuneCommand<'a> {
    Defaults,
    Runtime(&'a [u8]),
    Tilt(&'a TiltTune),
    Other(&'a OtherTune),
    Booster([u8; 4]),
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
        && sync.lights_off_when_lifted()
        && let Some(imu) = shared
            .imu_to_main
            .read_into_uninit(&mut core::mem::MaybeUninit::uninit())
        && imu.sample_seq != 0
    {
        *data = data.with_pitch(imu.pitch);
    }
    app_data.lcm.encode_poll_reply(
        sync.external_leds_enabled(),
        sync.lights_off_when_lifted(),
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
    lcm::encode_light_info_reply(
        sync.external_leds_enabled(),
        app_data.lcm.brightness(),
        reply,
    )
}

fn handle_lcm_device_info_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let sync = app_data.sync_lcm(shared);
    lcm::encode_device_info_reply(
        sync.external_leds_enabled().then_some(app_data.lcm.name()),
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
    let invalid_length = || {
        log_float_out_boy_command_header_error(
            ctx.io,
            FloatOutBoyCommandHeaderError::InvalidLength(bytes.len()),
        );
        false
    };
    let mut enqueue = |cmd| app_data.push_main_cmd(shared, cmd);
    match command {
        Command::CfgSave => enqueue(MainCommand::CfgSave),
        Command::CfgRestore => enqueue(MainCommand::CfgRestore),
        Command::Lock => payload.first().map_or_else(invalid_length, |&b| {
            enqueue(MainCommand::Lock { disabled: b != 0 })
        }),
        Command::Handtest => payload.first().map_or_else(invalid_length, |&b| {
            enqueue(MainCommand::Handtest { enabled: b != 0 })
        }),
        Command::Flywheel => {
            payload
                .split_first_chunk()
                .map_or_else(invalid_length, |(core, tail)| {
                    FloatOutBoyFlywheelRequest::from_payload(*core, tail.first().copied())
                        .is_some_and(|request| enqueue(MainCommand::Flywheel(request)))
                })
        }
        Command::TuneDefaults => enqueue(MainCommand::TuneDefaults),
        Command::RtTune => {
            app_data.stage_runtime_tune(shared, payload);
            true
        }
        Command::TuneTilt => TiltTune::decode(payload)
            .map_or_else(invalid_length, |tune| enqueue(MainCommand::TuneTilt(tune))),
        Command::TuneOther => OtherTune::decode(payload)
            .map_or_else(invalid_length, |tune| enqueue(MainCommand::TuneOther(tune))),
        Command::Booster => payload.try_into().map_or_else(
            |_| invalid_length(),
            |bytes| enqueue(MainCommand::Booster(bytes)),
        ),
        Command::ChargingState => ChargingStateCommand::decode(payload)
            .is_some_and(|reading| enqueue(MainCommand::ChargingState(reading))),
        Command::Remote => payload
            .first()
            .is_some_and(|&raw| enqueue(MainCommand::Remote(i8::from_ne_bytes([raw])))),
        Command::AlertsControl => {
            payload.first() != Some(&1) || enqueue(MainCommand::AlertsClearFatal)
        }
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
        Command::GetAllData => crate::protocol::parse_all_data_mode(payload)
            .map_or_else(invalid_length, |mode| {
                packet_response::all_data(shared, *ctx.telemetry, reply, mode)
            }),
        Command::AlertsList => handle_alerts_list_packet(shared, *ctx.telemetry, reply, payload),
        Command::LcmPoll => {
            handle_lcm_poll_packet(app_data, shared, *ctx.telemetry, reply, payload)
        }
        Command::LcmLightInfo => handle_lcm_light_info_packet(app_data, shared, reply),
        Command::LcmLightCtrl => {
            let sync = app_data.sync_lcm(shared);
            app_data
                .lcm
                .apply_light_control(sync.external_leds_enabled(), payload);
            true
        }
        Command::LcmDeviceInfo => handle_lcm_device_info_packet(app_data, shared, reply),
        Command::LcmGetBattery => lcm::battery(shared, *ctx.telemetry, reply),
        Command::LightsControl => handle_lights_control_packet(app_data, shared, reply, payload),
        Command::DataRecord => handle_phased_data_recorder_packet(shared, ctx.io, reply, payload),
        Command::DataRecordHeader | Command::DataRecordData | Command::LcmDebug => false,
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
