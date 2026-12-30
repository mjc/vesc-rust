//! Float Out Boy package callback and loader-state plumbing.
//!
//! C map: package init stores loader ARG/stop handlers and registers app-data
//! callbacks at `third_party/float-out-boy/src/main.c:2419-2461`.

use super::FloatOutBoyShared;
use super::state::{
    AppDataChannelPerms, DATA_RESPONSE_HEADER_LEN, lcm, lcm::LcmSyncSnapshot, packet_response,
};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::{AppDataReplyError, Firmware, FirmwareEffects};

/// Zero-sized capability tag for the `AppData` -> `Main` command queue producer.
pub(in crate::package) struct MainCmdProdTag;

/// Zero-sized capability tag for the `AppData` -> `Main` command queue consumer.
pub(in crate::package) struct MainCmdConsTag;

/// Zero-sized capability tag for the `AppData` -> `Main` full-resolution `RtTune` seqlock.
pub(in crate::package) struct RtTuneFullTag;

/// Max payload length carried by [`MainCommand::Flywheel`] (6 required + 1 optional speed byte).
pub(in crate::package) const FLYWHEEL_CMD_MAX_LEN: usize = 7;

/// Max legacy + extended payload length carried by [`MainCommand::RtTune`] (`0..26`).
///
/// Full-resolution runtime tune payloads (up to [`RT_TUNE_FULL_MAX_LEN`] = 94 bytes)
/// travel out-of-band through the [`RtTuneFullTag`] seqlock via [`pack_rt_tune_full`]
/// / [`unpack_rt_tune_full`], signaled by [`MainCommand::RtTuneFull`].
pub(in crate::package) const RT_TUNE_CMD_MAX_LEN: usize = 26;

/// Max payload length carried by [`MainCommand::TuneTilt`] (5 required + 1 optional speed byte).
pub(in crate::package) const TUNE_TILT_CMD_MAX_LEN: usize = 6;

/// Max payload length carried by [`MainCommand::TuneOther`] (12 required + 3 optional input/flag bytes).
pub(in crate::package) const TUNE_OTHER_CMD_MAX_LEN: usize = 15;

/// Exact payload length carried by [`MainCommand::Booster`].
pub(in crate::package) const BOOSTER_CMD_LEN: usize = 4;

/// Max payload length carried by [`MainCommand::ChargingState`] (wire message is 6 bytes).
pub(in crate::package) const CHARGING_STATE_CMD_MAX_LEN: usize = 8;

/// Max payload length carried by [`MainCommand::Remote`] (command reads byte 0).
pub(in crate::package) const REMOTE_CMD_MAX_LEN: usize = 8;

/// Maximum payload length carried by the full-resolution `RtTune` mailbox (94 bytes).
pub(in crate::package) const RT_TUNE_FULL_MAX_LEN: usize = 94;

/// Word count for a packed full-resolution `RtTune` payload:
/// `generation` (1) + `len` (1) + 24 little-endian payload words (96 bytes, 2 bytes spare).
pub(in crate::package) const RT_TUNE_FULL_WORDS: usize = 26;

const _: () =
    assert!(RT_TUNE_FULL_WORDS == 2_usize.saturating_add(RT_TUNE_FULL_MAX_LEN.div_ceil(4)));

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> u8 {
    for (slot, &byte) in dst.iter_mut().zip(src) {
        *slot = byte;
    }
    u8::try_from(dst.len().min(src.len())).unwrap_or(u8::MAX)
}

fn prefix_slice(buf: &[u8], len: u8) -> &[u8] {
    buf.get(..usize::from(len)).unwrap_or(buf)
}

/// Compact command sent from `FloatOutBoyAppData` to the `Main` owner thread
/// through `SpscQueue<MainCommand, 16, MainCmdProdTag, MainCmdConsTag>`.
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
    /// Start, stop, or reconfigure flywheel mode.
    Flywheel {
        /// Prefix bytes of the flywheel command payload.
        payload: [u8; FLYWHEEL_CMD_MAX_LEN],
        /// Valid byte count in `payload` (`0..=7`).
        len: u8,
    },
    /// Reset tuning parameters to defaults.
    TuneDefaults,
    /// Apply legacy/torque/brake/extended runtime tune bytes (`0..26`).
    RtTune {
        /// Prefix bytes of the runtime tune payload.
        payload: [u8; RT_TUNE_CMD_MAX_LEN],
        /// Valid byte count in `payload` (`0..=26`).
        len: u8,
    },
    /// Apply the latest full-resolution runtime tune payload (`0..=94`) stored in
    /// the [`RtTuneFullTag`] seqlock mailbox.
    RtTuneFull,
    /// Apply tiltback/duty pushback tune bytes.
    TuneTilt {
        /// Prefix bytes of the tilt tune payload.
        payload: [u8; TUNE_TILT_CMD_MAX_LEN],
        /// Valid byte count in `payload` (`0..=6`).
        len: u8,
    },
    /// Apply miscellaneous and optional input tune bytes.
    TuneOther {
        /// Prefix bytes of the other tune payload.
        payload: [u8; TUNE_OTHER_CMD_MAX_LEN],
        /// Valid byte count in `payload` (`0..=15`).
        len: u8,
    },
    /// Apply accel and brake booster nibble bytes.
    Booster {
        /// Exact 4-byte booster payload.
        payload: [u8; BOOSTER_CMD_LEN],
    },
    /// Update charging state, voltage, and current.
    ChargingState {
        /// Prefix bytes of the charging state payload.
        payload: [u8; CHARGING_STATE_CMD_MAX_LEN],
        /// Valid byte count in `payload` (`0..=8`).
        len: u8,
    },
    /// Apply a remote move/tilt command.
    Remote {
        /// Prefix bytes of the remote command payload.
        payload: [u8; REMOTE_CMD_MAX_LEN],
        /// Valid byte count in `payload` (`0..=8`).
        len: u8,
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

const _: () = assert!(core::mem::size_of::<MainCommand>() <= 28);

impl MainCommand {
    /// Build a [`MainCommand::Flywheel`] copying up to [`FLYWHEEL_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn flywheel(src: &[u8]) -> Self {
        let mut payload = [0_u8; FLYWHEEL_CMD_MAX_LEN];
        let len = copy_prefix(&mut payload, src);
        Self::Flywheel { payload, len }
    }

    /// Build a [`MainCommand::RtTune`] copying up to [`RT_TUNE_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn rt_tune(src: &[u8]) -> Self {
        let mut payload = [0_u8; RT_TUNE_CMD_MAX_LEN];
        let len = copy_prefix(&mut payload, src);
        Self::RtTune { payload, len }
    }

    /// Build a [`MainCommand::TuneTilt`] copying up to [`TUNE_TILT_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn tune_tilt(src: &[u8]) -> Self {
        let mut payload = [0_u8; TUNE_TILT_CMD_MAX_LEN];
        let len = copy_prefix(&mut payload, src);
        Self::TuneTilt { payload, len }
    }

    /// Build a [`MainCommand::TuneOther`] copying up to [`TUNE_OTHER_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn tune_other(src: &[u8]) -> Self {
        let mut payload = [0_u8; TUNE_OTHER_CMD_MAX_LEN];
        let len = copy_prefix(&mut payload, src);
        Self::TuneOther { payload, len }
    }

    /// Build a [`MainCommand::Booster`] when `src` has exact length [`BOOSTER_CMD_LEN`].
    #[must_use]
    pub(in crate::package) fn booster(src: &[u8]) -> Option<Self> {
        let &[a, b, c, d] = src else {
            return None;
        };
        Some(Self::Booster {
            payload: [a, b, c, d],
        })
    }

    /// Build a [`MainCommand::ChargingState`] copying up to [`CHARGING_STATE_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn charging_state(src: &[u8]) -> Self {
        let mut payload = [0_u8; CHARGING_STATE_CMD_MAX_LEN];
        let len = copy_prefix(&mut payload, src);
        Self::ChargingState { payload, len }
    }

    /// Build a [`MainCommand::Remote`] copying up to [`REMOTE_CMD_MAX_LEN`] bytes.
    #[must_use]
    pub(in crate::package) fn remote(src: &[u8]) -> Self {
        let mut payload = [0_u8; REMOTE_CMD_MAX_LEN];
        let len = copy_prefix(&mut payload, src);
        Self::Remote { payload, len }
    }

    /// Return the valid payload byte slice for variable-payload variants.
    #[must_use]
    pub(in crate::package) fn payload_slice(&self) -> Option<&[u8]> {
        match self {
            Self::Flywheel { payload, len } => Some(prefix_slice(payload, *len)),
            Self::RtTune { payload, len } => Some(prefix_slice(payload, *len)),
            Self::TuneTilt { payload, len } => Some(prefix_slice(payload, *len)),
            Self::TuneOther { payload, len } => Some(prefix_slice(payload, *len)),
            Self::Booster { payload } => Some(payload),
            Self::ChargingState { payload, len } | Self::Remote { payload, len } => {
                Some(prefix_slice(payload, *len))
            }
            Self::CfgSave
            | Self::CfgRestore
            | Self::Lock { .. }
            | Self::Handtest { .. }
            | Self::TuneDefaults
            | Self::RtTuneFull
            | Self::AlertsClearFatal
            | Self::LightsControl { .. } => None,
        }
    }
}

/// Pack a `generation` and up to [`RT_TUNE_FULL_MAX_LEN`] bytes into `dst`
/// (little-endian words, zero-padded tail).
pub(in crate::package) fn pack_rt_tune_full(
    generation: u32,
    payload: &[u8],
    dst: &mut [u32; RT_TUNE_FULL_WORDS],
) {
    let Some((header, data_words)) = dst.split_at_mut_checked(2) else {
        return;
    };
    let clamped_len = payload.len().min(RT_TUNE_FULL_MAX_LEN);
    if let [gen_word, len_word] = header {
        *gen_word = generation;
        *len_word = u32::try_from(clamped_len).unwrap_or(0);
    }

    let mut iter = payload.iter().take(clamped_len).copied();
    for word in data_words {
        let b0 = iter.next().unwrap_or(0);
        let b1 = iter.next().unwrap_or(0);
        let b2 = iter.next().unwrap_or(0);
        let b3 = iter.next().unwrap_or(0);
        *word = u32::from_le_bytes([b0, b1, b2, b3]);
    }
}

/// Unpack `src` into `dst` and return `(generation, len)`.
pub(in crate::package) fn unpack_rt_tune_full(
    src: &[u32; RT_TUNE_FULL_WORDS],
    dst: &mut [u8; RT_TUNE_FULL_MAX_LEN],
) -> (u32, usize) {
    let Some((header, data_words)) = src.split_at_checked(2) else {
        return (0, 0);
    };
    let (generation, raw_len) = match header {
        [gen_word, len_word] => (*gen_word, *len_word),
        _ => return (0, 0),
    };
    let len = usize::try_from(raw_len)
        .unwrap_or(RT_TUNE_FULL_MAX_LEN)
        .min(RT_TUNE_FULL_MAX_LEN);

    let mut out = dst.iter_mut();
    for &word in data_words {
        for byte in word.to_le_bytes() {
            if let Some(slot) = out.next() {
                *slot = byte;
            }
        }
    }
    (generation, len)
}

pub struct FloatOutBoyAppData {
    lcm: lcm::LcmState,
    lcm_synced_gen: u8,
    main_cmd_tx: vescpkg_rs::ProducerPerm<MainCmdProdTag>,
    rt_tune_full_tx: vescpkg_rs::WriterPerm<RtTuneFullTag>,
    rt_tune_full_gen: u32,
    lights_override_mask: u8,
    lights_override_value: u8,
    lights_cmd_seq: u8,
}

impl FloatOutBoyAppData {
    pub(in crate::package) fn init_in_place(
        perms: AppDataChannelPerms,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyAppData {
            lcm: lcm::LcmState::new(),
            lcm_synced_gen: 0,
            main_cmd_tx: perms.main_cmd_tx,
            rt_tune_full_tx: perms.rt_tune_full_tx,
            rt_tune_full_gen: 0,
            lights_override_mask: 0,
            lights_override_value: 0,
            lights_cmd_seq: 0,
        })
    }

    #[cfg(test)]
    pub(in crate::package) fn from_perms_for_test(perms: AppDataChannelPerms) -> Self {
        Self {
            lcm: lcm::LcmState::new(),
            lcm_synced_gen: 0,
            main_cmd_tx: perms.main_cmd_tx,
            rt_tune_full_tx: perms.rt_tune_full_tx,
            rt_tune_full_gen: 0,
            lights_override_mask: 0,
            lights_override_value: 0,
            lights_cmd_seq: 0,
        }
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
                ]
                .map(lcm::Brightness::from_percent_clamped),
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

#[inline(never)]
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
    if payload.len() > RT_TUNE_CMD_MAX_LEN {
        app_data.rt_tune_full_gen = app_data.rt_tune_full_gen.wrapping_add(1);
        let mut words = [0_u32; RT_TUNE_FULL_WORDS];
        pack_rt_tune_full(app_data.rt_tune_full_gen, payload, &mut words);
        shared
            .rt_tune_full
            .write_ref(&mut app_data.rt_tune_full_tx, &words);
        app_data.push_main_cmd(shared, MainCommand::RtTuneFull)
    } else {
        app_data.push_main_cmd(shared, MainCommand::rt_tune(payload))
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_alerts_list_packet(
    shared: &FloatOutBoyShared,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    shared
        .alerts_history
        .read_with(|history| {
            reply
                .write_with_scratch(|scratch| {
                    Ok(super::state::encode_alerts_list_view(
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
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let sync = app_data.sync_lcm(shared);
    let Some(mut ride_data) = shared.ride_telemetry.read_with(|ride| ride.ride_data) else {
        return false;
    };
    if let Some(pitch) = shared
        .imu_to_main
        .read_with(|imu| (imu.sample_seq != 0).then_some(imu.pitch))
        .flatten()
    {
        ride_data = ride_data.with_pitch(pitch);
    }
    let snapshot = app_data.lcm.take_poll_snapshot(
        sync.external_leds_enabled,
        sync.lights_off_when_lifted,
        &ride_data,
        payload,
    );
    reply
        .write_bytes(snapshot.encode(telemetry).as_bytes())
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lcm_light_info_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let sync = app_data.sync_lcm(shared);
    lcm::encode_light_info_reply(sync.external_leds_enabled, app_data.lcm.brightness(), reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lcm_device_info_packet(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let sync = app_data.sync_lcm(shared);
    lcm::encode_device_info_reply(
        sync.external_leds_enabled.then(|| app_data.lcm.name()),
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
        app_data.lights_override_mask |= *mask & 0x03;
        if *mask & 1 != 0 {
            app_data.lights_override_value = (app_data.lights_override_value & !1) | (*value & 1);
        }
        if *mask & 2 != 0 {
            app_data.lights_override_value = (app_data.lights_override_value & !2) | (*value & 2);
        }
        app_data.lights_cmd_seq = app_data.lights_cmd_seq.wrapping_add(1) & 0x3f;
        let cmd = MainCommand::LightsControl {
            mask: *mask,
            value: *value,
            seq: app_data.lights_cmd_seq,
        };
        let _ = app_data.push_main_cmd(shared, cmd);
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
            let Some(data) = response.get_mut(DATA_RESPONSE_HEADER_LEN..) else {
                return Err(AppDataReplyError::SliceOutOfBounds);
            };
            let snapshot = shared.prepare_data_recorder_reply(payload, data, io);
            let len = snapshot.write_to(response);
            if len.is_none() {
                snapshot.log_rejection(io, payload);
            }
            len.ok_or(AppDataReplyError::SliceOutOfBounds)
        })
        .is_ok()
}

pub(super) struct AppDataDispatch<'a, T, N> {
    pub(super) fw: Firmware,
    pub(super) io: &'a mut FirmwareEffects,
    pub(super) telemetry: &'a T,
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
            MainCommand::flywheel(payload)
        }
        Command::TuneDefaults => MainCommand::TuneDefaults,
        Command::RtTune => return Some(handle_rt_tune_packet(app_data, shared, payload)),
        Command::TuneTilt => MainCommand::tune_tilt(payload),
        Command::TuneOther => MainCommand::tune_other(payload),
        Command::Booster => MainCommand::booster(payload)?,
        Command::ChargingState => MainCommand::charging_state(payload),
        Command::Remote => MainCommand::remote(payload),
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

pub(super) fn dispatch_app_data<T, N>(
    app_data: &mut FloatOutBoyAppData,
    shared: &FloatOutBoyShared,
    ctx: &mut AppDataDispatch<'_, T, N>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    bytes: &[u8],
) -> bool
where
    T: vescpkg_rs::MotorTelemetry,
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
            packet_response::realtime_data(shared, ctx.telemetry, reply, ctx.now)
        }
        Command::RealtimeData => packet_response::realtime_selected(
            shared,
            ctx.fw,
            ctx.telemetry,
            reply,
            payload,
            ctx.now,
        ),
        Command::GetAllData => packet_response::all_data(shared, ctx.telemetry, reply, payload),
        Command::AlertsList => handle_alerts_list_packet(shared, ctx.telemetry, reply, payload),
        Command::LcmPoll => handle_lcm_poll_packet(app_data, shared, ctx.telemetry, reply, payload),
        Command::LcmLightInfo => handle_lcm_light_info_packet(app_data, shared, reply),
        Command::LcmLightCtrl => {
            let sync = app_data.sync_lcm(shared);
            app_data
                .lcm
                .apply_light_control(sync.external_leds_enabled, payload);
            true
        }
        Command::LcmDeviceInfo => handle_lcm_device_info_packet(app_data, shared, reply),
        Command::LcmGetBattery => lcm::battery(shared, ctx.telemetry, reply),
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
