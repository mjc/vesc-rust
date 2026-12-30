//! Keel-owned persistent configuration image. This format is deliberately
//! independent of firmware and other packages' EEPROM layouts.

use super::settings::{
    ConfigParseError, KeelSettings, LoadedSettings, RawElectricalLimits, SettingsSource,
    VESC_TOOL_FLOAT_COUNT, VESC_TOOL_OFFSET_BRAKE_A, VESC_TOOL_OFFSET_CHARGE_A,
    VESC_TOOL_OFFSET_DISCHARGE_A, VESC_TOOL_OFFSET_DRIVE_A, VESC_TOOL_OFFSET_EQUILIBRIUM_MODE,
    VESC_TOOL_OFFSET_KT_NM_PER_A, VESC_TOOL_OFFSET_MASS_KG, VESC_TOOL_OFFSET_MAX_V,
    VESC_TOOL_OFFSET_MIN_V, VESC_TOOL_OFFSET_POLE_PAIRS,
    VESC_TOOL_OFFSET_POSTURE_GAIN_DEG_PER_GRADE, VESC_TOOL_OFFSET_RADIUS_M,
    VESC_TOOL_OFFSET_RESISTANCE_OHM, VESC_TOOL_OFFSET_WHEEL_INERTIA_KG_M2, VESC_TOOL_SIGNATURE,
};

pub(crate) const VESC_TOOL_CONFIG_LEN: usize = super::settings::VESC_TOOL_CONFIG_LEN;
const _: () = assert!(
    VESC_TOOL_FLOAT_COUNT == 12 && VESC_TOOL_CONFIG_LEN == 55,
    "update the Keel Tool codec when its fields or encoded length change"
);
use keel_core::ride::RawBoardParams;
use vescpkg_rs::{
    ConfigXml, CustomConfigHandler, EepromWordOffset, Firmware, FirmwareEffects, NoSlowIo,
};

const IMAGE_LEN: usize = 64;
const KEEL_EEPROM_START: EepromWordOffset = EepromWordOffset::from_index(112);

#[derive(Clone, Copy)]
pub(crate) struct VescToolConfigBytes(pub(crate) [u8; VESC_TOOL_CONFIG_LEN]);

impl VescToolConfigBytes {
    pub(crate) const fn as_bytes(&self) -> &[u8; VESC_TOOL_CONFIG_LEN] {
        &self.0
    }
}

impl Default for VescToolConfigBytes {
    fn default() -> Self {
        Self(VESC_TOOL_DEFAULT_CONFIG)
    }
}

pub(crate) const VESC_TOOL_DEFAULT_CONFIG: [u8; VESC_TOOL_CONFIG_LEN] =
    encode_vesc_tool_config(KeelSettings::DEFAULT);

pub(crate) const fn encode_vesc_tool_config(settings: KeelSettings) -> [u8; VESC_TOOL_CONFIG_LEN] {
    let board = settings.board();
    let mut bytes = [0; VESC_TOOL_CONFIG_LEN];
    write_u32_be(&mut bytes, 0, VESC_TOOL_SIGNATURE);
    write_byte(
        &mut bytes,
        VESC_TOOL_OFFSET_EQUILIBRIUM_MODE,
        board.mode().id(),
    );
    write_u16_be(&mut bytes, VESC_TOOL_OFFSET_POLE_PAIRS, board.pole_pairs());
    let values = config_floats(settings);
    let offsets = [
        VESC_TOOL_OFFSET_RADIUS_M,
        VESC_TOOL_OFFSET_KT_NM_PER_A,
        VESC_TOOL_OFFSET_MASS_KG,
        VESC_TOOL_OFFSET_WHEEL_INERTIA_KG_M2,
        VESC_TOOL_OFFSET_POSTURE_GAIN_DEG_PER_GRADE,
        VESC_TOOL_OFFSET_DRIVE_A,
        VESC_TOOL_OFFSET_BRAKE_A,
        VESC_TOOL_OFFSET_DISCHARGE_A,
        VESC_TOOL_OFFSET_CHARGE_A,
        VESC_TOOL_OFFSET_MIN_V,
        VESC_TOOL_OFFSET_MAX_V,
        VESC_TOOL_OFFSET_RESISTANCE_OHM,
    ];
    let mut remaining_values: &[f32] = &values;
    let mut remaining_offsets: &[usize] = &offsets;
    while let (Some((&value, value_tail)), Some((&offset, offset_tail))) = (
        remaining_values.split_first(),
        remaining_offsets.split_first(),
    ) {
        write_u32_be(
            &mut bytes,
            offset,
            vesc_protocol::buffer::float32_auto_bits(value),
        );
        remaining_values = value_tail;
        remaining_offsets = offset_tail;
    }
    bytes
}

pub(crate) fn decode_vesc_tool_config(
    bytes: &[u8; VESC_TOOL_CONFIG_LEN],
) -> Result<KeelSettings, ConfigParseError> {
    let sig_bytes: [u8; 4] = bytes
        .get(0..4)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    if u32::from_be_bytes(sig_bytes) != VESC_TOOL_SIGNATURE {
        return Err(ConfigParseError::InvalidSignature);
    }
    let mode_byte = *bytes
        .get(VESC_TOOL_OFFSET_EQUILIBRIUM_MODE)
        .ok_or(ConfigParseError::InvalidLength)?;
    let mode = KeelSettings::parse_equilibrium_mode(mode_byte)?;
    let pole_bytes: [u8; 2] = bytes
        .get(VESC_TOOL_OFFSET_POLE_PAIRS..VESC_TOOL_OFFSET_POLE_PAIRS + 2)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    let pole_pairs = u16::from_be_bytes(pole_bytes);
    let mut values = [0.0_f32; 12];
    for (value, offset) in values.iter_mut().zip([
        VESC_TOOL_OFFSET_RADIUS_M,
        VESC_TOOL_OFFSET_KT_NM_PER_A,
        VESC_TOOL_OFFSET_MASS_KG,
        VESC_TOOL_OFFSET_WHEEL_INERTIA_KG_M2,
        VESC_TOOL_OFFSET_POSTURE_GAIN_DEG_PER_GRADE,
        VESC_TOOL_OFFSET_DRIVE_A,
        VESC_TOOL_OFFSET_BRAKE_A,
        VESC_TOOL_OFFSET_DISCHARGE_A,
        VESC_TOOL_OFFSET_CHARGE_A,
        VESC_TOOL_OFFSET_MIN_V,
        VESC_TOOL_OFFSET_MAX_V,
        VESC_TOOL_OFFSET_RESISTANCE_OHM,
    ]) {
        let mut index = offset;
        *value = vesc_protocol::buffer::read_float32_auto(bytes, &mut index)
            .ok_or(ConfigParseError::TruncatedFloat)?;
    }
    let [
        radius_m,
        kt_nm_per_a,
        mass_kg,
        wheel_inertia_kg_m2,
        posture_gain_deg_per_grade,
        drive_a,
        brake_a,
        discharge_a,
        charge_a,
        min_v,
        max_v,
        resistance_ohm,
    ] = values;
    let board = RawBoardParams {
        radius_m,
        kt_nm_per_a,
        mass_kg,
        wheel_inertia_kg_m2,
        posture_gain_deg_per_grade,
        pole_pairs,
        mode,
    };
    KeelSettings::parse_stored(
        board,
        RawElectricalLimits {
            drive_a,
            brake_a,
            discharge_a,
            charge_a,
            min_v,
            max_v,
        },
        resistance_ohm,
    )
}

pub(crate) const fn encode_image(settings: KeelSettings) -> [u8; IMAGE_LEN] {
    let board = settings.board();
    let mut image = [0; IMAGE_LEN];
    write_byte(&mut image, 0, b'K');
    write_byte(&mut image, 1, b'L');
    write_byte(&mut image, 2, b'0');
    write_byte(&mut image, 3, b'2');
    write_byte(&mut image, 4, 1);
    write_byte(&mut image, 5, board.mode().id());
    write_u16_le(&mut image, 6, board.pole_pairs());
    let values = config_floats(settings);
    let mut offset = 8_usize;
    let mut remaining: &[f32] = &values;
    while let Some((&value, tail)) = remaining.split_first() {
        write_u32_le(&mut image, offset, value.to_bits());
        offset = offset.saturating_add(4);
        remaining = tail;
    }
    let crc = crc32_image_prefix(&image);
    write_u32_le(&mut image, 60, crc);
    image
}

pub(crate) fn decode_image(bytes: &[u8; IMAGE_LEN]) -> Result<KeelSettings, ConfigParseError> {
    if bytes.get(..4) != Some(b"KL02".as_slice()) {
        return Err(ConfigParseError::InvalidSignature);
    }
    if bytes.get(4) != Some(&1) {
        return Err(ConfigParseError::UnsupportedVersion);
    }
    if bytes.get(56..60) != Some([0; 4].as_slice()) {
        return Err(ConfigParseError::NonZeroReserved);
    }
    let prefix = bytes.get(..60).ok_or(ConfigParseError::InvalidLength)?;
    let stored_crc_bytes: [u8; 4] = bytes
        .get(60..64)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    if vesc_protocol::crc32_ieee(prefix) != u32::from_le_bytes(stored_crc_bytes) {
        return Err(ConfigParseError::ChecksumMismatch);
    }
    let mode_byte = *bytes.get(5).ok_or(ConfigParseError::InvalidLength)?;
    let mode = KeelSettings::parse_equilibrium_mode(mode_byte)?;
    let pole_bytes: [u8; 2] = bytes
        .get(6..8)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    let pole_pairs = u16::from_le_bytes(pole_bytes);
    let board = RawBoardParams {
        radius_m: read_f32(bytes, 8)?,
        kt_nm_per_a: read_f32(bytes, 12)?,
        mass_kg: read_f32(bytes, 16)?,
        wheel_inertia_kg_m2: read_f32(bytes, 20)?,
        posture_gain_deg_per_grade: read_f32(bytes, 24)?,
        pole_pairs,
        mode,
    };
    KeelSettings::parse_stored(
        board,
        RawElectricalLimits {
            drive_a: read_f32(bytes, 28)?,
            brake_a: read_f32(bytes, 32)?,
            discharge_a: read_f32(bytes, 36)?,
            charge_a: read_f32(bytes, 40)?,
            min_v: read_f32(bytes, 44)?,
            max_v: read_f32(bytes, 48)?,
        },
        read_f32(bytes, 52)?,
    )
}

fn read_f32(bytes: &[u8; IMAGE_LEN], offset: usize) -> Result<f32, ConfigParseError> {
    let end = offset
        .checked_add(4)
        .ok_or(ConfigParseError::TruncatedFloat)?;
    let raw: [u8; 4] = bytes
        .get(offset..end)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::TruncatedFloat)?;
    Ok(f32::from_le_bytes(raw))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn load_or_calibrate(fw: Firmware, effects: &FirmwareEffects) -> LoadedSettings {
    if let Ok(image) = fw
        .eeprom()
        .with_effects(effects)
        .read_image_at::<IMAGE_LEN>(KEEL_EEPROM_START)
        && let Ok(settings) = decode_image(&image)
    {
        return LoadedSettings {
            settings,
            source: SettingsSource::Persisted,
        };
    }
    LoadedSettings {
        settings: KeelSettings::calibrate_from_firmware(fw.settings()),
        source: SettingsSource::Calibrated,
    }
}

pub(crate) fn persist(fw: Firmware, effects: &FirmwareEffects, settings: KeelSettings) -> bool {
    let image = encode_image(settings);
    fw.eeprom()
        .with_effects(effects)
        .write_signature_committed_image_at(KEEL_EEPROM_START, &image)
        .is_ok()
}

/// VESC Tool settings bridge for the active Keel session.
/// Keel custom-config callback handler.
pub struct KeelCustomConfig;

impl CustomConfigHandler<super::KeelShared> for KeelCustomConfig {
    const LEN: usize = VESC_TOOL_CONFIG_LEN;
    type Error = ();

    fn default_config() -> &'static [u8] {
        &VESC_TOOL_DEFAULT_CONFIG
    }

    fn write_current_config(
        shared: &super::KeelShared,
        out: &mut [u8],
        _fw: &Firmware,
        _lock: &mut NoSlowIo,
    ) -> usize {
        let applied = shared
            .applied_pending_config_seq
            .load(core::sync::atomic::Ordering::Acquire);
        let pending_written = shared.pending_config.read_with(|pending| {
            if pending.seq != 0 && pending.seq != applied {
                out.get_mut(..VESC_TOOL_CONFIG_LEN)
                    .map_or(0, |destination| {
                        for (dst, &src) in destination.iter_mut().zip(&pending.vesc_tool_config) {
                            *dst = src;
                        }
                        VESC_TOOL_CONFIG_LEN
                    })
            } else {
                0
            }
        });
        if let Some(len) = pending_written
            && len != 0
        {
            return len;
        }
        shared
            .config_snapshot
            .read_with(|snapshot| {
                let bytes = snapshot.effective_vesc_tool_config();
                out.get_mut(..VESC_TOOL_CONFIG_LEN)
                    .map_or(0, |destination| {
                        for (dst, &src) in destination.iter_mut().zip(bytes) {
                            *dst = src;
                        }
                        VESC_TOOL_CONFIG_LEN
                    })
            })
            .unwrap_or(0)
    }

    fn set_config(
        shared: &super::KeelShared,
        bytes: &[u8],
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), Self::Error> {
        let config: &[u8; VESC_TOOL_CONFIG_LEN] = bytes.try_into().map_err(|_| ())?;
        let settings = decode_vesc_tool_config(config).map_err(|_| ())?;
        let result = shared.pending_config.with_shared_writer(|writer| {
            if shared.panel_access_busy.is_set() {
                return Err(());
            }
            let applied = shared
                .applied_pending_config_seq
                .load(core::sync::atomic::Ordering::Acquire);
            let current_pending = shared.pending_config.read();
            let base_revision = if let Some(pending) = current_pending.as_ref()
                && pending.seq != 0
                && pending.seq != applied
            {
                pending.revision
            } else {
                shared
                    .telemetry_snapshot
                    .read()
                    .map_or(0, |t| t.config_revision)
            };
            let last_seq = current_pending.map_or(0, |p| p.seq);
            let next_seq = {
                let incremented = last_seq.wrapping_add(1);
                if incremented == 0 { 1 } else { incremented }
            };
            writer.write_ref(&super::channels::PendingConfigSnapshot {
                seq: next_seq,
                revision: base_revision.wrapping_add(1),
                settings: super::channels::SettingsSnapshot::from_settings(settings),
                vesc_tool_config: *config,
            });
            Ok(())
        });
        if result.is_ok()
            && let Some(sem) = &shared.imu_signal
        {
            sem.signal();
        }
        result
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(include_bytes!(concat!(env!("OUT_DIR"), "/config_xml.dat")))
    }
}

const fn config_floats(settings: KeelSettings) -> [f32; 12] {
    let board = settings.board();
    [
        board.radius_m(),
        board.kt_nm_per_a(),
        board.mass_kg(),
        board.wheel_inertia_kg_m2(),
        board.posture_gain_deg_per_grade(),
        settings.drive_a(),
        settings.brake_a(),
        settings.discharge_a(),
        settings.charge_a(),
        settings.min_v(),
        settings.max_v(),
        settings.resistance_ohm(),
    ]
}

const fn write_bytes_at<const N: usize>(bytes: &mut [u8; N], index: usize, encoded: &[u8]) {
    let mut remaining: &mut [u8] = bytes;
    let mut offset = 0_usize;
    while offset < index {
        let Some((_, tail)) = remaining.split_first_mut() else {
            return;
        };
        remaining = tail;
        offset = offset.saturating_add(1);
    }
    let mut src = encoded;
    while let Some((&byte, tail)) = src.split_first() {
        let Some((slot, dst_tail)) = remaining.split_first_mut() else {
            return;
        };
        *slot = byte;
        remaining = dst_tail;
        src = tail;
    }
}

const fn write_byte<const N: usize>(bytes: &mut [u8; N], index: usize, value: u8) {
    write_bytes_at(bytes, index, &[value]);
}

const fn write_u16_be<const N: usize>(bytes: &mut [u8; N], index: usize, value: u16) {
    write_bytes_at(bytes, index, &value.to_be_bytes());
}

const fn write_u16_le<const N: usize>(bytes: &mut [u8; N], index: usize, value: u16) {
    write_bytes_at(bytes, index, &value.to_le_bytes());
}

const fn write_u32_be<const N: usize>(bytes: &mut [u8; N], index: usize, value: u32) {
    write_bytes_at(bytes, index, &value.to_be_bytes());
}

const fn write_u32_le<const N: usize>(bytes: &mut [u8; N], index: usize, value: u32) {
    write_bytes_at(bytes, index, &value.to_le_bytes());
}

const fn crc32_image_prefix(image: &[u8; IMAGE_LEN]) -> u32 {
    let Some((prefix, _)) = image.split_first_chunk::<60>() else {
        return 0;
    };
    vesc_protocol::crc32_ieee(prefix)
}

#[cfg(test)]
mod tests;
