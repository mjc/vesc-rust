use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{ConfigWireSlot, FloatOutBoyConfig, config_wire_slot};
use crate::package::callbacks::TuneCommand;
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::SystemInstant;

macro_rules! wire_slot {
    ($offset:literal) => {{
        const SLOT: ConfigWireSlot = config_wire_slot($offset);
        SLOT
    }};
}

#[derive(Clone, Copy)]
enum ScaleKind {
    Set,
    NzOffset,
    SkipZero,
}

#[derive(Clone, Copy)]
struct ScaledSpec {
    slot: ConfigWireSlot,
    idx: u8,
    shift: u8,
    mask: u8,
    scale: i16,
    add: i16,
    kind: ScaleKind,
}

macro_rules! scaled_specs {
    ($($kind:ident($field:expr, $idx:expr, $shift:expr, $mask:expr, $scale:expr, $offset:expr)),* $(,)?) => {
        [$(ScaledSpec {
            slot: {
                let slot = config_wire_slot($field);
                assert!(!slot.is_byte_wide());
                assert!(!slot.is_u16() || ($scale >= 0 && $offset >= 0));
                slot
            },
            idx: $idx,
            shift: $shift,
            mask: $mask,
            scale: $scale,
            add: $offset,
            kind: ScaleKind::$kind,
        }),*]
    };
}

macro_rules! full_res_rules {
    ($($kind:ident($field:expr, $min:expr, $max:expr)),* $(,)?) => {
        [$(FullResRule::$kind(config_wire_slot($field), $min, $max)),*]
    };
}

impl FloatOutBoyConfig {
    fn set_scaled(&mut self, target: ConfigWireSlot, byte: u8, scale: i16, add: i16) {
        let raw = i16::from(byte).saturating_mul(scale).saturating_add(add);
        self.set_slot_raw(target, raw.cast_unsigned());
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_scaled(&mut self, payload: &[u8], specs: &[ScaledSpec]) {
        for &spec in specs {
            let Some(&byte) = payload.get(usize::from(spec.idx)) else {
                continue;
            };
            let value = (byte >> spec.shift) & spec.mask;
            let add = match spec.kind {
                ScaleKind::Set => spec.add,
                ScaleKind::NzOffset => {
                    if value == 0 {
                        0
                    } else {
                        spec.add
                    }
                }
                ScaleKind::SkipZero => {
                    if value == 0 {
                        continue;
                    }
                    spec.add
                }
            };
            self.set_scaled(spec.slot, value, spec.scale, add);
        }
    }

    fn set_booster(&mut self, angles: u8, current: u8, brake: bool) {
        let (angle, ramp, amps) = if brake {
            (wire_slot!(129), wire_slot!(131), wire_slot!(133))
        } else {
            (wire_slot!(123), wire_slot!(125), wire_slot!(127))
        };
        self.set_scaled(angle, angles & 0x0f, 100, 500);
        self.set_scaled(ramp, angles >> 4, 100, 200);
        let current = current & 0x0f;
        self.set_scaled(amps, current, 200, if current == 0 { 0 } else { 800 });
    }
}

const PRIMARY_RUNTIME_SPECS: [ScaledSpec; 15] = scaled_specs![
    // mode(field, idx, shift, mask, scale, offset)
    Set(4, 0, 0, 0x0f, 10, 150),
    Set(6, 0, 4, 0x0f, 10, 0),
    NzOffset(121, 1, 4, 0x0f, 10, 190),
    Set(143, 3, 4, 0x0f, 100, 0),
    Set(145, 4, 0, 0x03, 100, 200),
    Set(149, 4, 2, 0x03, 500, 1_000),
    Set(10, 4, 4, 0x0f, 1_000, 15_000),
    NzOffset(156, 5, 0, 0x0f, 100, 500),
    NzOffset(158, 5, 4, 0x0f, 100, 500),
    Set(166, 7, 0, 0x0f, 100, 500),
    Set(168, 8, 4, 0x0f, 200, 1_000),
    Set(172, 9, 0, 0x0f, 100, 500),
    Set(174, 9, 4, 0x0f, 100, 500),
    Set(176, 10, 0, 0x0f, 100, 0),
    Set(178, 10, 4, 0x0f, 1_000, 0),
];

const ATR_FILTER_LIMIT_SPECS: [ScaledSpec; 2] =
    scaled_specs![Set(24, 7, 4, 0x03, 100, 300), Set(26, 7, 6, 0x03, 100, 200),];

const TORQUE_RUNTIME_SPECS: [ScaledSpec; 7] = scaled_specs![
    Set(160, 12, 0, 0x0f, 50, 0),
    Set(162, 12, 4, 0x0f, 50, 0),
    Set(139, 13, 0, 0x0f, 30, 0),
    Set(141, 13, 4, 0x0f, 30, 0),
    Set(137, 14, 0, 0x0f, 50, 0),
    Set(135, 14, 4, 0x0f, 100, 1_500),
    Set(36, 15, 4, 0x0f, 100, 300),
];

const BRAKE_RUNTIME_SPECS: [ScaledSpec; 2] =
    scaled_specs![Set(14, 16, 0, 0x0f, 10, 10), Set(16, 16, 4, 0x0f, 10, 0),];

const EXTENDED_RUNTIME_SPECS: [ScaledSpec; 2] = scaled_specs![
    SkipZero(12, 17, 0, 0x0f, 1_000, 10_000),
    SkipZero(147, 17, 4, 0x0f, 100, 0),
];

const ATR_SPEED_OVERRIDE_SPECS: [ScaledSpec; 2] =
    scaled_specs![Set(24, 18, 0, 0x0f, 200, 0), Set(26, 18, 4, 0x0f, 200, 0),];

const TILT_SPECS: [ScaledSpec; 3] = scaled_specs![
    Set(64, 3, 0, 0xff, 10, 0),
    Set(66, 4, 0, 0xff, 10, 0),
    SkipZero(84, 1, 0, 0xff, 10, 0),
];

const OTHER_FLAG_FIELDS: [(ConfigWireSlot, u8); 7] = [
    (wire_slot!(248), 0x02),
    (wire_slot!(63), 0x04),
    (wire_slot!(59), 0x08),
    (wire_slot!(62), 0x10),
    (wire_slot!(117), 0x20),
    (wire_slot!(115), 0x40),
    (wire_slot!(116), 0x80),
];

const OTHER_SPECS: [ScaledSpec; 4] = scaled_specs![
    Set(112, 1, 0, 0xff, 100, 0),
    Set(108, 2, 0, 0xff, 10, 0),
    Set(110, 3, 0, 0xff, 100, 0),
    Set(119, 4, 0, 0xff, 50, 0),
];

const OTHER_TILTBACK_SPECS: [ScaledSpec; 4] = scaled_specs![
    Set(89, 8, 0, 0xff, 100, 0),
    Set(91, 9, 0, 0xff, 10, 0),
    Set(95, 11, 0, 0xff, 100, 0),
    SkipZero(97, 7, 0, 0xff, 10, 0),
];

const SMOOTHING_FIELDS: [ConfigWireSlot; 7] = [
    wire_slot!(18),
    wire_slot!(20),
    wire_slot!(22),
    wire_slot!(28),
    wire_slot!(30),
    wire_slot!(32),
    wire_slot!(38),
];

const FULL_RES_RUNTIME_TUNE_OFFSET: usize = 26;
const FULL_RES_RUNTIME_TUNE_FIELD_COUNT: usize = 34;
const FULL_RES_RUNTIME_TUNE_LEN: usize =
    FULL_RES_RUNTIME_TUNE_OFFSET + FULL_RES_RUNTIME_TUNE_FIELD_COUNT * 2;

#[derive(Clone, Copy)]
enum FullResRule {
    I16(ConfigWireSlot, i16, i16),
    U16(ConfigWireSlot, u16, u16),
    U8(ConfigWireSlot, u8, u8),
}

impl FullResRule {
    const fn i16(slot: ConfigWireSlot, min: i16, max: i16) -> Self {
        assert!(min <= max && !slot.is_u16() && !slot.is_byte_wide());
        Self::I16(slot, min, max)
    }

    const fn u16(slot: ConfigWireSlot, min: u16, max: u16) -> Self {
        assert!(min <= max && slot.is_u16());
        Self::U16(slot, min, max)
    }

    const fn u8(slot: ConfigWireSlot, min: u8, max: u8) -> Self {
        assert!(min <= max && slot.is_byte_wide());
        Self::U8(slot, min, max)
    }

    fn apply(self, config: &mut FloatOutBoyConfig, raw: [u8; 2]) {
        // Bounds are checked in the constant table. Ord::clamp adds a panic path on ARM.
        match self {
            Self::I16(field, min, max) => {
                config.set_slot_i16(field, i16::from_be_bytes(raw).max(min).min(max));
            }
            Self::U16(field, min, max) => {
                config.set_slot_u16(field, u16::from_be_bytes(raw).max(min).min(max));
            }
            Self::U8(field, min, max) => {
                let byte = u16::from_be_bytes(raw)
                    .max(u16::from(min))
                    .min(u16::from(max))
                    .to_be_bytes()[1];
                config.set_slot_u8(field, byte);
            }
        }
    }
}

const FULL_RES_RUNTIME_RULES: [FullResRule; FULL_RES_RUNTIME_TUNE_FIELD_COUNT] = full_res_rules![
    i16(4, 0, 600),
    i16(6, 0, 300),
    i16(8, 0, 30_000),
    i16(121, 0, 5_000),
    i16(10, 2_000, 30_000),
    i16(12, 0, 30_000),
    i16(14, 20, 300),
    i16(16, 0, 300),
    i16(139, 0, 1_000),
    i16(141, 0, 1_000),
    i16(135, 0, 10_000),
    i16(137, 0, 3_000),
    i16(34, 0, 10_000),
    i16(36, 0, 10_000),
    i16(143, -3_000, 3_000),
    i16(145, 0, 3_000),
    u16(149, 100, 10_000),
    u16(151, 0, 10_000),
    u16(153, 100, 50_000),
    u8(155, 50, 180),
    i16(147, 0, 4_500),
    i16(156, 0, 3_500),
    i16(158, 0, 3_500),
    i16(160, 0, 500),
    i16(162, 0, 500),
    i16(164, -10_000, 10_000),
    i16(166, 0, 3_000),
    i16(24, 0, 10_000),
    i16(26, 0, 10_000),
    i16(168, 1_000, 4_000),
    i16(172, 500, 3_000),
    i16(174, 400, 3_000),
    i16(176, 0, 2_000),
    i16(178, 1_000, 5_000),
];

fn edit_runtime_tune(config: &mut FloatOutBoyConfig, payload: &[u8], full_res: Option<&[u8]>) {
    if let Some(head) = payload.first_chunk::<12>() {
        config.apply_scaled(head, &PRIMARY_RUNTIME_SPECS);
        config.set_booster(head[2], head[3], false);
        let ki = head[1] & 0x0f;
        config.set_scaled(
            wire_slot!(8),
            ki.saturating_sub(1),
            1_000,
            if ki == 1 { 500 } else { 0 },
        );
        let boost = head[6];
        // Low nibble == 0 selects a positive boost scale.
        let scale = if boost.trailing_zeros() >= 4 {
            500
        } else {
            -500
        };
        config.set_scaled(wire_slot!(164), boost >> 4, scale, 0);
        if head[7] >> 4 != 0 {
            config.apply_scaled(head, &ATR_FILTER_LIMIT_SPECS);
        }
    }
    if let Some(on_off) = payload.get(15).copied() {
        config.apply_scaled(payload, &TORQUE_RUNTIME_SPECS);
        let (mul, add) = if payload.len() >= 19 {
            (100, 300)
        } else {
            (50, 0)
        };
        config.set_scaled(wire_slot!(34), on_off & 0x0f, mul, add);
    }
    if payload.get(16).is_some() {
        config.apply_scaled(payload, &BRAKE_RUNTIME_SPECS);
    }
    if let Some(&[_, atr_speeds]) = payload.get(17..19) {
        config.apply_scaled(payload, &EXTENDED_RUNTIME_SPECS);
        if atr_speeds & 0x0f > 0 && atr_speeds >> 4 > 0 {
            config.apply_scaled(payload, &ATR_SPEED_OVERRIDE_SPECS);
        }
        if let Some(smoothing) = payload.get(19..26) {
            for (&raw, &field) in smoothing.iter().zip(&SMOOTHING_FIELDS) {
                config.set_scaled(field, raw.max(1), 10, 0);
            }
        }
    }
    if let Some(full_res) = full_res {
        edit_full_res_runtime_tune_bytes(config, full_res);
    }
}

#[cfg(test)]
fn edit_full_res_runtime_tune(config: &mut FloatOutBoyConfig, payload: &[u8]) {
    let Some(full_res) = payload.get(FULL_RES_RUNTIME_TUNE_OFFSET..FULL_RES_RUNTIME_TUNE_LEN)
    else {
        return;
    };
    edit_full_res_runtime_tune_bytes(config, full_res);
}

fn edit_full_res_runtime_tune_bytes(config: &mut FloatOutBoyConfig, full_res: &[u8]) {
    for (&rule, &raw) in FULL_RES_RUNTIME_RULES
        .iter()
        .zip(full_res.as_chunks::<2>().0)
    {
        rule.apply(config, raw);
    }
}

fn edit_tilt_tune(config: &mut FloatOutBoyConfig, payload: &[u8]) -> bool {
    let Some((&core, optional)) = payload.split_first_chunk::<5>() else {
        return false;
    };
    config.set_slot_u8(wire_slot!(70), u8::from(core[0] & 0x01 != 0));
    config.set_scaled(wire_slot!(68), core[2].min(100), 10, 0);
    config.apply_scaled(&core, &TILT_SPECS);
    if let Some(&speed_pushback) = optional.first() {
        config.set_slot_u8(wire_slot!(83), speed_pushback);
    }
    true
}

fn edit_other_tune(config: &mut FloatOutBoyConfig, payload: &[u8]) -> bool {
    let Some((&core, optional_input)) = payload.split_first_chunk::<12>() else {
        return false;
    };
    for &(field, mask) in &OTHER_FLAG_FIELDS {
        config.set_slot_u8(field, u8::from(core[0] & mask != 0));
    }
    config.apply_scaled(&core, &OTHER_SPECS);
    config.set_slot_u8(wire_slot!(114), core[5]);

    if (80..=120).contains(&core[6]) {
        config.set_slot_i16(
            wire_slot!(87),
            i16::from(core[6]).saturating_sub(100).saturating_mul(500),
        );
        config.apply_scaled(&core, &OTHER_TILTBACK_SPECS);
        let maximum = core[10].min(200);
        let (max_value, max_mul) = if maximum > 100 {
            (maximum.saturating_sub(100), -10)
        } else {
            (maximum, 10)
        };
        config.set_scaled(wire_slot!(93), max_value, max_mul, 0);
    }

    edit_input_tune(config, optional_input);
    true
}

fn edit_input_tune(config: &mut FloatOutBoyConfig, optional_input: &[u8]) {
    if let [input, _input_speed, ..] = optional_input {
        let remote_type = *input & 0x03;
        if remote_type <= 2 {
            config.set_slot_u8(wire_slot!(99), remote_type);
            if remote_type != 0 {
                config.set_scaled(wire_slot!(100), *input >> 2, 100, 0);
            }
        }
    }
    if let Some(flags) = optional_input.get(2).copied() {
        config.set_slot_u8(wire_slot!(60), u8::from(flags & 0x01 != 0));
        config.set_slot_u8(wire_slot!(48), u8::from(flags & 0x02 != 0));
        let pbmode = (flags >> 2) & 0x03;
        if pbmode <= 2 {
            config.set_slot_u8(wire_slot!(118), pbmode);
        }
    }
}

fn edit_booster_tune(
    config: &mut FloatOutBoyConfig,
    [angles, current, brake_angles, brake_current]: [u8; 4],
) {
    config.set_booster(angles, current, false);
    config.set_booster(brake_angles, brake_current, true);
}

#[derive(Clone, Copy)]
struct RuntimeTune<'a> {
    payload: &'a [u8],
    full_res: Option<&'a [u8]>,
}

impl<'a> RuntimeTune<'a> {
    fn new(payload: &'a [u8]) -> Self {
        let full_res = payload.get(FULL_RES_RUNTIME_TUNE_OFFSET..FULL_RES_RUNTIME_TUNE_LEN);
        Self { payload, full_res }
    }

    fn zeroes_kp(self) -> bool {
        if let Some(full_res) = self.full_res
            && let Some(&[kp, kp2]) = full_res.as_chunks::<2>().0.first_chunk::<2>()
        {
            return i16::from_be_bytes(kp) <= 0 || i16::from_be_bytes(kp2) <= 0;
        }
        self.payload
            .first_chunk::<12>()
            .is_some_and(|chunk| chunk[0] >> 4 == 0)
    }

    fn apply(self, config: &mut FloatOutBoyConfig) {
        edit_runtime_tune(config, self.payload, self.full_res);
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn apply_booster_tune(&mut self, payload: [u8; 4]) {
        if self.all_data_payloads.ride_state().mode() != FloatOutBoyMode::Normal {
            return;
        }
        edit_booster_tune(&mut self.config, payload);
        self.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
        self.beeper.alert(FloatOutBoyBeeperAlert::Short(1));
        self.active_config_dirty = true;
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_tune_config(
        &mut self,
        command: TuneCommand,
        payload: &[u8],
        now: SystemInstant,
    ) -> bool {
        if self.all_data_payloads.ride_state().mode() != FloatOutBoyMode::Normal {
            return false;
        }
        let running = self.is_running();
        match command {
            TuneCommand::Tilt => {
                if !edit_tilt_tune(&mut self.config, payload) {
                    return false;
                }
                self.beeper.alert(FloatOutBoyBeeperAlert::Short(3));
                self.active_config_dirty = true;
                return true;
            }
            TuneCommand::Other => {
                if !edit_other_tune(&mut self.config, payload) {
                    return false;
                }
                self.beeper.set_enabled(self.config.beeper_enabled());
                self.idle_ticks = now;
                self.active_config_dirty = true;
                return true;
            }
            TuneCommand::Defaults => {
                if running {
                    return false;
                }
                self.config.reset_tune_defaults_in_place();
            }
            TuneCommand::Runtime => {
                let runtime_tune = RuntimeTune::new(payload);
                if running && runtime_tune.zeroes_kp() {
                    return false;
                }
                runtime_tune.apply(&mut self.config);
                if payload.get(16).is_some() {
                    self.beeper.alert(FloatOutBoyBeeperAlert::Long(1));
                }
            }
        }
        // Runtime packets can change modifier filter speeds and time constants.
        self.reconfigure_active_config();
        if command == TuneCommand::Defaults {
            self.beeper.set_enabled(self.config.beeper_enabled());
        }
        self.idle_ticks = now;
        true
    }
}

#[cfg(test)]
mod tests;
