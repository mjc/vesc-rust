use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F, FloatOutBoyFilterConfig as H, FloatOutBoyMotorControlConfig as M,
    FloatOutBoyStartupConfig as S,
};
use crate::package::callbacks::TuneCommand;
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::{CustomConfigRawField, SystemInstant};

#[derive(Clone, Copy)]
enum ScaleKind {
    Set,
    NzOffset,
    SkipZero,
}

#[derive(Clone, Copy)]
struct ScaledSpec {
    field: CustomConfigRawField<2>,
    idx: u8,
    shift: u8,
    mask: u8,
    scale: i16,
    offset: i16,
    kind: ScaleKind,
}

macro_rules! scaled_specs {
    ($($kind:ident($field:expr, $idx:expr, $shift:expr, $mask:expr, $scale:expr, $offset:expr)),* $(,)?) => {
        [$(ScaledSpec {
            field: $field.raw_field(),
            idx: $idx,
            shift: $shift,
            mask: $mask,
            scale: $scale,
            offset: $offset,
            kind: ScaleKind::$kind,
        }),*]
    };
}

macro_rules! full_res_rules {
    ($($kind:ident($field:expr, $min:expr, $max:expr)),* $(,)?) => {
        [$(FullResRule::$kind($field.raw_field(), $min, $max)),*]
    };
}

impl FloatOutBoyConfigEditor<'_> {
    fn set_scaled(&mut self, field: CustomConfigRawField<2>, byte: u8, scale: i16, offset: i16) {
        let raw = i16::from(byte).saturating_mul(scale).saturating_add(offset);
        let _ = self.set_raw_i16(field, raw);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_scaled(&mut self, payload: &[u8], specs: &[ScaledSpec]) {
        for &spec in specs {
            let Some(&byte) = payload.get(usize::from(spec.idx)) else {
                continue;
            };
            let value = (byte >> spec.shift) & spec.mask;
            let offset = match spec.kind {
                ScaleKind::Set => spec.offset,
                ScaleKind::NzOffset => {
                    if value == 0 {
                        0
                    } else {
                        spec.offset
                    }
                }
                ScaleKind::SkipZero => {
                    if value == 0 {
                        continue;
                    }
                    spec.offset
                }
            };
            self.set_scaled(spec.field, value, spec.scale, offset);
        }
    }

    fn set_booster(&mut self, angles: u8, current: u8, brake: bool) {
        let (angle, ramp, amps) = if brake {
            (
                B::BRAKE_BOOSTER_ANGLE_FIELD.raw_field(),
                B::BRAKE_BOOSTER_RAMP_FIELD.raw_field(),
                B::BRAKE_BOOSTER_CURRENT_FIELD.raw_field(),
            )
        } else {
            (
                B::BOOSTER_ANGLE_FIELD.raw_field(),
                B::BOOSTER_RAMP_FIELD.raw_field(),
                B::BOOSTER_CURRENT_FIELD.raw_field(),
            )
        };
        self.set_scaled(angle, angles & 0x0f, 100, 500);
        self.set_scaled(ramp, angles >> 4, 100, 200);
        let current = current & 0x0f;
        self.set_scaled(amps, current, 200, if current == 0 { 0 } else { 800 });
    }
}

const PRIMARY_RUNTIME_SPECS: [ScaledSpec; 15] = scaled_specs![
    // mode(field, idx, shift, mask, scale, offset)
    Set(B::KP_FIELD, 0, 0, 0x0f, 10, 150),
    Set(B::KP2_FIELD, 0, 4, 0x0f, 10, 0),
    NzOffset(B::KI_LIMIT_FIELD, 1, 4, 0x0f, 10, 190),
    Set(B::TURN_TILT_STRENGTH_FIELD, 3, 4, 0x0f, 100, 0),
    Set(B::TURN_TILT_ANGLE_LIMIT_FIELD, 4, 0, 0x03, 100, 200),
    Set(B::TURN_TILT_START_ERPM_FIELD, 4, 2, 0x03, 500, 1_000),
    Set(H::MAHONY_KP_FIELD, 4, 4, 0x0f, 1_000, 15_000),
    NzOffset(B::ATR_STRENGTH_UP_FIELD, 5, 0, 0x0f, 100, 500),
    NzOffset(B::ATR_STRENGTH_DOWN_FIELD, 5, 4, 0x0f, 100, 500),
    Set(B::ATR_ANGLE_LIMIT_FIELD, 7, 0, 0x0f, 100, 500),
    Set(B::ATR_TRANSITION_BOOST_FIELD, 8, 4, 0x0f, 200, 1_000),
    Set(B::ATR_AMPS_ACCEL_RATIO_FIELD, 9, 0, 0x0f, 100, 500),
    Set(B::ATR_AMPS_DECEL_RATIO_FIELD, 9, 4, 0x0f, 100, 500),
    Set(B::BRAKE_TILT_STRENGTH_FIELD, 10, 0, 0x0f, 100, 0),
    Set(B::BRAKE_TILT_LINGERING_FIELD, 10, 4, 0x0f, 1_000, 0),
];

const ATR_FILTER_LIMIT_SPECS: [ScaledSpec; 2] = scaled_specs![
    Set(B::ATR_FILTER_ON_SPEED_LIMIT_FIELD, 7, 4, 0x03, 100, 300),
    Set(B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD, 7, 6, 0x03, 100, 200),
];

const TORQUE_RUNTIME_SPECS: [ScaledSpec; 7] = scaled_specs![
    Set(B::ATR_THRESHOLD_UP_FIELD, 12, 0, 0x0f, 50, 0),
    Set(B::ATR_THRESHOLD_DOWN_FIELD, 12, 4, 0x0f, 50, 0),
    Set(B::TORQUE_TILT_STRENGTH_FIELD, 13, 0, 0x0f, 30, 0),
    Set(B::TORQUE_TILT_REGEN_STRENGTH_FIELD, 13, 4, 0x0f, 30, 0),
    Set(B::TORQUE_TILT_ANGLE_LIMIT_FIELD, 14, 0, 0x0f, 50, 0),
    Set(B::TORQUE_TILT_START_CURRENT_FIELD, 14, 4, 0x0f, 100, 1_500),
    Set(
        B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD,
        15,
        4,
        0x0f,
        100,
        300
    ),
];

const BRAKE_RUNTIME_SPECS: [ScaledSpec; 2] = scaled_specs![
    Set(B::KP_BRAKE_FIELD, 16, 0, 0x0f, 10, 10),
    Set(B::KP2_BRAKE_FIELD, 16, 4, 0x0f, 10, 0),
];

const EXTENDED_RUNTIME_SPECS: [ScaledSpec; 2] = scaled_specs![
    SkipZero(H::MAHONY_KP_ROLL_FIELD, 17, 0, 0x0f, 1_000, 10_000),
    SkipZero(B::TURN_TILT_START_ANGLE_FIELD, 17, 4, 0x0f, 100, 0),
];

const ATR_SPEED_OVERRIDE_SPECS: [ScaledSpec; 2] = scaled_specs![
    Set(B::ATR_FILTER_ON_SPEED_LIMIT_FIELD, 18, 0, 0x0f, 200, 0),
    Set(B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD, 18, 4, 0x0f, 200, 0),
];

const TILT_SPECS: [ScaledSpec; 3] = scaled_specs![
    Set(C::DUTY_PUSHBACK_ANGLE_FIELD, 3, 0, 0xff, 10, 0),
    Set(C::DUTY_PUSHBACK_SPEED_FIELD, 4, 0, 0xff, 10, 0),
    SkipZero(C::TILTBACK_RETURN_SPEED_FIELD, 1, 0, 0xff, 10, 0),
];

const OTHER_FLAG_FIELDS: [(CustomConfigRawField<1>, u8); 7] = [
    (C::BEEPER_ENABLED_FIELD.raw_field(), 0x02),
    (F::REVERSESTOP_FIELD.raw_field(), 0x04),
    (F::DUAL_SWITCH_FIELD.raw_field(), 0x08),
    (F::DARKRIDE_FIELD.raw_field(), 0x10),
    (S::DIRTY_LANDINGS_FIELD.raw_field(), 0x20),
    (S::SIMPLESTART_FIELD.raw_field(), 0x40),
    (S::PUSHSTART_FIELD.raw_field(), 0x80),
];

const OTHER_SPECS: [ScaledSpec; 4] = scaled_specs![
    Set(S::SPEED_FIELD, 1, 0, 0xff, 100, 0),
    Set(S::PITCH_TOLERANCE_FIELD, 2, 0, 0xff, 10, 0),
    Set(S::ROLL_TOLERANCE_FIELD, 3, 0, 0xff, 100, 0),
    Set(M::BRAKE_CURRENT_FIELD, 4, 0, 0xff, 50, 0),
];

const OTHER_TILTBACK_SPECS: [ScaledSpec; 4] = scaled_specs![
    Set(C::TILTBACK_CONSTANT_ERPM_FIELD, 8, 0, 0xff, 100, 0),
    Set(C::TILTBACK_VARIABLE_RATE_FIELD, 9, 0, 0xff, 10, 0),
    Set(C::TILTBACK_VARIABLE_ERPM_FIELD, 11, 0, 0xff, 100, 0),
    SkipZero(C::NOSE_ANGLING_SPEED_FIELD, 7, 0, 0xff, 10, 0),
];

const SMOOTHING_FIELDS: [CustomConfigRawField<2>; 7] = [
    B::ATR_FILTER_TIME_CONSTANT_FIELD.raw_field(),
    B::ATR_FILTER_ON_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::ATR_FILTER_OFF_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::TORQUE_TILT_FILTER_TIME_CONSTANT_FIELD.raw_field(),
    B::TORQUE_TILT_FILTER_ON_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::TORQUE_TILT_FILTER_OFF_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::TURN_TILT_FILTER_TIME_CONSTANT_FIELD.raw_field(),
];

const FULL_RES_RUNTIME_TUNE_OFFSET: usize = 26;
const FULL_RES_RUNTIME_TUNE_FIELD_COUNT: usize = 34;
const FULL_RES_RUNTIME_TUNE_LEN: usize =
    FULL_RES_RUNTIME_TUNE_OFFSET + FULL_RES_RUNTIME_TUNE_FIELD_COUNT * 2;

#[derive(Clone, Copy)]
enum FullResRule {
    I16(CustomConfigRawField<2>, i16, i16),
    U16(CustomConfigRawField<2>, u16, u16),
    U8(CustomConfigRawField<1>, u8, u8),
}

impl FullResRule {
    const fn i16(field: CustomConfigRawField<2>, min: i16, max: i16) -> Self {
        assert!(min <= max);
        Self::I16(field, min, max)
    }

    const fn u16(field: CustomConfigRawField<2>, min: u16, max: u16) -> Self {
        assert!(min <= max);
        Self::U16(field, min, max)
    }

    const fn u8(field: CustomConfigRawField<1>, min: u8, max: u8) -> Self {
        assert!(min <= max);
        Self::U8(field, min, max)
    }

    fn apply(self, config: &mut FloatOutBoyConfigEditor<'_>, raw: [u8; 2]) {
        // Bounds are checked in the constant table. Ord::clamp adds a panic path on ARM.
        match self {
            Self::I16(field, min, max) => {
                let _ = config.set_raw_i16(field, i16::from_be_bytes(raw).max(min).min(max));
            }
            Self::U16(field, min, max) => {
                let _ = config.set_raw_u16(field, u16::from_be_bytes(raw).max(min).min(max));
            }
            Self::U8(field, min, max) => {
                let byte = u16::from_be_bytes(raw)
                    .max(u16::from(min))
                    .min(u16::from(max))
                    .to_be_bytes()[1];
                let _ = config.set_raw_u8(field, byte);
            }
        }
    }
}

const FULL_RES_RUNTIME_RULES: [FullResRule; FULL_RES_RUNTIME_TUNE_FIELD_COUNT] = full_res_rules![
    i16(B::KP_FIELD, 0, 600),
    i16(B::KP2_FIELD, 0, 300),
    i16(B::KI_FIELD, 0, 30_000),
    i16(B::KI_LIMIT_FIELD, 0, 5_000),
    i16(H::MAHONY_KP_FIELD, 2_000, 30_000),
    i16(H::MAHONY_KP_ROLL_FIELD, 0, 30_000),
    i16(B::KP_BRAKE_FIELD, 20, 300),
    i16(B::KP2_BRAKE_FIELD, 0, 300),
    i16(B::TORQUE_TILT_STRENGTH_FIELD, 0, 1_000),
    i16(B::TORQUE_TILT_REGEN_STRENGTH_FIELD, 0, 1_000),
    i16(B::TORQUE_TILT_START_CURRENT_FIELD, 0, 10_000),
    i16(B::TORQUE_TILT_ANGLE_LIMIT_FIELD, 0, 3_000),
    i16(B::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD, 0, 10_000),
    i16(B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD, 0, 10_000),
    i16(B::TURN_TILT_STRENGTH_FIELD, -3_000, 3_000),
    i16(B::TURN_TILT_ANGLE_LIMIT_FIELD, 0, 3_000),
    u16(B::TURN_TILT_START_ERPM_FIELD, 100, 10_000),
    u16(B::TURN_TILT_ERPM_BOOST_RAW_FIELD, 0, 10_000),
    u16(B::TURN_TILT_START_ERPM_BOOST_END_FIELD, 100, 50_000),
    u8(B::TURN_TILT_YAW_AGGREGATE_FIELD, 50, 180),
    i16(B::TURN_TILT_START_ANGLE_FIELD, 0, 4_500),
    i16(B::ATR_STRENGTH_UP_FIELD, 0, 3_500),
    i16(B::ATR_STRENGTH_DOWN_FIELD, 0, 3_500),
    i16(B::ATR_THRESHOLD_UP_FIELD, 0, 500),
    i16(B::ATR_THRESHOLD_DOWN_FIELD, 0, 500),
    i16(B::ATR_SPEED_BOOST_FIELD, -10_000, 10_000),
    i16(B::ATR_ANGLE_LIMIT_FIELD, 0, 3_000),
    i16(B::ATR_FILTER_ON_SPEED_LIMIT_FIELD, 0, 10_000),
    i16(B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD, 0, 10_000),
    i16(B::ATR_TRANSITION_BOOST_FIELD, 1_000, 4_000),
    i16(B::ATR_AMPS_ACCEL_RATIO_FIELD, 500, 3_000),
    i16(B::ATR_AMPS_DECEL_RATIO_FIELD, 400, 3_000),
    i16(B::BRAKE_TILT_STRENGTH_FIELD, 0, 2_000),
    i16(B::BRAKE_TILT_LINGERING_FIELD, 1_000, 5_000),
];

#[cfg_attr(target_arch = "arm", inline(never))]
fn edit_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    if let Some(head) = payload.first_chunk::<12>() {
        config.apply_scaled(head, &PRIMARY_RUNTIME_SPECS);
        config.set_booster(head[2], head[3], false);
        let ki = head[1] & 0x0f;
        config.set_scaled(
            B::KI_FIELD.raw_field(),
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
        config.set_scaled(B::ATR_SPEED_BOOST_FIELD.raw_field(), boost >> 4, scale, 0);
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
        config.set_scaled(
            B::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
            on_off & 0x0f,
            mul,
            add,
        );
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
            for (&raw, field) in smoothing.iter().zip(SMOOTHING_FIELDS) {
                config.set_scaled(field, raw.max(1), 10, 0);
            }
        }
    }
    edit_full_res_runtime_tune(config, payload);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn edit_full_res_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some(full_res) = payload.get(FULL_RES_RUNTIME_TUNE_OFFSET..FULL_RES_RUNTIME_TUNE_LEN)
    else {
        return;
    };
    for (rule, &raw) in FULL_RES_RUNTIME_RULES
        .into_iter()
        .zip(full_res.as_chunks::<2>().0)
    {
        rule.apply(config, raw);
    }
}

fn edit_tilt_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let Some((&core, optional)) = payload.split_first_chunk::<5>() else {
        return false;
    };
    let _ = config.set_raw_u8(
        C::DUTY_BEEP_ENABLED_FIELD.raw_field(),
        u8::from(core[0] & 0x01 != 0),
    );
    config.set_scaled(
        C::DUTY_PUSHBACK_THRESHOLD_FIELD.raw_field(),
        core[2].min(100),
        10,
        0,
    );
    config.apply_scaled(&core, &TILT_SPECS);
    if let Some(&speed_pushback) = optional.first() {
        let _ = config.set_raw_u8(
            C::SPEED_PUSHBACK_THRESHOLD_FIELD.raw_field(),
            speed_pushback,
        );
    }
    true
}

fn edit_other_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let Some((&core, optional_input)) = payload.split_first_chunk::<12>() else {
        return false;
    };
    for (field, mask) in OTHER_FLAG_FIELDS {
        let _ = config.set_raw_u8(field, u8::from(core[0] & mask != 0));
    }
    config.apply_scaled(&core, &OTHER_SPECS);
    let _ = config.set_raw_u8(S::CLICK_CURRENT_FIELD.raw_field(), core[5]);

    if (80..=120).contains(&core[6]) {
        let _ = config.set_raw_i16(
            C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(),
            i16::from(core[6]).saturating_sub(100).saturating_mul(500),
        );
        config.apply_scaled(&core, &OTHER_TILTBACK_SPECS);
        let maximum = core[10].min(200);
        let (max_value, max_mul) = if maximum > 100 {
            (maximum.saturating_sub(100), -10)
        } else {
            (maximum, 10)
        };
        config.set_scaled(
            C::TILTBACK_VARIABLE_MAX_FIELD.raw_field(),
            max_value,
            max_mul,
            0,
        );
    }

    edit_input_tune(config, optional_input);
    true
}

fn edit_input_tune(config: &mut FloatOutBoyConfigEditor<'_>, optional_input: &[u8]) {
    if let [input, _input_speed, ..] = optional_input {
        let remote_type = *input & 0x03;
        if remote_type <= 2 {
            let _ = config.set_raw_u8(C::INPUT_TILT_REMOTE_TYPE_FIELD.raw_field(), remote_type);
            if remote_type != 0 {
                config.set_scaled(
                    C::INPUT_TILT_ANGLE_LIMIT_FIELD.raw_field(),
                    *input >> 2,
                    100,
                    0,
                );
            }
        }
    }
    if let Some(flags) = optional_input.get(2).copied() {
        let _ = config.set_raw_u8(
            F::MOVING_FAULT_DISABLED_FIELD.raw_field(),
            u8::from(flags & 0x01 != 0),
        );
        let _ = config.set_raw_u8(
            C::FOOT_BEEP_ENABLED_FIELD.raw_field(),
            u8::from(flags & 0x02 != 0),
        );
        let pbmode = (flags >> 2) & 0x03;
        if pbmode <= 2 {
            let _ = config.set_raw_u8(M::PARKING_BRAKE_MODE_FIELD.raw_field(), pbmode);
        }
    }
}

fn edit_booster_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let &[angles, current, brake_angles, brake_current] = payload else {
        return false;
    };
    config.set_booster(angles, current, false);
    config.set_booster(brake_angles, brake_current, true);
    true
}

fn runtime_tune_zeroes_kp(payload: &[u8]) -> bool {
    if let Some(full_res) = payload.get(FULL_RES_RUNTIME_TUNE_OFFSET..FULL_RES_RUNTIME_TUNE_LEN)
        && let Some(&[kp, kp2]) = full_res.as_chunks::<2>().0.first_chunk::<2>()
    {
        return i16::from_be_bytes(kp) <= 0 || i16::from_be_bytes(kp2) <= 0;
    }
    payload
        .first_chunk::<12>()
        .is_some_and(|chunk| chunk[0] >> 4 == 0)
}

impl FloatOutBoyPackageState {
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
        let brake_tune = match command {
            TuneCommand::Defaults => {
                if running {
                    return false;
                }
                self.config.reset_tune_defaults_in_place();
                true
            }
            TuneCommand::Runtime => {
                if running && runtime_tune_zeroes_kp(payload) {
                    return false;
                }
                let mut image = C::defaults();
                self.config.encode_to_image(&mut image);
                edit_runtime_tune(&mut image.editor(), payload);
                self.config.decode_from_bytes(image.as_bytes());
                payload.get(16).is_some()
            }
            TuneCommand::Tilt => {
                let mut image = C::defaults();
                self.config.encode_to_image(&mut image);
                if !edit_tilt_tune(&mut image.editor(), payload) {
                    return false;
                }
                self.config.decode_from_bytes(image.as_bytes());
                self.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
                self.active_config_dirty = true;
                return true;
            }
            TuneCommand::Other => {
                let mut image = C::defaults();
                self.config.encode_to_image(&mut image);
                if !edit_other_tune(&mut image.editor(), payload) {
                    return false;
                }
                self.config.decode_from_bytes(image.as_bytes());
                self.beeper.set_enabled(self.config.beeper_enabled());
                self.refresh_idle_epoch(now);
                self.active_config_dirty = true;
                return true;
            }
            TuneCommand::Booster => {
                let mut image = C::defaults();
                self.config.encode_to_image(&mut image);
                if !edit_booster_tune(&mut image.editor(), payload) {
                    return false;
                }
                self.config.decode_from_bytes(image.as_bytes());
                self.refresh_runtime_balance_loop_config();
                self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
                self.active_config_dirty = true;
                return true;
            }
        };
        if command == TuneCommand::Runtime && brake_tune {
            self.alert_beeper(FloatOutBoyBeeperAlert::Long(1));
        }
        // Runtime packets can change modifier filter speeds and time constants.
        self.reconfigure_active_config();
        if command == TuneCommand::Defaults {
            self.beeper.set_enabled(self.config.beeper_enabled());
        }
        self.refresh_idle_epoch(now);
        true
    }
}

#[cfg(test)]
mod tests;
