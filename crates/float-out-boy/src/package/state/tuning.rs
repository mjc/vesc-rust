use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F, FloatOutBoyFilterConfig as H, FloatOutBoyMotorControlConfig as M,
    FloatOutBoyStartupConfig as S,
};
use crate::package::callbacks::TuneCommand;
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::{CustomConfigRawField, SystemInstant};

impl FloatOutBoyConfigEditor<'_> {
    fn set_scaled(&mut self, field: CustomConfigRawField<2>, byte: u8, scale: i16, offset: i16) {
        let raw = i16::from(byte).saturating_mul(scale).saturating_add(offset);
        let _ = self.set_raw_i16(field, raw);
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
    I16 {
        field: CustomConfigRawField<2>,
        min: i16,
        max: i16,
    },
    U16 {
        field: CustomConfigRawField<2>,
        min: u16,
        max: u16,
    },
    U8FromU16 {
        field: CustomConfigRawField<1>,
        min: u8,
        max: u8,
    },
}

impl FullResRule {
    const fn i16(field: CustomConfigRawField<2>, min: i16, max: i16) -> Self {
        assert!(min <= max);
        Self::I16 { field, min, max }
    }

    const fn u16(field: CustomConfigRawField<2>, min: u16, max: u16) -> Self {
        assert!(min <= max);
        Self::U16 { field, min, max }
    }

    const fn u8_from_u16(field: CustomConfigRawField<1>, min: u8, max: u8) -> Self {
        assert!(min <= max);
        Self::U8FromU16 { field, min, max }
    }

    fn apply(self, config: &mut FloatOutBoyConfigEditor<'_>, raw: [u8; 2]) {
        // Bounds are checked in the constant table. Ord::clamp adds a panic path on ARM.
        match self {
            Self::I16 { field, min, max } => {
                let _ = config.set_raw_i16(field, i16::from_be_bytes(raw).max(min).min(max));
            }
            Self::U16 { field, min, max } => {
                let _ = config.set_raw_u16(field, u16::from_be_bytes(raw).max(min).min(max));
            }
            Self::U8FromU16 { field, min, max } => {
                let byte = u16::from_be_bytes(raw)
                    .max(u16::from(min))
                    .min(u16::from(max))
                    .to_be_bytes()[1];
                let _ = config.set_raw_u8(field, byte);
            }
        }
    }
}

const FULL_RES_RUNTIME_RULES: [FullResRule; FULL_RES_RUNTIME_TUNE_FIELD_COUNT] = [
    FullResRule::i16(B::KP_FIELD.raw_field(), 0, 600),
    FullResRule::i16(B::KP2_FIELD.raw_field(), 0, 300),
    FullResRule::i16(B::KI_FIELD.raw_field(), 0, 30_000),
    FullResRule::i16(B::KI_LIMIT_FIELD.raw_field(), 0, 5_000),
    FullResRule::i16(H::MAHONY_KP_FIELD.raw_field(), 2_000, 30_000),
    FullResRule::i16(H::MAHONY_KP_ROLL_FIELD.raw_field(), 0, 30_000),
    FullResRule::i16(B::KP_BRAKE_FIELD.raw_field(), 20, 300),
    FullResRule::i16(B::KP2_BRAKE_FIELD.raw_field(), 0, 300),
    FullResRule::i16(B::TORQUE_TILT_STRENGTH_FIELD.raw_field(), 0, 1_000),
    FullResRule::i16(B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(), 0, 1_000),
    FullResRule::i16(B::TORQUE_TILT_START_CURRENT_FIELD.raw_field(), 0, 10_000),
    FullResRule::i16(B::TORQUE_TILT_ANGLE_LIMIT_FIELD.raw_field(), 0, 3_000),
    FullResRule::i16(
        B::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
        0,
        10_000,
    ),
    FullResRule::i16(
        B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        0,
        10_000,
    ),
    FullResRule::i16(B::TURN_TILT_STRENGTH_FIELD.raw_field(), -3_000, 3_000),
    FullResRule::i16(B::TURN_TILT_ANGLE_LIMIT_FIELD.raw_field(), 0, 3_000),
    FullResRule::u16(B::TURN_TILT_START_ERPM_FIELD.raw_field(), 100, 10_000),
    FullResRule::u16(B::TURN_TILT_ERPM_BOOST_RAW_FIELD.raw_field(), 0, 10_000),
    FullResRule::u16(
        B::TURN_TILT_START_ERPM_BOOST_END_FIELD.raw_field(),
        100,
        50_000,
    ),
    FullResRule::u8_from_u16(B::TURN_TILT_YAW_AGGREGATE_FIELD.raw_field(), 50, 180),
    FullResRule::i16(B::TURN_TILT_START_ANGLE_FIELD.raw_field(), 0, 4_500),
    FullResRule::i16(B::ATR_STRENGTH_UP_FIELD.raw_field(), 0, 3_500),
    FullResRule::i16(B::ATR_STRENGTH_DOWN_FIELD.raw_field(), 0, 3_500),
    FullResRule::i16(B::ATR_THRESHOLD_UP_FIELD.raw_field(), 0, 500),
    FullResRule::i16(B::ATR_THRESHOLD_DOWN_FIELD.raw_field(), 0, 500),
    FullResRule::i16(B::ATR_SPEED_BOOST_FIELD.raw_field(), -10_000, 10_000),
    FullResRule::i16(B::ATR_ANGLE_LIMIT_FIELD.raw_field(), 0, 3_000),
    FullResRule::i16(B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(), 0, 10_000),
    FullResRule::i16(B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(), 0, 10_000),
    FullResRule::i16(B::ATR_TRANSITION_BOOST_FIELD.raw_field(), 1_000, 4_000),
    FullResRule::i16(B::ATR_AMPS_ACCEL_RATIO_FIELD.raw_field(), 500, 3_000),
    FullResRule::i16(B::ATR_AMPS_DECEL_RATIO_FIELD.raw_field(), 400, 3_000),
    FullResRule::i16(B::BRAKE_TILT_STRENGTH_FIELD.raw_field(), 0, 2_000),
    FullResRule::i16(B::BRAKE_TILT_LINGERING_FIELD.raw_field(), 1_000, 5_000),
];

fn edit_primary_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some((&[gains, integral, angles, current, turn], rest)) = payload.split_first_chunk::<5>()
    else {
        return;
    };
    let Some(&atr) = rest.first_chunk::<7>() else {
        return;
    };
    config.set_scaled(B::KP_FIELD.raw_field(), gains & 0x0f, 10, 150);
    config.set_scaled(B::KP2_FIELD.raw_field(), gains >> 4, 10, 0);
    let limit = integral >> 4;
    config.set_scaled(
        B::KI_LIMIT_FIELD.raw_field(),
        limit,
        10,
        if limit == 0 { 0 } else { 190 },
    );
    let ki = integral & 0x0f;
    config.set_scaled(
        B::KI_FIELD.raw_field(),
        ki.saturating_sub(1),
        1_000,
        if ki == 1 { 500 } else { 0 },
    );
    config.set_booster(angles, current, false);
    config.set_scaled(
        B::TURN_TILT_STRENGTH_FIELD.raw_field(),
        current >> 4,
        100,
        0,
    );
    config.set_scaled(
        B::TURN_TILT_ANGLE_LIMIT_FIELD.raw_field(),
        turn & 0x03,
        100,
        200,
    );
    config.set_scaled(
        B::TURN_TILT_START_ERPM_FIELD.raw_field(),
        (turn & 0x0f) >> 2,
        500,
        1_000,
    );
    config.set_scaled(H::MAHONY_KP_FIELD.raw_field(), turn >> 4, 1_000, 15_000);
    edit_atr_tune(config, atr);
}

#[expect(
    clippy::verbose_bit_mask,
    reason = "Keep the protocol's low-nibble sign test explicit."
)]
fn edit_atr_tune(
    config: &mut FloatOutBoyConfigEditor<'_>,
    [atr, boost, filters, transition, ratios, brake, _]: [u8; 7],
) {
    for (field, value) in [
        (B::ATR_STRENGTH_UP_FIELD.raw_field(), atr & 0x0f),
        (B::ATR_STRENGTH_DOWN_FIELD.raw_field(), atr >> 4),
    ] {
        config.set_scaled(field, value, 100, if value == 0 { 0 } else { 500 });
    }
    let scale = if boost & 0x0f == 0 { 500 } else { -500 };
    config.set_scaled(B::ATR_SPEED_BOOST_FIELD.raw_field(), boost >> 4, scale, 0);
    config.set_scaled(
        B::ATR_ANGLE_LIMIT_FIELD.raw_field(),
        filters & 0x0f,
        100,
        500,
    );
    if filters >> 4 != 0 {
        config.set_scaled(
            B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
            (filters >> 4) & 0x03,
            100,
            300,
        );
        config.set_scaled(
            B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
            filters >> 6,
            100,
            200,
        );
    }
    config.set_scaled(
        B::ATR_TRANSITION_BOOST_FIELD.raw_field(),
        transition >> 4,
        200,
        1_000,
    );
    config.set_scaled(
        B::ATR_AMPS_ACCEL_RATIO_FIELD.raw_field(),
        ratios & 0x0f,
        100,
        500,
    );
    config.set_scaled(
        B::ATR_AMPS_DECEL_RATIO_FIELD.raw_field(),
        ratios >> 4,
        100,
        500,
    );
    config.set_scaled(
        B::BRAKE_TILT_STRENGTH_FIELD.raw_field(),
        brake & 0x0f,
        100,
        0,
    );
    config.set_scaled(
        B::BRAKE_TILT_LINGERING_FIELD.raw_field(),
        brake >> 4,
        1_000,
        0,
    );
}

fn edit_torque_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some([thresholds, strengths, limits, on_off]) = payload.get(12..16) else {
        return;
    };
    config.set_scaled(
        B::ATR_THRESHOLD_UP_FIELD.raw_field(),
        thresholds & 0x0f,
        50,
        0,
    );
    config.set_scaled(
        B::ATR_THRESHOLD_DOWN_FIELD.raw_field(),
        thresholds >> 4,
        50,
        0,
    );
    config.set_scaled(
        B::TORQUE_TILT_STRENGTH_FIELD.raw_field(),
        strengths & 0x0f,
        30,
        0,
    );
    config.set_scaled(
        B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(),
        strengths >> 4,
        30,
        0,
    );
    config.set_scaled(
        B::TORQUE_TILT_ANGLE_LIMIT_FIELD.raw_field(),
        limits & 0x0f,
        50,
        0,
    );
    config.set_scaled(
        B::TORQUE_TILT_START_CURRENT_FIELD.raw_field(),
        limits >> 4,
        100,
        1_500,
    );
    config.set_scaled(
        B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        on_off >> 4,
        100,
        300,
    );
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

fn edit_extended_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some([orientation, atr_speeds]) = payload.get(17..19) else {
        return;
    };
    let roll_gain = orientation & 0x0f;
    if roll_gain > 0 {
        config.set_scaled(
            H::MAHONY_KP_ROLL_FIELD.raw_field(),
            roll_gain,
            1_000,
            10_000,
        );
    }
    let turn_start_angle = orientation >> 4;
    if turn_start_angle > 0 {
        config.set_scaled(
            B::TURN_TILT_START_ANGLE_FIELD.raw_field(),
            turn_start_angle,
            100,
            0,
        );
    }
    let atr_on = atr_speeds & 0x0f;
    let atr_off = atr_speeds >> 4;
    if atr_on > 0 && atr_off > 0 {
        config.set_scaled(
            B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
            atr_on,
            200,
            0,
        );
        config.set_scaled(
            B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
            atr_off,
            200,
            0,
        );
    }
    if let Some(smoothing) = payload.get(19..26) {
        for (raw, field) in smoothing.iter().zip(SMOOTHING_FIELDS) {
            config.set_scaled(field, (*raw).max(1), 10, 0);
        }
    }
}

fn edit_brake_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    if let Some(&byte) = payload.get(16) {
        config.set_scaled(B::KP_BRAKE_FIELD.raw_field(), byte & 0x0f, 10, 10);
        config.set_scaled(B::KP2_BRAKE_FIELD.raw_field(), byte >> 4, 10, 0);
    }
}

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
    let [
        flags,
        return_speed,
        duty_threshold,
        duty_angle,
        duty_speed,
        optional @ ..,
    ] = payload
    else {
        return false;
    };

    let _ = config.set_raw_u8(
        C::DUTY_BEEP_ENABLED_FIELD.raw_field(),
        u8::from(flags & 0x01 != 0),
    );
    config.set_scaled(
        C::DUTY_PUSHBACK_THRESHOLD_FIELD.raw_field(),
        (*duty_threshold).min(100),
        10,
        0,
    );
    config.set_scaled(C::DUTY_PUSHBACK_ANGLE_FIELD.raw_field(), *duty_angle, 10, 0);
    config.set_scaled(C::DUTY_PUSHBACK_SPEED_FIELD.raw_field(), *duty_speed, 10, 0);
    if *return_speed != 0 {
        config.set_scaled(
            C::TILTBACK_RETURN_SPEED_FIELD.raw_field(),
            *return_speed,
            10,
            0,
        );
    }
    if let Some(speed_pushback) = optional.first() {
        let _ = config.set_raw_u8(
            C::SPEED_PUSHBACK_THRESHOLD_FIELD.raw_field(),
            *speed_pushback,
        );
    }
    true
}

fn edit_other_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [
        flags,
        speed,
        pitch_tolerance,
        roll_tolerance,
        brake_current,
        click_current,
        tilt_constant,
        nose_speed,
        tiltback_erpm,
        variable_rate,
        variable_max,
        variable_erpm,
        optional_input @ ..,
    ] = payload
    else {
        return false;
    };

    for (field, mask) in [
        (C::BEEPER_ENABLED_FIELD.raw_field(), 0x02),
        (F::REVERSESTOP_FIELD.raw_field(), 0x04),
        (F::DUAL_SWITCH_FIELD.raw_field(), 0x08),
        (F::DARKRIDE_FIELD.raw_field(), 0x10),
        (S::DIRTY_LANDINGS_FIELD.raw_field(), 0x20),
        (S::SIMPLESTART_FIELD.raw_field(), 0x40),
        (S::PUSHSTART_FIELD.raw_field(), 0x80),
    ] {
        let _ = config.set_raw_u8(field, u8::from(*flags & mask != 0));
    }
    config.set_scaled(S::SPEED_FIELD.raw_field(), *speed, 100, 0);
    config.set_scaled(
        S::PITCH_TOLERANCE_FIELD.raw_field(),
        *pitch_tolerance,
        10,
        0,
    );
    config.set_scaled(S::ROLL_TOLERANCE_FIELD.raw_field(), *roll_tolerance, 100, 0);
    config.set_scaled(M::BRAKE_CURRENT_FIELD.raw_field(), *brake_current, 50, 0);
    let _ = config.set_raw_u8(S::CLICK_CURRENT_FIELD.raw_field(), *click_current);

    if (80..=120).contains(tilt_constant) {
        let _ = config.set_raw_i16(
            C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(),
            i16::from(*tilt_constant)
                .saturating_sub(100)
                .saturating_mul(500),
        );
        config.set_scaled(
            C::TILTBACK_CONSTANT_ERPM_FIELD.raw_field(),
            *tiltback_erpm,
            100,
            0,
        );
        config.set_scaled(
            C::TILTBACK_VARIABLE_RATE_FIELD.raw_field(),
            *variable_rate,
            10,
            0,
        );
        config.set_scaled(
            C::TILTBACK_VARIABLE_ERPM_FIELD.raw_field(),
            *variable_erpm,
            100,
            0,
        );
        let maximum = (*variable_max).min(200);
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
        if *nose_speed != 0 {
            config.set_scaled(C::NOSE_ANGLING_SPEED_FIELD.raw_field(), *nose_speed, 10, 0);
        }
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
                self.serialized_config.reset_tune_defaults_in_place();
                true
            }
            TuneCommand::Runtime => {
                if running && runtime_tune_zeroes_kp(payload) {
                    return false;
                }
                let mut editor = self.serialized_config.editor();
                edit_primary_runtime_tune(&mut editor, payload);
                edit_torque_runtime_tune(&mut editor, payload);
                edit_brake_runtime_tune(&mut editor, payload);
                edit_extended_runtime_tune(&mut editor, payload);
                edit_full_res_runtime_tune(&mut editor, payload);
                payload.get(16).is_some()
            }
            TuneCommand::Tilt => {
                let mut editor = self.serialized_config.editor();
                if !edit_tilt_tune(&mut editor, payload) {
                    return false;
                }
                self.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
                self.active_config_dirty = true;
                return true;
            }
            TuneCommand::Other => {
                let mut editor = self.serialized_config.editor();
                if !edit_other_tune(&mut editor, payload) {
                    return false;
                }
                self.beeper
                    .set_enabled(self.serialized_config.beeper_enabled());
                self.refresh_idle_epoch(now);
                self.active_config_dirty = true;
                return true;
            }
            TuneCommand::Booster => {
                let mut editor = self.serialized_config.editor();
                if !edit_booster_tune(&mut editor, payload) {
                    return false;
                }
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
            self.beeper
                .set_enabled(self.serialized_config.beeper_enabled());
        }
        self.refresh_idle_epoch(now);
        true
    }
}

#[cfg(test)]
mod tests;
