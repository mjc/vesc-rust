use super::{
    B_DARKRIDE_ENABLED, B_REVERSESTOP_ENABLED, F_BRAKE_CURRENT, F_DUTY_PUSHBACK_ANGLE,
    F_DUTY_PUSHBACK_SPEED, F_DUTY_PUSHBACK_THRESHOLD, F_KP, F_KP2, F_PITCH_ANGLE,
    F_PITCH_TOLERANCE, F_ROLL_ANGLE, F_ROLL_TOLERANCE, F_TILTBACK_RETURN_SPEED,
    F_TILTBACK_VARIABLE_MAX, FloatOutBoyConfig,
};
#[cfg(test)]
use super::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F, FloatOutBoyMotorControlConfig as M, FloatOutBoyStartupConfig as S,
};
use vescpkg_rs::Ratio;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyFlywheelConfig {
    pub(crate) kp_raw: u8,
    pub(crate) kp2_raw: u8,
    pub(crate) duty_angle_raw: u8,
    pub(crate) duty_threshold_raw: u8,
    pub(crate) duty_speed_half_deg_s: u8,
    pub(crate) relaxed_roll: bool,
}

fn wire_or(raw: u8, scale: f32, default: f32) -> f32 {
    if raw == 0 {
        default
    } else {
        f32::from(raw) * scale
    }
}

#[cfg(test)]
fn raw_or(raw: u8, default: u8) -> i16 {
    i16::from(if raw == 0 { default } else { raw })
}

#[cfg(test)]
impl FloatOutBoyConfigEditor<'_> {
    pub(crate) fn apply_flywheel_overrides(&mut self, config: FloatOutBoyFlywheelConfig) {
        let duty_speed_raw = i16::from(config.duty_speed_half_deg_s).saturating_mul(50);
        let raw_i16_writes = [
            (S::PITCH_TOLERANCE_FIELD.raw_field(), 20),
            (S::ROLL_TOLERANCE_FIELD.raw_field(), 2_500),
            (B::KP_FIELD.raw_field(), raw_or(config.kp_raw, 80)),
            (B::KP2_FIELD.raw_field(), raw_or(config.kp2_raw, 30)),
            (
                C::DUTY_PUSHBACK_ANGLE_FIELD.raw_field(),
                raw_or(config.duty_angle_raw, 20).saturating_mul(10),
            ),
            (
                C::DUTY_PUSHBACK_THRESHOLD_FIELD.raw_field(),
                raw_or(config.duty_threshold_raw.min(100), 10).saturating_mul(10),
            ),
            (C::DUTY_PUSHBACK_SPEED_FIELD.raw_field(), duty_speed_raw),
            (C::TILTBACK_RETURN_SPEED_FIELD.raw_field(), duty_speed_raw),
            (M::BRAKE_CURRENT_FIELD.raw_field(), 0),
            (C::TILTBACK_VARIABLE_MAX_FIELD.raw_field(), 0),
        ];
        let raw_u8_writes = [
            (F::PITCH_FIELD.raw_field(), 6),
            (
                F::ROLL_FIELD.raw_field(),
                if config.relaxed_roll { 90 } else { 35 },
            ),
            (F::DARKRIDE_FIELD.raw_field(), 0),
            (F::REVERSESTOP_FIELD.raw_field(), 0),
        ];
        self.apply_handtest_safety_overrides();
        for (field, raw) in raw_i16_writes {
            let _ = self.set_raw_i16(field, raw);
        }
        for (field, raw) in raw_u8_writes {
            let _ = self.set_raw_u8(field, raw);
        }
    }
}

impl FloatOutBoyConfig {
    pub(crate) fn apply_flywheel_overrides(&mut self, config: FloatOutBoyFlywheelConfig) {
        let duty_speed = f32::from(config.duty_speed_half_deg_s) * 0.5;
        let float_writes = [
            (F_PITCH_TOLERANCE, 20.0 / 100.0),
            (F_ROLL_TOLERANCE, 2_500.0 / 100.0),
            (F_KP, wire_or(config.kp_raw, 0.1, 8.0)),
            (F_KP2, wire_or(config.kp2_raw, 0.01, 0.3)),
            (
                F_DUTY_PUSHBACK_ANGLE,
                wire_or(config.duty_angle_raw, 0.1, 2.0),
            ),
            (
                F_DUTY_PUSHBACK_THRESHOLD,
                Ratio::from_ratio_const(wire_or(config.duty_threshold_raw, 0.01, 0.1)).as_ratio(),
            ),
            (F_DUTY_PUSHBACK_SPEED, duty_speed),
            (F_TILTBACK_RETURN_SPEED, duty_speed),
            (F_BRAKE_CURRENT, 0.0),
            (F_TILTBACK_VARIABLE_MAX, 0.0),
            (F_PITCH_ANGLE, 6.0),
            (F_ROLL_ANGLE, if config.relaxed_roll { 90.0 } else { 35.0 }),
        ];
        self.apply_handtest_safety_overrides();
        for (index, value) in float_writes {
            self.set_float(index, value);
        }
        self.set_byte(B_DARKRIDE_ENABLED, 0);
        self.set_byte(B_REVERSESTOP_ENABLED, 0);
    }
}

#[cfg(test)]
mod tests {
    use super::super::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfig, FloatOutBoyConfigImage};
    use super::FloatOutBoyFlywheelConfig;
    use vescpkg_rs::Ratio;

    #[test]
    fn flywheel_overrides_preserve_exact_f32_semantics_and_wire_parity_for_all_bytes() {
        let mut encoded = [0_u8; FLOAT_OUT_BOY_CONFIG_LEN];
        for raw in 0_u8..=u8::MAX {
            for relaxed_roll in [false, true] {
                let cfg = FloatOutBoyFlywheelConfig {
                    kp_raw: raw,
                    kp2_raw: raw,
                    duty_angle_raw: raw,
                    duty_threshold_raw: raw,
                    duty_speed_half_deg_s: raw,
                    relaxed_roll,
                };
                let mut native = FloatOutBoyConfig::defaults();
                native.apply_flywheel_overrides(cfg);

                let mut img = FloatOutBoyConfigImage::defaults();
                img.editor().apply_flywheel_overrides(cfg);
                native.encode_into_bytes(&mut encoded);
                assert_eq!(
                    &encoded,
                    img.as_bytes(),
                    "raw={raw}, relaxed={relaxed_roll}"
                );

                // The old runtime multiplied the packet bytes directly. A
                // wire round trip can reproduce the bytes but lose a bit.
                let v = f32::from(raw);
                let (kp, kp2, angle, threshold) = if raw == 0 {
                    (8.0, 0.3, 2.0, 0.1)
                } else {
                    (v * 0.1, v * 0.01, v * 0.1, v * 0.01)
                };
                let expected = [
                    kp,
                    kp2,
                    angle,
                    Ratio::from_ratio_const(threshold).as_ratio(),
                    v * 0.5,
                    v * 0.5,
                    if relaxed_roll { 90.0 } else { 35.0 },
                ];
                let actual = [
                    native.balance().kp().base_amps_per_degree(),
                    native.balance().kp2().as_amps_per_degree_per_second(),
                    native.duty_pushback_angle().as_degrees(),
                    native.duty_pushback_threshold().as_ratio(),
                    native.duty_pushback_speed().as_degrees_per_second(),
                    native.tiltback_return_speed().as_degrees_per_second(),
                    native.faults().roll_angle().as_degrees(),
                ];
                assert_eq!(
                    actual.map(f32::to_bits),
                    expected.map(f32::to_bits),
                    "raw={raw}, relaxed={relaxed_roll}"
                );
            }
        }
    }
}
