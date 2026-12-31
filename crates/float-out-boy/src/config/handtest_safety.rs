use super::{
    F_ATR_STRENGTH_DOWN, F_ATR_STRENGTH_UP, F_BOOSTER_ANGLE, F_BRAKE_BOOSTER_ANGLE, F_KI,
    F_KP_BRAKE, F_KP2_BRAKE, F_PITCH_DELAY, F_ROLL_DELAY, F_TILTBACK_CONSTANT, F_TILTBACK_VARIABLE,
    F_TORQUE_TILT_REGEN_STRENGTH, F_TORQUE_TILT_STRENGTH, F_TURN_TILT_STRENGTH, FloatOutBoyConfig,
};
#[cfg(test)]
use super::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F,
};
#[cfg(test)]
use vescpkg_rs::CustomConfigRawField;

#[cfg(test)]
const HANDTEST_RAW_OVERRIDES: [(CustomConfigRawField<2>, i16); 14] = [
    (B::KI_FIELD.raw_field(), 0),
    (B::KP_BRAKE_FIELD.raw_field(), 100),
    (B::KP2_BRAKE_FIELD.raw_field(), 100),
    (B::BOOSTER_ANGLE_FIELD.raw_field(), 10_000),
    (B::BRAKE_BOOSTER_ANGLE_FIELD.raw_field(), 10_000),
    (B::TORQUE_TILT_STRENGTH_FIELD.raw_field(), 0),
    (B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(), 0),
    (B::ATR_STRENGTH_UP_FIELD.raw_field(), 0),
    (B::ATR_STRENGTH_DOWN_FIELD.raw_field(), 0),
    (B::TURN_TILT_STRENGTH_FIELD.raw_field(), 0),
    (C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(), 0),
    (C::TILTBACK_VARIABLE_RATE_FIELD.raw_field(), 0),
    (F::DELAY_PITCH_FIELD.raw_field(), 50),
    (F::DELAY_ROLL_FIELD.raw_field(), 50),
];

const HANDTEST_NATIVE_OVERRIDES: [(super::FloatSlot, f32); 14] = [
    (F_KI, 0.0),
    (F_KP_BRAKE, 1.0),
    (F_KP2_BRAKE, 1.0),
    (F_BOOSTER_ANGLE, 100.0),
    (F_BRAKE_BOOSTER_ANGLE, 100.0),
    (F_TORQUE_TILT_STRENGTH, 0.0),
    (F_TORQUE_TILT_REGEN_STRENGTH, 0.0),
    (F_ATR_STRENGTH_UP, 0.0),
    (F_ATR_STRENGTH_DOWN, 0.0),
    (F_TURN_TILT_STRENGTH, 0.0),
    (F_TILTBACK_CONSTANT, 0.0),
    (F_TILTBACK_VARIABLE, 0.0),
    (F_PITCH_DELAY, 0.05),
    (F_ROLL_DELAY, 0.05),
];

#[cfg(test)]
impl FloatOutBoyConfigEditor<'_> {
    pub(crate) fn apply_handtest_safety_overrides(&mut self) {
        // C map: HANDTEST temporarily clears these tune fields at
        // `third_party/float-out-boy/src/main.c:1431-1444`; the serialized offsets
        // follow `third_party/float-out-boy/src/conf/settings.xml:3943-3981`.
        for &(field, raw) in &HANDTEST_RAW_OVERRIDES {
            let _ = self.set_raw_i16(field, raw);
        }
    }
}

impl FloatOutBoyConfig {
    pub(crate) fn apply_handtest_safety_overrides(&mut self) {
        // C map: HANDTEST temporarily clears these tune fields at
        // `third_party/float-out-boy/src/main.c:1431-1444`; the serialized offsets
        // follow `third_party/float-out-boy/src/conf/settings.xml:3943-3981`.
        for &(index, value) in &HANDTEST_NATIVE_OVERRIDES {
            self.set_float(index, value);
        }
    }
}
