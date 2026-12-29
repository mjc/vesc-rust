use super::{
    FULL_RES_RUNTIME_RULES, FULL_RES_RUNTIME_TUNE_LEN, FULL_RES_RUNTIME_TUNE_OFFSET,
    edit_booster_tune, edit_full_res_runtime_tune,
};
use crate::config::FloatOutBoyConfigImage;
use vescpkg_rs::{Angle, Current, MotorCurrent};

#[test]
fn booster_tune_decodes_both_nibble_endpoints() {
    let mut config = FloatOutBoyConfigImage::defaults();
    for (byte, degrees, amps) in [(0, 5.0, 0.0), (255, 20.0, 38.0)] {
        assert!(edit_booster_tune(&mut config.editor(), &[byte; 4]));
        let balance = config.balance();
        assert_eq!(balance.booster_angle(), Angle::from_degrees(degrees));
        assert_eq!(
            balance.booster_current(),
            MotorCurrent::new(Current::from_amps(amps))
        );
    }
}

fn full_res_payload(words: [u16; 34]) -> [u8; FULL_RES_RUNTIME_TUNE_LEN] {
    let mut payload = [0; FULL_RES_RUNTIME_TUNE_LEN];
    for (index, word) in words.into_iter().enumerate() {
        let offset = FULL_RES_RUNTIME_TUNE_OFFSET + index * 2;
        payload[offset..offset + 2].copy_from_slice(&word.to_be_bytes());
    }
    payload
}

#[test]
fn full_res_runtime_tune_applies_and_clamps_values() {
    assert_eq!(FULL_RES_RUNTIME_RULES.len(), 34);

    let mut words = [100_u16; 34];
    words[0] = 900; // Angle P: max 60.0.
    words[16] = 0; // Turn tilt start ERPM: min 100.
    words[17] = 20_000; // Turn tilt ERPM boost: max 10,000.
    words[18] = 0; // Turn tilt boost end: min 100.
    words[19] = 0; // Yaw aggregate: min 50.
    let payload = full_res_payload(words);
    let mut config = FloatOutBoyConfigImage::defaults();
    edit_full_res_runtime_tune(&mut config.editor(), &payload);
    let balance = config.balance();
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 60.0);
    assert_f32_eq!(
        balance
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute(),
        100.0
    );
    assert_eq!(balance.turn_tilt_erpm_boost(), 10_000);
    assert_f32_eq!(
        balance
            .turn_tilt_erpm_boost_end()
            .as_revolutions_per_minute(),
        100.0
    );
    assert_f32_eq!(balance.turn_tilt_yaw_aggregate().as_degrees(), 50.0);
}

#[test]
fn full_res_tune_decodes_signed_big_endian_turn_tilt_before_clamping() {
    for (raw, expected) in [
        (-3_001_i16, -30.0),
        (-3_000, -30.0),
        (-125, -1.25),
        (3_000, 30.0),
        (3_001, 30.0),
    ] {
        let mut words = [0; 34];
        words[14] = u16::from_be_bytes(raw.to_be_bytes());
        let mut config = FloatOutBoyConfigImage::defaults();
        edit_full_res_runtime_tune(&mut config.editor(), &full_res_payload(words));
        assert_f32_eq!(config.balance().turn_tilt_strength().value(), expected);
    }
}

#[test]
fn full_res_runtime_tune_ignores_incomplete_override_block() {
    let mut payload = vec![0; FULL_RES_RUNTIME_TUNE_LEN - 1];
    payload[FULL_RES_RUNTIME_TUNE_OFFSET..].fill(0xff);
    let mut config = FloatOutBoyConfigImage::defaults();
    edit_full_res_runtime_tune(&mut config.editor(), &payload);
    assert_eq!(config, FloatOutBoyConfigImage::defaults());
}
