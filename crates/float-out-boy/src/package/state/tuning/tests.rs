use super::{
    FULL_RES_RUNTIME_RULES, FULL_RES_RUNTIME_TUNE_LEN, FULL_RES_RUNTIME_TUNE_OFFSET, RuntimeTune,
    TuneCommand, edit_booster_tune, edit_full_res_runtime_tune,
};
use crate::config::FloatOutBoyConfig;
use vescpkg_rs::{Angle, Current, MotorCurrent};

#[test]
fn booster_tune_decodes_both_nibble_endpoints() {
    let mut config = FloatOutBoyConfig::defaults();
    for (byte, degrees, amps) in [(0, 5.0, 0.0), (255, 20.0, 38.0)] {
        edit_booster_tune(&mut config, [byte; 4]);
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
fn runtime_tune_borrows_only_complete_legacy_prefixes() {
    for (len, primary, torque, brake, extended, smoothing, full_res) in [
        (0, false, false, false, false, false, false),
        (11, false, false, false, false, false, false),
        (12, true, false, false, false, false, false),
        (15, true, false, false, false, false, false),
        (16, true, true, false, false, false, false),
        (17, true, true, true, false, false, false),
        (18, true, true, true, false, false, false),
        (19, true, true, true, true, false, false),
        (25, true, true, true, true, false, false),
        (26, true, true, true, true, true, false),
        (93, true, true, true, true, true, false),
        (94, true, true, true, true, true, true),
    ] {
        let payload = [0_u8; 94];
        let tune = RuntimeTune::new(&payload[..len]);
        assert_eq!(tune.primary.is_some(), primary, "length {len}");
        assert_eq!(tune.torque.is_some(), torque, "length {len}");
        assert_eq!(tune.brake.is_some(), brake, "length {len}");
        assert_eq!(tune.extended.is_some(), extended, "length {len}");
        assert_eq!(tune.smoothing.is_some(), smoothing, "length {len}");
        assert_eq!(tune.full_res.is_some(), full_res, "length {len}");
    }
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
    let mut config = FloatOutBoyConfig::defaults();
    edit_full_res_runtime_tune(&mut config, &payload);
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
        let mut config = FloatOutBoyConfig::defaults();
        edit_full_res_runtime_tune(&mut config, &full_res_payload(words));
        assert_f32_eq!(config.balance().turn_tilt_strength().value(), expected);
    }
}

#[test]
fn full_res_runtime_tune_ignores_incomplete_override_block() {
    let mut payload = vec![0; FULL_RES_RUNTIME_TUNE_LEN - 1];
    payload[FULL_RES_RUNTIME_TUNE_OFFSET..].fill(0xff);
    let mut config = FloatOutBoyConfig::defaults();
    edit_full_res_runtime_tune(&mut config, &payload);
    assert_eq!(config.to_image(), FloatOutBoyConfig::defaults().to_image());
}

#[test]
fn tune_commands_are_rejected_in_flywheel_and_handtest_modes() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::SystemInstant;

    let tilt = super::TiltTune::decode(&[1, 15, 85, 25, 30]).unwrap();
    let other =
        super::OtherTune::decode(&[0xFE, 25, 20, 15, 25, 7, 110, 30, 20, 25, 35, 40]).unwrap();
    let commands = [
        TuneCommand::Defaults,
        TuneCommand::Runtime(&[0x12; 16]),
        TuneCommand::Tilt(&tilt),
        TuneCommand::Other(&other),
        TuneCommand::Booster([1; 4]),
    ];

    for mode in [FloatOutBoyMode::Flywheel, FloatOutBoyMode::Handtest] {
        for command in commands {
            let mut state = board(FloatOutBoyRunState::Ready, mode);
            let before = state.config;
            assert!(
                !state.apply_tune_config(command, SystemInstant::from_ticks(1)),
                "command {command:?} must be rejected in mode {mode:?}"
            );
            assert_eq!(state.config, before);
        }
    }
}

#[test]
fn booster_tune_command_updates_config_and_side_effects() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.imu_cfg_ver = vescpkg_rs::SeqlockVersion::INITIAL;
    assert!(state.apply_tune_config(
        TuneCommand::Booster([0xA3, 0x04, 0x21, 0xF2]),
        vescpkg_rs::SystemInstant::from_ticks(1),
    ));
    assert_eq!(state.imu_cfg_ver, vescpkg_rs::SeqlockVersion::UNINITIALIZED);
    assert!(state.active_config_dirty);
    assert_f32_eq!(state.config.balance().booster_angle().as_degrees(), 8.0);
}

#[test]
fn tune_defaults_is_rejected_while_running() {
    use crate::config::FloatOutBoyBalanceConfig;
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::{AngleCurrentGain, SystemInstant};

    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    assert!(state.config.edit_via_wire(|editor| editor.set(
        FloatOutBoyBalanceConfig::KP_FIELD,
        AngleCurrentGain::new(12.0)
    )));
    let before = state.config;

    assert!(!state.apply_tune_config(TuneCommand::Defaults, SystemInstant::from_ticks(1)));
    assert_eq!(state.config, before);
}

#[test]
fn runtime_tune_rejects_zero_kp_or_kp2_while_running() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::SystemInstant;

    // Coarse RtTune with kp2 nibble == 0.
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let before = state.config;
    let mut coarse = [0_u8; 16];
    coarse[0] = 0x02;
    assert!(!state.apply_tune_config(TuneCommand::Runtime(&coarse), SystemInstant::from_ticks(1)));
    assert_eq!(state.config, before);

    // Full-res RtTune with kp == 0.
    let mut words = [100_u16; 34];
    words[0] = 0;
    assert!(!state.apply_tune_config(
        TuneCommand::Runtime(&full_res_payload(words)),
        SystemInstant::from_ticks(1),
    ));
    assert_eq!(state.config, before);

    // Full-res RtTune with kp2 == 0.
    let mut words = [100_u16; 34];
    words[1] = 0;
    assert!(!state.apply_tune_config(
        TuneCommand::Runtime(&full_res_payload(words)),
        SystemInstant::from_ticks(1),
    ));
    assert_eq!(state.config, before);

    // Full-res RtTune with valid non-zero kp and kp2 succeeds even with zero coarse prefix.
    let mut words = [100_u16; 34];
    words[0] = 200;
    words[1] = 50;
    assert!(state.apply_tune_config(
        TuneCommand::Runtime(&full_res_payload(words)),
        SystemInstant::from_ticks(1),
    ));
    assert_f32_eq!(
        state.config.balance().kp().effective_amps_per_degree(),
        20.0
    );
    assert_f32_eq!(
        state.config.balance().kp2().as_amps_per_degree_per_second(),
        0.5
    );
}
