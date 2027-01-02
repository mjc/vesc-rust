use super::{
    BRAKE_RUNTIME_LEN, FULL_RES_RUNTIME_RULES, FULL_RES_RUNTIME_TUNE_LEN, LEGACY_RUNTIME_TUNE_LEN,
    PRIMARY_RUNTIME_LEN, RuntimeTune, SMOOTHING_RUNTIME_OFFSET, TORQUE_RUNTIME_LEN, TuneEdit,
    edit_booster_tune, edit_full_res_runtime_tune, edit_runtime_tune,
};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::{FloatOutBoyConfig, FloatOutBoyConfigImage};
use crate::package::state::ConfigPublication;
use crate::package::test_support::{board, collect_beeper_ticks};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::{Angle, Current, MotorCurrent, SystemInstant};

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

const TORQUE_ON_OFF_OFFSET: usize = PRIMARY_RUNTIME_LEN + TORQUE_RUNTIME_LEN - 1;
const BRAKE_RUNTIME_END: usize = PRIMARY_RUNTIME_LEN + TORQUE_RUNTIME_LEN + BRAKE_RUNTIME_LEN;

fn ready_beeper_board() -> crate::package::state::FloatOutBoyPackageState {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    assert!(state.config.edit_via_wire(|editor| {
        editor.set(FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD, true)
    }));
    state.apply_config_runtime_state();
    state
}

fn full_res_payload(words: [u16; 34]) -> [u8; FULL_RES_RUNTIME_TUNE_LEN] {
    let mut payload = [0; FULL_RES_RUNTIME_TUNE_LEN];
    for (index, word) in words.into_iter().enumerate() {
        let offset = LEGACY_RUNTIME_TUNE_LEN + index * 2;
        payload[offset..offset + 2].copy_from_slice(&word.to_be_bytes());
    }
    payload
}

#[test]
fn runtime_tune_selects_full_res_only_when_complete() {
    let payload = [0_u8; FULL_RES_RUNTIME_TUNE_LEN + 1];
    for len in 0..=payload.len() {
        let tune = RuntimeTune::new(&payload[..len]);
        assert_eq!(matches!(tune, RuntimeTune::FullRes { .. }), len >= 94);
        assert_eq!(tune.has_brake(), len >= 17);
    }
}

#[test]
fn full_res_runtime_tune_matches_legacy_prefix_then_overlay() {
    let mut non_default = FloatOutBoyConfig::defaults();
    edit_booster_tune(&mut non_default, [0x47, 0x05, 0x32, 0x08]);

    let mut rng = 0x402a_2ea3_u32;
    for iteration in 0..4096 {
        let mut bytes = [0_u8; FULL_RES_RUNTIME_TUNE_LEN + 1];
        for byte in &mut bytes {
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            *byte = if iteration < 256 {
                u8::try_from(iteration).unwrap()
            } else {
                rng.to_be_bytes()[0]
            };
        }

        let base = if iteration % 2 == 0 {
            FloatOutBoyConfig::defaults()
        } else {
            non_default
        };
        let mut expected = base;
        let mut actual = base;

        edit_runtime_tune(
            &mut expected,
            RuntimeTune::new(&bytes[..LEGACY_RUNTIME_TUNE_LEN]),
        );
        edit_full_res_runtime_tune(&mut expected, &bytes);
        edit_runtime_tune(&mut actual, RuntimeTune::new(&bytes));

        assert_eq!(actual, expected, "iteration {iteration}");
        assert_eq!(actual.to_image(), expected.to_image());
    }
}

#[test]
fn legacy_runtime_tune_preserves_prefix_scaling_and_ignores_trailing_bytes() {
    let mut payload = [0x5a_u8; FULL_RES_RUNTIME_TUNE_LEN + 1];
    // Keep torque[3] distinct so extended vs non-extended scaling differs.
    payload[TORQUE_ON_OFF_OFFSET] = 0x24;
    for (complete, trailing) in [
        (PRIMARY_RUNTIME_LEN, TORQUE_ON_OFF_OFFSET),
        (BRAKE_RUNTIME_END, SMOOTHING_RUNTIME_OFFSET - 1),
        (SMOOTHING_RUNTIME_OFFSET, LEGACY_RUNTIME_TUNE_LEN - 1),
        (LEGACY_RUNTIME_TUNE_LEN, FULL_RES_RUNTIME_TUNE_LEN - 1),
        (FULL_RES_RUNTIME_TUNE_LEN, FULL_RES_RUNTIME_TUNE_LEN + 1),
    ] {
        let mut exact = FloatOutBoyConfig::defaults();
        let mut with_trailing = FloatOutBoyConfig::defaults();
        edit_runtime_tune(&mut exact, RuntimeTune::new(&payload[..complete]));
        edit_runtime_tune(&mut with_trailing, RuntimeTune::new(&payload[..trailing]));
        assert_eq!(
            with_trailing, exact,
            "trailing bytes between {complete} and {trailing} must be ignored"
        );
    }

    let mut without_extended = FloatOutBoyConfig::defaults();
    let mut with_extended = FloatOutBoyConfig::defaults();
    edit_runtime_tune(
        &mut without_extended,
        RuntimeTune::new(&payload[..BRAKE_RUNTIME_END]),
    );
    edit_runtime_tune(
        &mut with_extended,
        RuntimeTune::new(&payload[..SMOOTHING_RUNTIME_OFFSET]),
    );
    assert_f32_eq!(
        without_extended
            .balance()
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        2.0
    );
    assert_f32_eq!(
        with_extended
            .balance()
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        7.0
    );
}

#[test]
fn runtime_tune_beeps_only_when_brake_block_is_present() {
    let now = SystemInstant::from_ticks(1);
    let mut payload = [0x22_u8; FULL_RES_RUNTIME_TUNE_LEN + 1];
    for len in [0, 11, 12, 15, 16] {
        let mut state = ready_beeper_board();
        assert!(state.apply_runtime_tune(&payload[..len], now));
        assert_eq!(state.tick_beeper(), None, "unexpected beep for len {len}");
    }

    let mut baseline = ready_beeper_board();
    assert!(baseline.apply_runtime_tune(&payload[..BRAKE_RUNTIME_END], now));
    let expected = collect_beeper_ticks(&mut baseline, 1..=240);
    assert!(
        expected
            .iter()
            .any(|&(_, level)| level == FloatOutBoyBeeperLevel::High)
    );

    payload[LEGACY_RUNTIME_TUNE_LEN..].fill(0x01);
    for len in [18, 19, 25, 26, 93, 94, 95] {
        let mut state = ready_beeper_board();
        assert!(state.apply_runtime_tune(&payload[..len], now));
        assert_eq!(
            collect_beeper_ticks(&mut state, 1..=240),
            expected,
            "len {len}"
        );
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
    payload[LEGACY_RUNTIME_TUNE_LEN..].fill(0xff);
    let mut config = FloatOutBoyConfig::defaults();
    edit_full_res_runtime_tune(&mut config, &payload);
    assert_eq!(config.to_image(), FloatOutBoyConfig::defaults().to_image());
}

#[test]
fn tune_commands_are_rejected_in_flywheel_and_handtest_modes() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::SystemInstant;

    let edits = [
        TuneEdit::Defaults,
        TuneEdit::decode_tilt(&[1, 15, 85, 25, 30]).unwrap(),
        TuneEdit::decode_other(&[0xFE, 25, 20, 15, 25, 7, 110, 30, 20, 25, 35, 40]).unwrap(),
        TuneEdit::Booster([1; 4]),
    ];

    for mode in [FloatOutBoyMode::Flywheel, FloatOutBoyMode::Handtest] {
        for edit in &edits {
            let mut state = board(FloatOutBoyRunState::Ready, mode);
            let before = state.config;
            assert!(
                !state.apply_tune_edit(edit, SystemInstant::from_ticks(1)),
                "edit {edit:?} must be rejected in mode {mode:?}"
            );
            assert_eq!(state.config, before);
        }
        let mut state = board(FloatOutBoyRunState::Ready, mode);
        let before = state.config;
        assert!(
            !state.apply_runtime_tune(&[0x12; 16], SystemInstant::from_ticks(1)),
            "runtime tune must be rejected in mode {mode:?}"
        );
        assert_eq!(state.config, before);
    }
}

#[test]
fn booster_tune_command_updates_config_and_side_effects() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.imu_cfg_ver = vescpkg_rs::SeqlockVersion::INITIAL;
    state.active_config_publish = ConfigPublication::Published;
    assert!(state.apply_tune_edit(
        &TuneEdit::Booster([0xA3, 0x04, 0x21, 0xF2]),
        vescpkg_rs::SystemInstant::from_ticks(1),
    ));
    assert_eq!(state.imu_cfg_ver, vescpkg_rs::SeqlockVersion::UNINITIALIZED);
    assert_eq!(state.active_config_publish, ConfigPublication::Encode);
    assert_f32_eq!(state.config.balance().booster_angle().as_degrees(), 8.0);
}

#[test]
fn tune_commands_invalidate_expected_config_snapshots() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::{SeqlockVersion, SystemInstant};

    let now = SystemInstant::from_ticks(1);

    let mut tilt = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    tilt.imu_cfg_ver = SeqlockVersion::INITIAL;
    tilt.active_config_publish = ConfigPublication::Published;
    let edit = TuneEdit::decode_tilt(&[1, 15, 85, 25, 30]).unwrap();
    assert!(tilt.apply_tune_edit(&edit, now));
    assert_eq!(tilt.imu_cfg_ver, SeqlockVersion::INITIAL);
    assert_eq!(tilt.active_config_publish, ConfigPublication::Encode);

    let mut other = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    other.imu_cfg_ver = SeqlockVersion::INITIAL;
    other.active_config_publish = ConfigPublication::Published;
    let edit = TuneEdit::decode_other(&[0xFE, 25, 20, 15, 25, 7, 110, 30, 20, 25, 35, 40]).unwrap();
    assert!(other.apply_tune_edit(&edit, now));
    assert_eq!(other.imu_cfg_ver, SeqlockVersion::UNINITIALIZED);
    assert_eq!(other.active_config_publish, ConfigPublication::Encode);

    let mut defaults = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    defaults.imu_cfg_ver = SeqlockVersion::INITIAL;
    defaults.active_config_publish = ConfigPublication::Published;
    assert!(defaults.apply_tune_edit(&TuneEdit::Defaults, now));
    assert_eq!(defaults.imu_cfg_ver, SeqlockVersion::UNINITIALIZED);
    assert_eq!(defaults.active_config_publish, ConfigPublication::Encode);

    let mut runtime = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    runtime.imu_cfg_ver = SeqlockVersion::INITIAL;
    runtime.active_config_publish = ConfigPublication::Published;
    assert!(runtime.apply_runtime_tune(&[0x12; 16], now));
    assert_eq!(runtime.imu_cfg_ver, SeqlockVersion::UNINITIALIZED);
    assert_eq!(runtime.active_config_publish, ConfigPublication::Encode);

    let mut rejected = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    rejected.imu_cfg_ver = SeqlockVersion::INITIAL;
    rejected.active_config_publish = ConfigPublication::Published;
    assert!(!rejected.apply_tune_edit(&TuneEdit::Defaults, now));
    assert_eq!(rejected.imu_cfg_ver, SeqlockVersion::INITIAL);
    assert_eq!(rejected.active_config_publish, ConfigPublication::Published);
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

    assert!(!state.apply_tune_edit(&TuneEdit::Defaults, SystemInstant::from_ticks(1)));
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
    assert!(!state.apply_runtime_tune(&coarse, SystemInstant::from_ticks(1)));
    assert_eq!(state.config, before);

    // Empty / too-short payload is accepted without mutating config.
    assert!(state.apply_runtime_tune(&[], SystemInstant::from_ticks(1)));
    assert!(state.apply_runtime_tune(&[0_u8; 11], SystemInstant::from_ticks(1)));
    assert_eq!(state.config, before);

    // Full-res RtTune with kp == 0 or negative.
    let mut words = [100_u16; 34];
    words[0] = 0;
    assert!(!state.apply_runtime_tune(&full_res_payload(words), SystemInstant::from_ticks(1)));
    words[0] = u16::from_be_bytes((-1_i16).to_be_bytes());
    assert!(!state.apply_runtime_tune(&full_res_payload(words), SystemInstant::from_ticks(1)));
    assert_eq!(state.config, before);

    // Full-res RtTune with kp2 == 0 or negative.
    let mut words = [100_u16; 34];
    words[1] = 0;
    assert!(!state.apply_runtime_tune(&full_res_payload(words), SystemInstant::from_ticks(1)));
    words[1] = u16::from_be_bytes((-1_i16).to_be_bytes());
    assert!(!state.apply_runtime_tune(&full_res_payload(words), SystemInstant::from_ticks(1)));
    assert_eq!(state.config, before);

    // Full-res RtTune with valid non-zero kp and kp2 succeeds even with zero coarse prefix.
    let mut words = [100_u16; 34];
    words[0] = 200;
    words[1] = 50;
    assert!(state.apply_runtime_tune(&full_res_payload(words), SystemInstant::from_ticks(1)));
    assert_f32_eq!(
        state.config.balance().kp().effective_amps_per_degree(),
        20.0
    );
    assert_f32_eq!(
        state.config.balance().kp2().as_amps_per_degree_per_second(),
        0.5
    );
}
