use super::{FloatOutBoyPackageState, config_storage::FLOAT_OUT_BOY_EEPROM_LEN};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::FloatOutBoyParkingBrakeMode;
use crate::package::RideData;
use crate::package::test_support::{collect_beeper_ticks, send};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    Angle, AngleCurrentGain, AngularVelocity, Current, MahonyRollGain, MotorCurrent, Ratio,
    SystemInstant,
};

const TUNE_DEFAULTS_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::TuneDefaults.id(),
];
const RUNTIME_TUNE_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::RtTune.id(),
    0xA3,
    0x21,
    0xA3,
    0x54,
    0xB9,
    0x20,
    0x71,
    0xD4,
    0xA5,
    0x43,
    0x21,
    0xFF,
    0x86,
    0xA5,
    0x47,
    0x63,
    0x82,
];
const TILT_TUNE_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::TuneTilt.id(),
    1,
    15,
    85,
    25,
    30,
];
const OTHER_TUNE_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::TuneOther.id(),
    0xFE,
    25,
    20,
    15,
    25,
    7,
    110,
    30,
    20,
    25,
    35,
    40,
    50,
    8,
];
const BOOSTER_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::Booster.id(),
    0xA3,
    0x04,
    0x21,
    0xF2,
];

fn new_state() -> FloatOutBoyPackageState {
    FloatOutBoyPackageState::new(RideData::default())
}

#[test]
fn runtime_only_tunes_leave_persisted_config_unchanged_across_restart() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        AngleCurrentGain::new(15.0)
    )));
    let candidate = state.serialized_config();
    assert!(state.store_serialized_config(&candidate));
    let persisted_config = state.config;
    let mut persisted_image = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    assert!(
        firmware
            .with_effects(|effects| effects.eeprom().read_bytes(&mut persisted_image))
            .is_ok()
    );
    let packets = [
        TUNE_DEFAULTS_PACKET,
        RUNTIME_TUNE_PACKET,
        TILT_TUNE_PACKET,
        OTHER_TUNE_PACKET,
        BOOSTER_PACKET,
    ];

    for packet in &packets {
        assert!(send(&mut state, &firmware, 0, packet,));
        let mut current_image = [0; FLOAT_OUT_BOY_EEPROM_LEN];
        assert!(
            firmware
                .with_effects(|effects| effects.eeprom().read_bytes(&mut current_image))
                .is_ok()
        );
        assert_eq!(current_image, persisted_image);
    }

    assert_ne!(state.config, persisted_config);
    let restarted = FloatOutBoyPackageState::from_persisted_config(RideData::default());
    assert_eq!(restarted.config, persisted_config);
}

#[test]
fn active_balance_loop_config_tracks_each_tune_edit_before_main_reconfigure() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    for packet in [
        TUNE_DEFAULTS_PACKET,
        RUNTIME_TUNE_PACKET,
        TILT_TUNE_PACKET,
        OTHER_TUNE_PACKET,
        BOOSTER_PACKET,
    ] {
        apply_tune_packet(&mut state, &firmware, packet);
        assert_eq!(
            state.main_to_imu_cfg_payload().active_balance_loop_config,
            state.config.balance_loop_config(),
            "tune command {} left cached balance settings stale",
            packet[1]
        );
    }
}

#[test]
fn runtime_tune_refreshes_idle_epoch_like_refloat_reconfigure() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    state.idle_reminder.reset(SystemInstant::from_ticks(7));

    assert!(send(
        &mut state,
        &firmware,
        42,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RtTune.id(),
        ],
    ));

    assert_eq!(
        state.idle_reminder,
        crate::package::state::IdleReminder::new(SystemInstant::from_ticks(42))
    );
}

#[test]
fn other_reconfigure_commands_refresh_idle_epoch_like_refloat() {
    let firmware = FirmwareTest::new();
    let packets: &[&[u8]] = &[
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneDefaults.id(),
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            25,
            20,
            15,
            25,
            7,
            110,
            30,
            20,
            25,
            35,
            40,
        ],
    ];

    for packet in packets {
        let mut state = new_state();
        state.idle_reminder.reset(SystemInstant::from_ticks(7));
        assert!(send(&mut state, &firmware, 42, packet));
        assert_eq!(
            state.idle_reminder,
            crate::package::state::IdleReminder::new(SystemInstant::from_ticks(42))
        );
    }
}

#[test]
fn runtime_tune_reconfigures_once_after_applying_all_blocks() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    let mut packet = RUNTIME_TUNE_PACKET.to_vec();
    packet.extend_from_slice(&[0x54, 0x63]);
    state.idle_reminder.reset(SystemInstant::from_ticks(7));
    assert!(!state.internal_led_refresh_pending_for_test());

    assert!(send(&mut state, &firmware, 42, &packet));
    assert_eq!(
        state.idle_reminder,
        crate::package::state::IdleReminder::new(SystemInstant::from_ticks(42))
    );
    assert!(!state.internal_led_refresh_pending_for_test());
    assert_ne!(state.config, crate::config::FloatOutBoyConfig::defaults());
}

#[test]
fn non_reconfigure_tune_commands_preserve_idle_epoch_like_refloat() {
    let firmware = FirmwareTest::new();
    let packets: &[&[u8]] = &[
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0,
            0,
            0,
            0,
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneTilt.id(),
            0,
            0,
            0,
            0,
            0,
        ],
    ];

    for packet in packets {
        let mut state = new_state();
        state.idle_reminder.reset(SystemInstant::from_ticks(7));
        assert!(send(&mut state, &firmware, 42, packet));
        assert_eq!(
            state.idle_reminder,
            crate::package::state::IdleReminder::new(SystemInstant::from_ticks(7))
        );
    }
}

#[test]
fn booster_command_decodes_nibbles_and_acknowledges_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    )));
    state.apply_config_runtime_state();

    assert!(send(&mut state, &firmware, 0, BOOSTER_PACKET,));

    let balance = state.config.balance();
    assert_eq!(balance.booster_angle(), Angle::from_degrees(8.0));
    assert_eq!(balance.booster_ramp(), Angle::from_degrees(12.0));
    assert_eq!(
        balance.booster_current(),
        MotorCurrent::new(Current::from_amps(16.0)),
    );
    assert_eq!(balance.brake_booster_angle(), Angle::from_degrees(6.0),);
    assert_eq!(balance.brake_booster_ramp(), Angle::from_degrees(4.0),);
    assert_eq!(
        balance.brake_booster_current(),
        MotorCurrent::new(Current::from_amps(12.0)),
    );

    let changes = collect_beeper_ticks(&mut state, 1..=240);
    assert_eq!(
        changes,
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn booster_command_rejects_wrong_payload_length_without_alerting() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    )));
    state.apply_config_runtime_state();
    let before = state.config;

    assert!(!send(
        &mut state,
        &firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0xA3,
            0x04,
            0x21,
        ],
    ));
    assert_eq!(state.config, before);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn runtime_tune_applies_all_three_float_out_boy_blocks_and_long_acknowledgement() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    )));
    state.apply_config_runtime_state();
    let balance_filter_before_tune = state.test_imu.balance_filter;

    assert!(send(&mut state, &firmware, 0, RUNTIME_TUNE_PACKET,));

    let mut expected_balance_filter = balance_filter_before_tune;
    let filter = state.config.filter();
    expected_balance_filter.configure(filter.mahony_kp(), filter.mahony_kp_roll());
    assert_eq!(state.test_imu.balance_filter, expected_balance_filter);

    let bytes = state.serialized_config();
    for (offset, expected) in [
        (4, [0x00, 0xB4]),
        (6, [0x00, 0x64]),
        (8, [0x01, 0xF4]),
        (10, [0x65, 0x90]),
        (14, [0x00, 0x1E]),
        (16, [0x00, 0x50]),
        (121, [0x00, 0xD2]),
        (135, [0x07, 0x6C]),
        (137, [0x01, 0x5E]),
        (34, [0x00, 0x96]),
        (36, [0x03, 0x84]),
        (139, [0x00, 0x96]),
        (141, [0x01, 0x2C]),
        (143, [0x01, 0xF4]),
        (145, [0x01, 0x2C]),
        (149, [0x07, 0xD0]),
        (156, [0x00, 0x00]),
        (158, [0x02, 0xBC]),
        (160, [0x01, 0x2C]),
        (162, [0x01, 0x90]),
        (164, [0xF2, 0x54]),
        (166, [0x03, 0x84]),
        (24, [0x01, 0x90]),
        (26, [0x01, 0xF4]),
        (168, [0x0B, 0xB8]),
        (172, [0x03, 0x20]),
        (174, [0x03, 0x84]),
        (176, [0x00, 0x64]),
        (178, [0x07, 0xD0]),
    ] {
        assert_eq!(&bytes[offset..offset + 2], &expected);
    }

    let changes = collect_beeper_ticks(&mut state, 1..=900);
    assert_eq!(
        changes,
        [
            (26, FloatOutBoyBeeperLevel::Low),
            (52, FloatOutBoyBeeperLevel::High),
            (78, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn extended_runtime_tune_applies_cutoff_orientation_and_speed_fields() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    let mut packet = RUNTIME_TUNE_PACKET.to_vec();
    packet.extend_from_slice(&[0x54, 0x63]);

    assert!(send(&mut state, &firmware, 0, &packet));

    let config = state.config;
    assert_eq!(config.filter().mahony_kp_roll(), MahonyRollGain::new(1.4));
    assert_eq!(
        config.balance().turn_tilt_start_angle(),
        Angle::from_degrees(5.0)
    );
    assert_eq!(
        config.balance().atr_filter_on_speed_limit(),
        AngularVelocity::from_degrees_per_second(6.0)
    );
    assert_eq!(
        config.balance().atr_filter_off_speed_limit(),
        AngularVelocity::from_degrees_per_second(12.0)
    );
    assert_eq!(
        config.balance().torque_tilt_filter_on_speed_limit(),
        AngularVelocity::from_degrees_per_second(6.0)
    );
    assert_eq!(
        config.balance().torque_tilt_filter_off_speed_limit(),
        AngularVelocity::from_degrees_per_second(9.0)
    );
}

#[test]
fn full_resolution_runtime_tune_overrides_coarse_tune_fields() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    let mut packet = RUNTIME_TUNE_PACKET.to_vec();
    packet.resize(96, 0);
    packet[28..30].copy_from_slice(&600_i16.to_be_bytes());
    packet[62..64].copy_from_slice(&10_000_u16.to_be_bytes());

    assert!(send(&mut state, &firmware, 0, &packet));

    assert_f32_eq!(
        state.config.balance().kp().effective_amps_per_degree(),
        60.0
    );
    assert_eq!(state.config.balance().turn_tilt_erpm_boost(), 10_000);
}

#[test]
fn runtime_tune_zero_speed_fields_preserve_existing_atr_filter_limits() {
    let firmware = FirmwareTest::new();

    for optional_extended_speeds in [None, Some(0x03), Some(0x30)] {
        let mut state = new_state();
        assert!(state.config.edit_via_wire(|editor| {
            assert!(editor.set(
                crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_ON_SPEED_LIMIT_FIELD,
                AngularVelocity::from_degrees_per_second(8.0)
            ));
            editor.set(
                crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_OFF_SPEED_LIMIT_FIELD,
                AngularVelocity::from_degrees_per_second(10.0),
            )
        }));

        let mut packet = RUNTIME_TUNE_PACKET[..14].to_vec();
        packet[9] &= 0x0f;
        if let Some(speeds) = optional_extended_speeds {
            packet.extend_from_slice(&[0, 0, 0, 0, 0, 0, speeds]);
        }

        assert!(send(&mut state, &firmware, 0, &packet));

        let atr = state.config.balance();
        assert_eq!(
            atr.atr_filter_on_speed_limit(),
            AngularVelocity::from_degrees_per_second(8.0),
            "extended speeds {optional_extended_speeds:?}",
        );
        assert_eq!(
            atr.atr_filter_off_speed_limit(),
            AngularVelocity::from_degrees_per_second(10.0),
            "extended speeds {optional_extended_speeds:?}",
        );
    }
}

#[test]
fn runtime_tune_preserves_float_out_boy_progressive_payload_lengths() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    )));
    state.apply_config_runtime_state();
    let original = state.config;
    let original_bytes = original.to_image();

    assert!(send(
        &mut state,
        &firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RtTune.id(),
            0x11,
        ],
    ));
    assert_eq!(state.config, original);

    let mut block_one = [0_u8; 14];
    block_one[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    block_one[1] = FloatOutBoyAppDataCommand::RtTune.id();
    block_one[2] = 0x22;
    assert!(send(&mut state, &firmware, 0, &block_one,));
    assert_ne!(
        &state.serialized_config()[4..6],
        &original_bytes.as_bytes()[4..6]
    );

    let mut block_two = [0_u8; 18];
    block_two[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    block_two[1] = FloatOutBoyAppDataCommand::RtTune.id();
    block_two[14] = 0x22;
    assert!(send(&mut state, &firmware, 0, &block_two,));
    assert_ne!(
        &state.serialized_config()[149..151],
        &original_bytes.as_bytes()[149..151]
    );
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn runtime_tune_updates_setpoint_smoothing_time_constants_only_when_complete() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();

    let initial_atr = state
        .config
        .balance()
        .atr_filter_time_constant()
        .as_seconds();

    // 25-byte payload (only 6 of the 7 smoothing bytes) leaves them unchanged.
    let mut partial = Vec::from(RUNTIME_TUNE_PACKET);
    partial.extend_from_slice(&[0x32, 0x33, 5, 10, 15, 20, 25, 30]);
    assert!(send(&mut state, &firmware, 0, &partial,));
    assert_f32_eq!(
        state
            .config
            .balance()
            .atr_filter_time_constant()
            .as_seconds(),
        initial_atr
    );

    // 26-byte payload (header + 26 bytes = 28 bytes total) applies all 7 fields
    // and clamps zero bytes to 0.01s.
    let mut complete = Vec::from(RUNTIME_TUNE_PACKET);
    complete.extend_from_slice(&[0x32, 0x33, 0, 12, 24, 35, 45, 55, 65]);
    assert!(send(&mut state, &firmware, 0, &complete,));
    let balance = state.config.balance();
    assert_f32_eq!(balance.atr_filter_time_constant().as_seconds(), 0.01);
    assert_f32_eq!(
        balance.atr_filter_on_speed_time_constant().as_seconds(),
        0.12
    );
    assert_f32_eq!(
        balance.atr_filter_off_speed_time_constant().as_seconds(),
        0.24
    );
    assert_f32_eq!(
        balance.torque_tilt_filter_time_constant().as_seconds(),
        0.35
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_on_speed_time_constant()
            .as_seconds(),
        0.45
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_off_speed_time_constant()
            .as_seconds(),
        0.55
    );
    assert_f32_eq!(balance.turn_tilt_filter_time_constant().as_seconds(), 0.65);
}

#[test]
fn tilt_tune_applies_duty_settings_and_three_short_beeps() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    )));
    state.apply_config_runtime_state();

    assert!(send(&mut state, &firmware, 0, TILT_TUNE_PACKET,));

    let bytes = state.serialized_config();
    assert_eq!(&bytes[64..71], &[0x00, 0xFA, 0x01, 0x2C, 0x03, 0x52, 1]);
    assert_eq!(&bytes[84..86], &[0x00, 0x96]);
    let changes = collect_beeper_ticks(&mut state, 1..=560);
    assert_eq!(
        changes,
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
            (24, FloatOutBoyBeeperLevel::High),
            (30, FloatOutBoyBeeperLevel::Low),
            (36, FloatOutBoyBeeperLevel::High),
            (42, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn tilt_tune_optional_speed_pushback_threshold_is_cutoff_compatible() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
        vescpkg_rs::WireByte::new(12)
    )));

    assert!(send(&mut state, &firmware, 0, TILT_TUNE_PACKET));
    assert_f32_eq!(
        state
            .config
            .speed_pushback_threshold()
            .as_kilometers_per_hour(),
        12.0
    );

    let mut extended = TILT_TUNE_PACKET.to_vec();
    extended.push(34);
    assert!(send(&mut state, &firmware, 0, &extended));
    assert_f32_eq!(
        state
            .config
            .speed_pushback_threshold()
            .as_kilometers_per_hour(),
        34.0
    );
}

#[test]
fn tune_other_republishes_the_imu_brake_settings() {
    use crate::package::test_support::FloatOutBoyPackageTestExt;
    use crate::package::threads::main_worker::FloatOutBoyMainWorker;
    let fw = FirmwareTest::new();
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
    let shared = pkg.shared();
    let prior = shared.main_to_imu_cfg.version();
    let mut packet = OTHER_TUNE_PACKET.to_vec();
    packet.push(2 << 2);
    let _ = pkg.dispatch_app_data(&packet);
    main.step().unwrap();
    let fast = shared.main_to_imu.try_read().unwrap();
    assert_ne!(fast.cfg_ver, prior);
    let cfg = shared
        .main_to_imu_cfg
        .try_read_at_version(fast.cfg_ver)
        .unwrap();
    assert_f32_eq!(cfg.brake_current.as_amps(), 12.5);
    assert_eq!(u8::from(cfg.parking_brake_mode), 2);
}

#[test]
fn tune_other_applies_startup_nose_and_input_settings_without_alerting() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();

    assert!(send(&mut state, &firmware, 0, OTHER_TUNE_PACKET,));

    let bytes = state.serialized_config();
    assert_eq!(&bytes[59..64], &[1, 0, 1, 1, 1]);
    assert_eq!(
        &bytes[87..102],
        &[
            0x13, 0x88, 0x07, 0xD0, 0x00, 0xFA, 0x01, 0x5E, 0x0F, 0xA0, 0x01, 0x2C, 2, 0x04, 0xB0
        ]
    );
    assert_eq!(
        &bytes[108..118],
        &[0x00, 0xC8, 0x05, 0xDC, 0x09, 0xC4, 7, 1, 1, 1]
    );
    assert_eq!(&bytes[119..121], &[0x04, 0xE2]);
    assert_eq!(bytes[248], 1);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn tune_other_decodes_cutoff_negative_variable_tilt_boundaries() {
    let firmware = FirmwareTest::new();

    for (encoded, expected_degrees) in [
        (35, 3.5),
        (100, 10.0),
        (101, -0.1),
        (110, -1.0),
        (u8::MAX, -10.0),
    ] {
        let mut state = new_state();
        let mut packet = OTHER_TUNE_PACKET.to_vec();
        packet[12] = encoded;

        assert!(send(&mut state, &firmware, 0, &packet));
        assert_f32_eq!(
            state.config.tiltback_variable_max().as_degrees(),
            expected_degrees
        );
    }
}

#[test]
fn integer_ki_and_torque_rules_preserve_edge_values_in_semantic_reads() {
    let firmware = FirmwareTest::new();

    for (encoded, expected) in [(0, 0.0), (1, 0.005), (2, 0.01)] {
        let mut state = new_state();
        let mut packet = vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RtTune.id(),
        ];
        let mut payload = [0; 16];
        payload[1] = encoded;
        packet.extend_from_slice(&payload);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(
            state.config.balance().ki().as_amps_per_degree_per_tick(),
            expected
        );
    }

    for encoded in 0..=15 {
        let mut state = new_state();
        let mut payload = [0; 16];
        payload[13] = encoded;
        let mut packet = vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RtTune.id(),
        ];
        packet.extend_from_slice(&payload);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(
            state.config.balance().torque_tilt_strength().value(),
            f32::from(encoded) * 0.03
        );
    }
}

#[test]
fn integer_tilt_constant_rules_preserve_guard_edges() {
    let firmware = FirmwareTest::new();
    let mut below = new_state();
    let baseline = below.config.tiltback_constant();
    apply_tune_packet(&mut below, &firmware, &other_tune_packet(79, 100));
    assert_eq!(below.config.tiltback_constant(), baseline);

    for (encoded, expected) in [(80, -10.0), (100, 0.0), (120, 10.0)] {
        let mut state = new_state();
        let mut packet = other_tune_packet(encoded, 0);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(state.config.tiltback_constant().as_degrees(), expected);

        packet[8] = 121;
        let mut guarded = new_state();
        let baseline = guarded.config.tiltback_constant();
        apply_tune_packet(&mut guarded, &firmware, &packet);
        assert_eq!(guarded.config.tiltback_constant(), baseline);
    }
}

#[test]
fn tilt_tune_zero_return_speed_preserves_existing_value() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    let expected = AngularVelocity::from_degrees_per_second(9.0);
    assert!(state.config.edit_via_wire(|editor| editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_RETURN_SPEED_FIELD,
        expected
    )));

    apply_tune_packet(
        &mut state,
        &firmware,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneTilt.id(),
            0,
            0,
            85,
            25,
            30,
        ],
    );

    assert_eq!(state.config.tiltback_return_speed(), expected);
}

#[test]
fn integer_variable_max_rules_preserve_edge_values() {
    let firmware = FirmwareTest::new();
    for (encoded, expected) in [
        (0, 0.0),
        (100, 10.0),
        (101, -0.1),
        (200, -10.0),
        (u8::MAX, -10.0),
    ] {
        let mut state = new_state();
        let packet = other_tune_packet(100, encoded);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(state.config.tiltback_variable_max().as_degrees(), expected);
    }
}

fn other_tune_packet(tilt_constant: u8, variable_max: u8) -> [u8; 14] {
    [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::TuneOther.id(),
        0,
        0,
        0,
        0,
        0,
        0,
        tilt_constant,
        0,
        0,
        0,
        variable_max,
        0,
    ]
}

fn apply_tune_packet(state: &mut FloatOutBoyPackageState, firmware: &FirmwareTest, packet: &[u8]) {
    assert!(send(state, firmware, 0, packet));
}

#[test]
fn tune_other_applies_cutoff_secondary_flags() {
    let firmware = FirmwareTest::new();

    for (flags, moving_faults_disabled, foot_beep_enabled, parking_brake_mode) in [
        (0b0000, false, false, FloatOutBoyParkingBrakeMode::ALWAYS),
        (0b0001, true, false, FloatOutBoyParkingBrakeMode::ALWAYS),
        (0b0010, false, true, FloatOutBoyParkingBrakeMode::ALWAYS),
        (0b0100, false, false, FloatOutBoyParkingBrakeMode::IDLE),
        (0b1000, false, false, FloatOutBoyParkingBrakeMode::NEVER),
        (0b1111, true, true, FloatOutBoyParkingBrakeMode::IDLE),
    ] {
        let mut state = new_state();
        let mut packet = OTHER_TUNE_PACKET.to_vec();
        packet.push(flags);

        assert!(send(&mut state, &firmware, 0, &packet));
        assert!(
            crate::config::FloatOutBoyConfigImage::from_serialized(&state.serialized_config())
                .is_some(),
            "flags {flags:#06b} must leave serialized config reloadable"
        );
        assert_eq!(
            state.config.faults().moving_faults_disabled(),
            moving_faults_disabled,
            "flags {flags:#06b}",
        );
        assert_eq!(
            state.config.foot_beep_enabled(),
            foot_beep_enabled,
            "flags {flags:#06b}",
        );
        assert_eq!(
            state.config.motor_control().parking_brake_mode(),
            parking_brake_mode,
            "flags {flags:#06b}",
        );
    }
}

#[test]
fn tune_other_input_requires_the_speed_byte_and_ignores_extensions() {
    let firmware = FirmwareTest::new();
    let apply = |extra: &[u8]| {
        let mut packet = OTHER_TUNE_PACKET[..14].to_vec();
        packet.extend_from_slice(extra);
        let mut state = new_state();
        apply_tune_packet(&mut state, &firmware, &packet);
        state.serialized_config()
    };
    assert_eq!(apply(&[]), apply(&[50]));
    assert_ne!(apply(&[]), apply(&[50, 0]));
    assert_eq!(apply(&[50, 0]), apply(&[50, 255]));
    assert_eq!(apply(&[50, 0, 7]), apply(&[50, 0, 7, 255]));
}

#[test]
fn tune_other_preserves_float_out_boy_payload_and_value_gates() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();
    let original_nose = state.serialized_config()[67..84].to_vec();

    assert!(!send(
        &mut state,
        &firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            1,
            2,
            3,
            4,
            5,
            121,
            6,
            7,
            8,
            9,
        ],
    ));

    assert!(send(
        &mut state,
        &firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            1,
            2,
            3,
            4,
            5,
            121,
            6,
            7,
            8,
            9,
            10,
        ],
    ));
    assert_eq!(&state.serialized_config()[67..84], original_nose);

    let original_input = state.serialized_config()[79..84].to_vec();
    assert!(send(
        &mut state,
        &firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            1,
            2,
            3,
            4,
            5,
            121,
            6,
            7,
            8,
            9,
            10,
            3,
            11,
        ],
    ));
    assert_eq!(&state.serialized_config()[79..84], original_input);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn tune_tilt_clamps_duty_pushback_threshold_above_one_hundred_percent() {
    let firmware = FirmwareTest::new();
    let mut state = new_state();

    for duty in [101_u8, 120, u8::MAX] {
        assert!(send(
            &mut state,
            &firmware,
            0,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::TuneTilt.id(),
                1,
                15,
                duty,
                25,
                30,
            ],
        ));
        assert_eq!(
            state.config.duty_pushback_threshold(),
            Ratio::from_ratio_const(1.0),
            "duty byte {duty} should clamp to 1.0"
        );
    }

    assert!(send(&mut state, &firmware, 0, TILT_TUNE_PACKET,));
    assert_eq!(
        state.config.duty_pushback_threshold(),
        Ratio::from_ratio_const(0.85)
    );
}

#[test]
fn all_tune_commands_preserve_reloadable_config_without_queuing_led_updates() {
    let firmware = FirmwareTest::new();
    let mut full_res_min_tc = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RtTune.id(),
    ];
    full_res_min_tc.extend_from_slice(&[0_u8; 94]);
    // Set atr.filter.time_constant (field 19, bytes 40..42 of payload) to minimum 0.01 s (10 ms).
    let tc_bytes = 10_i16.to_be_bytes();
    full_res_min_tc[2 + 40] = tc_bytes[0];
    full_res_min_tc[2 + 41] = tc_bytes[1];

    let mut cases: Vec<Vec<u8>> = vec![
        RUNTIME_TUNE_PACKET.to_vec(),
        full_res_min_tc,
        TILT_TUNE_PACKET.to_vec(),
        vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0x23,
            0x04,
            0x23,
            0x04,
        ],
        vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneDefaults.id(),
        ],
    ];
    for flags2 in 0_u8..16 {
        let mut other = OTHER_TUNE_PACKET.to_vec();
        other.push(flags2);
        cases.push(other);
    }

    let mut config = crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    let config = crate::config::FloatOutBoyConfigImage::from_serialized(&config).unwrap();
    for packet in cases {
        let mut state = new_state();
        state.replace_serialized_config_for_test(&config);
        assert!(send(&mut state, &firmware, 42, &packet));
        assert_eq!(
            state.internal_leds,
            super::internal_leds::InternalLedSharedState::default(),
            "tune packet cmd={} queued an LED update",
            packet[1]
        );
        assert!(
            crate::config::FloatOutBoyConfigImage::from_serialized(&state.serialized_config())
                .is_some(),
            "tune packet cmd={} must remain reloadable from EEPROM",
            packet[1]
        );
    }
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use super::*;
    use proptest::prelude::*;

    fn proptest_config() -> ProptestConfig {
        ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        }
    }

    proptest! {
        #![proptest_config(proptest_config())]

        #[test]
        fn tune_packets_keep_active_config_decodable_for_arbitrary_payloads(
            payload in prop::collection::vec(any::<u8>(), 0..=160),
            command_index in 0_usize..5,
        ) {
            let command = match command_index {
                0 => FloatOutBoyAppDataCommand::TuneDefaults,
                1 => FloatOutBoyAppDataCommand::RtTune,
                2 => FloatOutBoyAppDataCommand::TuneTilt,
                3 => FloatOutBoyAppDataCommand::TuneOther,
                _ => FloatOutBoyAppDataCommand::Booster,
            };
            let mut packet = vec![FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
            packet.extend_from_slice(&payload);
            let mut state = new_state();
            let _ = send(&mut state, &FirmwareTest::new(), 1, &packet);

            let bytes = state.serialized_config();
            prop_assert_eq!(&bytes[..4], &[0x19, 0x1a, 0x6c, 0x1b]);
            prop_assert!(crate::config::FloatOutBoyConfigImage::from_serialized(&bytes).is_some());
        }
    }
}
