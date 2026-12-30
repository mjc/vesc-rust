use super::{MainBytesCmd, MainCommand};
use crate::package::FloatOutBoyPackageState;
use crate::package::custom_config::{pack_rt_tune_full, unpack_rt_tune_full};
use crate::package::test_support::{
    FloatOutBoyPackageTestExt, board, default_float_out_boy_config_bytes, dispatch,
    editable_config_from_state, sample_all_data_payloads,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    FloatOutBoyRunState,
};
use std::vec::Vec;
use vescpkg_rs::test_support::{FirmwareTest, TestPackage};
use vescpkg_rs::{NoSlowIo, SignedRatio, SystemInstant};

impl super::FloatOutBoyAppData {
    pub(in crate::package) fn from_perms_for_test(perms: super::AppDataChannelPerms) -> Self {
        Self {
            lcm: super::lcm::LcmState::new(),
            lcm_synced_gen: 0,
            main_cmd_tx: perms.main_cmd_tx,
            lights_override_mask: 0,
            lights_override_value: 0,
            lights_cmd_seq: 0,
        }
    }
}

fn last_log(firmware: &FirmwareTest) -> Vec<u8> {
    let mut bytes = [0; 128];
    let len = firmware.copy_last_log(&mut bytes);
    bytes[..len].to_vec()
}

#[test]
fn main_commands_keep_only_the_inline_payload_prefix() {
    let long: Vec<u8> = (1_u8..=20).collect();
    assert!(matches!(
        MainCommand::bytes(MainBytesCmd::Flywheel, &long),
        MainCommand::Bytes {
            kind: MainBytesCmd::Flywheel,
            payload,
        } if payload.as_slice() == &long[..super::MAIN_BYTES_CMD_MAX_LEN]
    ));
    assert!(matches!(
        MainCommand::bytes(MainBytesCmd::TuneTilt, &[9, 8]),
        MainCommand::Bytes {
            kind: MainBytesCmd::TuneTilt,
            payload,
        } if payload.as_slice() == [9, 8]
    ));
}

#[test]
fn rt_tune_full_uses_packed_words_and_caps_payload_length() {
    let payload: Vec<u8> = (0_u8..100).collect();
    let mut words = vescpkg_rs::PackedWords::<{ super::RT_TUNE_FULL_WORDS }>::ZERO;
    pack_rt_tune_full(&payload, &mut words);

    let mut unpacked = [0; super::RT_TUNE_FULL_MAX_LEN];
    assert_eq!(
        unpack_rt_tune_full(&words, &mut unpacked),
        super::RT_TUNE_FULL_MAX_LEN
    );
    assert_eq!(unpacked.as_slice(), &payload[..super::RT_TUNE_FULL_MAX_LEN]);
}

fn package_reply(
    package: &TestPackage<crate::FloatOutBoyPackage>,
    packet: &[u8],
) -> Option<Vec<u8>> {
    package
        .dispatch_app_data(packet)?
        .as_bytes()
        .map(<[u8]>::to_vec)
}

fn started_package(
    firmware: &FirmwareTest,
    state: FloatOutBoyPackageState,
) -> TestPackage<crate::FloatOutBoyPackage> {
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("Float Out Boy package must start in host tests");
    package.with_state_mut(|installed| *installed = state);
    package
}

#[test]
fn app_data_callback_logs_exact_truncated_header_lengths_before_dispatch() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    for (packet, expected) in [
        (
            [].as_slice(),
            b"Received command data too short: 0 bytes.".as_slice(),
        ),
        (
            [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID].as_slice(),
            b"Received command data too short: 1 byte.".as_slice(),
        ),
        (
            [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID - 1, 0].as_slice(),
            b"Invalid Package ID: 100".as_slice(),
        ),
    ] {
        assert_eq!(dispatch(&mut state, &firmware, 0, packet), None);
        assert_eq!(last_log(&firmware), expected);
    }
}

#[test]
fn malformed_payloads_log_the_full_packet_length_without_touching_state() {
    use FloatOutBoyAppDataCommand as Command;

    for (command, len) in [
        (Command::Lock, 2),
        (Command::Handtest, 2),
        (Command::TuneOther, 13),
        (Command::TuneTilt, 6),
        (Command::GetAllData, 2),
        (Command::GetAllData, 4),
        (Command::Booster, 5),
        (Command::Booster, 260),
        (Command::Flywheel, 7),
    ] {
        let firmware = FirmwareTest::new();
        let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
        let before = state.clone();
        let mut packet = std::vec![0; len];
        packet[..2].copy_from_slice(&[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()]);
        assert_eq!(
            dispatch(&mut state, &firmware, 0, &packet),
            None,
            "{command:?}"
        );
        let expected = std::format!("Command data length incorrect: {len}");
        assert_eq!(last_log(&firmware), expected.as_bytes(), "{command:?}");
        assert_eq!(state, before, "{command:?}");
    }
}

#[test]
fn recorder_responses_and_reserved_debug_are_rejected_without_state_access() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    for command in [
        FloatOutBoyAppDataCommand::DataRecordHeader,
        FloatOutBoyAppDataCommand::DataRecordData,
        FloatOutBoyAppDataCommand::LcmDebug,
    ] {
        let packet = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
        let before = state.clone();
        assert_eq!(
            dispatch(&mut state, &firmware, 0, &packet),
            None,
            "{command:?}"
        );
        assert_eq!(state, before, "{command:?}");
    }
}

#[test]
fn handler_rejects_empty_and_sends_valid_packets() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    assert_eq!(dispatch(&mut state, &firmware, 0, &[]), None);

    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        1,
    ];
    let reply = dispatch(&mut state, &firmware, 0, &request).expect("GetAllData replies");
    assert_eq!(&reply[..3], &request);
}

#[test]
fn app_data_callback_dispatches_legacy_realtime_data_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let payloads = sample_all_data_payloads();
    let mut expected = [0_u8; 72];
    let expected_len = crate::protocol::encode_float_out_boy_get_realtime_data_response_into(
        &payloads,
        SignedRatio::from_ratio_const(0.0),
        0.0,
        &mut expected,
    )
    .expect("legacy realtime data fits in 72 bytes");
    let mut state = FloatOutBoyPackageState::new(payloads);
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetRtData.id(),
    ];

    assert_eq!(
        dispatch(&mut state, &firmware, 0, &request).as_deref(),
        Some(&expected[..expected_len])
    );
}

#[test]
fn app_data_callback_rejects_malformed_legacy_realtime_data_requests() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    for request in [
        &[][..],
        &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID][..],
        &[100, 1][..],
    ] {
        assert_eq!(dispatch(&mut state, &firmware, 0, request), None);
    }
}

#[test]
fn app_data_callback_routes_unified_remote_without_reply_and_rejects_removed_rc_move() {
    let firmware = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let command = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Remote.id(),
        127,
    ];

    assert_eq!(dispatch(&mut state, &firmware, 30_001, &command), None);
    assert_eq!(
        state.remote_input_for_test(),
        SignedRatio::from_ratio_const(1.0)
    );
    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            30_001,
            &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 7, 1, 40, 2, 42],
        ),
        None
    );
}

#[test]
fn app_data_callback_dispatches_without_main_loop_refresh_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);

    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeDataInternal.id(),
        0,
    ];
    assert!(dispatch(&mut state, &firmware, 0, &request).is_some());

    // Upstream `on_command_received` only dispatches app commands at
    // `third_party/float-out-boy/src/main.c:2143-2225`; READY engage and
    // IMU/motor refresh stay in `float_out_boy_thd` at `third_party/float-out-boy/src/main.c:772-1080`.
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
}

fn assert_real_config_restore_context(firmware: &FirmwareTest) {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    let persisted = editable_config_from_state(&state);
    state.replace_serialized_config_for_test(&crate::config::FloatOutBoyConfigImage::defaults());

    let _ = dispatch(
        &mut state,
        firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::CfgRestore.id(),
        ],
    );
    assert_eq!(&state.serialized_config(), persisted.as_bytes());
}

fn assert_real_config_save_context(firmware: &FirmwareTest) {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.make_parked_for_test(SystemInstant::from_ticks(0));
    state.initialize_time_epochs(SystemInstant::from_ticks(0));
    let expected = state.serialized_config();

    let _ = dispatch(
        &mut state,
        firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::CfgSave.id(),
        ],
    );

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<320>())
        .expect("config save must write the complete EEPROM image");
    assert_eq!(&persisted[..expected.len()], &expected);
}

fn assert_real_lock_context(firmware: &FirmwareTest) {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    state.make_parked_for_test(SystemInstant::from_ticks(0));

    let _ = dispatch(
        &mut state,
        firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Lock.id(),
            1,
        ],
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled
    );
}

fn assert_real_handtest_restore_context(firmware: &FirmwareTest) {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    assert_eq!(
        state.prepare_handtest_command(&[1]),
        super::super::state::ModeCommandOutcome::Applied
    );

    let _ = dispatch(
        &mut state,
        firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Handtest.id(),
            0,
        ],
    );
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

fn assert_real_flywheel_restore_context(firmware: &FirmwareTest) {
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    assert_eq!(
        state.prepare_flywheel_command(&[0x81, 90, 50, 30, 20, 1]),
        super::super::state::ModeCommandOutcome::Applied
    );

    let _ = dispatch(
        &mut state,
        firmware,
        0,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Flywheel.id(),
            0x80,
            0,
            0,
            0,
            0,
            0,
        ],
    );
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

#[test]
fn effectful_app_data_commands_persist_restore_and_lock_state() {
    let firmware = FirmwareTest::new();

    assert_real_config_save_context(&firmware);
    assert_real_config_restore_context(&firmware);
    assert_real_lock_context(&firmware);
    assert_real_handtest_restore_context(&firmware);
    assert_real_flywheel_restore_context(&firmware);
}

#[test]
fn tune_packets_apply_in_sequence() {
    let firmware = FirmwareTest::new();
    let packets = [
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneDefaults.id(),
        ][..],
        &[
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
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneTilt.id(),
            1,
            15,
            85,
            25,
            30,
        ],
        &[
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
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0xA3,
            0x04,
            0x21,
            0xF2,
        ],
    ];
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let before = state.clone();
    for packet in packets {
        assert_eq!(dispatch(&mut state, &firmware, 0, packet), None);
    }
    assert_ne!(state, before);
}

#[test]
fn app_data_callback_encodes_alerts_list() {
    let firmware = FirmwareTest::new().with_firmware_fault(vescpkg_rs::FirmwareFault::Active(
        vescpkg_rs::FirmwareFaultId::OverTemperatureFet,
    ));
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    state.refresh_runtime_state(
        firmware.telemetry(),
        &firmware.imu(),
        SystemInstant::from_ticks(42),
    );
    let mut expected_state = state.clone();
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::AlertsList.id(),
    ];
    let expected =
        dispatch(&mut expected_state, &firmware, 0, &request).expect("alerts list replies");

    assert_eq!(
        dispatch(&mut state, &firmware, 0, &request).as_deref(),
        Some(expected.as_slice())
    );
}

fn assert_query_callback_cases(
    firmware: &FirmwareTest,
    state: &mut FloatOutBoyPackageState,
    cases: &[(&[u8], bool)],
) {
    for &(packet, expects_reply) in cases {
        assert_eq!(
            dispatch(state, firmware, 0, packet).is_some(),
            expects_reply,
            "packet={packet:?}"
        );
    }
}

fn phased_query_test_firmware() -> FirmwareTest {
    let firmware = FirmwareTest::new()
        .with_input_voltage_and_temperatures(
            vescpkg_rs::InputVoltage::new(vescpkg_rs::Voltage::from_volts(74.5)),
            vescpkg_rs::MosfetTemperature::new(vescpkg_rs::Temperature::from_degrees_celsius(43.2)),
            vescpkg_rs::MotorTemperature::new(vescpkg_rs::Temperature::from_degrees_celsius(54.1)),
        )
        .with_battery_level_remaining(vescpkg_rs::WattHoursRemaining::new(
            vescpkg_rs::Energy::from_watt_hours(180.0),
        ));
    firmware.set_gnss_available(true);
    firmware
}

#[test]
fn query_app_data_callbacks_preserve_wire_bytes_with_minimal_state_phases() {
    let firmware = phased_query_test_firmware();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    let mut selected_with_gnss = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeData.id(),
        0,
    ];
    selected_with_gnss.extend_from_slice(&0xffff_u32.to_be_bytes());
    selected_with_gnss.extend_from_slice(&(1_u32 << 9).to_be_bytes());

    let p = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    let cases: [(&[u8], bool); 11] = [
        (&[p, FloatOutBoyAppDataCommand::PrintInfo.id()], false),
        (&[p, FloatOutBoyAppDataCommand::Experiment.id()], false),
        (
            &[p, FloatOutBoyAppDataCommand::RealtimeDataInternalIds.id()],
            true,
        ),
        (&[p, FloatOutBoyAppDataCommand::Info.id(), 1], true),
        (&[p, FloatOutBoyAppDataCommand::Info.id(), 2], true),
        (&[p, FloatOutBoyAppDataCommand::GetRtData.id()], true),
        (
            &[p, FloatOutBoyAppDataCommand::RealtimeDataInternal.id()],
            true,
        ),
        (selected_with_gnss.as_slice(), true),
        (&[p, FloatOutBoyAppDataCommand::GetAllData.id(), 1], true),
        (&[p, FloatOutBoyAppDataCommand::GetAllData.id(), 2], true),
        (&[p, FloatOutBoyAppDataCommand::GetAllData.id(), 3], true),
    ];

    assert_query_callback_cases(&firmware, &mut state, &cases);
}

#[test]
fn lcm_app_data_callbacks_preserve_wire_bytes_with_minimal_state_phases() {
    let firmware = phased_query_test_firmware();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    state.set_lcm_hardware_mode_for_test(crate::leds::FloatOutBoyLedMode::External);
    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            0,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::LcmLightCtrl.id(),
                50,
                25,
                10,
                0xaa,
                0xbb,
            ],
        ),
        None
    );

    let p = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    let cases: [(&[u8], bool); 5] = [
        (&[p, FloatOutBoyAppDataCommand::LcmLightInfo.id()], true),
        (&[p, FloatOutBoyAppDataCommand::LcmDeviceInfo.id()], true),
        (&[p, FloatOutBoyAppDataCommand::LcmGetBattery.id()], true),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                1,
                0,
            ],
            true,
        ),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::LcmPoll.id(),
                b'b',
                b'o',
                b'a',
                b'r',
                b'd',
                0,
            ],
            true,
        ),
    ];

    assert_query_callback_cases(&firmware, &mut state, &cases);
}

#[test]
fn query_app_data_early_rejections_and_fault_fast_path_skip_state() {
    let firmware = FirmwareTest::new().with_firmware_fault(vescpkg_rs::FirmwareFault::Active(
        vescpkg_rs::FirmwareFaultId::AbsoluteOverCurrent,
    ));
    firmware.set_gnss_available(false);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            0,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::RealtimeData.id(),
                0,
                0,
            ],
        ),
        None
    );

    let mut gnss_selected = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeData.id(),
        0,
    ];
    gnss_selected.extend_from_slice(&0_u32.to_be_bytes());
    gnss_selected.extend_from_slice(&(1_u32 << 9).to_be_bytes());
    assert_eq!(dispatch(&mut state, &firmware, 0, &gnss_selected), None);

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            0,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::GetAllData.id(),
            ],
        ),
        None
    );

    let expected_fault = crate::protocol::encode_float_out_boy_all_data_fault_response(
        vescpkg_rs::FirmwareFaultId::AbsoluteOverCurrent.wire_code(),
    );
    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            0,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::GetAllData.id(),
                1,
            ],
        )
        .as_deref(),
        Some(expected_fault.as_slice())
    );
}

#[test]
fn recorder_reports_missing_request_fields_and_unavailable_storage() {
    let firmware = FirmwareTest::new();
    let package = started_package(
        &firmware,
        board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal),
    );
    let assert_rejected =
        |package: &TestPackage<crate::FloatOutBoyPackage>, payload: &[u8], message: &str| {
            let mut request = std::vec![
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::DataRecord.id()
            ];
            request.extend_from_slice(payload);
            assert_eq!(package_reply(package, &request), None);
            assert_eq!(last_log(&firmware), message.as_bytes());
        };
    for (payload, message) in [
        (&[1][..], "Data Record request missing data."),
        (&[1, 4][..], "Data Record request missing value, length: 2"),
        (
            &[2, 2, 0, 0, 0][..],
            "Data Record request missing offset, length: 5",
        ),
    ] {
        assert_rejected(&package, payload, message);
    }
    package
        .shared()
        .stop_data_recorder(&mut NoSlowIo::new_for_test());
    for payload in [&[1, 0][..], &[1]] {
        assert_rejected(&package, payload, "Data Record not supported.");
    }
}

#[test]
fn data_recorder_status_reply_preserves_wire_bytes() {
    let firmware = FirmwareTest::new();
    let package = started_package(
        &firmware,
        board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal),
    );
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecord.id(),
        1,
        1,
        1,
    ];

    assert_eq!(
        package_reply(&package, &request),
        Some(std::vec![101, 41, 1, 0b111, 1, 0, 3])
    );
}

#[test]
fn data_recorder_callback_preserves_header_and_paged_data() {
    let firmware = FirmwareTest::new();
    let package = started_package(
        &firmware,
        board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal),
    );
    let mut enable = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecord.id(),
        1,
        1,
        1,
    ];
    let _ = package_reply(&package, &enable);
    for timestamp in 1..=24 {
        let now = SystemInstant::from_ticks(timestamp);
        let (ride, frame) = package.with_state(|state| {
            (
                state.ride_telemetry_snapshot(),
                state.recorder_sample_frame_for_test(now),
            )
        });
        package
            .shared()
            .sample_data_recorder(now, &ride, frame, &mut NoSlowIo::new_for_test());
    }
    enable[4] = 0;
    let _ = package_reply(&package, &enable);

    let header = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecord.id(),
        2,
        1,
    ];
    let reply = package_reply(&package, &header).expect("header reply");
    assert_eq!(reply.len(), 188);
    assert_eq!(&reply[..6], &[101, 42, 0, 0, 0, 24]);

    for (offset, expected_len, first_timestamp, last_timestamp) in
        [(0_u32, 501_usize, 1_u32, 15_u32), (15, 303, 16, 24)]
    {
        let offset = offset.to_be_bytes();
        let request = [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::DataRecord.id(),
            2,
            2,
            offset[0],
            offset[1],
            offset[2],
            offset[3],
        ];
        let reply = package_reply(&package, &request).expect("data reply");
        assert_eq!(reply.len(), expected_len);
        assert_eq!(
            &reply[..6],
            &[101, 43, offset[0], offset[1], offset[2], offset[3]]
        );
        assert_eq!(&reply[6..10], &first_timestamp.to_be_bytes());
        let last_sample_timestamp = expected_len - 33;
        assert_eq!(
            &reply[last_sample_timestamp..last_sample_timestamp + 4],
            &last_timestamp.to_be_bytes()
        );
    }

    let past_end = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecord.id(),
        2,
        2,
        0,
        0,
        0,
        24,
    ];
    assert_eq!(
        package_reply(&package, &past_end),
        Some(std::vec![101, 43, 0, 0, 0, 24])
    );
}

#[test]
fn data_recorder_callback_suppresses_empty_and_unavailable_replies() {
    for unavailable in [false, true] {
        let firmware = FirmwareTest::new();
        let package = started_package(
            &firmware,
            board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal),
        );
        if unavailable {
            package
                .shared()
                .stop_data_recorder(&mut NoSlowIo::new_for_test());
        }
        let empty_data = [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::DataRecord.id(),
            2,
            2,
            0,
            0,
            0,
            0,
        ];
        assert_eq!(package_reply(&package, &empty_data), None);
        if unavailable {
            let unavailable_status = [
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::DataRecord.id(),
                1,
                0,
            ];
            assert_eq!(package_reply(&package, &unavailable_status), None);
        }
    }
}
