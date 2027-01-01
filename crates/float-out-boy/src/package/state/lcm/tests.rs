use super::*;
use crate::package::RideData;
use crate::package::test_support::send_app_data_reply;
use crate::package::test_support::{dispatch_with_telemetry as capture, send};
use crate::protocol::FloatOutBoyRunState;
use std::vec::Vec;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn brightness_stays_within_percent_bounds_for_ratio_inputs() {
    assert_eq!(brightness_from_ratio_clamped(-0.5), 0);
    assert_eq!(brightness_from_ratio_clamped(0.375), 37);
    assert_eq!(brightness_from_ratio_clamped(1.5), 100);
}

#[test]
fn lcm_sync_word_round_trips_all_fields_and_consumes_updates_once() {
    let cases = [
        LcmSyncSnapshot::default(),
        LcmSyncSnapshot {
            riding_brightness: 100,
            idle_brightness: 42,
            status_brightness: 77,
            external_leds_enabled: true,
            lights_off_when_lifted: false,
            pending: true,
        },
        LcmSyncSnapshot {
            riding_brightness: u8::MAX,
            idle_brightness: 128,
            status_brightness: 1,
            external_leds_enabled: false,
            lights_off_when_lifted: true,
            pending: true,
        },
    ];

    for expected in cases {
        let word = vescpkg_rs::AtomicPacked::new(expected);
        assert_eq!(word.load(), expected);
        assert_eq!(LcmSyncSnapshot::unpack(word.raw()), expected);
    }

    let word = vescpkg_rs::AtomicPacked::<LcmSyncSnapshot>::default();
    word.store(cases[1]);
    assert_eq!(word.swap(LcmSyncSnapshot::default()), cases[1]);
    assert!(!word.load().pending);
}

fn external_state() -> FloatOutBoyPackageState {
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::External);
    state
}

fn dispatch(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    packet: &[u8],
) -> Vec<u8> {
    let (handled, response) = send_app_data_reply(
        state,
        firmware.telemetry(),
        vescpkg_rs::SystemInstant::from_ticks(0),
        packet,
    );
    assert!(handled);
    response
}

struct LcmSession {
    shared: FloatOutBoyShared,
    app_data: crate::package::FloatOutBoyAppData,
    tokens: crate::package::FloatOutBoyStartTokens,
}

impl LcmSession {
    fn new(state: FloatOutBoyPackageState) -> Self {
        let (shared, _imu_perms, app_perms, tokens) =
            FloatOutBoyShared::from_state_with_perms_for_test(state);
        Self {
            shared,
            app_data: crate::package::FloatOutBoyAppData::from_perms_for_test(app_perms),
            tokens,
        }
    }

    fn send(&mut self, firmware: &FirmwareTest, packet: &[u8]) -> (bool, Vec<u8>) {
        let mut effects = vescpkg_rs::FirmwareEffects::new_for_test();
        let mut response = [0; vescpkg_rs::MAX_APP_DATA_PAYLOAD_LEN];
        let mut reply = AppDataReply::new_for_test(&mut response);
        let telemetry = firmware.telemetry();
        let mut now = || vescpkg_rs::SystemInstant::from_ticks(0);
        let handled = crate::package::app_data::dispatch_app_data(
            &mut self.app_data,
            &self.shared,
            &mut crate::package::app_data::AppDataDispatch {
                fw: *firmware.firmware(),
                io: &mut effects,
                telemetry: &telemetry,
                now: &mut now,
            },
            &mut reply,
            packet,
        );
        crate::package::threads::flush_main_inputs_for_test(
            &self.shared,
            &mut self.tokens.main_seed,
            &effects,
            vescpkg_rs::SystemInstant::from_ticks(0),
        );
        (
            handled,
            reply.staged_bytes().map(<[u8]>::to_vec).unwrap_or_default(),
        )
    }

    fn dispatch(&mut self, firmware: &FirmwareTest, packet: &[u8]) -> Vec<u8> {
        let (handled, response) = self.send(firmware, packet);
        assert!(handled);
        response
    }

    fn with_state_mut<R>(&mut self, f: impl FnOnce(&mut FloatOutBoyPackageState) -> R) -> R {
        self.shared.with_state_mut(f)
    }

    fn with_state<R>(&self, f: impl FnOnce(&FloatOutBoyPackageState) -> R) -> R {
        self.shared.with_state(f)
    }
}

#[test]
fn lcm_dispatch_recognizes_exactly_its_six_refloat_commands() {
    let firmware = FirmwareTest::new();

    for command_id in 0..=u8::MAX {
        let mut state = external_state();
        let command = FloatOutBoyAppDataCommand::try_from(command_id);
        let expected_lcm = matches!(
            command,
            Ok(FloatOutBoyAppDataCommand::LightsControl
                | FloatOutBoyAppDataCommand::LcmPoll
                | FloatOutBoyAppDataCommand::LcmLightInfo
                | FloatOutBoyAppDataCommand::LcmLightCtrl
                | FloatOutBoyAppDataCommand::LcmDeviceInfo
                | FloatOutBoyAppDataCommand::LcmGetBattery)
        );
        if !expected_lcm {
            continue;
        }
        let (handled, reply) = capture(
            &mut state,
            firmware.telemetry(),
            &mut || vescpkg_rs::SystemInstant::from_ticks(0),
            &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command_id],
        );
        assert!(handled, "command {command_id}");
        assert_eq!(
            reply.is_some(),
            command != Ok(FloatOutBoyAppDataCommand::LcmLightCtrl),
            "command {command_id}"
        );
    }

    for packet in [&[][..], &[101][..], &[100, 24][..]] {
        let mut state = external_state();
        assert!(!send(&mut state, &firmware, 0, packet));
    }
}

#[test]
fn every_lcm_response_starts_with_the_refloat_package_and_command_ids() {
    let mut state = external_state();
    let firmware = FirmwareTest::new();
    for command in [
        FloatOutBoyAppDataCommand::LcmLightInfo,
        FloatOutBoyAppDataCommand::LcmDeviceInfo,
    ] {
        let header = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
        assert!(dispatch(&mut state, &firmware, &header).starts_with(&header));
    }
}

#[test]
fn light_info_and_lights_control_match_refloat_wire_contract() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()]
        ),
        [101, 25, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                3,
                3,
            ]
        ),
        [101, 20, 3]
    );
}

#[test]
fn startup_lights_control_reflects_serialized_led_flags() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LightsControl.id()]
        ),
        [101, 20, 3]
    );
}

#[test]
fn external_lcm_configuration_uses_serialized_led_brightness_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut config = state.serialized_config();
    config[232] = crate::leds::FloatOutBoyLedMode::External.id();
    assert!(state.store_serialized_config(&config));

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()]
        ),
        [101, 25, 3, 50, 50, 20, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn external_lights_follow_the_active_brightness_channels() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::default();
    let mut config = state.serialized_config();
    config[232] = FloatOutBoyLedMode::Both.id();
    for (offset, value) in [(187, 3300_u16), (201, 7600), (214, 1200), (216, 6200)] {
        config[offset..offset + 2].copy_from_slice(&value.to_be_bytes());
    }
    assert!(state.store_serialized_config(&config));
    let mut session = LcmSession::new(state);
    for (flags, expected) in [(3, [76, 33, 62]), (1, [33, 33, 12]), (0, [0; 3])] {
        session.dispatch(
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                3,
                flags,
            ],
        );
        let reply = session.dispatch(
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()],
        );
        assert_eq!(
            reply,
            [
                101,
                25,
                3,
                expected[0],
                expected[1],
                expected[2],
                0,
                0,
                0,
                0,
                0,
                0
            ]
        );
    }
}

#[test]
fn lights_control_is_temporary_across_later_config_writes() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut config = state.serialized_config();
    config[232] = crate::leds::FloatOutBoyLedMode::External.id();
    assert!(state.store_serialized_config(&config));
    let mut session = LcmSession::new(state);

    assert_eq!(
        session.dispatch(
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                3,
                0
            ]
        ),
        [101, 20, 0]
    );
    assert!(session.with_state(|s| s.config.leds_enabled()));
    assert!(session.with_state(|s| s.config.headlights_enabled()));

    config[137] = 40;
    session.with_state_mut(|s| assert!(s.store_serialized_config(&config)));
    assert_eq!(
        session.dispatch(
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LightsControl.id()]
        ),
        [101, 20, 0]
    );
    assert_eq!(
        session.dispatch(
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()]
        ),
        [101, 25, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn lights_control_partial_mask_tracks_unoverridden_config_field() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let mut config = state.serialized_config();
    config[232] = crate::leds::FloatOutBoyLedMode::External.id();
    assert!(state.store_serialized_config(&config));
    let mut session = LcmSession::new(state);

    assert_eq!(
        session.dispatch(
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                1,
                0
            ]
        ),
        [101, 20, 2]
    );

    config[181] = 0;
    session.with_state_mut(|s| assert!(s.store_serialized_config(&config)));
    assert_eq!(
        session.dispatch(
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LightsControl.id()]
        ),
        [101, 20, 0]
    );
}

#[test]
fn lights_control_preserves_live_internal_renderer_state_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(
        crate::package::test_support::sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        ),
    );
    state.all_data_payloads =
        state
            .all_data_payloads
            .with_footpad(crate::protocol::FloatOutBoyFootpadSample::new(
                vescpkg_rs::Voltage::ZERO,
                vescpkg_rs::Voltage::ZERO,
                crate::protocol::FloatOutBoyFootpadState::None,
            ));
    let mut config = state.serialized_config();
    config[232] = crate::leds::FloatOutBoyLedMode::Both.id();
    assert!(state.store_serialized_config(&config));
    let mut owner = crate::package::state::FloatOutBoyInternalLedOwner::new();
    let now = vescpkg_rs::SystemInstant::from_ticks(10_000);
    state.start_internal_led_confirmation(now);
    let snapshot = state.take_internal_led_step(&owner, now);
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 1.0);
    state.finish_internal_led_step(outcome);
    let headlights = owner.config_for_test().unwrap().headlights_on;

    dispatch(
        &mut state,
        &firmware,
        &[
            101,
            FloatOutBoyAppDataCommand::LightsControl.id(),
            0,
            0,
            0,
            2,
            u8::from(!headlights),
        ],
    );

    let snapshot =
        state.take_internal_led_step(&owner, vescpkg_rs::SystemInstant::from_ticks(10_333));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 1.0333);
    state.finish_internal_led_step(outcome);
    assert_ne!(owner.config_for_test().unwrap().headlights_on, headlights);
    assert_eq!(owner.confirmation_start_for_test(), Some(1.0));
}

#[test]
fn light_control_payload_is_forwarded_once_by_poll_and_device_info_echoes_name() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());

    assert!(
        session
            .send(&firmware, &[101, 26, 10, 20, 30, 0xaa, 0x55])
            .0
    );

    let first = session.dispatch(&firmware, &[101, 24, b'L', b'C', b'M', 0]);
    assert_eq!(&first[..2], &[101, 24]);
    assert_eq!(&first[11..], &[10, 20, 30, 0xaa, 0x55]);

    let second = session.dispatch(&firmware, &[101, 24]);
    assert_eq!(second.len(), 14);
    assert_eq!(
        session.dispatch(&firmware, &[101, 27]),
        [101, 27, b'L', b'C', b'M', 0]
    );
}

#[test]
fn lcm_name_reserves_its_final_wire_byte_for_a_terminator() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());
    let mut poll = vec![101, 24];
    poll.extend(b'A'..=b'T');

    session.dispatch(&firmware, &poll);

    let response = session.dispatch(&firmware, &[101, 27]);
    assert_eq!(&response[..2], &[101, 27]);
    assert_eq!(&response[2..21], &(b'A'..=b'S').collect::<Vec<_>>());
    assert_eq!(response[21], 0);
}

#[test]
fn lcm_light_control_clamps_all_brightness_channels_to_percent() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());

    session.dispatch(&firmware, &[101, 26, 101, 200, u8::MAX]);

    assert_eq!(
        session.dispatch(&firmware, &[101, 25]),
        [101, 25, 3, 100, 100, 100, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn valid_lcm_light_control_without_extra_bytes_clears_pending_payload() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());

    session.dispatch(&firmware, &[101, 26, 10, 20, 30, 0xaa, 0x55]);
    session.dispatch(&firmware, &[101, 26, 40, 50, 60]);

    let response = session.dispatch(&firmware, &[101, 24]);
    assert_eq!(response.len(), 14);
    assert_eq!(&response[11..14], &[40, 50, 60]);
}

#[test]
fn light_control_relay_is_safely_capped_at_refloats_64_byte_storage() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());
    let mut command = vec![101, 26, 10, 20, 30];
    command.extend(0_u8..70);

    assert!(session.send(&firmware, &command).0);

    let response = session.dispatch(&firmware, &[101, 24]);
    assert_eq!(response.len(), 14 + MAX_LCM_PAYLOAD_LENGTH);
    assert_eq!(&response[14..], &(0_u8..64).collect::<Vec<_>>());
}

#[test]
fn refloat_reserved_lcm_debug_command_remains_undispatched() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();
    let (handled, reply) = capture(
        &mut state,
        firmware.telemetry(),
        &mut || vescpkg_rs::SystemInstant::from_ticks(0),
        &[101, FloatOutBoyAppDataCommand::LcmDebug.id()],
    );
    assert!(!handled);
    assert!(reply.is_none());
}

#[test]
fn shorter_lcm_name_replaces_the_previous_name_without_a_stale_suffix() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());

    session.dispatch(&firmware, &[101, 24, b'L', b'O', b'N', b'G', 0]);
    session.dispatch(&firmware, &[101, 24, b'N']);

    assert_eq!(session.dispatch(&firmware, &[101, 27]), [101, 27, b'N', 0]);
}

#[test]
fn lcm_name_stops_at_nul_and_reserves_a_terminator_at_refloats_twenty_byte_limit() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());

    session.dispatch(&firmware, &[101, 24, b'A', 0, b'B']);
    assert_eq!(session.dispatch(&firmware, &[101, 27]), [101, 27, b'A', 0]);

    let max_len = u8::try_from(MAX_LCM_NAME_LENGTH).expect("max LCM name length fits in u8");
    let mut poll = vec![101, 24];
    poll.extend(1_u8..=max_len + 1);
    session.dispatch(&firmware, &poll);
    let mut expected = vec![101, 27];
    expected.extend(1_u8..max_len);
    expected.push(0);
    assert_eq!(session.dispatch(&firmware, &[101, 27]), expected);
}

#[test]
fn battery_response_uses_float32_auto_and_disabled_lcm_stays_minimal() {
    let values = crate::package::test_support::sample_reply_telemetry();
    let firmware = FirmwareTest::new().with_ride_totals(
        values.odometer(),
        values.discharged_charge(),
        values.charged_charge(),
        values.discharged_energy(),
        values.charged_energy(),
        vescpkg_rs::BatteryLevel::from_fraction(0.5),
    );
    let mut state = external_state();
    assert_eq!(
        dispatch(&mut state, &firmware, &[101, 29]),
        [101, 29, 0x3f, 0, 0, 0]
    );

    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::Off);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 29]), [101, 29]);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 27]), [101, 27]);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 25]), [101, 25, 0]);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 24]), [101, 24]);
}

#[test]
fn battery_reads_published_led_mode_while_state_is_locked() {
    use crate::package::FloatOutBoyShared;
    use vescpkg_rs::{AppDataReply, MAX_APP_DATA_PAYLOAD_LEN};

    let firmware = FirmwareTest::new();
    let shared = FloatOutBoyShared::from_state_for_test(external_state());
    let mut response = [0; MAX_APP_DATA_PAYLOAD_LEN];
    let mut reply = AppDataReply::new_for_test(&mut response);

    let handled = shared.with_state(|_| super::battery(&shared, firmware.telemetry(), &mut reply));

    assert!(handled);
    let bytes = reply.staged_bytes().unwrap_or_default();
    assert_eq!(bytes.get(..2), Some(&[101, 29][..]));
    assert_eq!(bytes.len(), 6);
}

#[test]
fn device_info_empty_and_unterminated_storage_emit_single_nul() {
    let firmware = FirmwareTest::new();
    let mut session = LcmSession::new(external_state());

    assert_eq!(session.dispatch(&firmware, &[101, 27]), [101, 27, 0]);

    let mut poll = vec![101, 24];
    poll.extend([b'Z'; MAX_LCM_NAME_LENGTH + 1]);
    session.dispatch(&firmware, &poll);
    let mut expected = vec![101, 27];
    expected.extend(core::iter::repeat_n(b'Z', MAX_LCM_NAME_LENGTH - 1));
    expected.push(0);
    assert_eq!(session.dispatch(&firmware, &[101, 27]), expected);
    session.dispatch(&firmware, &[101, 24, b'A', 0, b'B']);
    assert_eq!(session.dispatch(&firmware, &[101, 27]), [101, 27, b'A', 0]);
    session.dispatch(&firmware, &[101, 24, 0]);
    assert_eq!(session.dispatch(&firmware, &[101, 27]), [101, 27, 0]);
}

#[test]
fn lights_control_response_matches_refloat_golden_bytes() {
    assert_eq!(encode_lights_control_response(false, false), [101, 20, 0]);
    assert_eq!(encode_lights_control_response(true, false), [101, 20, 1]);
    assert_eq!(encode_lights_control_response(false, true), [101, 20, 2]);
    assert_eq!(encode_lights_control_response(true, true), [101, 20, 3]);
}

#[test]
fn poll_rounds_signed_fields_and_appends_opaque_relay_once() {
    let mut state = FloatOutBoyPackageState::new(
        crate::package::test_support::sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Handtest,
        ),
    );
    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::External);
    let mut session = LcmSession::new(state);
    let firmware = |rpm, amps, volts| {
        use vescpkg_rs::{
            Current, DutyCycle, ElectricalSpeed, FirmwareFault, FirmwareFaultId, InputCurrent,
            InputVoltage, Rpm, SignedRatio, Speed, TotalMotorCurrent, VehicleSpeed, Voltage,
        };
        FirmwareTest::new()
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(rpm)),
                VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
                TotalMotorCurrent::new(Current::ZERO),
                InputCurrent::new(Current::ZERO),
                DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
            )
            .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet))
            .with_battery_current_unfiltered(InputCurrent::new(Current::from_amps(amps)))
            .with_input_voltage(InputVoltage::new(Voltage::from_volts(volts)))
    };
    session.dispatch(
        &firmware(0.0, 0.0, 0.0),
        &[101, 26, 200, 0, 50, 36, 101, 24, 0],
    );
    assert_eq!(
        session.dispatch(&firmware(-1499.5, 9.5, 75.16), &[101, 24]),
        [
            101, 24, 0xb1, 5, 25, 0xfa, 0x24, 0, 10, 2, 0xf0, 100, 0, 50, 36, 101, 24, 0
        ]
    );
    assert_eq!(
        session.dispatch(&firmware(-40_000.0, 40_000.0, -0.15), &[101, 24]),
        [
            101, 24, 0xb1, 5, 25, 0x80, 0, 0x7f, 0xff, 0xff, 0xfe, 100, 0, 50
        ]
    );
}

#[test]
fn lcm_poll_uses_filtered_duty_and_unfiltered_battery_current_like_refloat() {
    let firmware = FirmwareTest::new()
        .with_runtime_motor(
            vescpkg_rs::ElectricalSpeed::new(vescpkg_rs::Rpm::ZERO),
            vescpkg_rs::VehicleSpeed::new(vescpkg_rs::Speed::from_meters_per_second(0.0)),
            vescpkg_rs::TotalMotorCurrent::new(vescpkg_rs::Current::ZERO),
            vescpkg_rs::InputCurrent::new(vescpkg_rs::Current::from_amps(5.0)),
            vescpkg_rs::DutyCycle::new(vescpkg_rs::SignedRatio::from_ratio_const(0.88)),
        )
        .with_battery_current_unfiltered(vescpkg_rs::InputCurrent::new(
            vescpkg_rs::Current::from_amps(19.0),
        ));
    let mut state = FloatOutBoyPackageState::new(
        crate::package::test_support::sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        )
        .with_duty_cycle(vescpkg_rs::DutyCycle::new(
            vescpkg_rs::SignedRatio::from_ratio_const(0.31),
        )),
    );
    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::External);

    let poll = dispatch(&mut state, &firmware, &[101, 24]);
    // Byte 4 is EMA-filtered duty (31%), not instantaneous telemetry duty (88%).
    assert_eq!(poll[4], 31);
    // Bytes 7..9 are unfiltered battery current (19 A), not filtered battery current (5 A).
    assert_eq!(i16::from_be_bytes([poll[7], poll[8]]), 19);
}

#[test]
fn standalone_lcm_state_handles_direct_config_control_and_replies() {
    use vescpkg_rs::{AppDataReply, MAX_APP_DATA_PAYLOAD_LEN};

    let firmware = FirmwareTest::new();
    let ride = RideData::default();
    let mut lcm = LcmState::new();

    let mut sync = LcmSyncSnapshot {
        riding_brightness: 15,
        idle_brightness: 25,
        status_brightness: 150,
        pending: true,
        ..LcmSyncSnapshot::default()
    };
    assert!(lcm.sync(sync).is_none());
    assert_eq!(lcm.brightness, [0; 3]);
    sync.external_leds_enabled = true;
    assert_eq!(lcm.sync(sync).unwrap().state.brightness, [15, 25, 100]);
    sync.status_brightness = 35;
    assert_eq!(lcm.sync(sync).unwrap().state.brightness, [15, 25, 35]);

    let mut response = [0; MAX_APP_DATA_PAYLOAD_LEN];
    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(encode_light_info_reply(None, &mut reply));
    assert_eq!(reply.staged_bytes(), Some(&[101, 25, 0][..]));

    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(encode_light_info_reply(
        lcm.sync(LcmSyncSnapshot::default()).as_ref(),
        &mut reply
    ));
    assert_eq!(
        reply.staged_bytes(),
        Some(&[101, 25, 3, 15, 25, 35, 0, 0, 0, 0, 0, 0][..])
    );

    lcm.sync(LcmSyncSnapshot::default())
        .unwrap()
        .apply_light_control(&[90, 80, 150, 0xde, 0xad]);
    assert_eq!(lcm.brightness, [90, 80, 100]);

    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(encode_disabled_poll_reply(&mut reply));
    assert_eq!(reply.staged_bytes(), Some(&[101, 24][..]));
    assert!(lcm.name.is_empty());

    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(
        lcm.sync(LcmSyncSnapshot::default())
            .unwrap()
            .encode_poll_reply(&ride, 0, b"LCM\0EXTRA", firmware.telemetry(), &mut reply,)
    );
    let first = reply.staged_bytes().expect("first poll reply");
    assert_eq!(&first[..2], &[101, 24]);
    assert_eq!(&first[11..], &[90, 80, 100, 0xde, 0xad]);

    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(
        lcm.sync(LcmSyncSnapshot::default())
            .unwrap()
            .encode_poll_reply(&ride, 0, &[], firmware.telemetry(), &mut reply)
    );
    let second = reply.staged_bytes().expect("second poll reply");
    assert_eq!(&second[11..], &[90, 80, 100]);

    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(encode_device_info_reply(None, &mut reply));
    assert_eq!(reply.staged_bytes(), Some(&[101, 27][..]));

    let mut reply = AppDataReply::new_for_test(&mut response);
    assert!(encode_device_info_reply(
        lcm.sync(LcmSyncSnapshot::default()).as_ref(),
        &mut reply
    ));
    assert_eq!(
        reply.staged_bytes(),
        Some(&[101, 27, b'L', b'C', b'M', 0][..])
    );
}

#[test]
fn poll_clears_pending_relay_even_when_reply_storage_is_too_small() {
    use vescpkg_rs::AppDataReply;

    let firmware = FirmwareTest::new();
    let mut lcm = LcmState::new();
    lcm.sync(LcmSyncSnapshot {
        pending: true,
        external_leds_enabled: true,
        ..LcmSyncSnapshot::default()
    })
    .unwrap()
    .apply_light_control(&[10, 20, 30, 0xde, 0xad]);
    let mut response = [0; 2];
    let mut reply = AppDataReply::new_for_test(&mut response);

    assert!(
        !lcm.sync(LcmSyncSnapshot::default())
            .unwrap()
            .encode_poll_reply(
                &RideData::default(),
                0,
                &[],
                firmware.telemetry(),
                &mut reply,
            )
    );
    assert!(lcm.payload.is_empty());
}
