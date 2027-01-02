use super::{FloatOutBoyPackageState, FloatOutBoyShared};
use crate::package::test_support::sample_all_data_payloads;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand as Command};
use std::vec::Vec;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    AppDataReply, FirmwareEffects, LockToken, MAX_APP_DATA_PAYLOAD_LEN, NoSlowIo, SampleRate,
    SystemInstant,
};

impl FloatOutBoyShared {
    fn configure_data_recorder_sample_rate(&self, rate: SampleRate, token: &mut impl LockToken) {
        self.with_state(|state| self.update_recorder(state, None, Some(rate), token));
    }

    fn trigger_data_recorder(
        &self,
        trigger: super::DataRecorderTrigger,
        token: &mut impl LockToken,
    ) {
        self.with_state(|state| {
            self.update_recorder(state, Some(trigger), None, token);
        });
    }

    pub(in crate::package) fn with_data_recorder_locked_for_test<R>(
        &self,
        token: &mut impl LockToken,
        f: impl FnOnce() -> R,
    ) -> R {
        self.data_recorder.with_lock(token, |_| f())
    }

    pub(in crate::package) fn stop_data_recorder(&self, token: &mut impl LockToken) {
        self.data_recorder.with_lock(token, |domain| {
            domain.recorder.replace_storage(None);
            self.sync_recorder_domain(domain);
        });
    }

    pub(in crate::package) fn sample_data_recorder(
        &self,
        timestamp: SystemInstant,
        ride: &super::RideTelemetrySnapshot,
        frame: &super::RecorderSampleFrame,
        token: &mut impl LockToken,
    ) {
        self.data_recorder.with_lock(token, |domain| {
            let _ = domain.recorder.sample_with(timestamp, |sample| {
                super::data_recorder::RecorderBatch::new(&ride.0, ride.1.atr_transition_boost)
                    .encode(frame.imu_values, sample);
            });
            self.sync_recorder_domain(domain);
        });
    }

    pub(in crate::package) fn data_recorder_capable(&self) -> bool {
        self.recorder_status.load() != super::data_recorder::RecorderStatus::UNAVAILABLE
    }
}

fn new_shared() -> FloatOutBoyShared {
    FloatOutBoyShared::from_state_for_test(FloatOutBoyPackageState::new(sample_all_data_payloads()))
}

fn request(
    shared: &FloatOutBoyShared,
    command: Command,
    payload: &[u8],
) -> (bool, Option<Vec<u8>>) {
    let firmware = FirmwareTest::new();
    request_with_firmware(&firmware, shared, command, payload)
}

fn request_with_firmware(
    firmware: &FirmwareTest,
    shared: &FloatOutBoyShared,
    command: Command,
    payload: &[u8],
) -> (bool, Option<Vec<u8>>) {
    let mut packet = vec![FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
    packet.extend_from_slice(payload);
    let mut effects = FirmwareEffects::new_for_test();
    let mut response = [0; MAX_APP_DATA_PAYLOAD_LEN];
    let mut reply = AppDataReply::new_for_test(&mut response);
    let mut app_data = crate::package::FloatOutBoyAppData::from_perms_for_test(
        crate::package::state::AppDataChannelPerms {
            main_cmd_tx: vescpkg_rs::SpscQueue::<
                u8,
                1,
                crate::package::app_data::MainCmdProdTag,
                crate::package::state::MainConsumerTag,
            >::new_parts()
            .1,
        },
    );
    let telemetry = firmware.telemetry();
    let mut now = || SystemInstant::from_ticks(123);
    let handled = crate::package::app_data::dispatch_app_data(
        &mut app_data,
        shared,
        &mut crate::package::app_data::AppDataDispatch {
            fw: *firmware.firmware(),
            io: &mut effects,
            telemetry: &telemetry,
            now: &mut now,
        },
        &mut reply,
        &packet,
    );
    (handled, reply.staged_bytes().map(<[u8]>::to_vec))
}

fn reply(shared: &FloatOutBoyShared, command: Command, payload: &[u8]) -> Vec<u8> {
    let (handled, response) = request(shared, command, payload);
    assert!(handled, "{command:?} {payload:?}");
    response.expect("command should return a packet")
}

fn sample(shared: &FloatOutBoyShared, timestamp: SystemInstant) {
    let mut lock = NoSlowIo::new_for_test();
    let (ride, frame) = shared.with_state(|state| {
        let ride = state.ride_telemetry_snapshot();
        let frame = state.recorder_sample_frame_for_test(timestamp);
        (ride, frame)
    });
    shared.sample_data_recorder(timestamp, &ride, &frame, &mut lock);
}

#[test]
fn compact_recorder_frame_preserves_sample_wire_encoding() {
    use super::RecorderSampleFrame;
    use super::data_recorder::{RECORDED_VALUE_COUNT, RecorderBatch, SAMPLE_SIZE};

    let ride = sample_all_data_payloads();
    let atr_transition_boost = 1.375;
    let imu_values = [1.0, 620.0, 2.5, -4.25, 3.5, -1.75];
    let frame = RecorderSampleFrame::for_test(
        SystemInstant::from_ticks(0x0102_0304),
        &crate::package::imu_callback::ImuToMainTelemetry {
            imu_elapsed: vescpkg_rs::VescSeconds::from_seconds(0.001),
            imu_frequency: SampleRate::from_hertz(620.0),
            latency_excess_ms: 2.5,
            pitch: vescpkg_rs::Angle::from_degrees(-4.25),
            balance_pitch: vescpkg_rs::Angle::from_degrees(3.5),
            balance_current: vescpkg_rs::MotorCurrent::from_amps(-1.75),
            ..Default::default()
        },
    );
    assert_eq!(core::mem::size_of::<RecorderSampleFrame>(), 16);

    let mut actual = [0; SAMPLE_SIZE];
    RecorderBatch::new(&ride, atr_transition_boost).encode(frame.imu_values, &mut actual);

    let setpoints = ride.setpoints();
    let values: [f32; RECORDED_VALUE_COUNT] = [
        imu_values[0],
        imu_values[1],
        imu_values[2],
        ride.electrical_speed().rpm().as_revolutions_per_minute(),
        ride.directional_motor_current().current().as_amps(),
        ride.duty_cycle().ratio().as_ratio(),
        ride.motor_battery_voltage().voltage().as_volts(),
        imu_values[3],
        imu_values[4],
        setpoints.board().as_degrees(),
        setpoints.atr().as_degrees(),
        setpoints.torque_tilt().as_degrees(),
        imu_values[5],
        atr_transition_boost,
    ];
    let ride_state = ride.ride_state();
    let expected_flags = ride_state.setpoint_adjustment().id() << 4
        | ride.footpad().state().id() << 2
        | u8::from(ride_state.wheelslip() == crate::protocol::FloatOutBoyWheelSlipState::Detected)
            << 1
        | u8::from(ride_state.run_state() == crate::protocol::FloatOutBoyRunState::Running);
    let mut expected = [0; SAMPLE_SIZE];
    expected[4] = expected_flags;
    for (target, value) in expected[5..]
        .as_chunks_mut::<2>()
        .0
        .iter_mut()
        .zip(values.map(vesc_protocol::buffer::float16_auto_bits))
    {
        target.copy_from_slice(&value.to_be_bytes());
    }
    assert_eq!(actual, expected);
}

#[test]
fn recorder_control_updates_live_realtime_flags() {
    let shared = new_shared();

    let (handled, sent) = request(&shared, Command::DataRecord, &[1, 1, 1]);
    assert!(handled);
    assert_eq!(sent.unwrap(), [101, 41, 1, 0b111, 1, 0, 3]);

    let sent = reply(&shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(sent[3], 1);
}

#[test]
fn package_stop_clears_live_recorder_activity() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 1, 1]);

    shared.stop_data_recorder(&mut NoSlowIo::new_for_test());

    let sent = reply(&shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(sent[3] & 0x07, 0);

    let sent = reply(&shared, Command::Info, &[2, 0]);
    assert_eq!(
        u32::from_be_bytes([sent[55], sent[56], sent[57], sent[58]]) & (1 << 31),
        0
    );
}

#[test]
fn recorder_samples_and_streams_source_wire_packets() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    sample(&shared, SystemInstant::from_ticks(0x0102_0304));

    let header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&header[..7], &[101, 42, 0, 0, 0, 1, 14]);

    let data = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 0]);
    assert_eq!(&data[..11], &[101, 43, 0, 0, 0, 0, 1, 2, 3, 4, 0b0000_1101]);
    assert_eq!(data.len(), 39);
}

#[test]
fn recorder_control_preserves_autostart_and_autostop_policy() {
    let shared = new_shared();

    request(&shared, Command::DataRecord, &[1, 2, 0]);
    request(&shared, Command::DataRecord, &[1, 3, 0]);
    let sent = reply(&shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(sent[3] & 0x07, 0);
}

#[test]
fn recorder_status_and_each_control_return_the_complete_cutoff_state() {
    let shared = new_shared();

    for (payload, expected) in [
        (&[1, 0][..], [101, 41, 1, 0b110, 1, 0, 3]),
        (&[1, 2, 0][..], [101, 41, 1, 0b100, 1, 0, 3]),
        (&[1, 3, 0][..], [101, 41, 1, 0, 1, 0, 3]),
        (&[1, 4, 0][..], [101, 41, 1, 0, 1, 0, 3]),
        (&[1, 4, 3][..], [101, 41, 1, 0, 3, 0, 3]),
        (&[1, 1, 1][..], [101, 41, 1, 1, 3, 0, 3]),
    ] {
        let sent = reply(&shared, Command::DataRecord, payload);
        assert_eq!(sent, expected, "payload {payload:?}");
    }
}

#[test]
fn recorder_auto_decimation_tracks_live_rate_until_manually_overridden() {
    let shared = new_shared();
    shared.configure_data_recorder_sample_rate(
        SampleRate::from_hertz(48.0),
        &mut NoSlowIo::new_for_test(),
    );

    let initial = reply(&shared, Command::DataRecord, &[1, 0]);
    assert_eq!(initial, [101, 41, 1, 0b110, 20, 0, 50]);

    shared.configure_data_recorder_sample_rate(
        SampleRate::from_hertz(24.0),
        &mut NoSlowIo::new_for_test(),
    );
    let refreshed = reply(&shared, Command::DataRecord, &[1, 0]);
    assert_eq!(refreshed, [101, 41, 1, 0b110, 10, 0, 100]);

    request(&shared, Command::DataRecord, &[1, 4, 7]);
    shared.configure_data_recorder_sample_rate(
        SampleRate::from_hertz(48.0),
        &mut NoSlowIo::new_for_test(),
    );
    let manual = reply(&shared, Command::DataRecord, &[1, 0]);
    assert_eq!(manual, [101, 41, 1, 0b110, 7, 0, 50]);
}

#[test]
fn zero_decimation_selects_every_sample_even_after_rate_changes() {
    let shared = new_shared();
    shared.configure_data_recorder_sample_rate(
        SampleRate::from_hertz(48.0),
        &mut NoSlowIo::new_for_test(),
    );
    let manual = reply(&shared, Command::DataRecord, &[1, 4, 0]);
    assert_eq!(manual, [101, 41, 1, 0b110, 1, 0, 50]);
    shared.configure_data_recorder_sample_rate(
        SampleRate::from_hertz(24.0),
        &mut NoSlowIo::new_for_test(),
    );
    let started = reply(&shared, Command::DataRecord, &[1, 1, 1]);
    assert_eq!(started, [101, 41, 1, 0b111, 1, 0, 100]);
    for tick in 1..=2 {
        sample(&shared, SystemInstant::from_ticks(tick));
    }
    let header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(header[2..6], 2_u32.to_be_bytes());
}

#[test]
fn recorder_decimation_records_only_every_nth_sample_and_start_resets_the_counter() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 4, 3]);
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    for timestamp in 1..=3 {
        sample(&shared, SystemInstant::from_ticks(timestamp));
    }

    let header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&header[2..6], &[0, 0, 0, 1]);

    request(&shared, Command::DataRecord, &[1, 1, 1]);
    sample(&shared, SystemInstant::from_ticks(4));
    sample(&shared, SystemInstant::from_ticks(5));
    let restarted_header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&restarted_header[2..6], &[0, 0, 0, 0]);
}

#[test]
fn recorder_makes_duplicate_and_regressing_timestamps_strictly_increasing() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    for timestamp in [0, 0, 1, 1] {
        sample(&shared, SystemInstant::from_ticks(timestamp));
    }

    let data = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 0]);
    for (offset, expected) in [(6, 1), (39, 2), (72, 3), (105, 4)] {
        assert_eq!(&data[offset..offset + 4], &u32::to_be_bytes(expected));
    }
}

#[test]
fn recorder_triggers_and_overwrites_the_oldest_sample_like_refloat() {
    let shared = new_shared();
    shared.trigger_data_recorder(
        super::DataRecorderTrigger::Start,
        &mut NoSlowIo::new_for_test(),
    );
    for timestamp in 1..=25 {
        sample(&shared, SystemInstant::from_ticks(timestamp));
    }
    shared.trigger_data_recorder(
        super::DataRecorderTrigger::Stop,
        &mut NoSlowIo::new_for_test(),
    );
    sample(&shared, SystemInstant::from_ticks(6));

    let header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(
        u32::from_be_bytes([header[2], header[3], header[4], header[5]]),
        24
    );

    let data = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 0]);
    assert_eq!(u32::from_be_bytes([data[6], data[7], data[8], data[9]]), 2);
}

#[test]
fn experiment_command_is_recognized_as_the_source_noop() {
    let shared = new_shared();
    let (handled, sent) = request(&shared, Command::Experiment, &[]);

    assert!(handled);
    assert!(sent.is_none(), "unexpected packets: {sent:?}");
}

#[test]
fn print_info_command_is_recognized_as_the_source_noop() {
    let shared = new_shared();
    let (handled, sent) = request(&shared, Command::PrintInfo, &[]);

    assert!(handled);
    assert!(sent.is_none(), "unexpected packets: {sent:?}");
}

#[test]
fn unavailable_recorder_fails_closed_across_commands_flags_and_capability() {
    let shared = new_shared();
    shared.stop_data_recorder(&mut NoSlowIo::new_for_test());

    let (handled, recorder_response) = request(&shared, Command::DataRecord, &[1, 1, 1]);
    assert!(!handled);
    assert!(
        recorder_response.is_none(),
        "unexpected recorder response: {recorder_response:?}"
    );

    let realtime_response = reply(&shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(realtime_response[3] & 0x07, 0);

    let info_response = reply(&shared, Command::Info, &[2, 0]);
    assert_eq!(
        u32::from_be_bytes([
            info_response[55],
            info_response[56],
            info_response[57],
            info_response[58],
        ]) & (1 << 31),
        0
    );
}

fn assert_completes(check: impl FnOnce() + Send + 'static) {
    let (tx, rx) = std::sync::mpsc::channel();
    let worker = std::thread::spawn(move || {
        check();
        tx.send(()).unwrap();
    });
    rx.recv_timeout(std::time::Duration::from_secs(2)).unwrap();
    worker.join().unwrap();
}

#[test]
fn rejected_requests_do_not_acquire_the_recorder_lock() {
    assert_completes(|| {
        let shared = new_shared();
        let reject_while_locked = |payload: &[u8]| {
            shared.with_data_recorder_locked_for_test(&mut NoSlowIo::new_for_test(), || {
                let mut effects = FirmwareEffects::new_for_test();
                let mut response = [0; MAX_APP_DATA_PAYLOAD_LEN];
                assert_eq!(
                    shared.prepare_data_recorder_reply(payload, &mut response, &mut effects),
                    None
                );
            });
        };
        reject_while_locked(&[1, 4]);
        reject_while_locked(&[2, 2, 0]);
        reject_while_locked(&[9, 0]);
        shared.stop_data_recorder(&mut NoSlowIo::new_for_test());
        reject_while_locked(&[1, 0]);
    });
}

#[test]
fn malformed_and_unknown_recorder_requests_are_recognized_noops() {
    for payload in [
        &[][..],
        &[1][..],
        &[1, 1][..],
        &[2, 2][..],
        &[2, 2, 0, 0, 0][..],
        &[9, 9, 9][..],
    ] {
        let shared = new_shared();
        let (handled, sent) = request(&shared, Command::DataRecord, payload);
        assert!(!handled, "payload {payload:?}");
        assert!(sent.is_none(), "payload {payload:?}");
    }

    let shared = new_shared();
    let (handled, sent) = request(&shared, Command::DataRecord, &[1, 9, 1]);
    assert!(handled);
    assert_eq!(sent.unwrap(), [101, 41, 1, 0b110, 1, 0, 3]);
}

#[test]
fn manual_stop_preserves_samples_and_manual_start_clears_them() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    sample(&shared, SystemInstant::from_ticks(1));
    request(&shared, Command::DataRecord, &[1, 1, 0]);

    let stopped_header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&stopped_header[2..6], &[0, 0, 0, 1]);

    request(&shared, Command::DataRecord, &[1, 1, 1]);
    let restarted_header = reply(&shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&restarted_header[2..6], &[0, 0, 0, 0]);
}

#[test]
fn empty_and_out_of_range_data_requests_match_refloat_response_policy() {
    let shared = new_shared();

    let empty = request(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 0]).1;
    assert!(empty.is_none(), "unexpected recorder response: {empty:?}");

    request(&shared, Command::DataRecord, &[1, 1, 1]);
    sample(&shared, SystemInstant::from_ticks(1));
    let out_of_range = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 1]);
    assert_eq!(out_of_range, [101, 43, 0, 0, 0, 1]);
}

#[test]
fn engage_and_disengage_cover_every_autostart_autostop_combination() {
    for (autostart, autostop, expected_after_engage, expected_after_disengage) in [
        (false, false, false, false),
        (false, true, false, false),
        (true, false, true, true),
        (true, true, true, false),
    ] {
        let shared = new_shared();
        for (submode, enabled) in [(2, autostart), (3, autostop)] {
            request(
                &shared,
                Command::DataRecord,
                &[1, submode, u8::from(enabled)],
            );
        }

        shared.trigger_data_recorder(
            super::DataRecorderTrigger::Start,
            &mut NoSlowIo::new_for_test(),
        );
        let engaged = reply(&shared, Command::RealtimeDataInternal, &[]);
        assert_eq!(engaged[3] & 1 != 0, expected_after_engage);

        shared.trigger_data_recorder(
            super::DataRecorderTrigger::Stop,
            &mut NoSlowIo::new_for_test(),
        );
        let disengaged = reply(&shared, Command::RealtimeDataInternal, &[]);
        assert_eq!(disengaged[3] & 1 != 0, expected_after_disengage);
    }
}

#[test]
fn data_response_paginates_at_the_refloat_send_buffer_boundary() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    for timestamp in 1..=24 {
        sample(&shared, SystemInstant::from_ticks(timestamp));
    }

    let first_page = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 0]);
    assert_eq!(first_page.len(), 501);
    assert_eq!(&first_page[2..6], &[0, 0, 0, 0]);
    assert_eq!(&first_page[6..10], &[0, 0, 0, 1]);
    assert_eq!(&first_page[468..472], &[0, 0, 0, 15]);

    let second_page = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 15]);
    assert_eq!(second_page.len(), 303);
    assert_eq!(&second_page[2..6], &[0, 0, 0, 15]);
    assert_eq!(&second_page[6..10], &[0, 0, 0, 16]);
    assert_eq!(&second_page[270..274], &[0, 0, 0, 24]);
}

#[test]
fn prepare_data_recorder_reply_rejects_short_response_buffers() {
    let shared = new_shared();
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    sample(&shared, SystemInstant::from_ticks(1));

    let mut effects = FirmwareEffects::new_for_test();
    let mut short_status = [0; 6];
    assert_eq!(
        shared.prepare_data_recorder_reply(&[1, 0], &mut short_status, &mut effects),
        None
    );

    let mut short_data_header = [0; super::data_recorder::DATA_RESPONSE_HEADER_LEN - 1];
    assert_eq!(
        shared.prepare_data_recorder_reply(
            &[2, 2, 0, 0, 0, 0],
            &mut short_data_header,
            &mut effects,
        ),
        None
    );
}

#[test]
fn refloat_recording_advertises_and_delivers_latency_at_every_page_offset() {
    // RT_DATA_ALL_ITEMS in e96ddab, restricted to R entries by VISIT_REC.
    let ids = [
        "control.dt",
        "control.freq",
        "control.latency",
        "erpm",
        "dir_current",
        "duty_cycle",
        "batt_voltage",
        "pitch",
        "balance_pitch",
        "setpoint",
        "atr.setpoint",
        "torque_tilt.setpoint",
        "balance_current",
        "atr.transition_boost",
    ];
    let shared = new_shared();
    let mut lock = NoSlowIo::new_for_test();
    shared.trigger_data_recorder(super::DataRecorderTrigger::Start, &mut lock);
    let dt = vescpkg_rs::VescSeconds::from_seconds(0.001);
    let mut stamp = 14_000;
    for initial in [0, stamp] {
        shared.with_state_mut(|state| {
            state.test_imu.latency_tracker.update(
                true,
                vescpkg_rs::HighResInstant::from_ticks(initial),
                dt,
            );
        });
    }
    for tick in 1..=24 {
        stamp += 28_000;
        shared.with_state_mut(|state| {
            state.test_imu.latency_tracker.update(
                true,
                vescpkg_rs::HighResInstant::from_ticks(stamp),
                dt,
            );
        });
        sample(&shared, SystemInstant::from_ticks(tick));
    }
    let command = Command::DataRecord;
    let header = reply(&shared, command, &[2, 1]);
    let mut cursor = &header[7..];
    assert_eq!(usize::from(header[6]), ids.len());
    for id in ids {
        let (len, rest) = cursor.split_first().unwrap();
        let (name, rest) = rest.split_at(usize::from(*len));
        assert_eq!(name, id.as_bytes());
        cursor = rest;
    }
    assert_eq!(cursor, []);
    for offset in 0_u8..24 {
        let page = reply(&shared, command, &[2, 2, 0, 0, 0, offset]);
        let records = &page[6..];
        let size = 5 + 2 * ids.len();
        assert_eq!(
            records.len(),
            (24 - usize::from(offset)).min(505 / size) * size
        );
        for (record, tick) in records.chunks_exact(size).zip(offset + 1..) {
            assert_eq!(record[..4], u32::from(tick).to_be_bytes());
            assert_eq!(
                record[9..11],
                vesc_protocol::buffer::float16_auto_bits(f32::from(tick)).to_be_bytes()
            );
        }
    }
}

#[test]
fn zero_imu_sample_rate_falls_back_to_refloat_620hz_for_data_recorder() {
    let shared = new_shared();
    let mut lock = NoSlowIo::new_for_test();
    let rate = shared.with_state_mut(|state| {
        state.initialize_frequency_tracking(
            SampleRate::from_hertz(0.0),
            SystemInstant::from_ticks(10),
        )
    });
    shared.configure_data_recorder_sample_rate(rate, &mut lock);
    let actual = reply(&shared, Command::DataRecord, &[1, 0]);
    let expected_shared = new_shared();
    let rate = expected_shared.with_state_mut(|state| {
        state.initialize_frequency_tracking(
            SampleRate::from_hertz(620.0),
            SystemInstant::from_ticks(10),
        )
    });
    expected_shared.configure_data_recorder_sample_rate(rate, &mut lock);
    let expected = reply(&expected_shared, Command::DataRecord, &[1, 0]);
    assert_eq!(actual, expected);
}

#[test]
fn imu_read_queues_recorder_frames_only_when_active_and_drain_flushes_them() {
    use crate::package::imu_callback::FloatOutBoyImuRead;
    use crate::package::test_support::{
        sample_all_data_payloads_with_ride_state, stationary_imu_sample,
    };
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::{Angle, ImuReadHandler};
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let (shared, perms, _app_perms, _tokens) =
        FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut imu = FloatOutBoyImuRead::from_perms_for_test(perms);
    let mut lock = NoSlowIo::new_for_test();
    // Recorder starts inactive: IMU sample must NOT enqueue anything.
    firmware.set_clock_ticks(10);
    imu.read(
        &shared,
        stationary_imu_sample(Angle::ZERO),
        firmware.firmware(),
        &mut lock,
    );
    assert!(shared.recorder_queue.is_empty());
    assert_eq!(shared.recorder_status.load(), super::RecorderStatus::IDLE);
    // Keep every IMU sample and start recording through the app-data path.
    for payload in [&[1, 4, 1], &[1, 1, 1]] {
        assert!(request_with_firmware(&firmware, &shared, Command::DataRecord, payload).0);
    }
    assert!(shared.recorder_status.load().schedule().is_some());
    // Now IMU pushes lock-free frames without touching data_recorder mutex.
    firmware.set_clock_ticks(20);
    imu.read(
        &shared,
        stationary_imu_sample(Angle::ZERO),
        firmware.firmware(),
        &mut lock,
    );
    assert_eq!(shared.recorder_queue.len(), 1);
    // The main loop drains the first frame without stopping recording.
    shared.with_state(|state| shared.try_drain_recorder_queue(state, &mut lock));
    assert!(shared.recorder_queue.is_empty());
    assert!(shared.recorder_status.load().schedule().is_some());

    firmware.set_clock_ticks(30);
    imu.read(
        &shared,
        stationary_imu_sample(Angle::ZERO),
        firmware.firmware(),
        &mut lock,
    );
    assert_eq!(shared.recorder_queue.len(), 1);
    // Requesting the header drains the remaining frame and stops recording.
    let (handled, bytes) = request_with_firmware(&firmware, &shared, Command::DataRecord, &[2, 1]);
    assert!(handled);
    let bytes = bytes.expect("header reply");
    assert!(shared.recorder_queue.is_empty());
    assert_eq!(shared.recorder_status.load(), super::RecorderStatus::IDLE);
    assert_eq!(&bytes[2..6], &2_u32.to_be_bytes());
}

#[test]
fn main_recorder_drain_uses_owned_ride_data_and_preserves_wire_bytes() {
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (shared, mut imu, _, mut tokens) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    let expected = new_shared();
    let timestamp = SystemInstant::from_ticks(123);
    for recorder in [&shared, &expected] {
        request(recorder, Command::DataRecord, &[1, 1, 1]);
    }
    sample(&expected, timestamp);
    let frame = shared.with_state(|state| state.recorder_sample_frame_for_test(timestamp));
    shared
        .recorder_queue
        .push(&mut imu.recorder_tx, frame)
        .unwrap();

    // Distinguish Main's input from the separate copy visible to callbacks.
    let mut callback_ride = shared.ride_telemetry.try_read().unwrap();
    callback_ride.1.atr_transition_boost = 17.0;
    shared
        .ride_telemetry
        .write_ref(&mut tokens.main_seed.tx.tx, &callback_ride);
    let drain = || {
        shared.with_state(|state| {
            shared.try_drain_recorder_queue(state, &mut NoSlowIo::new_for_test());
        });
    };
    shared.with_data_recorder_locked_for_test(&mut NoSlowIo::new_for_test(), drain);
    assert_eq!(shared.recorder_queue.len(), 1);
    drain();
    assert!(shared.recorder_queue.is_empty());
    let data = |source| reply(source, Command::DataRecord, &[2, 2, 0, 0, 0, 0]);
    assert_eq!(data(&shared), data(&expected));
}

#[test]
fn stop_does_not_decimate_queued_samples_again_at_the_new_rate() {
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (shared, mut imu, _, _) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut io = NoSlowIo::new_for_test();
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0), &mut io);
    shared.trigger_data_recorder(super::DataRecorderTrigger::Start, &mut io);
    let mut sampler = super::RecorderSampler::default();
    let mut tick = |n| {
        sampler.capture(
            &shared,
            &mut imu.recorder_tx,
            &crate::package::imu_callback::ImuToMainTelemetry {
                last_sample_ticks: SystemInstant::from_ticks(n),
                ..Default::default()
            },
        );
    };
    // The ten-second test window keeps every twentieth frame at 48 Hz.
    for n in 1..=20 {
        tick(n);
    }
    assert_eq!(shared.recorder_queue.len(), 1);
    // A rate-only update must reach the producer even while recording.
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(24.0), &mut io);
    for n in 21..=30 {
        tick(n);
    }
    assert_eq!(shared.recorder_queue.len(), 2);
    shared.with_state(|state| {
        shared.update_recorder(
            state,
            Some(super::DataRecorderTrigger::Stop),
            Some(SampleRate::from_hertz(48.0)),
            &mut io,
        );
    });
    assert!(shared.recorder_queue.is_empty());
    assert_eq!(shared.recorder_status.load(), super::RecorderStatus::IDLE);
    assert_eq!(
        reply(&shared, Command::DataRecord, &[1, 0]),
        [101, 41, 1, 0b110, 20, 0, 50]
    );
    let data = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 0]);
    assert_eq!(data.len(), 72);
    assert_eq!(&data[6..10], &20_u32.to_be_bytes());
    assert_eq!(&data[39..43], &30_u32.to_be_bytes());
}

#[test]
fn idle_update_does_not_acquire_the_recorder_lock() {
    assert_completes(|| {
        let shared = new_shared();
        let mut io = NoSlowIo::new_for_test();
        shared.with_data_recorder_locked_for_test(&mut io, || {
            shared.with_state(|state| {
                shared.update_recorder(state, None, None, &mut NoSlowIo::new_for_test());
            });
        });
    });
}

#[test]
fn start_with_rate_applies_rate_before_starting() {
    let shared = new_shared();
    let mut io = NoSlowIo::new_for_test();
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0), &mut io);
    shared.with_state(|state| {
        shared.update_recorder(
            state,
            Some(super::DataRecorderTrigger::Start),
            Some(SampleRate::from_hertz(24.0)),
            &mut io,
        );
    });
    assert_eq!(
        shared.recorder_status.load().schedule().map(|s| s.1.get()),
        Some(10)
    );
    assert_eq!(
        reply(&shared, Command::DataRecord, &[1, 0]),
        [101, 41, 1, 0b111, 10, 0, 100]
    );
}

#[test]
fn imu_decimates_before_queueing_and_restarts_even_between_callbacks() {
    use crate::package::imu_callback::FloatOutBoyImuRead;
    use crate::package::test_support::stationary_imu_sample;
    use vescpkg_rs::{Angle, ImuReadHandler};
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (shared, perms) = FloatOutBoyShared::from_state_with_imu_perms_for_test(state);
    let mut imu = FloatOutBoyImuRead::from_perms_for_test(perms);
    let mut tick = |n| {
        firmware.set_clock_ticks(n);
        imu.read(
            &shared,
            stationary_imu_sample(Angle::ZERO),
            firmware.firmware(),
            &mut NoSlowIo::new_for_test(),
        );
        shared.recorder_queue.len()
    };
    let send = |payload: &[u8]| {
        request_with_firmware(&firmware, &shared, Command::DataRecord, payload)
            .1
            .unwrap()
    };
    let control = |op, arg| send(&[1, op, arg]);
    control(4, 3);
    control(1, 1);
    assert_eq!(tick(10), 0);
    assert_eq!(tick(20), 0);
    control(1, 1);
    assert_eq!(tick(30), 0);
    assert_eq!(tick(40), 0);
    assert_eq!(tick(50), 1);
    assert_eq!(tick(60), 1);
    control(4, 2);
    assert_eq!(tick(70), 1);
    let data = send(&[2, 2, 0, 0, 0, 0]);
    assert_eq!(data.len(), 6 + 2 * 33);
    assert_eq!(&data[6..10], &50_u32.to_be_bytes());
    assert_eq!(&data[39..43], &70_u32.to_be_bytes());
    assert_eq!(tick(80), 0);
    control(1, 0);
    control(1, 1);
    assert_eq!(tick(90), 0);
    assert_eq!(tick(100), 1);
}

#[test]
fn full_queue_drops_the_due_frame_without_shifting_capture_cadence() {
    let (shared, mut perms) = FloatOutBoyShared::from_state_with_imu_perms_for_test(
        FloatOutBoyPackageState::new(sample_all_data_payloads()),
    );
    let mut sampler = super::RecorderSampler::default();
    let mut tick = |n| {
        sampler.capture(
            &shared,
            &mut perms.recorder_tx,
            &crate::package::imu_callback::ImuToMainTelemetry {
                last_sample_ticks: SystemInstant::from_ticks(n),
                ..Default::default()
            },
        );
    };
    reply(&shared, Command::DataRecord, &[1, 4, 2]);
    reply(&shared, Command::DataRecord, &[1, 1, 1]);
    for n in 1..=34 {
        tick(n);
    }
    assert_eq!(shared.recorder_queue.len(), 16);
    shared
        .with_state(|state| shared.try_drain_recorder_queue(state, &mut NoSlowIo::new_for_test()));
    tick(35);
    assert!(shared.recorder_queue.is_empty());
    tick(36);
    assert_eq!(shared.recorder_queue.len(), 1);
    let last = reply(&shared, Command::DataRecord, &[2, 2, 0, 0, 0, 16]);
    assert_eq!(&last[6..10], &36_u32.to_be_bytes());
}

#[test]
fn engage_restart_excludes_queued_imu_samples() {
    use crate::package::imu_callback::FloatOutBoyImuRead;
    use crate::package::test_support::stationary_imu_sample;
    use vescpkg_rs::{Angle, ImuReadHandler};
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (shared, perms) = FloatOutBoyShared::from_state_with_imu_perms_for_test(state);
    let mut imu = FloatOutBoyImuRead::from_perms_for_test(perms);
    let mut tick = |n| {
        firmware.set_clock_ticks(n);
        imu.read(
            &shared,
            stationary_imu_sample(Angle::ZERO),
            firmware.firmware(),
            &mut NoSlowIo::new_for_test(),
        );
    };
    let send = |p: &[u8]| {
        request_with_firmware(&firmware, &shared, Command::DataRecord, p)
            .1
            .unwrap()
    };
    send(&[1, 2, 1]);
    send(&[1, 4, 1]);
    send(&[1, 1, 1]);
    let mut lock = NoSlowIo::new_for_test();
    shared.with_state(|state| shared.try_drain_recorder_queue(state, &mut lock));
    tick(10);
    assert_eq!(shared.recorder_queue.len(), 1);
    shared.trigger_data_recorder(super::DataRecorderTrigger::Start, &mut lock);
    tick(20);
    shared.with_state(|state| shared.try_drain_recorder_queue(state, &mut lock));
    let data = send(&[2, 2, 0, 0, 0, 0]);
    let stamps: Vec<_> = data[6..]
        .as_chunks::<33>()
        .0
        .iter()
        .map(|r| u32::from_be_bytes(r[..4].try_into().unwrap()))
        .collect();
    assert_eq!(stamps, vec![20]);
}

#[test]
fn restart_waits_for_old_capture_even_when_session_wraps() {
    use crate::protocol::FloatOutBoyDataRecorderFlags as Flags;
    use core::sync::atomic::Ordering;
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (shared, mut imu, _, _) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut io = NoSlowIo::new_for_test();
    assert!(shared.data_recorder_flags_lock_free().is_empty());
    request(&shared, Command::DataRecord, &[1, 4, 2]);
    request(&shared, Command::DataRecord, &[1, 1, 1]);
    let mut sampler = super::RecorderSampler::default();
    let sample = |sampler: &mut super::RecorderSampler, tx: &mut _, n| {
        sampler.capture(
            &shared,
            tx,
            &crate::package::imu_callback::ImuToMainTelemetry {
                last_sample_ticks: SystemInstant::from_ticks(n),
                ..Default::default()
            },
        );
    };
    sample(&mut sampler, &mut imu.recorder_tx, 1);
    assert!(shared.recorder_queue.is_empty());
    let old_frame = shared
        .with_state(|state| state.recorder_sample_frame_for_test(SystemInstant::from_ticks(10)));
    shared.recorder_capture_active.store(true, Ordering::SeqCst);
    for _ in 0..=u16::MAX {
        shared.trigger_data_recorder(super::DataRecorderTrigger::Start, &mut io);
    }
    shared
        .recorder_queue
        .push(&mut imu.recorder_tx, old_frame)
        .unwrap();
    shared.with_state(|state| shared.try_drain_recorder_queue(state, &mut io));
    assert_eq!(shared.recorder_queue.len(), 1);
    assert!(shared.recorder_status.load().schedule().is_none());
    // The closed schedule must leave the outstanding producer's claim intact.
    sample(&mut sampler, &mut imu.recorder_tx, 11);
    assert!(shared.recorder_capture_active.load(Ordering::SeqCst));
    assert_eq!(shared.data_recorder_flags_lock_free(), Flags::RECORDING);
    shared
        .recorder_capture_active
        .store(false, Ordering::SeqCst);
    shared.with_state(|state| shared.try_drain_recorder_queue(state, &mut io));
    assert!(shared.recorder_queue.is_empty());
    assert!(shared.recorder_status.load().schedule().is_some());
    assert_eq!(shared.data_recorder_flags_lock_free(), Flags::RECORDING);
    assert!(shared.recorder_reset_phase.load(Ordering::SeqCst));
    sample(&mut sampler, &mut imu.recorder_tx, 20);
    assert!(shared.recorder_queue.is_empty());
    sample(&mut sampler, &mut imu.recorder_tx, 21);
    assert_eq!(shared.recorder_queue.len(), 1);
}
