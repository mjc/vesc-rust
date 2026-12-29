use super::{FloatOutBoyPackageState, FloatOutBoySharedState};
use crate::package::test_support::sample_all_data_payloads;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand as Command};
use std::vec::Vec;
use vescpkg_rs::test_support::{FirmwareTest, TestCallbackContext};
use vescpkg_rs::{SampleRate, SystemInstant};

fn new_pair() -> (FloatOutBoyPackageState, FloatOutBoySharedState) {
    (
        FloatOutBoyPackageState::new(sample_all_data_payloads()),
        FloatOutBoySharedState::new(),
    )
}

fn request(
    state: &mut FloatOutBoyPackageState,
    shared: &FloatOutBoySharedState,
    command: Command,
    payload: &[u8],
) -> (bool, Option<Vec<u8>>) {
    let firmware = FirmwareTest::new();
    let mut packet = vec![FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
    packet.extend_from_slice(payload);
    let (handled, reply) =
        TestCallbackContext::new_with_shared(state, shared).with_reply(|context, reply| {
            crate::package::callbacks::dispatch_app_data(
                context,
                &firmware.telemetry(),
                reply,
                &packet,
                &mut || SystemInstant::from_ticks(123),
            )
        });
    (handled, reply.as_bytes().map(<[u8]>::to_vec))
}

fn reply(
    state: &mut FloatOutBoyPackageState,
    shared: &FloatOutBoySharedState,
    command: Command,
    payload: &[u8],
) -> Vec<u8> {
    let (handled, response) = request(state, shared, command, payload);
    assert!(handled, "{command:?} {payload:?}");
    response.expect("command should return a packet")
}

fn sample(
    state: &FloatOutBoyPackageState,
    shared: &FloatOutBoySharedState,
    timestamp: SystemInstant,
) {
    shared.sample_data_recorder(timestamp, state.data_recorder_sample_snapshot());
}

#[test]
fn recorder_control_updates_live_realtime_flags() {
    let (mut state, shared) = new_pair();

    let (handled, sent) = request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    assert!(handled);
    assert_eq!(sent.unwrap(), [101, 41, 1, 0b111, 1, 0, 3]);

    let sent = reply(&mut state, &shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(sent[3], 1);
}

#[test]
fn package_stop_clears_live_recorder_activity() {
    let (mut state, shared) = new_pair();
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);

    shared.stop_data_recorder();

    let sent = reply(&mut state, &shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(sent[3] & 0x07, 0);

    let sent = reply(&mut state, &shared, Command::Info, &[2, 0]);
    assert_eq!(
        u32::from_be_bytes([sent[55], sent[56], sent[57], sent[58]]) & (1 << 31),
        0
    );
}

#[test]
fn recorder_samples_and_streams_source_wire_packets() {
    let (mut state, shared) = new_pair();
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    sample(&state, &shared, SystemInstant::from_ticks(0x0102_0304));

    let header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&header[..7], &[101, 42, 0, 0, 0, 1, 14]);

    let data = reply(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 0],
    );
    assert_eq!(&data[..11], &[101, 43, 0, 0, 0, 0, 1, 2, 3, 4, 0b0000_1101]);
    assert_eq!(data.len(), 39);
}

#[test]
fn recorder_control_preserves_autostart_and_autostop_policy() {
    let (mut state, shared) = new_pair();

    request(&mut state, &shared, Command::DataRecord, &[1, 2, 0]);
    request(&mut state, &shared, Command::DataRecord, &[1, 3, 0]);
    let sent = reply(&mut state, &shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(sent[3] & 0x07, 0);
}

#[test]
fn recorder_status_and_each_control_return_the_complete_cutoff_state() {
    let (mut state, shared) = new_pair();

    for (payload, expected) in [
        (&[1, 0][..], [101, 41, 1, 0b110, 1, 0, 3]),
        (&[1, 2, 0][..], [101, 41, 1, 0b100, 1, 0, 3]),
        (&[1, 3, 0][..], [101, 41, 1, 0, 1, 0, 3]),
        (&[1, 4, 0][..], [101, 41, 1, 0, 1, 0, 3]),
        (&[1, 4, 3][..], [101, 41, 1, 0, 3, 0, 3]),
        (&[1, 1, 1][..], [101, 41, 1, 1, 3, 0, 3]),
    ] {
        let sent = reply(&mut state, &shared, Command::DataRecord, payload);
        assert_eq!(sent, expected, "payload {payload:?}");
    }
}

#[test]
fn recorder_auto_decimation_tracks_live_rate_until_manually_overridden() {
    let (mut state, shared) = new_pair();
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0));

    let initial = reply(&mut state, &shared, Command::DataRecord, &[1, 0]);
    assert_eq!(initial, [101, 41, 1, 0b110, 20, 0, 50]);

    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(24.0));
    let refreshed = reply(&mut state, &shared, Command::DataRecord, &[1, 0]);
    assert_eq!(refreshed, [101, 41, 1, 0b110, 10, 0, 100]);

    request(&mut state, &shared, Command::DataRecord, &[1, 4, 7]);
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0));
    let manual = reply(&mut state, &shared, Command::DataRecord, &[1, 0]);
    assert_eq!(manual, [101, 41, 1, 0b110, 7, 0, 50]);
}

#[test]
fn zero_decimation_selects_every_sample_even_after_rate_changes() {
    let (mut state, shared) = new_pair();
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0));
    let manual = reply(&mut state, &shared, Command::DataRecord, &[1, 4, 0]);
    assert_eq!(manual, [101, 41, 1, 0b110, 1, 0, 50]);
    shared.configure_data_recorder_sample_rate(SampleRate::from_hertz(24.0));
    let started = reply(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    assert_eq!(started, [101, 41, 1, 0b111, 1, 0, 100]);
    for tick in 1..=2 {
        sample(&state, &shared, SystemInstant::from_ticks(tick));
    }
    let header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(header[2..6], 2_u32.to_be_bytes());
}

#[test]
fn recorder_decimation_records_only_every_nth_sample_and_start_resets_the_counter() {
    let (mut state, shared) = new_pair();
    request(&mut state, &shared, Command::DataRecord, &[1, 4, 3]);
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    for timestamp in 1..=3 {
        sample(&state, &shared, SystemInstant::from_ticks(timestamp));
    }

    let header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&header[2..6], &[0, 0, 0, 1]);

    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    sample(&state, &shared, SystemInstant::from_ticks(4));
    sample(&state, &shared, SystemInstant::from_ticks(5));
    let restarted_header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&restarted_header[2..6], &[0, 0, 0, 0]);
}

#[test]
fn recorder_makes_duplicate_and_regressing_timestamps_strictly_increasing() {
    let (mut state, shared) = new_pair();
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    for timestamp in [0, 0, 1, 1] {
        sample(&state, &shared, SystemInstant::from_ticks(timestamp));
    }

    let data = reply(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 0],
    );
    for (offset, expected) in [(6, 1), (39, 2), (72, 3), (105, 4)] {
        assert_eq!(&data[offset..offset + 4], &u32::to_be_bytes(expected));
    }
}

#[test]
fn recorder_triggers_and_overwrites_the_oldest_sample_like_refloat() {
    let (mut state, shared) = new_pair();
    shared.trigger_data_recorder(super::DataRecorderTrigger::Start);
    for timestamp in 1..=25 {
        sample(&state, &shared, SystemInstant::from_ticks(timestamp));
    }
    shared.trigger_data_recorder(super::DataRecorderTrigger::Stop);
    sample(&state, &shared, SystemInstant::from_ticks(6));

    let header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(
        u32::from_be_bytes([header[2], header[3], header[4], header[5]]),
        24
    );

    let data = reply(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 0],
    );
    assert_eq!(u32::from_be_bytes([data[6], data[7], data[8], data[9]]), 2);
}

#[test]
fn experiment_command_is_recognized_as_the_source_noop() {
    let (mut state, shared) = new_pair();
    let (handled, sent) = request(&mut state, &shared, Command::Experiment, &[]);

    assert!(handled);
    assert!(sent.is_none(), "unexpected packets: {sent:?}");
}

#[test]
fn print_info_command_is_recognized_as_the_source_noop() {
    let (mut state, shared) = new_pair();
    let (handled, sent) = request(&mut state, &shared, Command::PrintInfo, &[]);

    assert!(handled);
    assert!(sent.is_none(), "unexpected packets: {sent:?}");
}

#[test]
fn unavailable_recorder_fails_closed_across_commands_flags_and_capability() {
    let (mut state, shared) = new_pair();
    shared.stop_data_recorder();

    let (handled, recorder_response) =
        request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    assert!(!handled);
    assert!(
        recorder_response.is_none(),
        "unexpected recorder response: {recorder_response:?}"
    );

    let realtime_response = reply(&mut state, &shared, Command::RealtimeDataInternal, &[]);
    assert_eq!(realtime_response[3] & 0x07, 0);

    let info_response = reply(&mut state, &shared, Command::Info, &[2, 0]);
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
        let (mut state, shared) = new_pair();
        let (handled, sent) = request(&mut state, &shared, Command::DataRecord, payload);
        assert!(!handled, "payload {payload:?}");
        assert!(sent.is_none(), "payload {payload:?}");
    }

    let (mut state, shared) = new_pair();
    let (handled, sent) = request(&mut state, &shared, Command::DataRecord, &[1, 9, 1]);
    assert!(handled);
    assert_eq!(sent.unwrap(), [101, 41, 1, 0b110, 1, 0, 3]);
}

#[test]
fn manual_stop_preserves_samples_and_manual_start_clears_them() {
    let (mut state, shared) = new_pair();
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    sample(&state, &shared, SystemInstant::from_ticks(1));
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 0]);

    let stopped_header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&stopped_header[2..6], &[0, 0, 0, 1]);

    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    let restarted_header = reply(&mut state, &shared, Command::DataRecord, &[2, 1]);
    assert_eq!(&restarted_header[2..6], &[0, 0, 0, 0]);
}

#[test]
fn empty_and_out_of_range_data_requests_match_refloat_response_policy() {
    let (mut state, shared) = new_pair();

    let empty = request(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 0],
    )
    .1;
    assert!(empty.is_none(), "unexpected recorder response: {empty:?}");

    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    sample(&state, &shared, SystemInstant::from_ticks(1));
    let out_of_range = reply(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 1],
    );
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
        let (mut state, shared) = new_pair();
        for (submode, enabled) in [(2, autostart), (3, autostop)] {
            request(
                &mut state,
                &shared,
                Command::DataRecord,
                &[1, submode, u8::from(enabled)],
            );
        }

        shared.trigger_data_recorder(super::DataRecorderTrigger::Start);
        let engaged = reply(&mut state, &shared, Command::RealtimeDataInternal, &[]);
        assert_eq!(engaged[3] & 1 != 0, expected_after_engage);

        shared.trigger_data_recorder(super::DataRecorderTrigger::Stop);
        let disengaged = reply(&mut state, &shared, Command::RealtimeDataInternal, &[]);
        assert_eq!(disengaged[3] & 1 != 0, expected_after_disengage);
    }
}

#[test]
fn data_response_paginates_at_the_refloat_send_buffer_boundary() {
    let (mut state, shared) = new_pair();
    request(&mut state, &shared, Command::DataRecord, &[1, 1, 1]);
    for timestamp in 1..=24 {
        sample(&state, &shared, SystemInstant::from_ticks(timestamp));
    }

    let first_page = reply(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 0],
    );
    assert_eq!(first_page.len(), 501);
    assert_eq!(&first_page[2..6], &[0, 0, 0, 0]);
    assert_eq!(&first_page[6..10], &[0, 0, 0, 1]);
    assert_eq!(&first_page[468..472], &[0, 0, 0, 15]);

    let second_page = reply(
        &mut state,
        &shared,
        Command::DataRecord,
        &[2, 2, 0, 0, 0, 15],
    );
    assert_eq!(second_page.len(), 303);
    assert_eq!(&second_page[2..6], &[0, 0, 0, 15]);
    assert_eq!(&second_page[6..10], &[0, 0, 0, 16]);
    assert_eq!(&second_page[270..274], &[0, 0, 0, 24]);
}

#[test]
fn data_reply_snapshot_rejects_a_sample_length_larger_than_the_wire_buffer() {
    let mut response = [0; 511];
    let snapshot = super::data_recorder::DataRecorderReplySnapshot::Data {
        offset: 0,
        sample_len: 506,
    };

    assert_eq!(snapshot.write_to(&mut response), None);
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
    let (mut state, shared) = new_pair();
    shared.trigger_data_recorder(super::DataRecorderTrigger::Start);
    let dt = vescpkg_rs::VescSeconds::from_seconds(0.001);
    let mut stamp = 14_000;
    for initial in [0, stamp] {
        state
            .latency_tracker
            .update(true, vescpkg_rs::HighResInstant::from_ticks(initial), dt);
    }
    for tick in 1..=24 {
        stamp += 28_000;
        state
            .latency_tracker
            .update(true, vescpkg_rs::HighResInstant::from_ticks(stamp), dt);
        sample(&state, &shared, SystemInstant::from_ticks(tick));
    }
    let command = Command::DataRecord;
    let header = reply(&mut state, &shared, command, &[2, 1]);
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
        let page = reply(&mut state, &shared, command, &[2, 2, 0, 0, 0, offset]);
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
                vescpkg_rs::protocol_buffer::float16_auto_bits(f32::from(tick)).to_be_bytes()
            );
        }
    }
}

#[test]
fn zero_imu_sample_rate_falls_back_to_refloat_620hz_for_data_recorder() {
    let (mut state, shared) = new_pair();
    let rate = state
        .initialize_frequency_tracking(SampleRate::from_hertz(0.0), SystemInstant::from_ticks(10));
    shared.configure_data_recorder_sample_rate(rate);
    let actual = reply(&mut state, &shared, Command::DataRecord, &[1, 0]);
    let (mut expected_state, expected_shared) = new_pair();
    let rate = expected_state.initialize_frequency_tracking(
        SampleRate::from_hertz(620.0),
        SystemInstant::from_ticks(10),
    );
    expected_shared.configure_data_recorder_sample_rate(rate);
    let expected = reply(
        &mut expected_state,
        &expected_shared,
        Command::DataRecord,
        &[1, 0],
    );
    assert_eq!(actual, expected);
}
