use super::{
    ALERTS_HISTORY_CAPACITY, FAULT_NAME_MAX_BYTES, IMU_TIMEOUT_ALERT_ID, bounded_fault_name,
    encode_alerts_list,
};
use vescpkg_rs::{FIRMWARE_FAULT_ALERT_ID, FirmwareFaultHistory};
use vescpkg_rs::{FirmwareFault, FirmwareFaultId, SystemInstant};

#[test]
fn imu_timeout_alert_uses_second_mask_bit_and_logs_transitions() {
    let mut history = FirmwareFaultHistory::<20>::default();

    history.record_alert(IMU_TIMEOUT_ALERT_ID, true, SystemInstant::from_ticks(10));
    history.record_alert(IMU_TIMEOUT_ALERT_ID, true, SystemInstant::from_ticks(11));
    assert_eq!(history.active_alert_mask(), 0b10);
    assert!(!history.fatal_error());

    history.update(
        FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet),
        SystemInstant::from_ticks(12),
        true,
    );
    assert_eq!(history.active_alert_mask(), 0b11);
    assert!(history.fatal_error());

    history.record_alert(IMU_TIMEOUT_ALERT_ID, false, SystemInstant::from_ticks(15));
    assert_eq!(history.active_alert_mask(), 0b01);

    let mut records = Vec::new();
    history.for_each_record_since(SystemInstant::from_ticks(0), |record| {
        records.push((record.id, record.active));
        true
    });
    assert_eq!(
        records,
        [
            (IMU_TIMEOUT_ALERT_ID, true),
            (FIRMWARE_FAULT_ALERT_ID, true),
            (IMU_TIMEOUT_ALERT_ID, false),
        ]
    );
}

#[test]
fn fault_names_match_refloats_fifty_byte_wire_limit() {
    let long_name = [b'X'; FAULT_NAME_MAX_BYTES + 1];

    assert_eq!(bounded_fault_name(b"SHORT"), b"SHORT");
    assert_eq!(
        bounded_fault_name(&long_name),
        &long_name[..FAULT_NAME_MAX_BYTES],
    );
}

#[test]
fn fault_names_drop_refloats_firmware_prefix() {
    assert_eq!(
        bounded_fault_name(b"FAULT_CODE_OVER_VOLTAGE"),
        b"OVER_VOLTAGE",
    );
}

#[test]
fn alerts_encoder_preserves_short_header_and_record_boundaries() {
    use vescpkg_rs::test_support::FirmwareTest;

    let telemetry = FirmwareTest::new().telemetry();
    let mut history = FirmwareFaultHistory::<ALERTS_HISTORY_CAPACITY>::default();
    let mut buf = [0xAA; 12 + 58];

    for (len, expected) in [0, 1, 2, 2, 2, 2, 6, 6, 6, 6, 10, 11]
        .into_iter()
        .enumerate()
    {
        assert_eq!(
            encode_alerts_list(&history, telemetry, &[], &mut buf[..len]),
            expected
        );
    }
    assert_eq!(encode_alerts_list(&history, telemetry, &[], &mut buf), 12);
    assert_eq!(buf[11], 0);

    history.record_alert(IMU_TIMEOUT_ALERT_ID, true, SystemInstant::from_ticks(5));
    assert_eq!(
        encode_alerts_list(&history, telemetry, &[], &mut buf[..12 + 57]),
        12
    );
    assert_eq!(buf[11], 0);
    assert_eq!(encode_alerts_list(&history, telemetry, &[], &mut buf), 19);
    assert_eq!(buf[11], 1);
    assert_eq!(u32::from_be_bytes(buf[12..16].try_into().unwrap()), 5);
    assert_eq!(&buf[16..19], &[IMU_TIMEOUT_ALERT_ID, 1, 0]);
}

#[test]
fn alerts_encoder_keeps_wrapped_timestamps_after_nonzero_since() {
    use vescpkg_rs::test_support::FirmwareTest;

    let telemetry = FirmwareTest::new().telemetry();
    let mut history = FirmwareFaultHistory::<ALERTS_HISTORY_CAPACITY>::default();
    history.record_alert(
        IMU_TIMEOUT_ALERT_ID,
        true,
        SystemInstant::from_ticks(u32::MAX),
    );
    history.record_alert(IMU_TIMEOUT_ALERT_ID, false, SystemInstant::from_ticks(0));
    history.record_alert(IMU_TIMEOUT_ALERT_ID, true, SystemInstant::from_ticks(1));
    let mut buf = [0; 12 + 58 * 3];

    let written = encode_alerts_list(&history, telemetry, &(u32::MAX - 1).to_be_bytes(), &mut buf);

    assert_eq!(buf[11], 3);
    assert_eq!(written, 12 + 7 * 3);
    assert_eq!(
        u32::from_be_bytes(buf[12..16].try_into().unwrap()),
        u32::MAX
    );
    assert_eq!(u32::from_be_bytes(buf[19..23].try_into().unwrap()), 0);
    assert_eq!(u32::from_be_bytes(buf[26..30].try_into().unwrap()), 1);

    // A zero cursor instead requests every record except the zero tick.
    let written = encode_alerts_list(&history, telemetry, &[0; 4], &mut buf);
    assert_eq!(written, 12 + 7 * 2);
    assert_eq!(buf[11], 2);
    assert_eq!(&buf[12..16], &u32::MAX.to_be_bytes());
    assert_eq!(&buf[19..23], &1_u32.to_be_bytes());
}

#[test]
fn alerts_history_seqlock_round_trips_empty_and_evicted_history() {
    use super::ALERTS_HISTORY_CAPACITY;
    use vescpkg_rs::Seqlock;

    let empty = FirmwareFaultHistory::<ALERTS_HISTORY_CAPACITY>::default();
    let (seqlock, mut tx) = Seqlock::<_, ()>::new_pair(empty);
    let decoded = seqlock.read().expect("empty history read");
    assert_eq!(decoded.active_alert_mask(), 0);
    assert_eq!(decoded.firmware_fault_code().wire_code(), 0);
    assert!(!decoded.fatal_error());

    let mut history = FirmwareFaultHistory::<ALERTS_HISTORY_CAPACITY>::default();
    history.update(
        FirmwareFault::Active(FirmwareFaultId::AbsoluteOverCurrent),
        SystemInstant::from_ticks(1),
        true,
    );
    history.update(FirmwareFault::None, SystemInstant::from_ticks(2), true);
    for tick in 3_u32..28 {
        history.record_alert(2, tick % 2 == 1, SystemInstant::from_ticks(tick));
    }

    seqlock.write_ref(&mut tx, &history);
    let decoded = seqlock.read().expect("populated history read");
    assert_eq!(decoded.active_alert_mask(), history.active_alert_mask());
    assert_eq!(decoded.firmware_fault_code(), history.firmware_fault_code());
    assert!(decoded.fatal_error());
    assert!(decoded.is_alert_active(2));
    assert!(!decoded.firmware_fault_active());

    let mut expected_records = Vec::new();
    history.for_each_record(|record| {
        expected_records.push(record);
        true
    });
    let mut actual_records = Vec::new();
    decoded.for_each_record(|record| {
        actual_records.push(record);
        true
    });
    assert_eq!(actual_records, expected_records);

    let mut since_records = Vec::new();
    decoded.for_each_record_since(SystemInstant::from_ticks(25), |record| {
        since_records.push(record.timestamp);
        true
    });
    assert_eq!(
        since_records,
        [SystemInstant::from_ticks(26), SystemInstant::from_ticks(27)]
    );
}

#[test]
fn clearing_fatal_alert_marks_history_for_publication() {
    use crate::package::test_support::board;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use vescpkg_rs::FirmwareFaultId;

    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.alert_tracker.update(
        FirmwareFault::Active(FirmwareFaultId::AbsoluteOverCurrent),
        SystemInstant::from_ticks(1),
        true,
    );
    state.alerts_dirty = false;
    assert!(state.alert_tracker.fatal_error());

    state.clear_fatal_alert();

    assert!(!state.alert_tracker.fatal_error());
    assert!(state.alerts_dirty);
}
