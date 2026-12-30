//! Behavioral tests for Float Out Boy's app-data command wire protocol.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand as Command, parse_all_data_mode,
};
use crate::protocol::FloatOutBoyRealtimeSelectedRequest;

const COMMANDS: [(Command, u8); 32] = [
    (Command::Info, 0),
    (Command::GetRtData, 1),
    (Command::RtTune, 2),
    (Command::TuneDefaults, 3),
    (Command::CfgSave, 4),
    (Command::CfgRestore, 5),
    (Command::TuneOther, 6),
    (Command::Booster, 8),
    (Command::PrintInfo, 9),
    (Command::GetAllData, 10),
    (Command::Experiment, 11),
    (Command::Lock, 12),
    (Command::Handtest, 13),
    (Command::TuneTilt, 14),
    (Command::Remote, 15),
    (Command::LightsControl, 20),
    (Command::Flywheel, 22),
    (Command::LcmPoll, 24),
    (Command::LcmLightInfo, 25),
    (Command::LcmLightCtrl, 26),
    (Command::LcmDeviceInfo, 27),
    (Command::ChargingState, 28),
    (Command::LcmGetBattery, 29),
    (Command::RealtimeDataInternal, 31),
    (Command::RealtimeDataInternalIds, 32),
    (Command::RealtimeData, 33),
    (Command::AlertsList, 35),
    (Command::AlertsControl, 36),
    (Command::DataRecord, 41),
    (Command::DataRecordHeader, 42),
    (Command::DataRecordData, 43),
    (Command::LcmDebug, 99),
];

#[test]
fn command_wire_ids_round_trip_and_parse_with_payload() {
    for (command, id) in COMMANDS {
        assert_eq!(command.id(), id);
        assert_eq!(Command::try_from(id), Ok(command));
        let packet = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, id, 0xa5, 0x5a];
        assert_eq!(
            vescpkg_rs::protocol_app_data::parse_app_data_command::<Command>(
                &packet,
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            ),
            Some((command, &[0xa5, 0x5a][..]))
        );
    }
}

#[test]
fn unknown_commands_and_truncated_headers_are_rejected() {
    assert!(Command::try_from(7).is_err());
    assert!(Command::try_from(255).is_err());
    for packet in [
        &[][..],
        &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID][..],
        &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 255][..],
    ] {
        assert_eq!(
            vescpkg_rs::protocol_app_data::parse_app_data_command::<Command>(
                packet,
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            ),
            None
        );
    }
}

#[test]
fn selected_realtime_parser_rejects_truncated_payloads() {
    for payload in [&[][..], &[0][..], &[0, 0, 0, 0][..]] {
        assert_eq!(FloatOutBoyRealtimeSelectedRequest::parse(payload), None);
    }
    assert!(FloatOutBoyRealtimeSelectedRequest::parse(&[0, 0, 0, 0, 1]).is_some());
}

#[test]
fn all_data_mode_parser_accepts_only_single_byte_payloads() {
    assert_eq!(parse_all_data_mode(&[]), None);
    assert_eq!(parse_all_data_mode(&[4, 1]), None);
    assert_eq!(parse_all_data_mode(&[4]), Some(4));
    assert_eq!(parse_all_data_mode(&[9]), Some(9));
}
