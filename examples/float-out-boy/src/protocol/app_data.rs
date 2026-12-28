//! App-data protocol types re-exported from [`refloat_protocol`] with Float Out Boy aliases.

pub use refloat_protocol::{
    Command as FloatOutBoyAppDataCommand, PACKAGE_ID as FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
};

/// Return whether this Refloat command changes tune/config values.
#[must_use]
pub const fn is_tune_command(command: FloatOutBoyAppDataCommand) -> bool {
    match command {
        FloatOutBoyAppDataCommand::TuneDefaults
        | FloatOutBoyAppDataCommand::RtTune
        | FloatOutBoyAppDataCommand::TuneTilt
        | FloatOutBoyAppDataCommand::TuneOther
        | FloatOutBoyAppDataCommand::Booster => true,
        FloatOutBoyAppDataCommand::Info
        | FloatOutBoyAppDataCommand::GetRtData
        | FloatOutBoyAppDataCommand::CfgSave
        | FloatOutBoyAppDataCommand::CfgRestore
        | FloatOutBoyAppDataCommand::PrintInfo
        | FloatOutBoyAppDataCommand::GetAllData
        | FloatOutBoyAppDataCommand::Experiment
        | FloatOutBoyAppDataCommand::Lock
        | FloatOutBoyAppDataCommand::Handtest
        | FloatOutBoyAppDataCommand::Remote
        | FloatOutBoyAppDataCommand::LightsControl
        | FloatOutBoyAppDataCommand::Flywheel
        | FloatOutBoyAppDataCommand::LcmPoll
        | FloatOutBoyAppDataCommand::LcmLightInfo
        | FloatOutBoyAppDataCommand::LcmLightCtrl
        | FloatOutBoyAppDataCommand::LcmDeviceInfo
        | FloatOutBoyAppDataCommand::ChargingState
        | FloatOutBoyAppDataCommand::LcmGetBattery
        | FloatOutBoyAppDataCommand::RealtimeDataInternal
        | FloatOutBoyAppDataCommand::RealtimeDataInternalIds
        | FloatOutBoyAppDataCommand::RealtimeData
        | FloatOutBoyAppDataCommand::AlertsList
        | FloatOutBoyAppDataCommand::AlertsControl
        | FloatOutBoyAppDataCommand::DataRecord
        | FloatOutBoyAppDataCommand::DataRecordHeader
        | FloatOutBoyAppDataCommand::DataRecordData
        | FloatOutBoyAppDataCommand::LcmDebug => false,
    }
}

vescpkg_rs::typed_newtypes! {
    attributes { #[derive(Debug, Clone, Copy, PartialEq, Eq)] }
    /// Float Out Boy all-data request mode byte.
    #[derive(PartialOrd, Ord, Hash)]
    pub struct FloatOutBoyAllDataMode(u8) => from_source_id(source_id), source_id;
    /// Float Out Boy all-data request.
    pub struct FloatOutBoyAllDataRequest(FloatOutBoyAllDataMode) => new(mode), mode;
}

impl FloatOutBoyAllDataMode {
    /// Return whether the mode includes mode 2 extension fields.
    #[must_use]
    pub const fn includes_mode2(self) -> bool {
        self.source_id() >= 2
    }

    /// Return whether the mode includes mode 3 extension fields.
    #[must_use]
    pub const fn includes_mode3(self) -> bool {
        self.source_id() >= 3
    }

    /// Return whether the mode includes mode 4 extension fields.
    #[must_use]
    pub const fn includes_mode4(self) -> bool {
        self.source_id() >= 4
    }
}

impl FloatOutBoyAllDataRequest {
    /// Parse the payload after a validated package and command header.
    #[must_use]
    pub fn parse_payload(payload: &[u8]) -> Option<Self> {
        let &[mode] = payload else { return None };
        Some(Self::new(FloatOutBoyAllDataMode::from_source_id(mode)))
    }
}

#[cfg(test)]
mod tests;
