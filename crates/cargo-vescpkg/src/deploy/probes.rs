use std::time::Duration;

use super::DeployError;
use crate::package_install::PackageInstallError;
use crate::package_transport::{
    BtlePackageInstallTransport, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion,
    FirmwareVersionInfo, LispStats, VescClientError, open_vesc_session,
};
use vescpkg_client::DeviceTarget;

pub(super) const CUSTOM_APP_DATA_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const LISP_STATS_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_IMU_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_VALUES_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);

/// Failure while reading or updating firmware IMU settings.
#[derive(Debug)]
pub enum FirmwareImuProbeError {
    /// Opening the device or completing firmware preflight failed.
    Connect(PackageInstallError),
    /// A read-only app-config query or decode failed.
    Read(PackageInstallError),
    /// The read-modify-write exchange failed; the device state may have changed.
    Update(PackageInstallError),
    /// The post-update readback failed after the update request may have been accepted.
    PostUpdateReadback(PackageInstallError),
    /// The live values returned by the device differ from the requested float32 values.
    ReadbackMismatch {
        /// Values requested by the CLI.
        requested: FirmwareImuSettings,
        /// Values returned by the device after the update.
        actual: FirmwareImuSettings,
    },
}

impl std::fmt::Display for FirmwareImuProbeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Connect(error) => write!(f, "connect or firmware preflight failed: {error}"),
            Self::Read(error) => write!(f, "firmware IMU read failed: {error}"),
            Self::Update(error) => {
                write!(
                    f,
                    "firmware IMU update failed; device state may have changed: {error}"
                )
            }
            Self::PostUpdateReadback(error) => write!(
                f,
                "firmware IMU update may have succeeded, but post-update readback failed: {error}"
            ),
            Self::ReadbackMismatch { requested, actual } => write!(
                f,
                "firmware IMU update readback mismatch: requested kp={}, ki={}, decay={}; got kp={}, ki={}, decay={}",
                requested.mahony_kp(),
                requested.mahony_ki(),
                requested.acceleration_confidence_decay(),
                actual.mahony_kp(),
                actual.mahony_ki(),
                actual.acceleration_confidence_decay(),
            ),
        }
    }
}

impl std::error::Error for FirmwareImuProbeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Connect(error)
            | Self::Read(error)
            | Self::Update(error)
            | Self::PostUpdateReadback(error) => Some(error),
            Self::ReadbackMismatch { .. } => None,
        }
    }
}

/// Opens BLE and exchanges one custom app-data payload with the installed package.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or the package response fails.
pub fn run_custom_app_data_probe(
    target: DeviceTarget,
    payload: &[u8],
) -> Result<CustomAppDataProbeReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let response = transport
            .custom_app_data(payload, CUSTOM_APP_DATA_RESPONSE_TIMEOUT)
            .map_err(DeployError::Transport)?;
        Ok(CustomAppDataProbeReport {
            firmware_version,
            response,
        })
    })();
    transport.close();
    result
}

/// Opens a shared BLE or USB session and reads raw custom-configuration bytes.
///
/// # Errors
///
/// Returns an error when session opening, the config response, or disconnect fails.
pub fn run_custom_config_probe(
    target: DeviceTarget,
    index: u8,
) -> Result<Vec<u8>, VescClientError> {
    let mut session = open_vesc_session(&target)?;
    let result = session.custom_config_bytes(index);
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(_), Err(error)) => Err(error),
        (Ok(bytes), Ok(())) => Ok(bytes),
    }
}

/// Sends one explicit raw firmware command over a shared typed device session.
///
/// The command is never retried. After a write attempt, a failure may leave the device-side
/// outcome unknown because arbitrary command semantics are not available to the host.
pub fn run_raw_message_probe(
    target: DeviceTarget,
    command: u8,
    payload: &[u8],
    expected_reply_command: u8,
    timeout: Duration,
) -> Result<Vec<u8>, VescClientError> {
    let mut session = open_vesc_session(&target)?;
    let result = session.raw_command_exchange(command, payload, expected_reply_command, timeout);
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(_), Err(error)) => Err(error),
        (Ok(reply), Ok(())) => Ok(reply),
    }
}

/// Opens a shared BLE or USB session and reads firmware identity.
///
/// # Errors
///
/// Returns an error when session opening, the identity response, or disconnect fails.
pub fn run_firmware_identity_probe(
    target: DeviceTarget,
) -> Result<FirmwareVersionInfo, VescClientError> {
    let mut session = open_vesc_session(&target)?;
    let result = session.confirm_fw_version();
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(_), Err(error)) => Err(error),
        (Ok(info), Ok(())) => Ok(info),
    }
}

/// Firmware identity and setup values captured by one read-only BLE probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareValuesProbeReport {
    firmware_version: FirmwareVersion,
    values: FirmwareSetupValues,
}

impl FirmwareValuesProbeReport {
    /// Return the firmware version captured during preflight.
    #[must_use]
    pub const fn firmware_version(self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the controller setup values.
    #[must_use]
    pub const fn values(self) -> FirmwareSetupValues {
        self.values
    }
}

/// Opens BLE and reads the controller firmware identity, odometer, and uptime.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or decoding fails.
pub fn run_firmware_values_probe(
    target: DeviceTarget,
) -> Result<FirmwareValuesProbeReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let values = transport
            .firmware_setup_values(FIRMWARE_VALUES_RESPONSE_TIMEOUT)
            .map_err(DeployError::Transport)?;
        Ok(FirmwareValuesProbeReport {
            firmware_version,
            values,
        })
    })();
    transport.close();
    result
}

/// Opens BLE and reads the Lisp evaluator's current runtime statistics.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or the Lisp response fails.
pub fn run_lisp_stats_probe(target: DeviceTarget) -> Result<LispStats, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = transport
        .lisp_stats(LISP_STATS_RESPONSE_TIMEOUT)
        .map_err(DeployError::Transport);
    transport.close();
    result
}

/// Operation performed by [`run_firmware_imu_probe`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ImuAction {
    /// Read the live firmware IMU AHRS settings without changing controller state.
    Read,
    /// Update the live firmware IMU AHRS settings in RAM without storing to flash.
    SetLive(FirmwareImuSettings),
    /// Update and store the firmware IMU AHRS settings in flash.
    Store(FirmwareImuSettings),
}

/// Opens BLE and reads or updates the live firmware IMU AHRS settings.
///
/// # Errors
///
/// Returns an error when connection, app-config read/update, or post-update verification fails.
pub fn run_firmware_imu_probe(
    target: DeviceTarget,
    action: ImuAction,
) -> Result<FirmwareImuSettings, FirmwareImuProbeError> {
    let transport = BtlePackageInstallTransport::new().map_err(FirmwareImuProbeError::Connect)?;
    transport
        .open(target)
        .map_err(FirmwareImuProbeError::Connect)?;
    let result = (|| match action {
        ImuAction::Read => transport
            .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
            .map_err(FirmwareImuProbeError::Read),
        ImuAction::SetLive(requested) => {
            transport
                .set_firmware_imu_settings_live(requested, FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::Update)?;
            let actual = transport
                .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::PostUpdateReadback)?;
            verify_firmware_imu_readback(requested, actual)?;
            Ok(actual)
        }
        ImuAction::Store(requested) => {
            transport
                .store_firmware_imu_settings(requested, FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::Update)?;
            let actual = transport
                .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::PostUpdateReadback)?;
            verify_firmware_imu_readback(requested, actual)?;
            Ok(actual)
        }
    })();
    transport.close();
    result
}

fn verify_firmware_imu_readback(
    requested: FirmwareImuSettings,
    actual: FirmwareImuSettings,
) -> Result<(), FirmwareImuProbeError> {
    // Both values are float32, which is also the precision of the app-config wire fields.
    if actual == requested {
        Ok(())
    } else {
        Err(FirmwareImuProbeError::ReadbackMismatch { requested, actual })
    }
}

/// One custom app-data response and its preflight firmware identity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CustomAppDataProbeReport {
    firmware_version: FirmwareVersion,
    response: Vec<u8>,
}

impl CustomAppDataProbeReport {
    /// Return the firmware version captured before the request.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the package response payload.
    #[must_use]
    pub fn response(&self) -> &[u8] {
        &self.response
    }
}

#[cfg(test)]
mod tests {
    use super::{FirmwareImuProbeError, verify_firmware_imu_readback};
    use crate::package_transport::FirmwareImuSettings;

    #[test]
    fn firmware_imu_readback_accepts_exact_float32_round_trip() {
        let requested =
            FirmwareImuSettings::new(f32::from_bits(0x3dcccccd), f32::from_bits(0x3ecccccd), 0.0);
        let read_back =
            FirmwareImuSettings::new(f32::from_bits(0x3dcccccd), f32::from_bits(0x3ecccccd), 0.0);
        assert!(verify_firmware_imu_readback(requested, read_back).is_ok());
    }

    #[test]
    fn firmware_imu_readback_rejects_a_clamped_value() {
        let requested = FirmwareImuSettings::new(0.1, 0.4, 0.0);
        let read_back = FirmwareImuSettings::new(0.1, 0.2, 0.0);
        assert!(matches!(
            verify_firmware_imu_readback(requested, read_back),
            Err(FirmwareImuProbeError::ReadbackMismatch { .. })
        ));
    }

    #[test]
    fn firmware_imu_update_errors_disclose_uncertain_device_state() {
        use crate::package_install::PackageInstallError;

        let update = FirmwareImuProbeError::Update(PackageInstallError::Device("timeout".into()));
        assert!(update.to_string().contains("device state may have changed"));
        let readback = FirmwareImuProbeError::PostUpdateReadback(PackageInstallError::Device(
            "reply timeout".into(),
        ));
        assert!(readback.to_string().contains("update may have succeeded"));
    }
}
