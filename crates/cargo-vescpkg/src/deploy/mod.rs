//! Device probe helpers and package deploy errors.

mod probes;
mod qml;

use crate::package_install::PackageInstallError;
use crate::package_transport::{VescClientError, VescSession, open_vesc_session};
use vescpkg_client::DeviceTarget;

pub use probes::{
    CustomAppDataProbeReport, FirmwareImuProbeError, FirmwareValuesProbeReport, ImuAction,
    run_custom_app_data_probe, run_custom_config_probe, run_firmware_identity_probe,
    run_firmware_imu_probe, run_firmware_values_probe, run_lisp_stats_probe, run_raw_message_probe,
};
pub use qml::{QmlAppPayload, QmlReadProbeReport, extract_qml_tab_title, run_qml_read_probe};

/// Opens a VESC session for `target`, runs `f`, and disconnects the session.
///
/// Preserves any error returned by `f` over a subsequent disconnect error.
pub(crate) fn with_session<T>(
    target: &DeviceTarget,
    f: impl FnOnce(&mut VescSession) -> Result<T, VescClientError>,
) -> Result<T, VescClientError> {
    let mut session = open_vesc_session(target)?;
    let result = f(&mut session);
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) | (Ok(_), Err(error)) => Err(error),
        (Ok(value), Ok(())) => Ok(value),
    }
}

/// Errors returned by device probes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeployError {
    /// Installing or probing over the transport failed.
    Transport(PackageInstallError),
}

impl std::fmt::Display for DeployError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Transport(error) => write!(f, "package install failed: {error}"),
        }
    }
}

impl std::error::Error for DeployError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Transport(error) => Some(error),
        }
    }
}
