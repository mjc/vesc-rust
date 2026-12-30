//! Typed VESC BLE and USB serial targets, optional CAN forwarding, and CLI flags.

use uuid::Uuid;
use vesc_protocol::can::{CanNodeId, CanRoute};

use crate::discovery::VESC_BLE_UART_SERVICE_UUID;

const DEFAULT_BLE_DEVICE_NAME_HINT: &str = "vesc-loopback-test";
const DEFAULT_BLE_SERVICE_NAME_HINT: &str = "vesc-loopback-service";

/// A BLE peripheral selector parsed from CLI or API target options.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BleSelector {
    /// Match the advertised BLE device name.
    Name(String),
    /// Match the advertised BLE device address.
    Address(String),
    /// Match both advertised BLE device name and address.
    NameAndAddress {
        /// Expected advertised BLE device name.
        name: String,
        /// Expected BLE device address.
        address: String,
    },
}

/// A device route selected once from shared CLI flags or caller configuration.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum DeviceTarget {
    /// Scan for any VESC BLE UART peripheral.
    #[default]
    Auto,
    /// Auto-detect an attached USB VESC serial port.
    Usb,
    /// Open the specified serial port path.
    SerialPort(String),
    /// Connect to a BLE peripheral matching the selector.
    Ble(BleSelector),
    /// Forward through one directly connected controller. Use [`Self::with_can_node`]
    /// to validate the bridge when building a target.
    Can {
        /// Physical connection to the bridge.
        bridge: Box<DeviceTarget>,
        /// Unicast destination on the bridge's CAN bus.
        node: CanNodeId,
    },
}

impl DeviceTarget {
    /// Selects a CAN node behind this physical bridge.
    ///
    /// # Errors
    ///
    /// Returns an error if this target already forwards to a CAN node.
    pub fn with_can_node(self, node: CanNodeId) -> Result<Self, String> {
        if let Self::Can { .. } = self {
            return Err("cannot forward through another CAN node".to_owned());
        }
        Ok(Self::Can {
            bridge: Box::new(self),
            node,
        })
    }

    /// Returns the command destination for this target.
    #[must_use]
    pub const fn can_route(&self) -> CanRoute {
        match self {
            Self::Can { node, .. } => CanRoute::Forwarded(*node),
            Self::Auto | Self::Usb | Self::SerialPort(_) | Self::Ble(_) => CanRoute::Local,
        }
    }

    /// Returns the physical target used to open the transport.
    #[must_use]
    pub fn bridge_target(&self) -> &Self {
        match self {
            Self::Can { bridge, .. } => bridge,
            Self::Auto | Self::Usb | Self::SerialPort(_) | Self::Ble(_) => self,
        }
    }

    /// Returns the preferred BLE device-name match hint, if one applies to this route.
    #[must_use]
    pub fn device_name_hint(&self) -> &str {
        match self.bridge_target() {
            Self::Auto => DEFAULT_BLE_DEVICE_NAME_HINT,
            Self::Ble(BleSelector::Name(name) | BleSelector::NameAndAddress { name, .. }) => name,
            Self::Usb
            | Self::SerialPort(_)
            | Self::Ble(BleSelector::Address(_))
            | Self::Can { .. } => "",
        }
    }

    /// Returns the preferred BLE service-name match hint, if one applies to this route.
    #[must_use]
    pub fn service_name_hint(&self) -> &str {
        match self.bridge_target() {
            Self::Auto => DEFAULT_BLE_SERVICE_NAME_HINT,
            Self::Usb | Self::SerialPort(_) | Self::Ble(_) | Self::Can { .. } => "",
        }
    }

    /// Returns the explicit BLE device name filter, if one was provided.
    #[must_use]
    pub fn ble_name(&self) -> Option<&str> {
        match self.bridge_target() {
            Self::Ble(BleSelector::Name(name) | BleSelector::NameAndAddress { name, .. }) => {
                Some(name)
            }
            Self::Auto
            | Self::Usb
            | Self::SerialPort(_)
            | Self::Ble(BleSelector::Address(_))
            | Self::Can { .. } => None,
        }
    }

    /// Returns the explicit BLE address filter, if one was provided.
    #[must_use]
    pub fn address(&self) -> Option<&str> {
        match self.bridge_target() {
            Self::Ble(
                BleSelector::Address(address) | BleSelector::NameAndAddress { address, .. },
            ) => Some(address),
            Self::Auto
            | Self::Usb
            | Self::SerialPort(_)
            | Self::Ble(BleSelector::Name(_))
            | Self::Can { .. } => None,
        }
    }

    /// Returns the explicit serial device path, if one was provided.
    #[must_use]
    pub fn serial_port_path(&self) -> Option<&str> {
        match self.bridge_target() {
            Self::SerialPort(port) => Some(port),
            Self::Auto | Self::Usb | Self::Ble(_) | Self::Can { .. } => None,
        }
    }

    /// Returns whether USB serial auto-detection was requested.
    #[must_use]
    pub fn is_usb_auto(&self) -> bool {
        matches!(self.bridge_target(), Self::Usb)
    }

    /// Returns whether this target uses USB/serial instead of BLE.
    #[must_use]
    pub fn is_serial(&self) -> bool {
        matches!(self.bridge_target(), Self::Usb | Self::SerialPort(_))
    }

    /// Returns a human-readable label describing the target route.
    #[must_use]
    pub fn progress_label(&self) -> String {
        let bridge = match self.bridge_target() {
            Self::SerialPort(port) => port.clone(),
            Self::Usb => "USB VESC".to_owned(),
            Self::Ble(
                BleSelector::Address(address) | BleSelector::NameAndAddress { address, .. },
            ) => address.clone(),
            Self::Ble(BleSelector::Name(name)) => name.clone(),
            Self::Auto | Self::Can { .. } => "VESC BLE UART".to_owned(),
        };
        match self.can_route() {
            CanRoute::Local => bridge,
            CanRoute::Forwarded(node) => format!("{bridge} → CAN {node}"),
        }
    }

    pub(crate) fn matches_ble_properties(
        &self,
        address: Option<&str>,
        local_name: Option<&str>,
        services: &[Uuid],
    ) -> bool {
        match self.bridge_target() {
            Self::Auto => {
                let name_matches = local_name.is_some_and(|name| {
                    name.eq_ignore_ascii_case(DEFAULT_BLE_DEVICE_NAME_HINT)
                        || name.eq_ignore_ascii_case(DEFAULT_BLE_SERVICE_NAME_HINT)
                });
                let service_matches = services.contains(&VESC_BLE_UART_SERVICE_UUID);
                name_matches || service_matches
            }
            Self::Ble(BleSelector::Name(expected_name)) => {
                local_name.is_some_and(|name| name.eq_ignore_ascii_case(expected_name))
            }
            Self::Ble(BleSelector::Address(expected_address)) => {
                address.is_some_and(|actual| actual.eq_ignore_ascii_case(expected_address))
            }
            Self::Ble(BleSelector::NameAndAddress {
                name: expected_name,
                address: expected_address,
            }) => {
                local_name.is_some_and(|name| name.eq_ignore_ascii_case(expected_name))
                    && address.is_some_and(|actual| actual.eq_ignore_ascii_case(expected_address))
            }
            Self::SerialPort(_) | Self::Usb | Self::Can { .. } => false,
        }
    }
}

/// Shared CLI flags for selecting a VESC BLE or USB serial device, or a saved profile.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, Default, PartialEq, Eq, clap::Args)]
pub struct DeviceArgs {
    /// Saved device profile name or stable UUID from the user profile store.
    #[arg(
        long = "device-profile",
        value_name = "NAME_OR_ID",
        conflicts_with_all = ["device_name", "address", "port", "usb"]
    )]
    pub device_profile: Option<String>,
    /// BLE device name to match during scan.
    #[arg(long = "device", conflicts_with_all = ["device_profile", "port", "usb"])]
    pub device_name: Option<String>,
    /// BLE device address to match during scan.
    #[arg(long, conflicts_with_all = ["device_profile", "port", "usb"])]
    pub address: Option<String>,
    /// Serial device path to open directly instead of BLE.
    #[arg(long, value_name = "PATH", conflicts_with_all = ["device_profile", "device_name", "address", "usb"])]
    pub port: Option<String>,
    /// Auto-detect an attached USB VESC serial port.
    #[arg(long, conflicts_with_all = ["device_profile", "device_name", "address", "port"])]
    pub usb: bool,
    /// Forward commands to CAN node ID 0 through 254 via the selected bridge.
    #[arg(long = "can-id", value_name = "ID")]
    pub can_id: Option<CanNodeId>,
}

#[cfg(feature = "cli")]
impl DeviceArgs {
    /// Returns the node explicitly requested with `--can-id`.
    #[must_use]
    pub const fn can_id(&self) -> Option<CanNodeId> {
        self.can_id
    }

    /// Validates the parsed flags and converts them into a typed [`DeviceTarget`].
    ///
    /// When `--device-profile` is set, loads the default user [`crate::ProfileStore`] and resolves
    /// the named profile before returning a [`DeviceTarget`].
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// the requested profile cannot be loaded, resolved, or used as a physical bridge.
    pub fn try_into_target(self) -> Result<DeviceTarget, String> {
        self.resolve_target(|selector| {
            crate::profile::ProfileStore::load_default()
                .and_then(|store| store.resolve_target(selector))
                .map_err(|error| error.to_string())
        })
    }

    /// Validates the parsed flags and converts them into a typed [`DeviceTarget`],
    /// resolving `--device-profile` against the provided [`crate::ProfileStore`] without disk I/O.
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// `--device-profile` is missing from `store` or already specifies a CAN node
    /// when `--can-id` is supplied.
    pub fn try_into_target_with_store(
        self,
        store: &crate::profile::ProfileStore,
    ) -> Result<DeviceTarget, String> {
        self.resolve_target(|selector| {
            store
                .resolve_target(selector)
                .map_err(|error| error.to_string())
        })
    }

    fn resolve_target(
        self,
        resolve_profile: impl FnOnce(&str) -> Result<DeviceTarget, String>,
    ) -> Result<DeviceTarget, String> {
        let bridge = match (
            self.device_profile,
            self.port,
            self.usb,
            self.device_name,
            self.address,
        ) {
            (Some(selector), None, false, None, None) => resolve_profile(&selector)?,
            (None, Some(port), false, None, None) => DeviceTarget::SerialPort(port),
            (None, None, true, None, None) => DeviceTarget::Usb,
            (None, None, false, None, None) => DeviceTarget::Auto,
            (None, None, false, Some(name), Some(address)) => {
                DeviceTarget::Ble(BleSelector::NameAndAddress { name, address })
            }
            (None, None, false, Some(name), None) => DeviceTarget::Ble(BleSelector::Name(name)),
            (None, None, false, None, Some(address)) => {
                DeviceTarget::Ble(BleSelector::Address(address))
            }
            _ => return Err("device route flags cannot be combined".to_owned()),
        };
        match self.can_id {
            Some(node) => bridge.with_can_node(node),
            None => Ok(bridge),
        }
    }
}

#[cfg(test)]
mod tests {
    use vesc_protocol::can::{CanNodeId, CanRoute};

    use super::{BleSelector, DeviceTarget};

    #[test]
    fn can_target_preserves_bridge_and_rejects_a_second_hop() {
        let bridge = DeviceTarget::SerialPort("/dev/ttyACM0".to_owned());
        assert_eq!(bridge.can_route(), CanRoute::Local);
        assert_eq!(bridge.bridge_target(), &bridge);
        let target = bridge
            .clone()
            .with_can_node(CanNodeId::MAX)
            .expect("first hop");
        assert_eq!(target.bridge_target(), &bridge);
        assert_eq!(target.can_route(), CanRoute::Forwarded(CanNodeId::MAX));
        assert!(target.clone().with_can_node(CanNodeId::MIN).is_err());
        assert_eq!(target.serial_port_path(), Some("/dev/ttyACM0"));
        assert!(target.is_serial());
        assert_eq!(target.progress_label(), "/dev/ttyACM0 → CAN 254");
    }

    #[test]
    fn device_target_helpers_cover_all_route_variants() {
        assert_eq!(DeviceTarget::Auto.device_name_hint(), "vesc-loopback-test");
        assert_eq!(
            DeviceTarget::Auto.service_name_hint(),
            "vesc-loopback-service"
        );
        assert!(!DeviceTarget::Auto.is_serial());
        assert!(!DeviceTarget::Auto.is_usb_auto());

        assert!(DeviceTarget::Usb.is_serial());
        assert!(DeviceTarget::Usb.is_usb_auto());
        assert_eq!(DeviceTarget::Usb.serial_port_path(), None);

        let serial = DeviceTarget::SerialPort("/dev/cu.usbmodem303".to_owned());
        assert!(serial.is_serial());
        assert!(!serial.is_usb_auto());
        assert_eq!(serial.serial_port_path(), Some("/dev/cu.usbmodem303"));

        let named = DeviceTarget::Ble(BleSelector::Name("PintV".to_owned()));
        assert_eq!(named.ble_name(), Some("PintV"));
        assert_eq!(named.device_name_hint(), "PintV");
        assert_eq!(named.address(), None);
        assert!(!named.is_serial());

        let addressed = DeviceTarget::Ble(BleSelector::Address("AA:BB".to_owned()));
        assert_eq!(addressed.ble_name(), None);
        assert_eq!(addressed.address(), Some("AA:BB"));
        assert!(!addressed.is_serial());

        let both = DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: "VESC BLE UART".to_owned(),
            address: "AA:BB".to_owned(),
        });
        assert_eq!(both.ble_name(), Some("VESC BLE UART"));
        assert_eq!(both.device_name_hint(), "VESC BLE UART");
        assert_eq!(both.address(), Some("AA:BB"));
        assert!(!both.is_serial());
    }

    #[test]
    fn session_opening_accepts_typed_target_and_reports_selected_serial_route() {
        let target = DeviceTarget::SerialPort("/vescpkg-client-missing-test-device".to_owned());
        let mut stages = Vec::new();
        let error = crate::session::open_vesc_session_with_status(&target, None, &mut |stage| {
            stages.push(stage.to_owned());
        })
        .expect_err("missing serial path should fail during connect");

        assert_eq!(error.step(), crate::VescClientFailure::Connect);
        assert_eq!(
            stages,
            ["Opening serial port (/vescpkg-client-missing-test-device)"]
        );
    }

    #[test]
    fn progress_labels_match_route_variants() {
        assert_eq!(DeviceTarget::Auto.progress_label(), "VESC BLE UART");
        assert_eq!(
            DeviceTarget::Ble(BleSelector::Name("VESC BLE UART".to_owned())).progress_label(),
            "VESC BLE UART"
        );
        assert_eq!(
            DeviceTarget::Ble(BleSelector::Address("AA:BB".to_owned())).progress_label(),
            "AA:BB"
        );
        assert_eq!(DeviceTarget::Usb.progress_label(), "USB VESC");
        assert_eq!(
            DeviceTarget::SerialPort("/dev/cu.usbmodem303".to_owned()).progress_label(),
            "/dev/cu.usbmodem303"
        );
    }

    #[cfg(feature = "cli")]
    #[derive(Debug, clap::Parser)]
    struct TestCli {
        #[command(flatten)]
        device: super::DeviceArgs,
    }

    #[cfg(feature = "cli")]
    #[test]
    fn can_id_accepts_unicast_ids_with_each_bridge_selector() {
        use clap::Parser;

        for (flags, bridge) in [
            (&[][..], DeviceTarget::Auto),
            (&["--usb"][..], DeviceTarget::Usb),
            (
                &["--port", "/dev/tty0"][..],
                DeviceTarget::SerialPort("/dev/tty0".into()),
            ),
            (
                &["--device", "Board"][..],
                DeviceTarget::Ble(BleSelector::Name("Board".into())),
            ),
            (
                &["--address", "AA:BB"][..],
                DeviceTarget::Ble(BleSelector::Address("AA:BB".into())),
            ),
        ] {
            for (id, node) in [("0", CanNodeId::MIN), ("254", CanNodeId::MAX)] {
                let args = TestCli::try_parse_from(
                    ["app", "--can-id", id]
                        .into_iter()
                        .chain(flags.iter().copied()),
                )
                .expect("unicast CAN id")
                .device;
                assert_eq!(args.can_id(), Some(node));
                let target = args.try_into_target().expect("valid bridge");
                assert_eq!(target.bridge_target(), &bridge);
                assert_eq!(target.can_route(), CanRoute::Forwarded(node));
            }
        }
        for id in ["255", "256", "-1", "1.5", "abc"] {
            assert!(TestCli::try_parse_from(["app", "--can-id", id]).is_err());
        }
    }

    #[cfg(feature = "cli")]
    #[test]
    fn device_args_parses_and_rejects_conflicting_flags() {
        use clap::Parser;

        let auto = TestCli::try_parse_from(["app"]).expect("default auto");
        assert_eq!(auto.device.try_into_target(), Ok(DeviceTarget::Auto));

        let usb = TestCli::try_parse_from(["app", "--usb"]).expect("--usb");
        assert_eq!(usb.device.try_into_target(), Ok(DeviceTarget::Usb));

        let port = TestCli::try_parse_from(["app", "--port", "/dev/ttyACM0"]).expect("--port");
        assert_eq!(
            port.device.try_into_target(),
            Ok(DeviceTarget::SerialPort("/dev/ttyACM0".to_owned()))
        );

        let ble = TestCli::try_parse_from([
            "app",
            "--device",
            "VESC BLE UART",
            "--address",
            "AA:BB:CC:DD:EE:FF",
        ])
        .expect("ble name and address");
        assert_eq!(
            ble.device.try_into_target(),
            Ok(DeviceTarget::Ble(BleSelector::NameAndAddress {
                name: "VESC BLE UART".to_owned(),
                address: "AA:BB:CC:DD:EE:FF".to_owned(),
            }))
        );

        assert!(TestCli::try_parse_from(["app", "--usb", "--port", "/dev/ttyACM0"]).is_err());
        assert!(TestCli::try_parse_from(["app", "--usb", "--device", "VESC"]).is_err());
        assert!(
            TestCli::try_parse_from(["app", "--port", "/dev/ttyACM0", "--address", "AA"]).is_err()
        );
    }
}
