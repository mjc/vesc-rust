//! Over-the-air inactive-slot updater subcommands (`lcm-flash ota ble|uart`).

use super::package_slots;
use crate::programmer::{ble, uart};
use anyhow::{Context, Result, anyhow};
use clap::{Args, Subcommand};
use lcm_protocol::recovery::{ImageVersion, SlotId};
use std::path::PathBuf;
use vescpkg_client::DeviceArgs;

/// Arguments for `lcm-flash ota`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct OtaArgs {
    /// Selected OTA transport.
    #[command(subcommand)]
    pub command: OtaCommand,
}

/// Supported `lcm-flash ota` subcommands.
#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
pub enum OtaCommand {
    /// Update one inactive application slot over BLE via the `lcm-bridge` VESC package.
    Ble(BleOtaArgs),
    /// Update only the inactive application over direct 115200-baud UART (or `unix:` socket).
    Uart {
        /// Private bundle image containing the device key.
        bundle: PathBuf,
        /// Target firmware version (RFC 1982 forward-increasing, non-zero).
        version: u32,
        /// Slot 0 (A) application binary.
        app_a: PathBuf,
        /// Slot 1 (B) application binary.
        app_b: PathBuf,
        /// Serial port path or `unix:<socket>` endpoint.
        port: String,
    },
}

/// Arguments for `lcm-flash ota ble`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct BleOtaArgs {
    /// Target VESC device route (BLE name/address, USB serial, or saved profile).
    #[command(flatten)]
    pub device: DeviceArgs,
    /// Target inactive slot (`0` or `1`).
    #[arg(long)]
    pub slot: u8,
    /// Do not send the bench-ota UART reboot trigger (use if holding PC3 manually).
    #[arg(long)]
    pub no_reboot: bool,
    /// Private bundle image containing the device key.
    pub bundle: PathBuf,
    /// Target firmware version (RFC 1982 forward-increasing, non-zero).
    pub version: u32,
    /// Slot 0 (A) application binary.
    pub app_a: PathBuf,
    /// Slot 1 (B) application binary.
    pub app_b: PathBuf,
}

pub(crate) fn run(args: OtaArgs) -> Result<()> {
    match args.command {
        OtaCommand::Ble(ble_args) => {
            let slot = SlotId::try_from_u8(ble_args.slot).context("slot must be 0 or 1")?;
            let version = ImageVersion::try_new(ble_args.version)
                .context("image version must be non-zero")?;
            let target = ble_args
                .device
                .try_into_target()
                .map_err(|err| anyhow!("invalid VESC device target: {err}"))?;
            let (_, images) =
                package_slots(&ble_args.bundle, version, &ble_args.app_a, &ble_args.app_b)?;
            ble::update(&target, slot, version, &images, !ble_args.no_reboot)?;
        }
        OtaCommand::Uart {
            bundle,
            version,
            app_a,
            app_b,
            port,
        } => {
            let version =
                ImageVersion::try_new(version).context("image version must be non-zero")?;
            let (key, images) = package_slots(&bundle, version, &app_a, &app_b)?;
            uart::update(&port, &key, &images)?;
            println!("Loader reported installation. Verify the running board separately.");
        }
    }
    Ok(())
}
