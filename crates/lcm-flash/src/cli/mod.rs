//! Command-line parser and dispatch for `lcm-flash`.

pub mod bundle;
pub mod ota;
pub mod probe;

use crate::chip::{FLASH_BASE, FLASH_SIZE};
use crate::firmware::{self, audit};
use crate::programmer::{self, swd};
use anyhow::{Context, Result, ensure};
use clap::{Args, Parser, Subcommand};
use lcm_protocol::recovery::{ImageVersion, ProvisionedKey, SlotId, Slots};
use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

/// Top-level `lcm-flash` CLI arguments.
#[derive(Debug, Parser)]
#[command(
    name = "lcm-flash",
    bin_name = "lcm-flash",
    version,
    about = "HK32F030MF4P6 LCM programmer, static safety auditor, dual-slot bundle tool, and OTA updater. Isolate motor and charger before SWD access.",
    arg_required_else_help = true
)]
pub struct Cli {
    /// Selected `lcm-flash` subcommand.
    #[command(subcommand)]
    pub command: Command,
}

/// Supported `lcm-flash` subcommands.
#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
pub enum Command {
    /// Audit any `.bin` or Intel `.hex` firmware offline for Option-Byte writes or GPIO/SWD reconfiguration.
    Audit(AuditArgs),
    /// Flash standalone HK32F030M firmware (`.bin` or Intel `.hex`) over SWD with Option-Byte and SWD-pin guards.
    Flash(FlashArgs),
    /// Discover, inspect, back up, verify, or restore main flash over ST-Link SWD.
    Probe(probe::ProbeArgs),
    /// Create, plan, or install 16 KiB dual-slot A/B factory bundles.
    Bundle(bundle::BundleArgs),
    /// Update an inactive application slot over BLE (via `lcm-bridge`) or direct UART.
    Ota(ota::OtaArgs),
}

/// Arguments for `lcm-flash audit`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct AuditArgs {
    /// Firmware image (`.bin` or Intel `.hex`).
    pub image: PathBuf,
    /// Check with the stricter dual-slot app policy (slot `0` or `1`) instead of standalone policy.
    #[arg(long)]
    pub slot: Option<u8>,
}

/// Arguments for `lcm-flash flash`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct FlashArgs {
    /// Parse, validate vectors, run the Thumb-1 safety audit, and stage all 128 pages offline without hardware.
    #[arg(long, conflicts_with_all = ["probe", "current", "recover", "confirmed"])]
    pub dry_run: bool,
    /// Exact ST-Link `VID:PID:SERIAL` from `lcm-flash probe list` (required unless `--dry-run`).
    #[arg(long, required_unless_present = "dry_run")]
    pub probe: Option<String>,
    /// Existing 16 KiB backup that must match this board before erase (required unless `--dry-run` or `--recover`).
    #[arg(
        long,
        required_unless_present_any = ["dry_run", "recover"],
        conflicts_with = "recover"
    )]
    pub current: Option<PathBuf>,
    /// Recover from an interrupted write (skips pre-erase match; keeps all Option-Byte and readback checks).
    #[arg(long)]
    pub recover: bool,
    /// Confirm an isolated bench LCM and allow replacement of main flash.
    #[arg(long = "write", required_unless_present = "dry_run")]
    pub confirmed: bool,
    /// Standalone firmware image (`.bin` or Intel `.hex`, strictly inside `0x0800_0000..0x0800_4000`).
    pub image: PathBuf,
}

/// Shared probe selector arguments for read-only SWD commands.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct ReadProbeArgs {
    /// Exact ST-Link `VID:PID:SERIAL` from `lcm-flash probe list` (auto-selected when exactly one is attached).
    #[arg(long)]
    pub probe: Option<String>,
}

/// Shared authorization arguments for destructive SWD main-flash writes.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct WriteArgs {
    /// Exact ST-Link `VID:PID:SERIAL` from `lcm-flash probe list`.
    #[arg(long)]
    pub probe: String,
    /// Existing 16 KiB backup that must match this board before erase.
    #[arg(long, required_unless_present = "recover", conflicts_with = "recover")]
    pub current: Option<PathBuf>,
    /// Recover from an interrupted write (skips pre-erase match; keeps all Option-Byte and readback checks).
    #[arg(long)]
    pub recover: bool,
    /// Confirm an isolated bench LCM and allow replacement of main flash.
    #[arg(long = "write", required = true)]
    pub confirmed: bool,
}

/// Parse CLI arguments and execute the selected subcommand, returning the exit code.
pub fn run_os_args<I>(args: I) -> ExitCode
where
    I: IntoIterator<Item = OsString>,
{
    let cli = match Cli::try_parse_from(args) {
        Ok(cli) => cli,
        Err(error) => {
            let exit_code = u8::try_from(error.exit_code()).unwrap_or(2);
            let _ = error.print();
            return ExitCode::from(exit_code);
        }
    };

    match dispatch(cli.command) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("Error: {error:#}");
            ExitCode::FAILURE
        }
    }
}

fn dispatch(command: Command) -> Result<()> {
    match command {
        Command::Audit(args) => run_audit(&args),
        Command::Flash(args) => run_flash(&args),
        Command::Probe(args) => probe::run(args),
        Command::Bundle(args) => bundle::run(args),
        Command::Ota(args) => ota::run(args),
    }
}

fn run_audit(args: &AuditArgs) -> Result<()> {
    if let Some(slot_idx) = args.slot {
        let slot = SlotId::try_from_u8(slot_idx).context("slot must be 0 or 1")?;
        let raw = read_file(&args.image)?;
        audit::verify_binary(audit::Policy::App, slot.base(), &raw)?;
        println!(
            "App audit passed for slot {slot_idx} ({} bytes). SHA-256 {}",
            raw.len(),
            programmer::digest(&raw)
        );
    } else {
        let loaded = firmware::load_main_flash(&args.image)?;
        firmware::validate_standalone_vectors(&loaded.bytes)?;
        audit::verify_binary(
            audit::Policy::Standalone,
            FLASH_BASE,
            &loaded.bytes[..loaded.used_len],
        )?;
        println!(
            "Standalone audit passed ({} bytes populated). SHA-256 {}",
            loaded.used_len,
            programmer::digest(&loaded.bytes)
        );
    }
    Ok(())
}

fn run_flash(args: &FlashArgs) -> Result<()> {
    let loaded = firmware::load_main_flash(&args.image)?;
    firmware::validate_standalone_vectors(&loaded.bytes)?;
    audit::verify_binary(
        audit::Policy::Standalone,
        FLASH_BASE,
        &loaded.bytes[..loaded.used_len],
    )?;
    swd::plan(&loaded.bytes)?;
    if args.dry_run {
        println!(
            "HK32F030MF4P6 dry run passed: 128 pages at {FLASH_BASE:#010x} ({} bytes populated). SHA-256 {}\nOffline plan only. No device accessed.",
            loaded.used_len,
            programmer::digest(&loaded.bytes)
        );
        return Ok(());
    }
    let probe_selector = args
        .probe
        .as_deref()
        .context("pass --probe VID:PID:SERIAL to select an ST-Link")?;
    probe::write_main(
        probe_selector,
        args.current.as_deref(),
        args.recover,
        args.confirmed,
        &loaded.bytes,
    )
}

pub(crate) fn read_file(path: &Path) -> Result<Vec<u8>> {
    fs::read(path).with_context(|| format!("read {}", path.display()))
}

pub(crate) fn read_full_flash(path: &Path) -> Result<Vec<u8>> {
    let bytes = read_file(path)?;
    ensure!(
        bytes.len() == FLASH_SIZE,
        "{} must be a full 16 KiB image",
        path.display()
    );
    Ok(bytes)
}

pub(crate) fn package_slots(
    bundle_path: &Path,
    version: ImageVersion,
    app_a: &Path,
    app_b: &Path,
) -> Result<(ProvisionedKey, Slots)> {
    let bytes = read_full_flash(bundle_path)?;
    let key = firmware::dual_slot::validate_bundle(&bytes)?;
    let images =
        firmware::dual_slot::package(&key, version, &read_file(app_a)?, &read_file(app_b)?)?;
    Ok((key, images))
}

#[cfg(test)]
mod tests;
