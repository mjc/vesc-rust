//! ST-Link SWD probe subcommands (`lcm-flash probe list|inspect|backup|verify|restore`).

use super::{ReadProbeArgs, WriteArgs, read_full_flash};
use crate::chip::{OptionBytes, WriteProtection, protection::split_complement_byte};
use crate::programmer::{self, FlashDevice, swd};
use anyhow::{Context, Result, bail, ensure};
use clap::{Args, Subcommand};
use serde::Serialize;
use std::path::{Path, PathBuf};

/// Arguments for `lcm-flash probe`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct ProbeArgs {
    /// Selected probe action.
    #[command(subcommand)]
    pub command: ProbeCommand,
}

/// Supported `lcm-flash probe` subcommands.
#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
pub enum ProbeCommand {
    /// List connected ST-Link probes without attaching.
    List,
    /// Read write-protection and Option Byte status over SWD.
    Inspect(InspectArgs),
    /// Save two matching reads of main flash to a new private file.
    Backup {
        /// Probe selector flags.
        #[command(flatten)]
        connection: ReadProbeArgs,
        /// Destination path for the new 16 KiB backup file.
        output: PathBuf,
    },
    /// Compare the complete 16 KiB main flash to a file over SWD.
    Verify {
        /// Probe selector flags.
        #[command(flatten)]
        connection: ReadProbeArgs,
        /// Expected 16 KiB firmware image file.
        file: PathBuf,
    },
    /// Restore main flash from a raw backup verified against its original SHA-256.
    Restore {
        /// Authorization flags for destructive flash writes.
        #[command(flatten)]
        write: WriteArgs,
        /// Expected lowercase or uppercase hex SHA-256 digest of the backup.
        #[arg(long)]
        sha256: String,
        /// Backup file to restore into main flash.
        backup: PathBuf,
    },
}

/// Arguments for `lcm-flash probe inspect`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct InspectArgs {
    /// Probe selector flags.
    #[command(flatten)]
    pub connection: ReadProbeArgs,
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    pub json: bool,
}

#[derive(Debug, Serialize)]
struct ObrFlagsReport {
    opterr: bool,
    rdprt1: bool,
    rdprt2: bool,
}

#[derive(Debug, Serialize)]
struct InspectReport {
    probe: String,
    flash_wrpr: u32,
    flash_wrpr_hex: String,
    flash_wrpr_status: &'static str,
    flash_obr: u32,
    flash_obr_hex: String,
    obr_flags: ObrFlagsReport,
    rdp_level: &'static str,
    unlocked_check_ok: bool,
    warning: Option<String>,
    option_bytes_hex: [String; 6],
    option_bytes: [u32; 6],
    iwdg_sw: bool,
    user_complement_ok: bool,
    data_bytes: [u8; 2],
    wrp_bytes: [u8; 4],
}

impl InspectReport {
    fn from_device_state(probe: String, protection: WriteProtection, ob: OptionBytes) -> Self {
        let (_, user_complement_ok) = split_complement_byte(ob.ob0(), 16);
        let warning = ob.verify_unlocked().err().map(|err| err.to_string());
        Self {
            probe,
            flash_wrpr: protection.raw(),
            flash_wrpr_hex: format!("{:#010x}", protection.raw()),
            flash_wrpr_status: protection.status_text(),
            flash_obr: ob.obr,
            flash_obr_hex: format!("{:#010x}", ob.obr),
            obr_flags: ObrFlagsReport {
                opterr: ob.opterr(),
                rdprt1: ob.rdprt1(),
                rdprt2: ob.rdprt2(),
            },
            rdp_level: ob.rdp_level_text(),
            unlocked_check_ok: warning.is_none(),
            warning,
            option_bytes_hex: ob.words.map(|w| format!("{w:#010x}")),
            option_bytes: ob.words,
            iwdg_sw: ob.iwdg_sw(),
            user_complement_ok,
            data_bytes: ob.data_bytes(),
            wrp_bytes: ob.wrp_bytes(),
        }
    }
}

pub(crate) fn run(args: ProbeArgs) -> Result<()> {
    match args.command {
        ProbeCommand::List => {
            let probes = swd::list();
            if probes.is_empty() {
                eprintln!("No ST-Link probes found.");
            }
            for selector in probes {
                println!("{selector}");
            }
        }
        ProbeCommand::Inspect(inspect) => {
            let selector = resolve_read_probe(inspect.connection.probe)?;
            let mut device = swd::StLink::connect(&selector)?;
            let protection = WriteProtection::from(device.protection()?);
            let ob = device.option_bytes()?;
            if inspect.json {
                let report = InspectReport::from_device_state(selector, protection, ob);
                println!("{}", serde_json::to_string_pretty(&report)?);
            } else {
                println!("{protection}");
                report_option_bytes(ob);
            }
        }
        ProbeCommand::Backup { connection, output } => {
            let selector = resolve_read_probe(connection.probe)?;
            let mut device = swd::StLink::connect(&selector)?;
            report_protection(device.protection()?);
            programmer::backup(&mut device, &output)?;
        }
        ProbeCommand::Verify { connection, file } => {
            let selector = resolve_read_probe(connection.probe)?;
            let bytes = read_full_flash(&file)?;
            programmer::verify(&mut swd::StLink::connect(&selector)?, &bytes)?;
            println!(
                "Verified all 16 KiB. SHA-256 {}",
                programmer::digest(&bytes)
            );
        }
        ProbeCommand::Restore {
            write,
            sha256,
            backup,
        } => {
            let bytes = read_full_flash(&backup)?;
            ensure!(
                programmer::digest(&bytes).eq_ignore_ascii_case(&sha256),
                "backup SHA-256 mismatch"
            );
            swd::plan(&bytes)?;
            write_main(
                &write.probe,
                write.current.as_deref(),
                write.recover,
                write.confirmed,
                &bytes,
            )?;
        }
    }
    Ok(())
}

pub(crate) fn select_single_probe(probes: &[String]) -> Result<String> {
    match probes {
        [only] => {
            println!("Auto-selected ST-Link {only}");
            Ok(only.clone())
        }
        [] => bail!(
            "no ST-Link probes found; connect a single ST-Link or pass --probe VID:PID:SERIAL"
        ),
        many => bail!(
            "found {} ST-Link probes ({}); pass --probe VID:PID:SERIAL to choose one",
            many.len(),
            many.join(", ")
        ),
    }
}

fn resolve_read_probe(probe: Option<String>) -> Result<String> {
    if let Some(selector) = probe {
        return Ok(selector);
    }
    select_single_probe(&swd::list())
}

pub(crate) fn report_protection(protection: u32) {
    println!("{}", WriteProtection::from(protection));
}

fn report_option_bytes(ob: OptionBytes) {
    println!("{}", ob.format_summary());
    if let Err(err) = ob.verify_unlocked() {
        eprintln!("WARNING: {err}");
    }
}

pub(crate) fn write_main(
    probe: &str,
    current_path: Option<&Path>,
    recover: bool,
    confirmed: bool,
    bytes: &[u8],
) -> Result<()> {
    ensure!(
        confirmed,
        "pass --write to authorize main flash replacement"
    );
    let mut device = swd::StLink::connect(probe)?;
    if recover {
        programmer::recover_flash(&mut device, bytes)?;
    } else {
        let current =
            read_full_flash(current_path.context("pass --current <backup.bin> before erasing")?)?;
        programmer::write_flash(&mut device, &current, bytes)?;
    }
    report_protection(device.protection()?);
    Ok(())
}
