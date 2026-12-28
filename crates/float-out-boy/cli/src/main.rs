//! Float Out Boy companion command line interface.

use std::num::NonZeroU16;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, Parser, Subcommand};
use vescpkg_client::{DeviceArgs, DeviceTarget};
use vescpkg_fob::FobError;

#[derive(Debug, Parser)]
#[command(name = "vescpkg-fob", about = "Float Out Boy companion tools")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Capture realtime Float Out Boy command 31 responses from current firmware.
    Log(LogArgs),
}

#[derive(Debug, Args)]
struct LogArgs {
    /// Number of responses to capture.
    #[arg(long, default_value = "100")]
    samples: u16,
    /// Delay between requests in milliseconds.
    #[arg(long, default_value = "100")]
    interval_ms: u16,
    /// Optional CSV output path. CSV is written to stdout when omitted.
    output: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct LogRequest {
    samples: NonZeroU16,
    interval: Duration,
    output: Option<PathBuf>,
    target: DeviceTarget,
}

impl LogArgs {
    fn try_into_request(self) -> Result<LogRequest, FobError> {
        let samples = NonZeroU16::new(self.samples)
            .ok_or_else(|| FobError::invalid_input("--samples must be greater than zero"))?;
        let target = self
            .device
            .try_into_target()
            .map_err(FobError::DeviceTarget)?;
        Ok(LogRequest {
            samples,
            interval: Duration::from_millis(u64::from(self.interval_ms)),
            output: self.output,
            target,
        })
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match cli.command {
        Command::Log(args) => run_log(args),
    }
}

fn run_log(args: LogArgs) -> ExitCode {
    let result = (|| -> Result<(), FobError> {
        let request = args.try_into_request()?;
        let report = vescpkg_fob::realtime::capture(
            &request.target,
            usize::from(request.samples.get()),
            request.interval,
        )?;
        vescpkg_fob::realtime::write_csv(request.output.as_deref(), &report)
    })();
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("FOB log failed: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Cli;
    use clap::Parser;

    #[test]
    fn log_command_parses() {
        assert!(Cli::try_parse_from(["vescpkg-fob", "log", "--samples", "5"]).is_ok());
    }
}
