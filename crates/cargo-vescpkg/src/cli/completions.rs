use std::io;
use std::process::ExitCode;

use clap::CommandFactory;
use clap_complete::{Shell, generate};

/// Print shell completion definitions for the cargo-vescpkg command.
pub(super) fn run(shell: Shell, short: bool) -> ExitCode {
    let mut command = if short {
        super::short_command()
    } else {
        super::Cli::command()
    };

    let bin = if short { "cargo-vesc" } else { "cargo-vescpkg" };
    generate(shell, &mut command, bin, &mut io::stdout());
    ExitCode::SUCCESS
}
