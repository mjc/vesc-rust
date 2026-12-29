use std::ffi::OsString;
use std::process::ExitCode;

use clap::{CommandFactory, Parser};

pub(crate) fn report(command: &str, rest: &[OsString]) -> ExitCode {
    let long_name = match command {
        "install" => "package-install",
        "erase" => "erase-package",
        name => name,
    };
    if matches!(command, "sim" | "emulate" | "debug") {
        if rest
            .iter()
            .any(|arg| matches!(arg.to_str(), Some("-h" | "--help")))
        {
            eprintln!(
                "cargo vesc {command} is unavailable. See `cargo vesc resolve --help` to inspect package capabilities."
            );
            return ExitCode::FAILURE;
        }
        let argv = ["cargo-vescpkg", "resolve"].map(OsString::from);
        match super::Cli::try_parse_from(argv.iter().chain(rest)) {
            Ok(super::Cli {
                command: super::Command::Resolve(args),
            }) => match super::packages::resolve(args) {
                Ok(target) => eprintln!("{}", target.capability_hint(command)),
                Err(error) => eprintln!(
                    "cargo vesc {command}: could not resolve a package target ({error}). Try `cargo vesc resolve`."
                ),
            },
            Ok(_) => unreachable!("resolve is the only command parsed"),
            Err(error) => {
                eprintln!("cargo vesc {command}: could not resolve a package target. {error}")
            }
        }
    } else if super::Cli::command().find_subcommand(long_name).is_some() {
        eprintln!("For `{command}`, see `cargo vescpkg {long_name} --help`.");
    } else {
        // Let Clap suggest the closest command from the same tree as help and completions.
        if let Err(error) = super::short_command().try_get_matches_from(["cargo-vesc", command]) {
            return super::print_clap_error(error);
        }
        eprintln!("cargo vesc: unknown command `{command}`");
    }
    eprintln!("See `cargo vesc --help` for available commands.");
    ExitCode::FAILURE
}
