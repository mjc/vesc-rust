//! Standalone `cargo vesc` compatibility entry point.
//!
//! The short command delegates package operations to the existing
//! `cargo-vescpkg` parser. Rust tests are owned by Cargo and are forwarded
//! directly so workspace and target selection keep Cargo's semantics.

use std::ffi::OsString;
use std::path::PathBuf;
use std::process::{Command, ExitCode};

const USAGE: &str = "\
Usage: cargo vesc <COMMAND> [ARGS...]
  build | check | audit | size | inspect | doctor | resolve
                                      delegate to `cargo vescpkg`
  test [ARGS...]                       delegate directly to `cargo test`
  --local <NS> --help                  delegate local companion help only

  cargo vesc build -p float-out-boy

Use `cargo vescpkg` for package creation, companions, and explicit device commands.
Use `cargo xtask` for repository gates.";

const FORWARDED_COMMANDS: &[&str] = &[
    "build", "check", "audit", "size", "inspect", "doctor", "resolve",
];

/// Run `cargo vesc` with string arguments and return the process exit code.
pub fn run_args<I, S>(args: I) -> ExitCode
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    run_os_args(args.into_iter().map(|arg| OsString::from(arg.as_ref())))
}

/// Run `cargo vesc` with OS arguments without requiring valid UTF-8.
pub fn run_os_args<I>(args: I) -> ExitCode
where
    I: IntoIterator<Item = OsString>,
{
    let args = normalize_args(args);
    let Some((command, rest)) = args.split_first().and_then(|(_, tail)| tail.split_first()) else {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    };

    match command.to_str() {
        Some("-h" | "--help" | "help") => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        Some("--local") => run_local_help(rest),
        Some("test") => run_cargo_test(rest),
        Some(name) if FORWARDED_COMMANDS.contains(&name) => {
            let mut forwarded = Vec::with_capacity(rest.len() + 2);
            forwarded.push(OsString::from("cargo-vescpkg"));
            forwarded.push(command.clone());
            forwarded.extend_from_slice(rest);
            crate::cli::run_os_args(forwarded)
        }
        Some(other) => {
            eprintln!("cargo vesc: unknown command `{other}`; see `cargo vesc --help`");
            ExitCode::FAILURE
        }
        None => {
            eprintln!("cargo vesc: command must be valid UTF-8; see `cargo vesc --help`");
            ExitCode::FAILURE
        }
    }
}

fn normalize_args<I>(args: I) -> Vec<OsString>
where
    I: IntoIterator<Item = OsString>,
{
    let mut args = args.into_iter().collect::<Vec<_>>();
    if args.get(1).is_some_and(|arg| arg == "vesc") {
        args.remove(1);
    }
    args
}

fn run_local_help(args: &[OsString]) -> ExitCode {
    match args {
        [namespace, flag]
            if namespace
                .to_str()
                .is_some_and(|value| !value.is_empty() && !value.starts_with('-'))
                && matches!(flag.to_str(), Some("-h" | "--help")) =>
        {
            crate::cli::run_os_args([
                OsString::from("cargo-vescpkg"),
                OsString::from("--local"),
                namespace.clone(),
                flag.clone(),
            ])
        }
        _ => {
            eprintln!("cargo vesc: usage: cargo vesc --local <namespace> --help (help only)");
            ExitCode::FAILURE
        }
    }
}

fn run_cargo_test(args: &[OsString]) -> ExitCode {
    let cwd = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    let status = cargo_test_command(&crate::build::cargo_program(), &cwd, args).status();
    match status {
        Ok(status) if status.success() => ExitCode::SUCCESS,
        Ok(status) => status
            .code()
            .and_then(|code| u8::try_from(code).ok())
            .map(ExitCode::from)
            .unwrap_or(ExitCode::FAILURE),
        Err(error) => {
            eprintln!("cargo vesc: failed to run cargo test: {error}");
            ExitCode::FAILURE
        }
    }
}

fn cargo_test_command(
    cargo: &std::ffi::OsStr,
    cwd: &std::path::Path,
    args: &[OsString],
) -> Command {
    let mut command = Command::new(cargo);
    command.current_dir(cwd).arg("test").args(args);
    command
}

#[cfg(test)]
mod tests {
    use std::ffi::OsString;

    use super::{FORWARDED_COMMANDS, cargo_test_command, normalize_args};

    #[test]
    fn routes_only_existing_package_commands() {
        assert_eq!(
            FORWARDED_COMMANDS,
            &[
                "build", "check", "audit", "size", "inspect", "doctor", "resolve"
            ]
        );
    }

    #[test]
    fn strips_only_cargos_inserted_vesc_selector() {
        assert_eq!(
            normalize_args([
                OsString::from("cargo-vesc"),
                OsString::from("vesc"),
                OsString::from("test"),
                OsString::from("--"),
                OsString::from("vesc"),
            ]),
            [
                OsString::from("cargo-vesc"),
                OsString::from("test"),
                OsString::from("--"),
                OsString::from("vesc"),
            ]
        );
    }

    #[cfg(unix)]
    #[test]
    fn cargo_test_receives_original_args_and_cwd_and_exit_status() {
        use std::os::unix::fs::PermissionsExt;

        let temp = tempfile::tempdir().expect("temporary directory");
        let cargo = temp.path().join("cargo");
        std::fs::write(
            &cargo,
            "#!/bin/sh\nprintf '%s\\n' \"$PWD\"\nfor arg in \"$@\"; do printf '<%s>\\n' \"$arg\"; done\nexit 23\n",
        )
        .expect("write fake Cargo");
        let mut permissions = std::fs::metadata(&cargo)
            .expect("fake Cargo metadata")
            .permissions();
        permissions.set_mode(0o755);
        std::fs::set_permissions(&cargo, permissions).expect("make fake Cargo executable");

        let args = [
            OsString::from("-p"),
            OsString::from("first package"),
            OsString::from("-p"),
            OsString::from("second"),
            OsString::from("--"),
            OsString::from("--list"),
        ];
        let output = cargo_test_command(cargo.as_os_str(), temp.path(), &args)
            .output()
            .expect("run fake Cargo");
        let stdout = String::from_utf8(output.stdout).expect("fake Cargo output is UTF-8");
        assert_eq!(output.status.code(), Some(23));
        assert_eq!(
            stdout.lines().collect::<Vec<_>>(),
            [
                temp.path()
                    .canonicalize()
                    .unwrap()
                    .to_str()
                    .expect("temporary path"),
                "<test>",
                "<-p>",
                "<first package>",
                "<-p>",
                "<second>",
                "<-->",
                "<--list>",
            ]
        );
    }
}
