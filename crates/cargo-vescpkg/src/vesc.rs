//! Standalone `cargo vesc` compatibility entry point.
//!
//! The short command delegates package operations to the existing
//! `cargo-vescpkg` parser. Rust tests are owned by Cargo and are forwarded
//! directly so workspace and target selection keep Cargo's semantics.

use std::ffi::OsString;
use std::path::PathBuf;
use std::process::{Command, ExitCode};

pub(crate) const SHORT_COMMANDS: &[&str] = &[
    "audit",
    "build",
    "check",
    "completions",
    "doctor",
    "inspect",
    "init",
    "new",
    "resolve",
    "size",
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
    let Some((_, tail)) = args.split_first() else {
        return crate::cli::run_short_args(vec!["cargo-vesc".into(), "--help".into()]);
    };
    let Some((command, rest)) = tail.split_first() else {
        return crate::cli::run_short_args(vec!["cargo-vesc".into(), "--help".into()]);
    };

    match command.to_str() {
        Some("-h" | "--help" | "help") => run_help(rest),
        Some("-V" | "--version") => crate::cli::run_short_args(args),
        Some("--local") => run_local_help(rest),
        Some("test") => run_cargo_test(rest),
        Some(name) if SHORT_COMMANDS.contains(&name) => crate::cli::run_short_args(args),
        Some(name) => crate::cli::unsupported::report(name, rest),
        None => crate::cli::unsupported::report(&command.to_string_lossy(), rest),
    }
}

fn run_help(args: &[OsString]) -> ExitCode {
    let Some(topic) = args.first() else {
        return crate::cli::run_short_args(vec!["cargo-vesc".into(), "--help".into()]);
    };
    if args.len() != 1 || topic == "help" {
        eprintln!("Usage: cargo vesc help [COMMAND]");
        return ExitCode::FAILURE;
    }
    if topic == "test" {
        return run_cargo_test(&[OsString::from("--help")]);
    }
    if !topic
        .to_str()
        .is_some_and(|topic| SHORT_COMMANDS.contains(&topic))
    {
        return crate::cli::unsupported::report(&topic.to_string_lossy(), &args[1..]);
    }

    crate::cli::run_short_args(vec!["cargo-vesc".into(), topic.clone(), "--help".into()])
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

    use super::{cargo_test_command, normalize_args};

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
