use std::env;
use std::path::Path;
use std::process::Command;

use super::{cargo_program, command_status};

fn forward_args(args: &[String]) -> Vec<String> {
    let mut forwarded = vec![
        "run".to_owned(),
        "--quiet".to_owned(),
        "--package".to_owned(),
        "cargo-vescpkg".to_owned(),
        "--bin".to_owned(),
        "cargo-vesc".to_owned(),
        "--".to_owned(),
    ];
    forwarded.extend_from_slice(args);
    forwarded
}

pub(crate) fn run(_root: &Path, args: &[String]) -> Result<(), String> {
    let cwd = env::current_dir().map_err(|e| format!("failed to resolve cwd: {e}"))?;
    command_status(
        Command::new(cargo_program())
            .current_dir(cwd)
            .args(forward_args(args)),
    )
}

#[cfg(test)]
mod tests {
    use super::forward_args;

    fn v(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn forwards_all_args_to_standalone_cargo_vesc_binary() {
        assert_eq!(
            forward_args(&v(&["build", "-p", "float-out-boy", "--release"])),
            v(&[
                "run",
                "--quiet",
                "--package",
                "cargo-vescpkg",
                "--bin",
                "cargo-vesc",
                "--",
                "build",
                "-p",
                "float-out-boy",
                "--release",
            ])
        );
        assert_eq!(
            forward_args(&v(&["--local", "keel", "--help"])),
            v(&[
                "run",
                "--quiet",
                "--package",
                "cargo-vescpkg",
                "--bin",
                "cargo-vesc",
                "--",
                "--local",
                "keel",
                "--help",
            ])
        );
        assert_eq!(
            forward_args(&v(&[])),
            v(&[
                "run",
                "--quiet",
                "--package",
                "cargo-vescpkg",
                "--bin",
                "cargo-vesc",
                "--",
            ])
        );
    }
}
