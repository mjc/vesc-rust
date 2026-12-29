//! Diagnostics for unavailable commands must never dispatch a device operation.
use std::fs;
use std::path::Path;
use std::process::{Command, Output};

fn binary() -> Command {
    Command::new(env!("CARGO_BIN_EXE_cargo-vesc"))
}

fn write_package(root: &Path, name: &str, metadata: &str) {
    fs::create_dir_all(root.join("src")).expect("create src directory");
    fs::write(
        root.join("Cargo.toml"),
        format!(
            "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\n{metadata}\n\n[[bin]]\nname = \"{name}\"\npath = \"src/main.rs\"\n"
        ),
    )
    .expect("write Cargo.toml");
    fs::write(root.join("src/main.rs"), "fn main() {}\n").expect("write main.rs");
}

fn run(args: &[&str], cwd: &Path) -> Output {
    binary()
        .args(args)
        .current_dir(cwd)
        .output()
        .expect("run cargo-vesc")
}

#[test]
fn suggests_common_command_typos_and_keeps_help_hint() {
    let root = tempfile::tempdir().expect("temp directory");
    let output = run(&["buid"], root.path());
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("unrecognized subcommand 'buid'"),
        "{stderr}"
    );
    assert!(stderr.contains("'build'"), "{stderr}");
    assert!(stderr.contains("--help"), "{stderr}");
}

#[test]
fn capability_help_does_not_print_resolve_usage() {
    let root = tempfile::tempdir().expect("temp directory");
    for command in ["sim", "emulate", "debug"] {
        let output = run(&[command, "--help"], root.path());
        assert!(!output.status.success());
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(!stderr.contains("Usage:"), "{stderr}");
        assert!(stderr.contains("cargo vesc resolve --help"), "{stderr}");
    }
}

#[test]
fn device_verbs_point_to_the_full_cli_without_running_operations() {
    let root = tempfile::tempdir().expect("temp directory");
    for command in ["deploy", "install", "erase", "scan", "device"] {
        let output = run(&[command], root.path());
        assert!(!output.status.success(), "{command} unexpectedly succeeded");
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(stderr.contains("cargo vescpkg"), "{command}: {stderr}");
        assert!(stderr.contains("cargo vesc --help"), "{command}: {stderr}");
    }
}

#[test]
fn unsupported_capability_reports_explicitly_selected_target_and_supported_commands() {
    let root = tempfile::tempdir().expect("temp directory");
    write_package(
        root.path(),
        "starter",
        "capabilities = [\"sim\", \"emulate\", \"debug\"]",
    );
    let output = run(&["sim", "--bin", "starter"], root.path());
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("`sim` is declared"), "{stderr}");
    assert!(stderr.contains("No command was run"), "{stderr}");
    assert!(
        stderr.contains("Selected target: starter (bin) in package `starter`"),
        "{stderr}"
    );
    assert!(
        stderr.contains("Supported package alternatives: build, test, audit, size, inspect"),
        "{stderr}"
    );
    assert!(stderr.contains("cargo vesc --help"), "{stderr}");
}

#[test]
fn ambiguous_workspace_is_reported_without_choosing_a_target() {
    let root = tempfile::tempdir().expect("temp directory");
    fs::write(
        root.path().join("Cargo.toml"),
        "[workspace]\nmembers = [\"alpha\", \"beta\"]\nresolver = \"3\"\n",
    )
    .expect("write workspace manifest");
    for name in ["alpha", "beta"] {
        write_package(&root.path().join(name), name, "");
    }

    let output = run(&["emulate"], root.path());
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("could not resolve a package target"),
        "{stderr}"
    );
    assert!(
        stderr.contains("alpha") && stderr.contains("beta"),
        "{stderr}"
    );
    assert!(stderr.contains("cargo vesc resolve"), "{stderr}");
    assert!(stderr.contains("cargo vesc --help"), "{stderr}");
}

#[test]
fn invalid_target_selector_is_explained_without_guessing() {
    let root = tempfile::tempdir().expect("temp directory");
    write_package(root.path(), "starter", "");
    let output = run(&["debug", "--bin", "missing"], root.path());
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("could not resolve a package target"),
        "{stderr}"
    );
    assert!(stderr.contains("missing"), "{stderr}");
    assert!(stderr.contains("cargo vesc --help"), "{stderr}");
}
