#![doc = "Behavioral smoke tests for cargo-vescpkg CLI help output."]

use std::process::{Command, Output};

const LEAKED_DOC: &str = "Shared CLI flags for selecting a VESC BLE or USB serial device";

fn run_cli(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .args(args)
        .output()
        .expect("run cargo-vescpkg")
}

fn help_stdout(args: &[&str]) -> String {
    let out = run_cli(args);
    let err = String::from_utf8(out.stderr).expect("UTF-8 stderr");
    let text = String::from_utf8(out.stdout).expect("UTF-8 stdout");
    assert!(out.status.success(), "{args:?} failed:\n{err}");
    assert!(!text.contains(LEAKED_DOC), "{args:?}:\n{text}");
    assert!(!err.contains(LEAKED_DOC), "{args:?}:\n{err}");
    text
}

fn assert_no_blank_commands(args: &[&str], help: &str) {
    let (mut count, mut pending) = (0usize, None::<&str>);
    for line in help.lines().skip_while(|l| *l != "Commands:").skip(1) {
        if line.is_empty() {
            break;
        }
        if let Some(rest) = line.strip_prefix("  ") {
            if rest.starts_with(' ') {
                pending = pending.filter(|_| rest.trim().is_empty());
            } else {
                assert!(pending.is_none(), "blank {pending:?} in {args:?}");
                let (name, desc) = rest.split_once(char::is_whitespace).unwrap_or((rest, ""));
                count += 1;
                pending = desc.trim().is_empty().then_some(name);
            }
        }
    }
    assert!(count > 0 && pending.is_none(), "{pending:?} in {args:?}");
}

#[test]
fn top_level_help_matches_direct_and_cargo_shim() {
    let help = help_stdout(&["--help"]);
    assert_eq!(help_stdout(&["-h"]), help);
    assert_eq!(help_stdout(&["vescpkg", "--help"]), help);
    assert!(help.contains("Usage: cargo vescpkg"), "{help}");
    assert!(help.contains("[alias: audit]"), "{help}");
    assert!(help.contains("[alias: size]"), "{help}");
    assert_no_blank_commands(&["--help"], &help);

    let bare = run_cli(&[]);
    let err = String::from_utf8(bare.stderr).expect("UTF-8 stderr");
    assert_eq!(bare.status.code(), Some(2));
    assert!(err.contains("Commands:"), "{err}");
}

#[test]
fn representative_subcommand_help_is_clean() {
    let cmds: &[&[&str]] = &[
        &["build", "--help"],
        &["audit", "--help"],
        &["size", "--help"],
        &["deploy", "--help"],
        &["package-install", "--help"],
        &["run", "--help"],
        &["loopback", "--help"],
        &["device", "--help"],
        &["device", "config", "--help"],
        &["device", "firmware", "identity", "--help"],
    ];
    for args in cmds {
        let help = help_stdout(args);
        let about = help.split_once("\nUsage:").map_or("", |(s, _)| s.trim());
        assert!(!about.is_empty(), "empty summary for {args:?}:\n{help}");
        if help.lines().any(|l| l == "Commands:") {
            assert_no_blank_commands(args, &help);
        }
    }
}

#[test]
fn missing_tools_give_checkout_instructions_without_polluting_json() {
    let empty = tempfile::tempdir().expect("empty tool directory");
    let doctor = |args: &[&str], devenv_root: Option<&str>| {
        Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
            .env("PATH", empty.path())
            .env_remove("DEVENV_ROOT")
            .envs(devenv_root.map(|root| ("DEVENV_ROOT", root)))
            .arg("doctor")
            .args(args)
            .output()
            .expect("run doctor")
    };
    let text = doctor(&[], None);
    assert!(!text.status.success());
    let report = String::from_utf8(text.stdout).expect("doctor output");
    assert!(report.contains("devenv shell -- cargo vescpkg doctor"));
    assert!(report.contains("--local keel --help"));
    assert!(!report.contains("nix develop"));
    let json = doctor(&["--json"], None);
    assert!(!json.status.success());
    let report: serde_json::Value = serde_json::from_slice(&json.stdout).expect("doctor JSON");
    assert_eq!(report["ok"], false);
    assert!(report["checks"].is_array());
    assert!(report["warnings"].is_array());

    let active = doctor(&[], Some(env!("CARGO_MANIFEST_DIR")));
    assert!(!active.status.success());
    let active_report = String::from_utf8(active.stdout).expect("doctor output");
    assert!(
        active_report.contains("DEVENV_ROOT is set"),
        "{active_report}"
    );
    assert!(!active_report.contains("devenv shell -- cargo vescpkg doctor"));
}
