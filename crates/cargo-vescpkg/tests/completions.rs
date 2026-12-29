#![doc = "Shell completion output tests for the cargo-vescpkg CLI."]

use std::process::{Command, Output};

fn run_completion(shell: &str, short: bool) -> Output {
    let mut command = Command::new(if short {
        env!("CARGO_BIN_EXE_cargo-vesc")
    } else {
        env!("CARGO_BIN_EXE_cargo-vescpkg")
    });
    command.args(["completions", shell]);
    command.output().expect("run completion generator")
}

#[test]
fn emits_supported_shell_completions_for_cargo_invocation() {
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let output = run_completion(shell, false);
        let stdout = String::from_utf8(output.stdout).expect("completion output is UTF-8");
        let stderr = String::from_utf8(output.stderr).expect("stderr is UTF-8");
        assert!(output.status.success(), "{shell}: {stderr}");
        assert!(!stdout.trim().is_empty(), "{shell} output is empty");
        assert!(stdout.contains("cargo-vescpkg"), "{shell}: {stdout}");
        assert!(stdout.contains("completions"), "{shell}: {stdout}");
        assert!(stdout.contains("deploy"), "{shell}: {stdout}");
    }
}

#[test]
fn short_completions_only_include_short_command_surface() {
    for shell in ["bash", "zsh", "fish", "powershell"] {
        let output = run_completion(shell, true);
        let stdout = String::from_utf8(output.stdout).expect("completion output is UTF-8");
        let stderr = String::from_utf8(output.stderr).expect("stderr is UTF-8");
        assert!(output.status.success(), "{shell}: {stderr}");
        assert!(stdout.contains("cargo-vesc"), "{shell}: {stdout}");
        assert!(stdout.contains("completions"), "{shell}: {stdout}");
        assert!(
            stdout.contains("test"),
            "short test command missing for {shell}: {stdout}"
        );
        assert!(
            !stdout.contains("control-loop-deploy"),
            "long command leaked into {shell}: {stdout}"
        );
    }
}

#[test]
fn rejects_unknown_shell_names() {
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .args(["completions", "unknown-shell"])
        .output()
        .expect("run completion generator");
    assert_eq!(output.status.code(), Some(2));
}
