//! CLI smoke tests for the interactive LispBM command.

use std::process::Command;

#[test]
fn lisp_command_help_is_available_without_connecting_to_a_device() {
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .args(["lisp", "--help"])
        .output()
        .expect("run cargo-vescpkg help");
    assert!(output.status.success());
    let help = String::from_utf8(output.stdout).expect("UTF-8 help");
    assert!(help.contains("--timeout-ms"));
    assert!(help.contains("--device"));
}
