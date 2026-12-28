//! Black-box checks for Cargo workspace package selection.

use std::fs;
use std::path::Path;
use std::process::{Command, Output};

fn binary() -> Command {
    Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
}

fn workspace() -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("temporary workspace");
    fs::write(
        dir.path().join("Cargo.toml"),
        "[workspace]\nmembers = [\"alpha\", \"beta\"]\nresolver = \"3\"\n",
    )
    .expect("workspace manifest");
    for name in ["alpha", "beta"] {
        write_package(dir.path(), name, true);
    }
    dir
}

fn write_package(root: &Path, name: &str, vescpkg: bool) {
    let package = root.join(name);
    fs::create_dir_all(package.join("src")).expect("package source directory");
    let metadata = if vescpkg {
        "\n[package.metadata.vescpkg]\n"
    } else {
        ""
    };
    fs::write(
        package.join("Cargo.toml"),
        format!(
            "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[lib]\ncrate-type = [\"staticlib\"]\n{metadata}"
        ),
    )
    .expect("package manifest");
    fs::write(package.join("src/lib.rs"), "#![no_std]\n").expect("package source");
}

fn output_at(args: &[&str], cwd: &Path) -> Output {
    binary()
        .args(args)
        .current_dir(cwd)
        .output()
        .expect("run cargo-vescpkg")
}

fn assert_ambiguous(output: &Output) {
    assert!(
        !output.status.success(),
        "ambiguous workspace selection succeeded"
    );
    let stderr = String::from_utf8_lossy(&output.stderr);
    for candidate in ["alpha", "beta"] {
        assert!(
            stderr.contains(candidate),
            "missing {candidate} in: {stderr}"
        );
    }
    assert!(
        stderr.contains("-p"),
        "missing package-selection example: {stderr}"
    );
}

fn assert_missing_elf(output: &Output, package: &str) {
    assert!(!output.status.success(), "missing ELF unexpectedly audited");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("elf-audit failed:"), "{stderr}");
    assert!(stderr.contains(&format!("lib{package}.elf")), "{stderr}");
}

#[test]
fn build_check_audit_and_size_report_reject_ambiguous_workspace_root() {
    let workspace = workspace();
    for args in [
        vec!["build"],
        vec!["check"],
        vec!["elf-audit"],
        vec!["size-report", "--build"],
    ] {
        assert_ambiguous(&output_at(&args, workspace.path()));
    }
}

#[test]
fn member_selection_package_override_and_manifest_path_select_the_expected_elf() {
    let workspace = workspace();
    for (cwd, args, expected) in [
        (workspace.path().join("alpha"), vec!["elf-audit"], "alpha"),
        (
            workspace.path().to_path_buf(),
            vec!["elf-audit", "-p", "beta"],
            "beta",
        ),
        (
            workspace.path().to_path_buf(),
            vec!["elf-audit", "--manifest-path", "alpha/Cargo.toml"],
            "alpha",
        ),
        (
            workspace.path().join("alpha"),
            vec!["elf-audit", "-p", "beta"],
            "beta",
        ),
    ] {
        assert_missing_elf(&output_at(&args, &cwd), expected);
    }
}

#[test]
fn virtual_root_infers_sole_vescpkg_package_and_ignores_unrelated_package() {
    let dir = tempfile::tempdir().expect("temporary workspace");
    fs::write(
        dir.path().join("Cargo.toml"),
        "[workspace]\nmembers = [\"vesc-app\", \"ordinary\"]\nresolver = \"3\"\n",
    )
    .expect("workspace manifest");
    write_package(dir.path(), "vesc-app", true);
    write_package(dir.path(), "ordinary", false);

    assert_missing_elf(&output_at(&["elf-audit"], dir.path()), "vesc_app");
}

#[cfg(unix)]
#[test]
fn symlinked_manifest_selects_the_named_member_without_falling_back() {
    let workspace = workspace();
    let root = workspace.path();
    fs::rename(root.join("alpha"), root.join("real-alpha")).unwrap();
    std::os::unix::fs::symlink("real-alpha", root.join("alpha")).unwrap();
    let args = ["elf-audit", "--manifest-path", "alpha/Cargo.toml"];
    assert_missing_elf(&output_at(&args, root), "alpha");

    write_package(root, "alpha", false);
    let output = output_at(&args, root);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(!output.status.success());
    assert!(
        stderr.contains("package `alpha` has no [package.metadata.vescpkg]"),
        "{stderr}"
    );
}
