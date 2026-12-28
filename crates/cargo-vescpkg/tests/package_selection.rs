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

fn assert_missing_bin_elf(output: &Output, target: &str) {
    assert!(!output.status.success(), "missing ELF unexpectedly audited");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("elf-audit failed:"), "{stderr}");
    assert!(stderr.contains(target), "{stderr}");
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

fn resolve_json(args: &[&str], cwd: &Path) -> serde_json::Value {
    let output = output_at(args, cwd);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "resolve {args:?} failed at {}: {stderr}",
        cwd.display()
    );
    serde_json::from_slice(&output.stdout).expect("valid resolve JSON")
}

#[test]
fn one_file_starter_resolves_without_src_layout_or_device_writes() {
    let dir = tempfile::tempdir().expect("starter tempdir");
    fs::write(
        dir.path().join("Cargo.toml"),
        "[package]\nname = \"one-file-starter\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\n\n[[bin]]\nname = \"one-file-starter\"\npath = \"app.rs\"\n",
    )
    .expect("starter manifest");
    fs::write(dir.path().join("app.rs"), "fn main() {}\n").expect("starter entry point");

    let resolved = resolve_json(&["resolve", "--json"], dir.path());
    assert_eq!(resolved["package"], "one-file-starter");
    assert_eq!(resolved["target"]["name"], "one-file-starter");
    assert_eq!(resolved["target"]["kind"], "bin");
    let expected_src = dir.path().join("app.rs").canonicalize().expect("src");
    let actual_src = std::path::PathBuf::from(resolved["target"]["src_path"].as_str().unwrap())
        .canonicalize()
        .expect("actual src");
    assert_eq!(actual_src, expected_src);
    assert_eq!(
        resolved["capabilities"],
        serde_json::json!(["build", "test", "audit", "size", "inspect"])
    );
    assert_eq!(resolved["declared_capabilities"], serde_json::json!([]));
    for forbidden in ["deploy", "install", "flash", "erase", "write", "run"] {
        assert!(
            !resolved["capabilities"]
                .as_array()
                .unwrap()
                .iter()
                .any(|cap| cap == forbidden),
            "unexpected device-write capability `{forbidden}` in {resolved}"
        );
    }
}

#[test]
fn relocated_entry_point_keeps_same_artifact_identity_and_capabilities() {
    let dir = tempfile::tempdir().expect("relocated tempdir");
    fs::create_dir_all(dir.path().join("src")).expect("initial src dir");
    fs::write(
        dir.path().join("Cargo.toml"),
        "[package]\nname = \"reloc-app\"\nversion = \"0.2.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\nname = \"Relocated App\"\ncapabilities = [\"sim\", \"debug\"]\n\n[[bin]]\nname = \"reloc-app\"\npath = \"src/main.rs\"\n",
    )
    .expect("initial manifest");
    fs::write(dir.path().join("src/main.rs"), "fn main() {}\n").expect("initial source");

    let before = resolve_json(&["resolve", "--json"], dir.path());
    assert_missing_bin_elf(&output_at(&["elf-audit"], dir.path()), "reloc-app");

    // Move source outside src/ and update only the manifest target path.
    fs::create_dir_all(dir.path().join("custom/entry")).expect("relocated dir");
    fs::rename(
        dir.path().join("src/main.rs"),
        dir.path().join("custom/entry/start.rs"),
    )
    .expect("move source");
    fs::remove_dir(dir.path().join("src")).expect("remove old src dir");
    fs::write(
        dir.path().join("Cargo.toml"),
        "[package]\nname = \"reloc-app\"\nversion = \"0.2.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\nname = \"Relocated App\"\ncapabilities = [\"sim\", \"debug\"]\n\n[[bin]]\nname = \"reloc-app\"\npath = \"custom/entry/start.rs\"\n",
    )
    .expect("updated manifest");

    let after = resolve_json(&["resolve", "--json"], dir.path());
    assert_eq!(after["package"], before["package"]);
    assert_eq!(after["display_name"], before["display_name"]);
    assert_eq!(after["version"], before["version"]);
    assert_eq!(after["target"]["name"], before["target"]["name"]);
    assert_eq!(after["target"]["kind"], before["target"]["kind"]);
    assert_eq!(after["capabilities"], before["capabilities"]);
    assert_eq!(
        after["declared_capabilities"],
        before["declared_capabilities"]
    );
    let expected_src = dir
        .path()
        .join("custom/entry/start.rs")
        .canonicalize()
        .expect("relocated src");
    let actual_src = std::path::PathBuf::from(after["target"]["src_path"].as_str().unwrap())
        .canonicalize()
        .expect("actual relocated src");
    assert_eq!(actual_src, expected_src);
    assert_ne!(after["target"]["src_path"], before["target"]["src_path"]);
    assert_missing_bin_elf(&output_at(&["elf-audit"], dir.path()), "reloc-app");
}

#[test]
fn resolve_reports_all_candidates_for_multiple_packages_and_targets() {
    let dir = workspace();
    let multi_pkg_err = output_at(&["resolve", "--json"], dir.path());
    assert!(!multi_pkg_err.status.success());
    let stderr = String::from_utf8_lossy(&multi_pkg_err.stderr);
    assert!(stderr.contains("alpha"), "{stderr}");
    assert!(stderr.contains("beta"), "{stderr}");
    assert!(!stderr.contains("float-out-boy"), "{stderr}");

    let single = tempfile::tempdir().expect("multi-target tempdir");
    fs::create_dir_all(single.path().join("bins")).expect("bins dir");
    fs::create_dir_all(single.path().join("examples")).expect("examples dir");
    fs::write(
        single.path().join("Cargo.toml"),
        "[package]\nname = \"multi-target\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\n\n[lib]\ncrate-type = [\"staticlib\"]\npath = \"lib_entry.rs\"\n\n[[bin]]\nname = \"tool-a\"\npath = \"bins/a.rs\"\n\n[[bin]]\nname = \"tool-b\"\npath = \"bins/b.rs\"\n\n[[example]]\nname = \"sample\"\npath = \"examples/sample.rs\"\n",
    )
    .expect("multi-target manifest");
    fs::write(single.path().join("lib_entry.rs"), "#![no_std]\n").expect("lib source");
    fs::write(single.path().join("bins/a.rs"), "fn main() {}\n").expect("bin a");
    fs::write(single.path().join("bins/b.rs"), "fn main() {}\n").expect("bin b");
    fs::write(single.path().join("examples/sample.rs"), "fn main() {}\n").expect("example");

    let ambiguous = output_at(&["resolve", "--json"], single.path());
    assert!(!ambiguous.status.success());
    let stderr = String::from_utf8_lossy(&ambiguous.stderr);
    for candidate in ["tool-a", "tool-b", "multi_target", "bins/a.rs", "bins/b.rs"] {
        assert!(
            stderr.contains(candidate),
            "missing `{candidate}` in: {stderr}"
        );
    }
    assert!(!stderr.contains("sample"), "{stderr}");

    let bin_b = resolve_json(&["resolve", "--bin", "tool-b", "--json"], single.path());
    assert_eq!(bin_b["target"]["name"], "tool-b");
    assert_eq!(bin_b["target"]["kind"], "bin");
    assert!(
        bin_b["target"]["src_path"]
            .as_str()
            .unwrap()
            .ends_with("bins/b.rs")
    );

    let lib = resolve_json(&["resolve", "--lib", "--json"], single.path());
    assert_eq!(lib["target"]["name"], "multi_target");
    assert_eq!(lib["target"]["kind"], "staticlib");
    assert!(
        lib["target"]["src_path"]
            .as_str()
            .unwrap()
            .ends_with("lib_entry.rs")
    );
}

#[test]
fn resolves_paths_containing_spaces_and_rejects_unknown_capabilities() {
    let dir = tempfile::tempdir().expect("spaces tempdir");
    let pkg = dir.path().join("my workspace/my app");
    let entry_dir = pkg.join("source files");
    fs::create_dir_all(&entry_dir).expect("dirs with spaces");
    fs::write(
        pkg.join("Cargo.toml"),
        "[package]\nname = \"space-app\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\ncapabilities = [\"emulate\"]\n\n[[bin]]\nname = \"space-app\"\npath = \"source files/my entry.rs\"\n",
    )
    .expect("manifest");
    fs::write(entry_dir.join("my entry.rs"), "fn main() {}\n").expect("entry source");

    let resolved = resolve_json(&["resolve", "--json"], &pkg);
    assert_eq!(resolved["package"], "space-app");
    assert!(
        resolved["manifest_path"]
            .as_str()
            .unwrap()
            .contains("my workspace/my app/Cargo.toml")
    );
    assert!(
        resolved["target"]["src_path"]
            .as_str()
            .unwrap()
            .contains("source files/my entry.rs")
    );
    assert!(
        resolved["declared_capabilities"] == serde_json::json!(["emulate"])
            && !resolved["capabilities"]
                .as_array()
                .unwrap()
                .iter()
                .any(|cap| cap == "emulate")
    );
    assert_missing_bin_elf(
        &output_at(
            &[
                "elf-audit",
                "--manifest-path",
                "my workspace/my app/Cargo.toml",
            ],
            dir.path(),
        ),
        "space-app",
    );

    // Unknown capability fails cleanly with actionable message.
    fs::write(
        pkg.join("Cargo.toml"),
        "[package]\nname = \"space-app\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\ncapabilities = [\"flash-now\"]\n\n[[bin]]\nname = \"space-app\"\npath = \"source files/my entry.rs\"\n",
    )
    .expect("bad manifest");
    let bad = output_at(&["resolve", "--json"], &pkg);
    assert!(!bad.status.success());
    let stderr = String::from_utf8_lossy(&bad.stderr);
    assert!(stderr.contains("flash-now"), "{stderr}");
    assert!(stderr.contains("expected one of:"), "{stderr}");
}
