//! End-to-end checks for Keel's default and legacy release build paths.

#![deny(warnings)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::OnceLock;
use std::time::Duration;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn run_cargo(cwd: &Path, args: &[&str], target_dir: &Path) -> Output {
    Command::new(env!("CARGO"))
        .current_dir(cwd)
        .args(args)
        .env("CARGO_TARGET_DIR", target_dir)
        .env("VESCPKG_BUILD_COMPRESSION", "fast")
        .output()
        .expect("run cargo")
}

fn cargo_vescpkg_bin(root: &Path) -> PathBuf {
    static BIN: OnceLock<PathBuf> = OnceLock::new();
    BIN.get_or_init(|| {
        let out = Command::new(env!("CARGO"))
            .current_dir(root)
            .args([
                "build",
                "--quiet",
                "-p",
                "cargo-vescpkg",
                "--bin",
                "cargo-vescpkg",
                "--message-format=json",
            ])
            .output()
            .expect("build cargo-vescpkg binary");
        assert!(
            out.status.success(),
            "failed to build cargo-vescpkg binary:\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8(out.stdout).expect("utf8 cargo json output");
        for line in stdout.lines() {
            let Ok(value) = serde_json::from_str::<serde_json::Value>(line) else {
                continue;
            };
            if value.get("reason").and_then(serde_json::Value::as_str) == Some("compiler-artifact")
                && value
                    .pointer("/target/name")
                    .and_then(serde_json::Value::as_str)
                    == Some("cargo-vescpkg")
                && let Some(exe) = value.get("executable").and_then(serde_json::Value::as_str)
            {
                return PathBuf::from(exe);
            }
        }
        panic!("cargo-vescpkg executable path not found in cargo build JSON output");
    })
    .clone()
}

fn run_cargo_vescpkg(root: &Path, cwd: &Path, args: &[&str], target_dir: &Path) -> Output {
    Command::new(cargo_vescpkg_bin(root))
        .current_dir(cwd)
        .args(args)
        .env("CARGO_TARGET_DIR", target_dir)
        .output()
        .expect("run cargo-vescpkg")
}

fn assert_keel_excludes_cli_dependency(root: &Path) {
    let tree = Command::new(env!("CARGO"))
        .current_dir(root)
        .args([
            "tree", "-p", "keel", "--edges", "normal", "--prefix", "none",
        ])
        .output()
        .expect("run cargo tree -p keel");
    assert!(
        tree.status.success(),
        "cargo tree -p keel failed:\n{}",
        String::from_utf8_lossy(&tree.stderr)
    );
    let tree_stdout = String::from_utf8_lossy(&tree.stdout);
    assert!(
        !tree_stdout.contains("vescpkg-keel"),
        "keel normal dependency graph must not include vescpkg-keel:\n{tree_stdout}"
    );
}

fn assert_decoded_vescpkg(keel_dir: &Path, expected_pkg: &Path) -> Vec<u8> {
    assert!(
        expected_pkg.is_file(),
        "expected generated archive at {}",
        expected_pkg.display()
    );
    let pkg_bytes = fs::read(expected_pkg).expect("read generated Keel .vescpkg");
    assert!(
        !pkg_bytes.is_empty(),
        "generated .vescpkg must be non-empty"
    );
    let expected_readme =
        fs::read_to_string(keel_dir.join("package/README.md")).expect("read Keel package README");
    let expected_qml =
        fs::read_to_string(keel_dir.join("package/ui.qml")).expect("read Keel package QML");
    let decoded =
        cargo_vescpkg::package::Package::from_bytes(&pkg_bytes).expect("decode Keel .vescpkg");
    assert_eq!(decoded.name, "Keel");
    assert_eq!(decoded.description_md, expected_readme);
    assert!(decoded.description.contains("Keel"));
    assert!(
        !decoded.lisp_data.is_empty(),
        "Keel package must include Lisp payload"
    );
    let qml = decoded.qml_app_ui.expect("Keel must include QML UI");
    assert_eq!(qml.source(), expected_qml);
    assert!(!qml.is_fullscreen());
    pkg_bytes
}

fn assert_elf_audit_and_size_report(root: &Path, target_dir: &Path, pkg_len: usize) {
    let audit = run_cargo_vescpkg(root, root, &["elf-audit", "-p", "keel"], target_dir);
    assert!(
        audit.status.success(),
        "elf-audit -p keel failed:\n{}",
        String::from_utf8_lossy(&audit.stderr)
    );
    let report = run_cargo_vescpkg(
        root,
        root,
        &["size-report", "-p", "keel", "--json"],
        target_dir,
    );
    assert!(
        report.status.success(),
        "size-report -p keel failed:\n{}",
        String::from_utf8_lossy(&report.stderr)
    );
    let parsed: serde_json::Value =
        serde_json::from_slice(&report.stdout).expect("parse size-report JSON");
    assert!(parsed["total_alloc_bytes"].as_u64().unwrap_or(0) > 0);
    assert!(parsed["flat_bin_bytes"].as_u64().unwrap_or(0) > 0);
    assert_eq!(
        parsed["package"]["vescpkg_bytes"].as_u64(),
        Some(pkg_len as u64)
    );
    assert!(
        parsed["package"]["native_import_bytes"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );
}

#[test]
fn default_release_build_is_plain_and_legacy_archive_matches_explicit_build() {
    let root = workspace_root();
    let keel_dir = root.join("crates/keel");
    assert!(
        keel_dir.join("Cargo.toml").is_file(),
        "expected crates/keel/Cargo.toml to exist"
    );
    assert!(
        !root.join("examples/keel").exists(),
        "examples/keel should be moved to crates/keel"
    );
    assert_keel_excludes_cli_dependency(&root);

    let target_root = std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .map_or_else(
            || root.join("target"),
            |p| if p.is_absolute() { p } else { root.join(p) },
        );
    let default_target = target_root.join("test-cache/keel-release-default");
    let default_pkg = default_target.join("vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg");
    fs::create_dir_all(&default_target).expect("create default Keel release target cache");
    if default_pkg.exists() {
        fs::remove_file(&default_pkg).expect("remove stale default Keel archive");
    }

    // The ordinary release build must not invoke the package builder.
    let clean = run_cargo(
        &root,
        &["build", "--release", "-p", "keel"],
        &default_target,
    );
    assert!(
        clean.status.success(),
        "default `cargo build --release -p keel` failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&clean.stdout),
        String::from_utf8_lossy(&clean.stderr),
    );
    assert!(
        !default_pkg.exists(),
        "default release build must not create a .vescpkg archive"
    );

    // Build the canonical archive with the explicit package command.
    let explicit_target = target_root.join("test-cache/keel-release-explicit");
    let explicit_pkg = explicit_target.join("vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg");
    fs::create_dir_all(&explicit_target).expect("create explicit Keel build target cache");
    let explicit = run_cargo_vescpkg(
        &root,
        &root,
        &["build", "-p", "keel", "--compression", "fast"],
        &explicit_target,
    );
    assert!(
        explicit.status.success(),
        "`cargo vesc build -p keel --compression fast` failed:\n{}",
        String::from_utf8_lossy(&explicit.stderr)
    );
    let explicit_bytes = assert_decoded_vescpkg(&keel_dir, &explicit_pkg);
    assert_elf_audit_and_size_report(&root, &explicit_target, explicit_bytes.len());

    // The opt-in helper remains compatible, including when all features are
    // enabled. Its nested package build must not recursively invoke itself.
    let legacy_target = target_root.join("test-cache/keel-release-legacy");
    let legacy_pkg = legacy_target.join("vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg");
    fs::create_dir_all(&legacy_target).expect("create legacy Keel release target cache");
    let legacy = run_cargo(
        &root,
        &["build", "--release", "-p", "keel", "--all-features"],
        &legacy_target,
    );
    assert!(
        legacy.status.success(),
        "legacy `cargo build --release -p keel --all-features` failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&legacy.stdout),
        String::from_utf8_lossy(&legacy.stderr),
    );
    let stale = legacy_target.join("thumbv7em-none-eabihf/release/keel");
    fs::create_dir_all(stale.parent().expect("stale parent dir")).expect("create stale parent");
    fs::write(stale, b"stale direct build").expect("write stale direct build");
    let legacy_bytes = assert_decoded_vescpkg(&keel_dir, &legacy_pkg);
    assert_eq!(
        legacy_bytes, explicit_bytes,
        "legacy archive should match explicit build"
    );

    assert_elf_audit_and_size_report(&root, &legacy_target, legacy_bytes.len());

    assert_legacy_incremental(&root, &legacy_target, &legacy_pkg, &explicit_bytes);
}

fn assert_legacy_incremental(
    root: &Path,
    legacy_target: &Path,
    legacy_pkg: &Path,
    explicit_bytes: &[u8],
) {
    // Deleting the watched archive must regenerate it; a steady-state build
    // must leave the archive's modification time alone.
    fs::remove_file(legacy_pkg).expect("delete legacy-generated .vescpkg");
    let regenerated = run_cargo(
        root,
        &["build", "--release", "-p", "keel", "--all-features"],
        legacy_target,
    );
    assert!(
        regenerated.status.success(),
        "legacy release build failed to regenerate deleted archive:\n{}",
        String::from_utf8_lossy(&regenerated.stderr)
    );
    assert_eq!(
        fs::read(legacy_pkg).expect("read regenerated legacy archive"),
        explicit_bytes,
        "regenerated legacy archive should match explicit build"
    );
    let mtime_before = fs::metadata(legacy_pkg)
        .expect("archive metadata")
        .modified()
        .expect("archive mtime");
    std::thread::sleep(Duration::from_millis(50));
    let steady = run_cargo(
        root,
        &["build", "--release", "-p", "keel", "--all-features"],
        legacy_target,
    );
    assert!(
        steady.status.success(),
        "steady-state legacy release build failed:\n{}",
        String::from_utf8_lossy(&steady.stderr)
    );
    let mtime_after = fs::metadata(legacy_pkg)
        .expect("archive metadata")
        .modified()
        .expect("archive mtime");
    assert_eq!(
        mtime_before, mtime_after,
        "steady-state legacy build should not rewrite an up-to-date archive"
    );
}
