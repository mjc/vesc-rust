//! Black-box integration tests for the standalone `cargo-vesc` binary.
//!
//! All fixture workspaces and standalone packages live in temp directories
//! outside the SDK checkout and contain no `xtask` crate.

use std::fs;
use std::path::Path;
use std::process::{Command, Output};

fn binary() -> Command {
    Command::new(env!("CARGO_BIN_EXE_cargo-vesc"))
}

fn run_at(args: &[&str], cwd: &Path) -> Output {
    binary()
        .args(args)
        .current_dir(cwd)
        .output()
        .unwrap_or_else(|err| panic!("run cargo-vesc {args:?} at {}: {err}", cwd.display()))
}

fn write_bin_package(root: &Path, name: &str, version: &str, extra_metadata: &str, body: &str) {
    let dir = root.join(name);
    fs::create_dir_all(dir.join("src")).expect("package src dir");
    fs::write(
        dir.join("Cargo.toml"),
        format!(
            "[package]\nname = \"{name}\"\nversion = \"{version}\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\n{extra_metadata}\n[[bin]]\nname = \"{name}\"\npath = \"src/main.rs\"\n"
        ),
    )
    .expect("package manifest");
    fs::write(dir.join("src/main.rs"), body).expect("package source");
}

fn write_workspace(names: &[&str], extra_metadata: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("temp workspace");
    let members = names
        .iter()
        .map(|name| format!("\"{name}\""))
        .collect::<Vec<_>>()
        .join(", ");
    fs::write(
        dir.path().join("Cargo.toml"),
        format!("[workspace]\nmembers = [{members}]\nresolver = \"3\"\n"),
    )
    .expect("workspace manifest");
    for name in names {
        let body = format!(
            "fn main() {{}}\n\n#[cfg(test)]\nmod tests {{\n    #[test]\n    fn smoke_{}() {{ assert_eq!(2 + 2, 4); }}\n}}\n",
            name.replace('-', "_")
        );
        write_bin_package(dir.path(), name, "0.1.0", extra_metadata, &body);
    }
    dir
}

#[test]
fn help_and_cargo_subcommand_normalization_work_outside_checkout() {
    let outside = tempfile::tempdir().expect("outside dir");
    let base = run_at(&["--help"], outside.path());
    assert!(base.status.success(), "{:?}", base);
    let help = String::from_utf8(base.stdout).expect("UTF-8 help");
    assert!(help.contains("Usage: cargo vesc"), "{help}");
    assert!(help.contains("cargo vescpkg"), "{help}");
    assert!(help.contains("cargo xtask"), "{help}");

    for args in [&[][..], &["-h"], &["help"], &["vesc", "--help"]] {
        let out = run_at(args, outside.path());
        assert!(out.status.success(), "{args:?}: {:?}", out);
        assert_eq!(
            String::from_utf8(out.stdout).expect("UTF-8"),
            help,
            "{args:?}"
        );
    }

    for subcmd in [
        "build", "check", "audit", "size", "inspect", "doctor", "resolve", "new", "init",
    ] {
        let out = run_at(&[subcmd, "--help"], outside.path());
        assert!(
            out.status.success(),
            "{subcmd} --help failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains(&format!("Usage: cargo vesc {subcmd}")),
            "{subcmd}: {stdout}"
        );
        let topic = run_at(&["help", subcmd], outside.path());
        assert!(
            topic.status.success(),
            "help {subcmd}: {}",
            String::from_utf8_lossy(&topic.stderr)
        );
        assert!(
            String::from_utf8_lossy(&topic.stdout).contains("Usage:"),
            "help {subcmd}: {}",
            String::from_utf8_lossy(&topic.stdout)
        );
    }

    let cargo_help = Command::new(env!("CARGO"))
        .current_dir(outside.path())
        .args(["test", "--help"])
        .output()
        .expect("run cargo test --help");
    assert!(cargo_help.status.success() && !cargo_help.stdout.is_empty());
    for args in [["help", "test"], ["test", "--help"]] {
        let forwarded = run_at(&args, outside.path());
        assert!(forwarded.status.success(), "{forwarded:?}");
        assert_eq!(forwarded.stdout, cargo_help.stdout, "{args:?}");
    }

    let short_version = run_at(&["-V"], outside.path());
    assert!(short_version.status.success(), "{:?}", short_version);
    let long_version = run_at(&["--version"], outside.path());
    assert!(long_version.status.success(), "{:?}", long_version);
    assert_eq!(short_version.stdout, long_version.stdout);
}

#[test]
fn help_rejects_multiple_topics_with_a_usage_error() {
    let outside = tempfile::tempdir().expect("outside dir");
    for args in [
        &["help", "bogus", "xyz"][..],
        &["help", "build", "extra"][..],
        &["help", "build", "-p", "foo"][..],
        &["help", "help"][..],
    ] {
        let output = run_at(args, outside.path());
        assert!(!output.status.success(), "{args:?} unexpectedly succeeded");
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(stderr.contains("Usage:"), "{args:?}: {stderr}");
    }
}

#[test]
fn new_and_init_delegate_offline_to_shared_parser() {
    let outside = tempfile::tempdir().expect("outside dir");
    let sdk = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("SDK root")
        .to_str()
        .expect("SDK root UTF-8");

    let created = run_at(&["new", "offline-new", "--sdk-path", sdk], outside.path());
    assert!(
        created.status.success(),
        "{}",
        String::from_utf8_lossy(&created.stderr)
    );
    assert!(outside.path().join("offline-new/Cargo.toml").is_file());

    let init_dir = outside.path().join("existing-project");
    fs::create_dir(&init_dir).expect("empty init directory");
    let initialized = run_at(
        &[
            "init",
            init_dir.to_str().expect("init path UTF-8"),
            "--sdk-path",
            sdk,
        ],
        outside.path(),
    );
    assert!(
        initialized.status.success(),
        "{}",
        String::from_utf8_lossy(&initialized.stderr)
    );
    assert!(init_dir.join("Cargo.toml").is_file());
}

#[test]
fn local_companion_flag_is_restricted_to_help_only() {
    let outside = tempfile::tempdir().expect("outside dir");
    for bad in [
        &["--local"][..],
        &["--local", "keel"],
        &["--local", "keel", "deploy"],
        &["--local", "keel", "deploy", "--help"],
        &["--local", "--help", "--help"],
    ] {
        let out = run_at(bad, outside.path());
        assert!(!out.status.success(), "{bad:?} unexpectedly succeeded");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(stderr.contains("help only"), "{bad:?}: {stderr}");
    }
}

#[test]
fn member_directory_and_repeated_packages_use_cargo_test_selection() {
    let ws = write_workspace(&["alpha", "beta"], "");
    let member_dir = ws.path().join("alpha");

    let resolved = run_at(&["resolve", "--json"], &member_dir);
    assert!(
        resolved.status.success(),
        "{}",
        String::from_utf8_lossy(&resolved.stderr)
    );
    let json: serde_json::Value = serde_json::from_slice(&resolved.stdout).expect("resolve JSON");
    assert_eq!(json["package"], "alpha");
    assert_eq!(json["target"]["name"], "alpha");
    assert_eq!(json["target"]["kind"], "bin");

    let test = binary()
        .current_dir(&member_dir)
        .env("CARGO_TARGET_DIR", ws.path().join("target"))
        .args(["test", "smoke_alpha"])
        .output()
        .expect("run cargo-vesc test");
    assert!(
        test.status.success(),
        "stdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&test.stdout),
        String::from_utf8_lossy(&test.stderr)
    );
    let stdout = String::from_utf8_lossy(&test.stdout);
    assert!(stdout.contains("smoke_alpha ... ok"), "{stdout}");

    let multi = binary()
        .current_dir(ws.path())
        .env("CARGO_TARGET_DIR", ws.path().join("target"))
        .args([
            "test",
            "--offline",
            "-p",
            "alpha",
            "-p",
            "beta",
            "--",
            "--list",
        ])
        .output()
        .unwrap();
    assert!(
        multi.status.success(),
        "{}",
        String::from_utf8_lossy(&multi.stderr)
    );
    let listed = String::from_utf8_lossy(&multi.stdout);
    assert!(
        listed.contains("smoke_alpha") && listed.contains("smoke_beta"),
        "{listed}"
    );
}

#[test]
fn explicit_manifest_path_with_spaces_works_from_unrelated_directory() {
    let base = tempfile::tempdir().expect("base dir");
    let unrelated = tempfile::tempdir().expect("unrelated cwd");
    let pkg_dir = base.path().join("my workspace/my app");
    let entry_dir = pkg_dir.join("entry points");
    fs::create_dir_all(&entry_dir).expect("entry dir");
    let manifest_path = pkg_dir.join("Cargo.toml");
    fs::write(
        &manifest_path,
        "[package]\nname = \"space-app\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\n\n[[bin]]\nname = \"space-app\"\npath = \"entry points/app entry.rs\"\n",
    )
    .expect("manifest");
    fs::write(
        entry_dir.join("app entry.rs"),
        "fn main() {}\n\n#[cfg(test)]\nmod tests {\n    #[test]\n    fn space_ok() { assert!(true); }\n}\n",
    )
    .expect("source");

    let manifest_arg = manifest_path.to_str().expect("UTF-8 manifest path");

    let resolved = run_at(
        &["resolve", "--manifest-path", manifest_arg, "--json"],
        unrelated.path(),
    );
    assert!(
        resolved.status.success(),
        "{}",
        String::from_utf8_lossy(&resolved.stderr)
    );
    let json: serde_json::Value = serde_json::from_slice(&resolved.stdout).expect("resolve JSON");
    assert_eq!(json["package"], "space-app");
    assert!(
        json["target"]["src_path"]
            .as_str()
            .unwrap()
            .contains("entry points/app entry.rs"),
        "{json}"
    );

    let test = binary()
        .current_dir(unrelated.path())
        .env("CARGO_TARGET_DIR", base.path().join("target"))
        .args(["test", "--manifest-path", manifest_arg, "--", "--nocapture"])
        .output()
        .expect("run cargo-vesc test");
    assert!(
        test.status.success(),
        "stdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&test.stdout),
        String::from_utf8_lossy(&test.stderr)
    );
    assert!(
        String::from_utf8_lossy(&test.stdout).contains("space_ok ... ok"),
        "{}",
        String::from_utf8_lossy(&test.stdout)
    );
}

#[test]
fn ambiguous_workspace_lists_every_candidate_for_packaging() {
    let ws = write_workspace(&["alpha", "beta"], "");
    for args in [
        &["resolve", "--json"][..],
        &["build"],
        &["audit"],
        &["size"],
    ] {
        let out = run_at(args, ws.path());
        assert!(!out.status.success(), "{args:?} unexpectedly succeeded");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.contains("alpha") && stderr.contains("beta"),
            "{args:?}: {stderr}"
        );
    }
}

#[test]
fn declarations_do_not_enable_unimplemented_verbs_or_device_commands() {
    let ws = write_workspace(
        &["starter"],
        "capabilities = [\"sim\", \"emulate\", \"debug\"]",
    );
    for verb in [
        "sim", "emulate", "debug", "deploy", "install", "erase", "bogus",
    ] {
        let out = run_at(&[verb], ws.path());
        assert!(!out.status.success());
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.contains(verb) && stderr.contains("--help"),
            "{stderr}"
        );
    }
}

#[test]
fn test_lib_works_without_a_firmware_target() {
    let dir = tempfile::tempdir().expect("rlib+bin");
    let pkg = dir.path().join("hybrid-app");
    fs::create_dir_all(pkg.join("src")).expect("src dir");
    fs::write(
        pkg.join("Cargo.toml"),
        "[package]\nname = \"hybrid-app\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\n\n[features]\nextra = []\n",
    )
    .expect("manifest");
    fs::write(
        pkg.join("src/lib.rs"),
        "pub fn value() -> u32 { if cfg!(feature = \"extra\") { 99 } else { 42 } }\n\n#[cfg(test)]\nmod tests {\n    #[test]\n    fn lib_check() { assert_eq!(super::value(), if cfg!(feature = \"extra\") { 99 } else { 42 }); }\n}\n",
    )
    .expect("lib.rs");

    let out = binary()
        .current_dir(dir.path())
        .env("CARGO_TARGET_DIR", dir.path().join("target"))
        .args([
            "test",
            "--manifest-path",
            pkg.join("Cargo.toml").to_str().unwrap(),
            "--lib",
            "--features",
            "extra",
            "lib_check",
        ])
        .output()
        .expect("run cargo-vesc test --lib");
    assert!(
        out.status.success(),
        "stdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(String::from_utf8_lossy(&out.stdout).contains("lib_check ... ok"));
}

fn set_sdk_rev(manifest: &Path, git_url: &str, rev: &str) {
    let mut doc: toml_edit::DocumentMut = fs::read_to_string(manifest)
        .expect("read manifest")
        .parse()
        .expect("parse manifest");
    for (section, name) in [
        ("dependencies", "vescpkg-rs"),
        ("dev-dependencies", "vescpkg-rs"),
        ("build-dependencies", "vescpkg-build-support"),
    ] {
        let entry = &mut doc[section][name];
        assert_eq!(entry["git"].as_str(), Some(git_url), "{section}.{name}");
        assert!(
            entry["rev"].is_str(),
            "missing revision for {section}.{name}"
        );
        entry["rev"] = toml_edit::value(rev);
    }
    fs::write(manifest, doc.to_string()).expect("write manifest");
}

fn assert_sdk_revision_locked(manifest: &Path, git_url: &str, rev: &str) {
    let metadata = cargo_metadata::MetadataCommand::new()
        .manifest_path(manifest)
        .other_options(vec!["--locked".into()])
        .exec()
        .unwrap_or_else(|err| panic!("cargo metadata --locked failed for {rev}: {err}"));

    // Verify Cargo's resolved packages, including the commit after the URL fragment.
    // A revision appearing elsewhere in Cargo.lock is insufficient.
    let expected = format!("git+{git_url}?rev={rev}#{rev}");
    for name in ["vescpkg-rs", "vescpkg-build-support"] {
        let sources: Vec<_> = metadata
            .packages
            .iter()
            .filter(|pkg| pkg.name == name)
            .map(|pkg| pkg.source.as_ref().map(|source| source.repr.as_str()))
            .collect();
        assert_eq!(
            sources,
            [Some(expected.as_str())],
            "locked sources for {name}"
        );
    }
}

#[test]
fn sdk_revision_edit_preserves_unrelated_values_and_is_repeatable() {
    let root = tempfile::tempdir().unwrap();
    let manifest = root.path().join("Cargo.toml");
    let original = r#"[dependencies]
vescpkg-rs = { git = "sdk", rev = "old", features = ["macros"] }
other = { git = "other", rev = "old" }
[dev-dependencies]
vescpkg-rs = { git = "sdk", rev = "old" }
[build-dependencies]
vescpkg-build-support = { git = "sdk", rev = "old" }
"#;
    fs::write(&manifest, original).unwrap();
    let expected = original.replace(r#"git = "sdk", rev = "old""#, r#"git = "sdk", rev = "new""#);
    for _ in 0..2 {
        set_sdk_rev(&manifest, "sdk", "new");
        assert_eq!(fs::read_to_string(&manifest).unwrap(), expected);
    }
}

/// Run explicitly with the ARM toolchain and Git dependencies available.
#[test]
#[ignore = "fetches two pinned SDK revisions and cross-compiles the monitor"]
fn upgrade_real_sdk_preserves_monitor_and_packaged_qml() {
    const SDK_GIT: &str = "https://github.com/mjc/vesc-rust";
    const OLD: &str = "5e59a13856e1c73c469a492eebb465cb8ccb517b";
    const NEW: &str = "109cccfae6fa0ef92a632f707ddf023b554324f6";
    assert_ne!(OLD, NEW);
    let root = tempfile::tempdir().unwrap();
    let project = root.path().join("my-monitor");
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .current_dir(root.path())
        .args([
            "new",
            "my-monitor",
            "--template",
            "monitor",
            "--sdk-git",
            SDK_GIT,
            "--sdk-rev",
            OLD,
        ])
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let source = project.join("src/main.rs");
    let manifest = project.join("Cargo.toml");
    let qml = project.join("package/ui.qml");
    let original = fs::read_to_string(&source).unwrap();
    let edited = original.replace("50.4", "51.4");
    assert_ne!(original, edited);
    fs::write(&source, &edited).unwrap();
    let existing_ui = fs::read_to_string(&qml).unwrap();
    let ui = existing_ui.replace("Drive monitor", "My monitor");
    assert_ne!(existing_ui, ui);
    fs::write(&qml, &ui).unwrap();
    for rev in [OLD, NEW, NEW] {
        if rev == NEW {
            set_sdk_rev(&manifest, SDK_GIT, rev);
        }
        for args in [&["test"][..], &["build", "--compression", "fast"]] {
            let out = binary()
                .current_dir(&project)
                .env("CARGO_TARGET_DIR", root.path().join("target"))
                .args(args)
                .output()
                .unwrap();
            assert!(
                out.status.success(),
                "{rev} {args:?}: {}",
                String::from_utf8_lossy(&out.stderr)
            );
            if args[0] == "build" {
                let path = String::from_utf8(out.stdout).unwrap();
                let archive = cargo_vescpkg::package::Package::read(path.trim()).unwrap();
                assert_eq!(archive.qml_app_ui.unwrap().source().trim(), ui.trim());
                assert!(!archive.lisp_data.is_empty());
            }
        }
        assert_sdk_revision_locked(&manifest, SDK_GIT, rev);
        assert_eq!(fs::read_to_string(&source).unwrap(), edited);
        assert_eq!(fs::read_to_string(&qml).unwrap(), ui);
    }
}
