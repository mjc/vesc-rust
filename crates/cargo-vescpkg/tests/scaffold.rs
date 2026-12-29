//! Black-box tests for `cargo vesc new` and `cargo vesc init` scaffolds.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn binary() -> Command {
    Command::new(env!("CARGO_BIN_EXE_cargo-vesc"))
}

fn sdk_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("cargo-vescpkg is under the SDK crates directory")
        .to_path_buf()
}

fn run(args: &[&str], cwd: &Path) -> Output {
    binary()
        .args(args)
        .current_dir(cwd)
        .output()
        .unwrap_or_else(|error| panic!("run cargo vesc {args:?}: {error}"))
}

#[test]
fn monitor_new_scaffolds_readme_gitignore_and_ui_in_spaced_path() {
    let temp = tempfile::tempdir().expect("temp dir");
    let destination = temp.path().join("monitor project with spaces");
    let destination_arg = destination.to_str().expect("UTF-8 temp path");
    let sdk_arg = sdk_root();
    let output = run(
        &[
            "new",
            "monitor-demo",
            "--path",
            destination_arg,
            "--template",
            "monitor",
            "--sdk-path",
            sdk_arg.to_str().expect("UTF-8 SDK path"),
        ],
        temp.path(),
    );
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );

    let readme = fs::read_to_string(destination.join("README.md")).expect("project README");
    assert!(readme.contains("# Monitor Demo"), "{readme}");
    assert!(
        readme.contains("cargo test\ncargo vesc build\ncargo vesc size"),
        "{readme}"
    );
    assert_eq!(
        fs::read_to_string(destination.join(".gitignore")).unwrap(),
        "/target\n"
    );
    assert!(
        !fs::read_to_string(destination.join("package/ui.qml"))
            .expect("monitor UI")
            .is_empty()
    );

    let config = |filename: &str| -> serde_json::Value {
        let bytes = fs::read(destination.join(".vscode").join(filename)).expect("editor config");
        serde_json::from_slice(&bytes).expect("valid editor JSON")
    };
    let tasks = config("tasks.json");
    let tasks = tasks["tasks"].as_array().expect("editor tasks");
    for args in [
        vec!["vesc", "check"],
        vec!["vesc", "test"],
        vec!["vesc", "build"],
        vec!["vesc", "size", "--build"],
    ] {
        assert!(
            tasks.iter().any(|task| task["type"] == "process"
                && task["command"] == "cargo"
                && task["args"] == serde_json::json!(args)),
            "missing task for {args:?}"
        );
    }
    let debug = config("launch.json");
    assert_eq!(debug["configurations"].as_array().unwrap().len(), 1);
    assert_eq!(
        debug["configurations"][0]["name"],
        "VESC: Debug starter binary tests"
    );
    assert_eq!(
        debug["configurations"][0]["cargo"]["args"],
        serde_json::json!(["test", "--bin", "${input:vescpkgBinary}", "--no-run"])
    );
    assert_eq!(debug["inputs"][0]["id"], "vescpkgBinary");

    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains(&format!("cd '{}'", destination.display())),
        "{stdout}"
    );
    assert!(stdout.contains("cargo vesc build"), "{stdout}");
}

#[test]
fn init_uses_the_current_directory_name_and_pins_the_sdk() {
    let temp = tempfile::tempdir().unwrap();
    let project = temp.path().join("bench-monitor");
    fs::create_dir(&project).unwrap();
    let output = run(&["init", "--template", "monitor"], &project);
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metadata = cargo_metadata::MetadataCommand::new()
        .current_dir(&project)
        .no_deps()
        .other_options(vec!["--offline".into()])
        .exec()
        .unwrap();
    let package = metadata.root_package().unwrap();
    assert_eq!(package.name.as_str(), "bench-monitor");
    let sources: Vec<_> = package
        .dependencies
        .iter()
        .filter(|dep| matches!(dep.name.as_str(), "vescpkg-rs" | "vescpkg-build-support"))
        .map(|dep| dep.source.as_ref().unwrap().to_string())
        .collect();
    assert_eq!(sources.len(), 3);
    assert!(sources.iter().all(|source| source == &sources[0]));
    let rev = sources[0]
        .strip_prefix("git+https://github.com/mjc/vesc-rust?rev=")
        .unwrap();
    assert_eq!(rev.len(), 40);
    assert!(rev.bytes().all(|byte| byte.is_ascii_hexdigit()));
}

#[test]
fn init_preserves_an_existing_monitor_ui_file() {
    let temp = tempfile::tempdir().expect("temp dir");
    let destination = temp.path().join("existing");
    fs::create_dir_all(destination.join("package")).expect("package dir");
    let ui_path = destination.join("package/ui.qml");
    fs::write(&ui_path, "user-owned UI\n").expect("user UI");
    let destination_arg = destination.to_str().expect("UTF-8 temp path");
    let sdk_arg = sdk_root();

    let output = run(
        &[
            "init",
            destination_arg,
            "--name",
            "safe-demo",
            "--template",
            "monitor",
            "--sdk-path",
            sdk_arg.to_str().expect("UTF-8 SDK path"),
        ],
        temp.path(),
    );
    assert!(!output.status.success(), "existing UI should be protected");
    assert_eq!(fs::read_to_string(ui_path).unwrap(), "user-owned UI\n");
    assert!(!destination.join("Cargo.toml").exists());
    assert!(!destination.join("README.md").exists());
}

#[test]
fn init_preserves_existing_project_readme_and_gitignore() {
    let temp = tempfile::tempdir().expect("temp dir");
    let sdk_arg = sdk_root();

    for (filename, contents) in [
        ("README.md", "user project notes\n"),
        (".gitignore", "user ignore rules\n"),
    ] {
        let destination = temp.path().join(filename.replace('.', "-").to_lowercase());
        fs::create_dir_all(&destination).expect("project dir");
        let protected_path = destination.join(filename);
        fs::write(&protected_path, contents).expect("existing user file");
        let destination_arg = destination.to_str().expect("UTF-8 temp path");
        let output = run(
            &[
                "init",
                destination_arg,
                "--name",
                "safe-demo",
                "--sdk-path",
                sdk_arg.to_str().expect("UTF-8 SDK path"),
            ],
            temp.path(),
        );

        assert!(!output.status.success(), "must not replace {filename}");
        assert_eq!(fs::read_to_string(protected_path).unwrap(), contents);
        assert!(!destination.join("Cargo.toml").exists());
    }
}
