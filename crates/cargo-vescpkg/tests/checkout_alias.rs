//! Verify the workspace Cargo alias exposes the checkout binary cleanly.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn cargo_help(cwd: &Path, path: Option<&std::ffi::OsStr>) -> Output {
    let mut command = Command::new(env!("CARGO"));
    command.current_dir(cwd).args(["vescpkg", "--help"]);
    if let Some(path) = path {
        command.env("PATH", path);
    }
    command.output().expect("run cargo vescpkg --help")
}

fn assert_clean_help(output: &Output) {
    assert!(
        output.status.success(),
        "cargo vescpkg --help failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("Usage:"), "missing help output: {stdout}");
    assert!(
        !stdout.contains("Running `") && !stdout.contains("Compiling "),
        "Cargo build status leaked to stdout: {stdout}"
    );
    assert!(
        !stdout.contains("fake installed binary"),
        "Cargo ran the fake installed subcommand: {stdout}"
    );
}

#[test]
fn checkout_alias_works_from_workspace_root_and_member() {
    let root = workspace_root();
    for cwd in [root.clone(), root.join("crates/cargo-vescpkg")] {
        let output = cargo_help(&cwd, None);
        assert_clean_help(&output);
    }
}

#[cfg(unix)]
#[test]
fn checkout_alias_precedes_a_fake_installed_subcommand() {
    use std::os::unix::fs::PermissionsExt;

    let root = workspace_root();
    let temp = tempfile::tempdir().expect("fake cargo subcommand directory");
    let fake = temp.path().join("cargo-vescpkg");
    fs::write(&fake, "#!/bin/sh\nprintf 'fake installed binary\\n'\n")
        .expect("write fake cargo-vescpkg");
    let mut permissions = fs::metadata(&fake).expect("fake metadata").permissions();
    permissions.set_mode(0o755);
    fs::set_permissions(&fake, permissions).expect("make fake executable");

    let path = std::env::var_os("PATH").unwrap_or_default();
    let inherited_paths = std::env::split_paths(&path);
    let search_paths = std::iter::once(temp.path().to_path_buf()).chain(inherited_paths);
    let search_path = std::env::join_paths(search_paths).expect("build fake-subcommand PATH");

    let output = cargo_help(&root, Some(&search_path));
    assert_clean_help(&output);
}
