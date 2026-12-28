//! Cargo build-script integration for assembling `.vescpkg` archives on host release builds.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::env;
use std::ffi::OsStr;
use std::fs;
use std::path::{Path, PathBuf};

use cargo_metadata::{DependencyKind, Metadata};

use crate::build::{
    BuildError, BuildOptions, BuildTargetDirs, TargetSelection, VESC_TARGET,
    VESCPKG_IN_BUILD_SCRIPT_ENV, build_package_artifacts_with_metadata_and_dirs,
    cargo_metadata_with_deps,
};
use crate::package_format::PackageCompression;

pub(crate) const NESTED_TARGET_DIR_NAME: &str = "vescpkg-target";
const VESCPKG_BUILD_COMPRESSION_ENV: &str = "VESCPKG_BUILD_COMPRESSION";

/// Build and validate the current Cargo package's `.vescpkg` archive during a host release build.
///
/// Invoke this from a VESC package's `build.rs` after
/// `vescpkg_build_support::build_current_package()`.
///
/// When Cargo is building for the host in the `release` profile (for example via
/// `cargo build --release` from the workspace root or crate directory, or
/// `cargo build --release -p <pkg>`), this helper runs the repository's ARM
/// cross-build, ELF audit, asset staging, and `.vescpkg` assembly pipeline using
/// an isolated nested Cargo target directory (`<target-dir>/vescpkg-target`) to
/// avoid deadlocking the outer Cargo target lock. The validated `.vescpkg`
/// archive is staged under `<target-dir>/vescpkg/`.
///
/// On non-release builds, direct ARM target builds (`thumbv7em-none-eabihf`), or
/// nested invocations marked with `VESCPKG_IN_BUILD_SCRIPT`, this function emits
/// environment rerun directives and returns without invoking Cargo.
///
/// # Panics
///
/// Panics when required Cargo build-script environment variables are missing or
/// when building, auditing, or assembling the `.vescpkg` archive fails.
pub fn build_release_package() {
    for var in [
        "PROFILE",
        "TARGET",
        VESCPKG_IN_BUILD_SCRIPT_ENV,
        VESCPKG_BUILD_COMPRESSION_ENV,
        "CARGO_TARGET_DIR",
    ] {
        println!("cargo::rerun-if-env-changed={var}");
    }

    let profile = env::var("PROFILE").expect("Cargo sets PROFILE");
    let target = env::var("TARGET").expect("Cargo sets TARGET");
    let in_build_script = env::var_os(VESCPKG_IN_BUILD_SCRIPT_ENV).is_some();
    if !should_build_release_package(&profile, &target, in_build_script) {
        return;
    }

    let manifest_dir =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("Cargo sets CARGO_MANIFEST_DIR"));
    let package_name = env::var("CARGO_PKG_NAME").expect("Cargo sets CARGO_PKG_NAME");
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR"));
    let env_target_dir = env::var_os("CARGO_TARGET_DIR").map(PathBuf::from);

    let rerun_paths = build_release_package_for_env(
        &manifest_dir,
        &package_name,
        &out_dir,
        &target,
        env_target_dir.as_deref(),
    )
    .unwrap_or_else(|error| {
        panic!("failed to build `{package_name}` .vescpkg archive during release build: {error}")
    });

    for path in rerun_paths {
        println!("cargo::rerun-if-changed={}", path.display());
    }
}

fn should_build_release_package(profile: &str, target: &str, in_build_script: bool) -> bool {
    profile == "release" && target != VESC_TARGET && !in_build_script
}

fn resolve_build_compression(raw: Option<&str>) -> Result<PackageCompression, BuildError> {
    match raw.map(str::trim) {
        None | Some("" | "zopfli") => Ok(PackageCompression::Zopfli),
        Some("fast") => Ok(PackageCompression::Fast),
        Some(other) => Err(BuildError(format!(
            "invalid {VESCPKG_BUILD_COMPRESSION_ENV} value `{other}` (expected `zopfli` or `fast`)"
        ))),
    }
}

fn build_release_package_for_env(
    manifest_dir: &Path,
    package_name: &str,
    out_dir: &Path,
    host_target: &str,
    env_target_dir: Option<&Path>,
) -> Result<Vec<PathBuf>, BuildError> {
    let manifest_path = manifest_dir.join("Cargo.toml");
    let metadata = cargo_metadata_with_deps(manifest_dir, Some(&manifest_path))?;
    let workspace_root = metadata.workspace_root.as_std_path();
    let outer_target_dir = resolve_outer_target_dir(out_dir, host_target, env_target_dir)
        .unwrap_or_else(|| metadata.target_directory.clone().into_std_path_buf());
    let nested_target_dir = outer_target_dir.join(NESTED_TARGET_DIR_NAME);
    let compression =
        resolve_build_compression(env::var(VESCPKG_BUILD_COMPRESSION_ENV).ok().as_deref())?;

    let options = BuildOptions {
        package: Some(package_name.to_owned()),
        manifest_path: Some(manifest_path),
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression,
        target_selection: TargetSelection::Auto,
    };
    let dirs = BuildTargetDirs {
        nested_cargo_target_dir: Some(nested_target_dir),
        artifact_target_dir: Some(outer_target_dir),
    };
    let artifacts =
        build_package_artifacts_with_metadata_and_dirs(workspace_root, &options, &metadata, &dirs)?;
    let output_vescpkg = artifacts.vescpkg_path.ok_or_else(|| {
        BuildError(format!(
            "package build for `{package_name}` did not produce a .vescpkg artifact"
        ))
    })?;

    collect_rerun_paths(&metadata, package_name, &output_vescpkg)
}

fn resolve_outer_target_dir(
    out_dir: &Path,
    target: &str,
    env_target_dir: Option<&Path>,
) -> Option<PathBuf> {
    if let Some(env_dir) = env_target_dir
        && !env_dir.as_os_str().is_empty()
        && out_dir.starts_with(env_dir)
    {
        return Some(env_dir.to_path_buf());
    }

    if out_dir.file_name() != Some(OsStr::new("out")) {
        return None;
    }
    // Cargo <=1.99 uses `<target>/<profile>/build/<pkg>-<hash>/out` (depth 2 above `out`),
    // while Cargo 1.100+ fine-grained build-dir layout uses
    // `<target>/<profile>/build/<pkg>/<hash>/out` (depth 3 above `out`).
    let mut cursor = out_dir.parent()?;
    let mut build_dir = None;
    for _ in 0..3 {
        if cursor.file_name() == Some(OsStr::new("build")) {
            build_dir = Some(cursor);
            break;
        }
        cursor = cursor.parent()?;
    }
    let build_dir = build_dir?;
    let profile_dir = build_dir.parent()?;
    let candidate = profile_dir.parent()?;

    if candidate.file_name() == Some(OsStr::new(target))
        && let Some(parent) = candidate.parent()
        && (parent.join(".cargo-lock").exists() || parent.join("CACHEDIR.TAG").exists())
    {
        return Some(parent.to_path_buf());
    }

    Some(candidate.to_path_buf())
}

fn collect_rerun_paths(
    metadata: &Metadata,
    package_name: &str,
    output_vescpkg: &Path,
) -> Result<Vec<PathBuf>, BuildError> {
    let package = metadata
        .workspace_packages()
        .into_iter()
        .find(|pkg| pkg.name.as_str() == package_name)
        .ok_or_else(|| BuildError(format!("Cargo metadata missing package `{package_name}`")))?;
    let mut watched = BTreeSet::new();
    for path in package_inputs(metadata, &package.id.repr) {
        if path.is_dir() {
            collect_tree(&path, &mut watched)?;
        } else if path.is_file() {
            watched.insert(path);
        }
    }
    watched.insert(output_vescpkg.to_owned());
    Ok(watched.into_iter().collect())
}

/// Inputs common to watch and the optional release hook. The watcher also
/// keeps missing paths so creating an asset directory triggers a rebuild.
pub(crate) fn package_inputs(metadata: &Metadata, root_id: &str) -> BTreeSet<PathBuf> {
    let reachable = reachable_package_ids(metadata, root_id);
    let mut inputs: BTreeSet<_> = [
        "Cargo.toml",
        "Cargo.lock",
        ".cargo/config.toml",
        ".cargo/config",
        "lispBM/c_libs/vesc_c_if.h",
    ]
    .into_iter()
    .map(|path| metadata.workspace_root.as_std_path().join(path))
    .collect();
    for package in &metadata.packages {
        if package.source.is_some() || !reachable.contains(&package.id.repr) {
            continue;
        }
        let manifest = package.manifest_path.as_std_path();
        inputs.insert(manifest.to_owned());
        if let Some(dir) = manifest.parent() {
            inputs.extend(
                ["build.rs", "vescpkg-link.ld", "src", "vendor", "package"]
                    .into_iter()
                    .map(|path| dir.join(path)),
            );
        }
        inputs.extend(
            package
                .targets
                .iter()
                .filter(|t| !t.is_test() && !t.is_example() && !t.is_bench())
                .map(|t| t.src_path.as_std_path().to_owned()),
        );
    }
    inputs
}

fn reachable_package_ids(metadata: &Metadata, root_id: &str) -> HashSet<String> {
    let nodes: HashMap<_, _> = metadata
        .resolve
        .iter()
        .flat_map(|resolve| &resolve.nodes)
        .map(|node| (node.id.repr.as_str(), node))
        .collect();
    let mut visited = HashSet::new();
    let mut pending = vec![root_id];
    while let Some(id) = pending.pop() {
        if !visited.insert(id.to_owned()) {
            continue;
        }
        if let Some(node) = nodes.get(id) {
            pending.extend(
                node.deps
                    .iter()
                    .filter(|dep| {
                        dep.dep_kinds.is_empty()
                            || dep
                                .dep_kinds
                                .iter()
                                .any(|edge| edge.kind != DependencyKind::Development)
                    })
                    .map(|dep| dep.pkg.repr.as_str()),
            );
        }
    }
    visited
}

fn collect_tree(dir: &Path, watched: &mut BTreeSet<PathBuf>) -> Result<(), BuildError> {
    watched.insert(dir.to_path_buf());
    let mut entries = fs::read_dir(dir)?.collect::<Result<Vec<_>, _>>()?;
    entries.sort_by_key(fs::DirEntry::file_name);
    for entry in entries {
        let path = entry.path();
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            collect_tree(&path, watched)?;
        } else if file_type.is_file() {
            watched.insert(path);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn resolves_build_compression_with_zopfli_default() {
        assert_eq!(
            resolve_build_compression(None).unwrap(),
            PackageCompression::Zopfli
        );
        assert_eq!(
            resolve_build_compression(Some("")).unwrap(),
            PackageCompression::Zopfli
        );
        assert_eq!(
            resolve_build_compression(Some("zopfli")).unwrap(),
            PackageCompression::Zopfli
        );
        assert_eq!(
            resolve_build_compression(Some("fast")).unwrap(),
            PackageCompression::Fast
        );
        assert!(resolve_build_compression(Some("bogus")).is_err());
    }

    #[test]
    fn gating_runs_only_for_outer_host_release_builds() {
        assert!(should_build_release_package(
            "release",
            "aarch64-apple-darwin",
            false
        ));
        assert!(should_build_release_package(
            "release",
            "x86_64-unknown-linux-gnu",
            false
        ));
        assert!(!should_build_release_package(
            "debug",
            "aarch64-apple-darwin",
            false
        ));
        assert!(!should_build_release_package("release", VESC_TARGET, false));
        assert!(!should_build_release_package(
            "release",
            "aarch64-apple-darwin",
            true
        ));
    }

    #[test]
    fn resolves_outer_target_dir_for_default_env_and_explicit_target_layouts() {
        let temp = tempfile::tempdir().expect("tempdir");
        let target_root = temp.path().join("custom-target");
        let default_out = target_root.join("release/build/keel-1234/out");
        fs::create_dir_all(&default_out).expect("create default out");
        assert_eq!(
            resolve_outer_target_dir(&default_out, "aarch64-apple-darwin", None),
            Some(target_root.clone())
        );
        assert_eq!(
            resolve_outer_target_dir(
                &default_out,
                "aarch64-apple-darwin",
                Some(target_root.as_path()),
            ),
            Some(target_root.clone())
        );

        let explicit_target_out =
            target_root.join("aarch64-apple-darwin/release/build/keel-1234/out");
        fs::create_dir_all(&explicit_target_out).expect("create explicit target out");
        fs::write(target_root.join(".cargo-lock"), b"").expect("write lock marker");
        assert_eq!(
            resolve_outer_target_dir(&explicit_target_out, "aarch64-apple-darwin", None),
            Some(target_root.clone())
        );

        let split_hash_out = target_root.join("release/build/keel/7396348c2a456934/out");
        fs::create_dir_all(&split_hash_out).expect("create split-hash out");
        assert_eq!(
            resolve_outer_target_dir(&split_hash_out, "aarch64-apple-darwin", None),
            Some(target_root.clone())
        );

        let explicit_split_out =
            target_root.join("aarch64-apple-darwin/release/build/keel/7396348c2a456934/out");
        fs::create_dir_all(&explicit_split_out).expect("create explicit split-hash out");
        assert_eq!(
            resolve_outer_target_dir(&explicit_split_out, "aarch64-apple-darwin", None),
            Some(target_root)
        );
    }

    #[test]
    fn rerun_paths_follow_local_normal_and_build_deps_and_skip_dev_and_registry() {
        let temp = tempfile::tempdir().expect("tempdir");
        let root = temp.path();
        fs::write(root.join("Cargo.toml"), "[workspace]\n").expect("workspace Cargo.toml");
        fs::write(root.join("Cargo.lock"), "# lock\n").expect("Cargo.lock");
        fs::create_dir_all(root.join(".cargo")).expect(".cargo dir");
        fs::write(root.join(".cargo/config.toml"), "").expect("cargo config");

        let pkg_dir = root.join("crates/keel");
        let dep_dir = root.join("crates/keel-core");
        let dev_dir = root.join("crates/dev-only");
        fs::create_dir_all(pkg_dir.join("src")).expect("pkg src");
        fs::create_dir_all(pkg_dir.join("package")).expect("pkg assets");
        fs::create_dir_all(dep_dir.join("src")).expect("dep src");
        fs::create_dir_all(dev_dir.join("src")).expect("dev src");

        fs::write(pkg_dir.join("Cargo.toml"), "").expect("pkg Cargo.toml");
        fs::write(pkg_dir.join("build.rs"), "").expect("pkg build.rs");
        fs::write(pkg_dir.join("src/lib.rs"), "").expect("pkg lib.rs");
        fs::write(pkg_dir.join("package/ui.qml"), "").expect("pkg ui.qml");
        fs::write(dep_dir.join("Cargo.toml"), "").expect("dep Cargo.toml");
        fs::write(dep_dir.join("src/lib.rs"), "").expect("dep lib.rs");
        fs::write(dev_dir.join("Cargo.toml"), "").expect("dev Cargo.toml");
        fs::write(dev_dir.join("src/lib.rs"), "").expect("dev lib.rs");

        let output_pkg = root.join("target/vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg");
        fs::create_dir_all(output_pkg.parent().expect("output parent")).expect("output dir");
        fs::write(&output_pkg, b"archive").expect("archive");

        let metadata = json!({
            "workspace_root": root,
            "packages": [
                {
                    "id": "keel-id",
                    "name": "keel",
                    "source": null,
                    "manifest_path": pkg_dir.join("Cargo.toml"),
                    "targets": []
                },
                {
                    "id": "core-id",
                    "name": "keel-core",
                    "source": null,
                    "manifest_path": dep_dir.join("Cargo.toml"),
                    "targets": []
                },
                {
                    "id": "dev-id",
                    "name": "dev-only",
                    "source": null,
                    "manifest_path": dev_dir.join("Cargo.toml"),
                    "targets": []
                },
                {
                    "id": "reg-id",
                    "name": "registry-crate",
                    "source": "registry+https://github.com/rust-lang/crates.io-index",
                    "manifest_path": root.join("registry/Cargo.toml"),
                    "targets": []
                }
            ],
            "resolve": {
                "nodes": [
                    {
                        "id": "keel-id",
                        "deps": [
                            { "pkg": "core-id", "dep_kinds": [{ "kind": null }] },
                            { "pkg": "dev-id", "dep_kinds": [{ "kind": "dev" }] },
                            { "pkg": "reg-id", "dep_kinds": [{ "kind": null }] }
                        ]
                    },
                    { "id": "core-id", "deps": [] },
                    { "id": "dev-id", "deps": [] },
                    { "id": "reg-id", "deps": [] }
                ]
            }
        });

        let watched = collect_rerun_paths(
            &crate::build::fixture_metadata(metadata),
            "keel",
            &output_pkg,
        )
        .expect("rerun paths");
        assert!(watched.contains(&root.join("Cargo.toml")));
        assert!(watched.contains(&root.join("Cargo.lock")));
        assert!(watched.contains(&root.join(".cargo/config.toml")));
        assert!(watched.contains(&pkg_dir.join("src/lib.rs")));
        assert!(watched.contains(&pkg_dir.join("package/ui.qml")));
        assert!(watched.contains(&dep_dir.join("src/lib.rs")));
        assert!(watched.contains(&output_pkg));
        assert!(!watched.contains(&dev_dir.join("src/lib.rs")));
        assert!(!watched.contains(&root.join("registry/Cargo.toml")));
    }

    #[test]
    fn dependency_reachability_uses_refreshed_graph_and_ignores_dev_only_edges() {
        let initial = json!({
            "resolve": { "nodes": [
                { "id": "root", "deps": [
                    { "pkg": "runtime", "dep_kinds": [{ "kind": null }] },
                    { "pkg": "tests", "dep_kinds": [{ "kind": "dev" }] }
                ] },
                { "id": "runtime", "deps": [] },
                { "id": "tests", "deps": [] }
            ] }
        });
        assert_eq!(
            reachable_package_ids(&crate::build::fixture_metadata(initial), "root"),
            HashSet::from(["root".to_owned(), "runtime".to_owned()])
        );

        let refreshed = json!({
            "resolve": { "nodes": [
                { "id": "root", "deps": [
                    { "pkg": "runtime", "dep_kinds": [{ "kind": null }] },
                    { "pkg": "tests", "dep_kinds": [{ "kind": "dev" }] },
                    { "pkg": "external", "dep_kinds": [{ "kind": "build" }] }
                ] },
                { "id": "runtime", "deps": [] },
                { "id": "tests", "deps": [] },
                { "id": "external", "deps": [] }
            ] }
        });
        assert_eq!(
            reachable_package_ids(&crate::build::fixture_metadata(refreshed), "root"),
            HashSet::from([
                "root".to_owned(),
                "runtime".to_owned(),
                "external".to_owned()
            ])
        );
    }
}
