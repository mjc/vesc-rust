use std::collections::BTreeSet;
use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Output};

use cargo_metadata::{CrateType, Message, Metadata, MetadataCommand};
use serde_json::Value;

use crate::elf_audit::inspect_elf_stack_audit;
use crate::package::Package;
use crate::package_format::{
    PackageCompression, VescPackageBuildOptions, VescPackageInput, build_vesc_package_with_options,
    descriptor_bool_property, descriptor_string_property,
};

#[cfg(test)]
mod artifact_identity_tests;
mod stack_audit;
#[cfg(test)]
mod stack_audit_tests;
#[cfg(test)]
mod tests;

const DEFAULT_LOADER: &str = concat!(
    "(import \"src/package_lib.bin\" 'package-lib)\n",
    "(print \"vesc-rust-load-v7\")\n",
    "(print (load-native-lib package-lib))\n",
);
pub(crate) const VESC_TARGET: &str = "thumbv7em-none-eabihf";
pub(crate) const VESCPKG_IN_BUILD_SCRIPT_ENV: &str = "VESCPKG_IN_BUILD_SCRIPT";

/// Explicit Cargo artifact target selection within a resolved package.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) enum TargetSelection {
    #[default]
    Auto,
    #[cfg(any(feature = "cli", test))]
    Bin(String),
    #[cfg(any(feature = "cli", test))]
    Lib,
}

// Declarations are hints from manifests, never permission to run a command.
const KNOWN_CAPABILITIES: &[&str] = &[
    "build", "test", "audit", "size", "inspect", "sim", "emulate", "debug",
];

/// Shared project resolution input used by CLI commands, editor tasks, and CI.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct ResolveOptions {
    pub(crate) package: Option<String>,
    pub(crate) manifest_path: Option<PathBuf>,
    pub(crate) target_selection: TargetSelection,
    pub(crate) features: Option<String>,
}

#[cfg(feature = "cli")]
impl PackageMetadata {
    pub(crate) fn capability_hint(&self, command: &str) -> String {
        let reason = if self.declared_capabilities.contains(command) {
            "is declared but has no runtime adapter"
        } else {
            "is unavailable for this target"
        };
        format!(
            "`{command}` {reason}. No command was run.\nSelected target: {} ({}) in package `{}`\nSupported package alternatives: {}",
            self.target_name,
            self.payload_kind.as_str(),
            self.name,
            self.capabilities.join(", ")
        )
    }

    pub(crate) fn to_json(&self) -> Value {
        serde_json::json!({
            "package": self.name, "package_id": self.id,
            "version": self.version, "display_name": self.display_name,
            "manifest_path": self.manifest_path,
            "target": {
                "name": self.target_name, "kind": self.payload_kind.as_str(),
                "src_path": self.target_src_path,
            },
            "capabilities": self.capabilities,
            "declared_capabilities": self.declared_capabilities,
        })
    }

    pub(crate) fn format_text(&self) -> String {
        format!(
            "package: {}\ntarget: {} ({})\nsrc_path: {}\nmanifest_path: {}\ncapabilities: {}\n",
            self.name,
            self.target_name,
            self.payload_kind.as_str(),
            self.target_src_path.display(),
            self.manifest_path.display(),
            self.capabilities.join(", ")
        )
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct BuildOptions {
    pub(crate) package: Option<String>,
    pub(crate) manifest_path: Option<PathBuf>,
    pub(crate) target: String,
    pub(crate) profile: String,
    pub(crate) features: Option<String>,
    pub(crate) compression: PackageCompression,
    pub(crate) target_selection: TargetSelection,
}

#[derive(Debug)]
pub(crate) struct BuildError(pub(crate) String);

impl std::fmt::Display for BuildError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl std::error::Error for BuildError {}

impl From<std::io::Error> for BuildError {
    fn from(error: std::io::Error) -> Self {
        Self(error.to_string())
    }
}

#[derive(Debug)]
pub(crate) struct PackageMetadata {
    id: String,
    name: String,
    #[cfg(any(feature = "cli", test))]
    manifest_path: PathBuf,
    multiple_payloads: bool,
    target_name: String,
    #[cfg(any(feature = "cli", test))]
    target_src_path: PathBuf,
    version: String,
    display_name: String,
    payload_kind: PayloadKind,
    qml_fullscreen: bool,
    audit_builtins: bool,
    deny_panic: bool,
    deny_double_soft_float: bool,
    deny_alloc: bool,
    allow_alloc_feature: Option<String>,
    #[cfg(any(feature = "cli", test))]
    resolved_features: BTreeSet<String>,
    #[cfg(any(feature = "cli", test))]
    capabilities: Vec<&'static str>,
    #[cfg(any(feature = "cli", test))]
    declared_capabilities: BTreeSet<String>,
}

impl PackageMetadata {
    fn audit_options(
        &self,
        audit_builtins_override: Option<bool>,
        deny_panic_override: bool,
    ) -> crate::elf_audit::AuditOptions {
        crate::elf_audit::AuditOptions {
            audit_builtins: audit_builtins_override.unwrap_or(self.audit_builtins),
            strict_writable_and_got: self.audit_builtins,
            deny_panic: deny_panic_override || self.deny_panic,
            deny_double_soft_float: self.deny_double_soft_float,
            deny_alloc: self.deny_alloc
                && !self
                    .allow_alloc_feature
                    .as_ref()
                    .is_some_and(|feature| self.resolved_features.contains(feature)),
        }
    }
}

#[derive(Debug)]
struct VescPackageMetadata {
    name: Option<String>,
    version: Option<String>,
    audit_builtins: bool,
    deny_panic: bool,
    deny_double_soft_float: bool,
    deny_alloc: bool,
    allow_alloc_feature: Option<String>,
    qml_fullscreen: bool,
    #[cfg(any(feature = "cli", test))]
    capabilities: BTreeSet<String>,
}

impl Default for VescPackageMetadata {
    fn default() -> Self {
        Self {
            name: None,
            version: None,
            audit_builtins: true,
            deny_panic: false,
            deny_double_soft_float: true,
            deny_alloc: false,
            allow_alloc_feature: None,
            qml_fullscreen: false,
            #[cfg(any(feature = "cli", test))]
            capabilities: BTreeSet::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PayloadKind {
    Binary,
    Staticlib,
    Cdylib,
}

impl PayloadKind {
    pub(crate) const fn as_str(self) -> &'static str {
        match self {
            Self::Binary => "bin",
            Self::Staticlib => "staticlib",
            Self::Cdylib => "cdylib",
        }
    }

    const fn supports_package_build(self) -> bool {
        match self {
            Self::Binary | Self::Staticlib => true,
            Self::Cdylib => false,
        }
    }
}

fn require_buildable_payload(package: &PackageMetadata) -> Result<(), BuildError> {
    if package.payload_kind.supports_package_build() {
        return Ok(());
    }
    Err(unsupported_cdylib_error(package))
}

fn unsupported_cdylib_error(package: &PackageMetadata) -> BuildError {
    BuildError(format!(
        "target `{}` in package `{}` is a `{}`, which is not supported for `.vescpkg` packaging (expected a `bin` or `staticlib` target)",
        package.target_name,
        package.name,
        package.payload_kind.as_str()
    ))
}

#[derive(Debug)]
struct CargoArtifacts {
    elf: PathBuf,
    out_dir: Option<PathBuf>,
    resolved_features: BTreeSet<String>,
}

const BUILD_STAMP_FILENAME: &str = ".vescpkg-build-stamp.json";

#[derive(Debug, Clone, Default)]
pub(crate) struct BuildTargetDirs {
    pub(crate) nested_cargo_target_dir: Option<PathBuf>,
    pub(crate) artifact_target_dir: Option<PathBuf>,
}

#[cfg(feature = "cli")]
pub(crate) fn build_package(root: &Path, options: &BuildOptions) -> Result<PathBuf, BuildError> {
    build_package_artifacts(root, options)?
        .vescpkg_path
        .ok_or_else(|| BuildError("package build did not produce a .vescpkg artifact".to_owned()))
}

#[cfg(feature = "cli")]
fn build_package_artifacts(
    root: &Path,
    options: &BuildOptions,
) -> Result<PackageArtifactPaths, BuildError> {
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    build_package_artifacts_with_metadata_and_dirs(
        root,
        options,
        &metadata,
        &BuildTargetDirs::default(),
    )
}

pub(crate) fn build_package_artifacts_with_metadata_and_dirs(
    root: &Path,
    options: &BuildOptions,
    metadata: &Metadata,
    dirs: &BuildTargetDirs,
) -> Result<PackageArtifactPaths, BuildError> {
    validate_target(&options.target)?;
    let mut package = resolve_selection(root, metadata, options)?;
    require_buildable_payload(&package)?;
    let artifacts = cargo_build(
        root,
        options,
        &package,
        dirs.nested_cargo_target_dir.as_deref(),
    )?;
    package.resolved_features = artifacts.resolved_features;
    crate::elf_audit::audit_elf_path(&artifacts.elf, package.audit_options(None, false))?;
    let artifact_name = package_artifact_name(&package);
    let target_root = match &dirs.artifact_target_dir {
        Some(path) => path.clone(),
        None => metadata.target_directory.clone().into_std_path_buf(),
    };
    let artifact_root = target_root.join("vescpkg");
    let output_dir = artifact_root.join(&artifact_name);
    if output_dir.parent() != Some(artifact_root.as_path()) {
        return Err(BuildError(
            "package artifact escaped its output root".to_owned(),
        ));
    }

    fs::create_dir_all(&artifact_root)?;
    let staging = tempfile::Builder::new()
        .prefix(".vescpkg-stage-")
        .tempdir_in(&artifact_root)?;
    fs::create_dir_all(staging.path().join("src"))?;
    let staged_flat_bin = staging.path().join("src/package_lib.bin");
    write_flattened_elf(&artifacts.elf, &staged_flat_bin)?;
    let generated = artifacts.out_dir.as_ref().map(|path| path.join("vescpkg"));
    if let Some(generated) = generated.as_ref() {
        stage_generated_assets(generated, staging.path())?;
    }
    let bytes = build_package_bytes(
        &package,
        &artifact_name,
        staging.path(),
        options.compression,
    )?;
    Package::from_bytes(&bytes)
        .map_err(|error| BuildError(format!("generated package failed validation: {error}")))?;
    let archive_name = archive_filename(&artifact_name);
    let staged_archive = staging.path().join(&archive_name);
    fs::write(&staged_archive, bytes)?;
    let flat_bin_path = output_dir.join("src/package_lib.bin");
    let output = output_dir.join(archive_name);
    write_build_stamp(
        staging.path(),
        &artifact_name,
        &package.name,
        &package.target_name,
        options,
        &artifacts.elf,
    )?;

    sync_staged_directory(staging, &output_dir, &artifact_root)?;

    Ok(PackageArtifactPaths {
        package_name: package.name,
        display_name: package.display_name,
        elf_path: artifacts.elf,
        flat_bin_path: Some(flat_bin_path),
        vescpkg_path: Some(output),
    })
}

fn sync_staged_directory(
    staging: tempfile::TempDir,
    output_dir: &Path,
    artifact_root: &Path,
) -> Result<(), BuildError> {
    if output_dir.is_dir() && directories_match_bytes(staging.path(), output_dir)? {
        return Ok(());
    }
    let staged_path = staging.keep();
    if output_dir.exists() {
        let backup = tempfile::Builder::new()
            .prefix(".vescpkg-old-")
            .tempdir_in(artifact_root)?;
        let backup_dir = backup.path().join("old");
        if let Err(error) = fs::rename(output_dir, &backup_dir) {
            let _ = fs::remove_dir_all(&staged_path);
            return Err(BuildError::from(error));
        }
        if let Err(error) = fs::rename(&staged_path, output_dir) {
            let _ = fs::rename(&backup_dir, output_dir);
            let _ = fs::remove_dir_all(&staged_path);
            return Err(BuildError::from(error));
        }
    } else if let Err(error) = fs::rename(&staged_path, output_dir) {
        let _ = fs::remove_dir_all(&staged_path);
        return Err(BuildError::from(error));
    }
    Ok(())
}

fn directories_match_bytes(left: &Path, right: &Path) -> Result<bool, std::io::Error> {
    let left_entries = collect_relative_entries(left, left)?;
    let right_entries = collect_relative_entries(right, right)?;
    if left_entries != right_entries {
        return Ok(false);
    }
    for (relative, is_dir) in left_entries {
        if !is_dir && fs::read(left.join(&relative))? != fs::read(right.join(&relative))? {
            return Ok(false);
        }
    }
    Ok(true)
}

fn collect_relative_entries(
    root: &Path,
    dir: &Path,
) -> Result<Vec<(PathBuf, bool)>, std::io::Error> {
    let mut entries = Vec::new();
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        let relative = path
            .strip_prefix(root)
            .map_err(std::io::Error::other)?
            .to_path_buf();
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            entries.push((relative, true));
            entries.extend(collect_relative_entries(root, &path)?);
        } else if file_type.is_file() {
            entries.push((relative, false));
        } else {
            return Err(std::io::Error::other(format!(
                "staged entry `{}` is not a regular file or directory",
                path.display()
            )));
        }
    }
    entries.sort();
    Ok(entries)
}

fn archive_filename(artifact_name: &str) -> String {
    format!("{artifact_name}.vescpkg")
}

fn build_package_bytes(
    package: &PackageMetadata,
    artifact_name: &str,
    output_dir: &Path,
    compression: PackageCompression,
) -> Result<Vec<u8>, BuildError> {
    // The fresh staging directory contains only inputs so far. Both files are
    // written after packing, and must never replace assets used by the descriptor.
    let archive = archive_filename(artifact_name);
    for output in [archive.as_str(), BUILD_STAMP_FILENAME] {
        if output_dir.join(output).try_exists()? {
            return Err(BuildError(format!(
                "staged asset `{output}` conflicts with a generated package output"
            )));
        }
    }
    let read = |name: &str| {
        let path = output_dir.join(name);
        path.is_file()
            .then_some(path)
            .map(fs::read_to_string)
            .transpose()
    };
    let description_md = read("README.md")?
        .unwrap_or_else(|| format!("{} {}\n", package.display_name, package.version));
    let loader = read("code.lisp")?.unwrap_or_else(|| DEFAULT_LOADER.to_owned());
    let qml = read("ui.qml")?.unwrap_or_default();
    let qml_path = if qml.is_empty() { "" } else { "ui.qml" };
    let descriptor = match read("pkgdesc.qml")? {
        Some(descriptor) => {
            validate_descriptor_artifacts(&descriptor, &archive, qml_path, output_dir)?;
            descriptor
        }
        None => format!(
            "import QtQuick 2.15\n\nItem {{\n    property string pkgName: \"{}\"\n    property string pkgDescriptionMd: \"README.md\"\n    property string pkgLisp: \"code.lisp\"\n    property string pkgQml: \"{}\"\n    property bool pkgQmlIsFullscreen: {}\n    property string pkgOutput: \"{}\"\n}}\n",
            qml_escape_string(&package.display_name),
            qml_escape_string(qml_path),
            package.qml_fullscreen,
            qml_escape_string(&archive),
        ),
    };
    validate_descriptor_fullscreen(&descriptor, package.qml_fullscreen)?;
    build_vesc_package_with_options(
        &VescPackageInput {
            name: &package.display_name,
            description_md: &description_md,
            lisp_source: &loader,
            lisp_editor_path: output_dir,
            qml_file: &qml,
            pkg_desc_qml: &descriptor,
            qml_is_fullscreen: package.qml_fullscreen,
        },
        VescPackageBuildOptions {
            reduce_lisp: true,
            compression,
        },
    )
    .map_err(BuildError::from)
}

fn qml_escape_string(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            ch if ch.is_control() => {
                use std::fmt::Write as _;
                let code = u32::from(ch);
                let _ = write!(out, "\\u{code:04x}");
            }
            ch => out.push(ch),
        }
    }
    out
}

fn validate_descriptor_artifacts(
    descriptor: &str,
    output_name: &str,
    qml_path: &str,
    output_dir: &Path,
) -> Result<(), BuildError> {
    for (property, expected) in [
        ("pkgDescriptionMd", "README.md"),
        ("pkgLisp", "code.lisp"),
        ("pkgQml", qml_path),
        ("pkgOutput", output_name),
    ] {
        let actual = descriptor_string_property(descriptor, property)
            .map_err(|error| BuildError(error.to_string()))?;
        if actual != expected {
            return Err(BuildError(format!(
                "{property} must be `{expected}` for the staged artifact, found `{actual}`"
            )));
        }
    }
    for (property, path) in [
        ("pkgDescriptionMd", "README.md"),
        ("pkgLisp", "code.lisp"),
        ("pkgQml", qml_path),
    ] {
        if !path.is_empty() && !output_dir.join(path).is_file() {
            return Err(BuildError(format!(
                "{property} names absent staged file `{path}`"
            )));
        }
    }
    Ok(())
}

fn validate_descriptor_fullscreen(descriptor: &str, expected: bool) -> Result<(), BuildError> {
    match descriptor_bool_property(descriptor, "pkgQmlIsFullscreen")
        .map_err(|error| BuildError(error.to_string()))?
    {
        None => Ok(()),
        Some(actual) if actual == expected => Ok(()),
        Some(actual) => Err(BuildError(format!(
            "pkgdesc.qml declares pkgQmlIsFullscreen={actual}, but Cargo metadata declares qml-fullscreen={expected}"
        ))),
    }
}

fn validate_target(target: &str) -> Result<(), BuildError> {
    (target == VESC_TARGET)
        .then_some(())
        .ok_or_else(|| BuildError(format!("unsupported VESC package target `{target}`")))
}

fn stage_generated_assets(generated: &Path, output: &Path) -> Result<(), BuildError> {
    if !generated.exists() {
        return Ok(());
    }
    stage_generated_asset_tree(generated, output, generated)
}

fn stage_generated_asset_tree(
    source_root: &Path,
    output: &Path,
    source_dir: &Path,
) -> Result<(), BuildError> {
    for entry in fs::read_dir(source_dir)? {
        let entry = entry?;
        let source = entry.path();
        let relative = source
            .strip_prefix(source_root)
            .map_err(|error| BuildError(error.to_string()))?;
        if relative == Path::new("src/package_lib.bin") {
            return Err(BuildError(
                "generated asset `src/package_lib.bin` conflicts with the native payload"
                    .to_owned(),
            ));
        }
        let destination = output.join(relative);
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            fs::create_dir_all(&destination)?;
            stage_generated_asset_tree(source_root, output, &source)?;
        } else if file_type.is_file() {
            if let Some(parent) = destination.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::copy(source, destination)?;
        } else {
            return Err(BuildError(format!(
                "generated package asset `{}` must be a regular file or directory",
                source.display()
            )));
        }
    }
    Ok(())
}

fn validate_path_component(label: &str, value: &str) -> Result<(), BuildError> {
    let mut components = Path::new(value).components();
    match components.next() {
        Some(Component::Normal(_))
            if components.next().is_none() && !value.contains(['/', '\\']) =>
        {
            Ok(())
        }
        _ => Err(BuildError(format!(
            "{label} `{value}` must be one normal filesystem path component"
        ))),
    }
}

fn command_output(command: &mut Command) -> Result<Output, BuildError> {
    let output = command.output()?;
    if output.status.success() {
        if !output.stderr.is_empty() {
            let _ = std::io::stderr().write_all(&output.stderr);
        }
        Ok(output)
    } else {
        Err(BuildError(command_failure_message(
            &output.stdout,
            &output.stderr,
        )))
    }
}

fn command_failure_message(stdout: &[u8], stderr: &[u8]) -> String {
    let rendered = cargo_rendered_diagnostics(stdout);
    if rendered.is_empty() {
        String::from_utf8_lossy(stderr).into_owned()
    } else {
        rendered
    }
}

fn cargo_rendered_diagnostics(stdout: &[u8]) -> String {
    stdout
        .split(|byte| *byte == b'\n')
        .filter_map(|line| serde_json::from_slice::<Value>(line).ok())
        .filter(|message| message["reason"] == "compiler-message")
        .filter_map(|message| message["message"]["rendered"].as_str().map(str::to_owned))
        .collect()
}

pub(crate) fn cargo_program() -> OsString {
    std::env::var_os("CARGO").unwrap_or_else(|| OsString::from("cargo"))
}

#[cfg(feature = "cli")]
fn cargo_metadata(root: &Path, options: &BuildOptions) -> Result<Metadata, BuildError> {
    run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        true,
        options.features.as_deref(),
    )
}

/// Resolves package, target entry point, and capabilities from Cargo metadata.
#[cfg(feature = "cli")]
pub(crate) fn resolve_project(
    root: &Path,
    options: &ResolveOptions,
) -> Result<PackageMetadata, BuildError> {
    let metadata = run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        true,
        options.features.as_deref(),
    )?;
    select_payload(
        root,
        &metadata,
        options.package.as_deref(),
        options.manifest_path.as_deref(),
        &options.target_selection,
    )
}

/// Finds local Cargo package roots that can affect one selected package build.
#[cfg(any(feature = "cli", test))]
pub(crate) fn package_watch_roots(
    root: &Path,
    options: &BuildOptions,
) -> Result<Vec<PathBuf>, BuildError> {
    let metadata = run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        false,
        options.features.as_deref(),
    )?;
    let package = resolve_selection(root, &metadata, options)?;
    Ok(crate::build_script::package_inputs(&metadata, &package.id)
        .into_iter()
        .collect())
}

fn run_cargo_metadata(
    root: &Path,
    manifest_path: Option<&Path>,
    no_deps: bool,
    features: Option<&str>,
) -> Result<Metadata, BuildError> {
    let mut command = MetadataCommand::new();
    command.current_dir(root).cargo_path(cargo_program());
    if no_deps {
        command.no_deps();
    }
    if let Some(path) = manifest_path {
        command.manifest_path(path);
    }
    if let Some(features) = features {
        command.other_options(vec!["--features".into(), features.into()]);
    }
    command
        .exec()
        .map_err(|error| BuildError(error.to_string()))
}

fn resolve_selection(
    root: &Path,
    metadata: &Metadata,
    options: &BuildOptions,
) -> Result<PackageMetadata, BuildError> {
    select_payload(
        root,
        metadata,
        options.package.as_deref(),
        options.manifest_path.as_deref(),
        &options.target_selection,
    )
}

fn select_payload(
    root: &Path,
    metadata: &Metadata,
    requested: Option<&str>,
    manifest: Option<&Path>,
    selection: &TargetSelection,
) -> Result<PackageMetadata, BuildError> {
    // Cargo includes every workspace member even from a member directory.
    let members = metadata.workspace_packages();
    if let Some(name) = requested {
        let matches: Vec<_> = members
            .into_iter()
            .filter(|p| p.name.as_str() == name)
            .collect();
        return match matches.as_slice() {
            [only] => package_payload(only, selection, metadata),
            [] => Err(BuildError(format!("Cargo package `{name}` was not found"))),
            many => {
                if let Some(path) = manifest {
                    let path = root.join(path).canonicalize()?;
                    if let Some(package) = many
                        .iter()
                        .find(|p| p.manifest_path.canonicalize().ok().as_ref() == Some(&path))
                    {
                        return package_payload(package, selection, metadata);
                    }
                }
                let paths = many
                    .iter()
                    .map(|p| p.manifest_path.as_str())
                    .collect::<Vec<_>>()
                    .join(", ");
                Err(BuildError(format!(
                    "multiple Cargo packages named `{name}`: {paths}. Pass --manifest-path <PATH> to disambiguate."
                )))
            }
        };
    }
    let current = match manifest {
        Some(path) => root.join(path),
        None => root
            .ancestors()
            .map(|dir| dir.join("Cargo.toml"))
            .find(|path| path.is_file())
            .ok_or_else(|| BuildError("no Cargo.toml found".to_owned()))?,
    }
    .canonicalize()?;
    for &package in &members {
        if package.manifest_path.canonicalize()? == current {
            if !package.metadata["vescpkg"].is_null() {
                return package_payload(package, selection, metadata);
            }
            return Err(BuildError(format!(
                "Cargo package `{}` has no [package.metadata.vescpkg]. Select a package with -p <NAME>.",
                package.name
            )));
        }
    }
    let candidates = eligible_vescpkg_packages(&members);
    match candidates.as_slice() {
        [] => Err(BuildError(
            "no packages declare [package.metadata.vescpkg]. Select a package with -p <NAME>."
                .into(),
        )),
        [only] => package_payload(only, selection, metadata),
        [first, ..] => Err(BuildError(format!(
            "multiple VESC packages: {}. Select one with -p <NAME>, for example -p {}.",
            candidates
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>()
                .join(", "),
            first.name
        ))),
    }
}

/// Workspace packages eligible for implicit VESC package selection.
pub(crate) fn eligible_vescpkg_packages<'a>(
    members: &[&'a cargo_metadata::Package],
) -> Vec<&'a cargo_metadata::Package> {
    let mut packages = members
        .iter()
        .copied()
        .filter(|package| !package.metadata["vescpkg"].is_null())
        .collect::<Vec<_>>();
    packages.sort_unstable_by_key(|package| &package.name);
    packages
}

fn package_payload(
    package: &cargo_metadata::Package,
    selection: &TargetSelection,
    metadata: &Metadata,
) -> Result<PackageMetadata, BuildError> {
    let name = package.name.as_str();
    let vescpkg = parse_vescpkg_metadata(&package.metadata)?;
    let mut targets = package
        .targets
        .iter()
        .filter_map(|target| {
            let kind = if target.is_bin() {
                PayloadKind::Binary
            } else if target.is_example() || target.is_test() || target.is_bench() {
                return None;
            } else if target.crate_types.contains(&CrateType::StaticLib) {
                PayloadKind::Staticlib
            } else if target.crate_types.contains(&CrateType::CDyLib) {
                PayloadKind::Cdylib
            } else {
                return None;
            };
            Some((target, kind))
        })
        .collect::<Vec<_>>();
    let buildable_count = targets
        .iter()
        .filter(|(_, kind)| kind.supports_package_build())
        .count();
    // Keep cdylibs discoverable on their own and via --lib, but never let
    // them compete with a payload the release build script can package.
    if *selection == TargetSelection::Auto && buildable_count > 0 {
        targets.retain(|(_, kind)| kind.supports_package_build());
    }
    targets.sort_unstable_by_key(|(target, kind)| (&target.name, kind.as_str()));
    let candidates = || {
        targets
            .iter()
            .map(|(t, k)| format!("{} ({}, {})", t.name, k.as_str(), t.src_path))
            .collect::<Vec<_>>()
            .join(", ")
    };
    #[cfg(any(feature = "cli", test))]
    let missing = |description: &str| {
        BuildError(format!(
            "{description} was not found in package `{name}` (available targets: {})",
            candidates()
        ))
    };
    let (target, payload_kind) = match selection {
        TargetSelection::Auto => match targets.as_slice() {
            [only] => *only,
            [] => {
                return Err(BuildError(format!(
                    "package `{name}` has no binary, staticlib, or cdylib target"
                )));
            }
            [(first, _), ..] => {
                let hint = if targets.iter().all(|(_, kind)| *kind == PayloadKind::Binary) {
                    format!(
                        "Select one with --bin <NAME>, for example --bin {}.",
                        first.name
                    )
                } else {
                    "Select one with --bin <NAME> or --lib.".into()
                };
                return Err(BuildError(format!(
                    "package `{name}` has multiple targets: {}. {hint}",
                    candidates()
                )));
            }
        },
        #[cfg(any(feature = "cli", test))]
        TargetSelection::Bin(bin) => targets
            .iter()
            .copied()
            .find(|(target, kind)| *kind == PayloadKind::Binary && &target.name == bin)
            .ok_or_else(|| missing(&format!("binary target `{bin}`")))?,
        #[cfg(any(feature = "cli", test))]
        TargetSelection::Lib => targets
            .iter()
            .copied()
            .find(|(_, kind)| *kind != PayloadKind::Binary)
            .ok_or_else(|| missing("library target (staticlib or cdylib)"))?,
    };
    let display_name = vescpkg.name.unwrap_or_else(|| name.to_owned());
    let version = vescpkg
        .version
        .unwrap_or_else(|| package.version.to_string());
    validate_path_component("package version", &version)?;
    #[cfg(any(feature = "cli", test))]
    let capabilities = {
        let mut available = Vec::new();
        let buildable =
            !package.metadata["vescpkg"].is_null() && payload_kind.supports_package_build();
        if buildable {
            available.push("build");
        }
        if package
            .targets
            .iter()
            .any(|t| t.test && !t.is_custom_build())
        {
            available.push("test");
        }
        if buildable {
            available.extend(["audit", "size", "inspect"]);
        }
        available
    };
    Ok(PackageMetadata {
        id: package.id.to_string(),
        name: name.to_owned(),
        #[cfg(any(feature = "cli", test))]
        manifest_path: package.manifest_path.clone().into_std_path_buf(),
        target_name: target.name.clone(),
        multiple_payloads: buildable_count > 1,
        #[cfg(any(feature = "cli", test))]
        target_src_path: target.src_path.clone().into_std_path_buf(),
        version,
        display_name,
        payload_kind,
        qml_fullscreen: vescpkg.qml_fullscreen,
        audit_builtins: vescpkg.audit_builtins,
        deny_panic: vescpkg.deny_panic,
        deny_double_soft_float: vescpkg.deny_double_soft_float,
        deny_alloc: vescpkg.deny_alloc,
        allow_alloc_feature: vescpkg.allow_alloc_feature,
        #[cfg(any(feature = "cli", test))]
        resolved_features: metadata
            .resolve
            .as_ref()
            .and_then(|resolve| resolve.nodes.iter().find(|node| node.id == package.id))
            .map(|node| node.features.iter().map(ToString::to_string).collect())
            .unwrap_or_default(),
        #[cfg(any(feature = "cli", test))]
        capabilities,
        #[cfg(any(feature = "cli", test))]
        declared_capabilities: vescpkg.capabilities,
    })
}

fn parse_vescpkg_metadata(metadata: &Value) -> Result<VescPackageMetadata, BuildError> {
    if metadata.is_null() {
        return Ok(VescPackageMetadata::default());
    }
    let Some(metadata) = metadata.as_object() else {
        return Err(BuildError(
            "Cargo package metadata must be an object".to_owned(),
        ));
    };
    let Some(vescpkg) = metadata.get("vescpkg") else {
        return Ok(VescPackageMetadata::default());
    };
    let Some(vescpkg) = vescpkg.as_object() else {
        return Err(BuildError(
            "package.metadata.vescpkg must be a table".to_owned(),
        ));
    };

    for key in vescpkg.keys() {
        if key != "name"
            && key != "version"
            && key != "audit-builtins"
            && key != "deny-panic"
            && key != "deny-double-soft-float"
            && key != "deny-alloc"
            && key != "allow-alloc-feature"
            && key != "qml"
            && key != "qml-fullscreen"
            && key != "readme"
            && key != "description"
            && key != "capabilities"
        {
            return Err(BuildError(format!(
                "unknown package.metadata.vescpkg key `{key}`"
            )));
        }
    }

    let _capabilities = match vescpkg.get("capabilities") {
        None => BTreeSet::new(),
        Some(value) => {
            let Some(items) = value.as_array() else {
                return Err(BuildError(
                    "package.metadata.vescpkg.capabilities must be an array of strings".to_owned(),
                ));
            };
            let mut parsed = BTreeSet::new();
            for item in items {
                let Some(raw) = item.as_str() else {
                    return Err(BuildError(
                        "package.metadata.vescpkg.capabilities must be an array of strings"
                            .to_owned(),
                    ));
                };
                if !KNOWN_CAPABILITIES.contains(&raw) {
                    return Err(BuildError(format!(
                        "unknown package.metadata.vescpkg.capabilities entry `{raw}` (expected one of: {}). Use explicit device commands for device writes.",
                        KNOWN_CAPABILITIES.join(", ")
                    )));
                }
                parsed.insert(raw.to_owned());
            }
            parsed
        }
    };

    let optional_string = |key: &str| -> Result<Option<String>, BuildError> {
        vescpkg
            .get(key)
            .map(|value| {
                value.as_str().map(str::to_owned).ok_or_else(|| {
                    BuildError(format!("package.metadata.vescpkg.{key} must be a string"))
                })
            })
            .transpose()
    };
    let optional_bool = |key: &str, default: bool| -> Result<bool, BuildError> {
        vescpkg
            .get(key)
            .map(|value| {
                value.as_bool().ok_or_else(|| {
                    BuildError(format!("package.metadata.vescpkg.{key} must be a boolean"))
                })
            })
            .transpose()
            .map(|value| value.unwrap_or(default))
    };

    for asset in ["qml", "description", "readme"] {
        optional_string(asset)?;
    }
    Ok(VescPackageMetadata {
        name: optional_string("name")?,
        version: optional_string("version")?,
        audit_builtins: optional_bool("audit-builtins", true)?,
        deny_panic: optional_bool("deny-panic", false)?,
        deny_double_soft_float: optional_bool("deny-double-soft-float", true)?,
        deny_alloc: optional_bool("deny-alloc", false)?,
        allow_alloc_feature: optional_string("allow-alloc-feature")?,
        qml_fullscreen: optional_bool("qml-fullscreen", false)?,
        #[cfg(any(feature = "cli", test))]
        capabilities: _capabilities,
    })
}

#[cfg(feature = "cli")]
pub(crate) fn audit_built_package_elf(
    root: &Path,
    options: &BuildOptions,
    audit_builtins: Option<bool>,
    deny_panic: bool,
) -> Result<PathBuf, BuildError> {
    validate_target(&options.target)?;
    let metadata = run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        false,
        options.features.as_deref(),
    )?;
    let package = resolve_selection(root, &metadata, options)?;
    let package = with_resolved_features(package, &metadata);
    let elf_path =
        existing_artifacts(metadata.target_directory.as_std_path(), &package, options)?.elf_path;
    crate::elf_audit::audit_elf_path(&elf_path, package.audit_options(audit_builtins, deny_panic))?;
    Ok(elf_path)
}

#[cfg(feature = "cli")]
fn with_resolved_features(mut package: PackageMetadata, metadata: &Metadata) -> PackageMetadata {
    package.resolved_features = metadata
        .resolve
        .as_ref()
        .and_then(|resolve| resolve.nodes.iter().find(|node| node.id.repr == package.id))
        .map(|node| node.features.iter().map(ToString::to_string).collect())
        .unwrap_or_default();
    package
}

/// Cargo-produced ELF, flat native payload, and `.vescpkg` paths for one package.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub(crate) struct PackageArtifactPaths {
    pub(crate) package_name: String,
    pub(crate) display_name: String,
    pub(crate) elf_path: PathBuf,
    pub(crate) flat_bin_path: Option<PathBuf>,
    pub(crate) vescpkg_path: Option<PathBuf>,
}

fn normalized_features(features: Option<&str>) -> Vec<String> {
    let mut normalized: Vec<String> = features
        .into_iter()
        .flat_map(|item| item.split(|ch: char| ch == ',' || ch.is_ascii_whitespace()))
        .map(str::trim)
        .filter(|item| !item.is_empty())
        .map(ToOwned::to_owned)
        .collect();
    normalized.sort();
    normalized.dedup();
    normalized
}

// Cargo chooses the ELF path. The two files assembled here are always relative
// to the package directory. This records a previous build, not source freshness.
#[derive(serde::Serialize, serde::Deserialize)]
struct BuildStamp {
    package_name: String,
    target_name: String,
    target: String,
    profile: String,
    features: Vec<String>,
    elf_path: PathBuf,
    elf_sha256: String,
    flat_bin_sha256: String,
    vescpkg_sha256: String,
}

fn file_digest(path: &Path) -> std::io::Result<String> {
    fs::read(path).map(|bytes| crate::digest::sha256_hex(&bytes))
}

fn write_build_stamp(
    staging: &Path,
    artifact_name: &str,
    package: &str,
    target_name: &str,
    options: &BuildOptions,
    elf: &Path,
) -> Result<(), BuildError> {
    let stamp = BuildStamp {
        package_name: package.to_owned(),
        target_name: target_name.to_owned(),
        target: options.target.clone(),
        profile: options.profile.clone(),
        features: normalized_features(options.features.as_deref()),
        elf_path: elf.to_owned(),
        elf_sha256: file_digest(elf)?,
        flat_bin_sha256: file_digest(&staging.join("src/package_lib.bin"))?,
        vescpkg_sha256: file_digest(&staging.join(archive_filename(artifact_name)))?,
    };
    let bytes = serde_json::to_vec_pretty(&stamp).map_err(|error| BuildError(error.to_string()))?;
    fs::write(staging.join(BUILD_STAMP_FILENAME), bytes)?;
    Ok(())
}

#[cfg(any(feature = "cli", test))]
fn stamped_artifact_paths(
    output_dir: &Path,
    package: &str,
    target_name: &str,
    options: &BuildOptions,
) -> Option<(PathBuf, PathBuf, PathBuf)> {
    let bytes = fs::read(output_dir.join(BUILD_STAMP_FILENAME)).ok()?;
    let stamp: BuildStamp = serde_json::from_slice(&bytes).ok()?;
    if stamp.package_name != package
        || stamp.target_name != target_name
        || stamp.target != options.target
        || stamp.profile != options.profile
        || stamp.features != normalized_features(options.features.as_deref())
    {
        return None;
    }
    let flat = output_dir.join("src/package_lib.bin");
    let archive = output_dir.join(archive_filename(output_dir.file_name()?.to_str()?));
    (file_digest(&stamp.elf_path).ok()? == stamp.elf_sha256
        && file_digest(&flat).ok()? == stamp.flat_bin_sha256
        && file_digest(&archive).ok()? == stamp.vescpkg_sha256)
        .then_some((stamp.elf_path, flat, archive))
}

fn package_artifact_name(package: &PackageMetadata) -> String {
    let base = format!(
        "{}-{}",
        package_slug(&package.display_name),
        package.version
    );
    if package.multiple_payloads {
        format!(
            "{base}-{}-{}",
            package.payload_kind.as_str(),
            package.target_name
        )
    } else {
        base
    }
}

#[cfg(feature = "cli")]
pub(crate) fn resolve_package_artifacts(
    root: &Path,
    options: &BuildOptions,
    build_first: bool,
) -> Result<PackageArtifactPaths, BuildError> {
    if build_first {
        return build_package_artifacts(root, options);
    }
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    let package = resolve_selection(root, &metadata, options)?;
    require_buildable_payload(&package)?;
    existing_artifacts(metadata.target_directory.as_std_path(), &package, options)
}

#[cfg(feature = "cli")]
fn existing_artifacts(
    target_dir: &Path,
    package: &PackageMetadata,
    options: &BuildOptions,
) -> Result<PackageArtifactPaths, BuildError> {
    let output_dir = target_dir
        .join("vescpkg")
        .join(package_artifact_name(package));
    let (elf_path, flat_bin_path, vescpkg_path) =
        match stamped_artifact_paths(&output_dir, &package.name, &package.target_name, options) {
            Some((elf, flat, archive)) => (elf, Some(flat), Some(archive)),
            None if package.multiple_payloads => {
                return Err(BuildError(format!(
                    "no matching build for target `{}`. Build the selected target first.",
                    package.target_name
                )));
            }
            // A plain Cargo build can produce an ELF with no VESC archive.
            None => {
                let profile = match options.profile.as_str() {
                    "dev" | "test" => "debug",
                    "bench" => "release",
                    other => other,
                };
                let name = match package.payload_kind {
                    PayloadKind::Binary => package.target_name.clone(),
                    PayloadKind::Staticlib => {
                        format!("lib{}.elf", package.target_name.replace('-', "_"))
                    }
                    PayloadKind::Cdylib => return Err(unsupported_cdylib_error(package)),
                };
                (
                    target_dir.join(&options.target).join(profile).join(name),
                    None,
                    None,
                )
            }
        };
    Ok(PackageArtifactPaths {
        package_name: package.name.clone(),
        display_name: package.display_name.clone(),
        elf_path,
        flat_bin_path,
        vescpkg_path,
    })
}

fn cargo_build(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
    nested_cargo_target_dir: Option<&Path>,
) -> Result<CargoArtifacts, BuildError> {
    let mut command =
        cargo_build_command_with_target_dir(root, options, package, nested_cargo_target_dir)?;
    let output = command_output(&mut command)?;
    let mut payload = None;
    let mut out_dir = None;
    let mut resolved_features = BTreeSet::new();
    for message in Message::parse_stream(output.stdout.as_slice()) {
        let message = message?;
        let (artifact, generated) = cargo_message_artifacts(&message, package);
        payload = artifact.or(payload);
        out_dir = generated.or(out_dir);
        if let Message::CompilerArtifact(artifact) = message
            && artifact.package_id.repr == package.id
            && artifact.target.name == package.target_name
        {
            resolved_features.extend(artifact.features);
        }
    }

    let payload = payload.ok_or_else(|| {
        BuildError(format!(
            "Cargo produced no final payload for `{}`",
            package.name
        ))
    })?;
    let elf = match package.payload_kind {
        PayloadKind::Binary => payload,
        PayloadKind::Staticlib => link_staticlib(&payload, !package.audit_builtins)?,
        PayloadKind::Cdylib => return Err(unsupported_cdylib_error(package)),
    };
    Ok(CargoArtifacts {
        elf,
        out_dir,
        resolved_features,
    })
}

#[cfg(test)]
fn cargo_build_command(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
) -> Result<Command, BuildError> {
    cargo_build_command_with_target_dir(root, options, package, None)
}

fn cargo_build_command_with_target_dir(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
    nested_cargo_target_dir: Option<&Path>,
) -> Result<Command, BuildError> {
    let mut command = Command::new(cargo_program());
    command.current_dir(root).args([
        "rustc",
        "--message-format=json-render-diagnostics",
        "--target",
        &options.target,
        "--profile",
        &options.profile,
        "--package",
        &package.name,
    ]);
    match package.payload_kind {
        PayloadKind::Binary => command.args(["--bin", &package.target_name]),
        PayloadKind::Staticlib => command.arg("--lib"),
        PayloadKind::Cdylib => return Err(unsupported_cdylib_error(package)),
    };
    if let Some(path) = &options.manifest_path {
        command.args([
            "--manifest-path",
            path.to_str()
                .ok_or_else(|| BuildError("manifest path is not valid UTF-8".to_owned()))?,
        ]);
    }
    if let Some(features) = &options.features {
        command.args(["--features", features]);
    }
    command.args([
        "--",
        "-C",
        "relocation-model=pic",
        "-C",
        "target-cpu=cortex-m4",
        "-C",
        "llvm-args=-enable-ipra",
        "-C",
        "llvm-args=-enable-gvn-hoist",
    ]);
    if let Some(target_dir) = nested_cargo_target_dir {
        command
            .env("CARGO_TARGET_DIR", target_dir)
            .env(VESCPKG_IN_BUILD_SCRIPT_ENV, "1")
            .env_remove("CARGO_ENCODED_RUSTFLAGS")
            .env_remove("RUSTFLAGS")
            .env_remove("CARGO_MAKEFLAGS");
    }
    Ok(command)
}

#[must_use]
fn cargo_message_artifacts(
    message: &Message,
    package: &PackageMetadata,
) -> (Option<PathBuf>, Option<PathBuf>) {
    match message {
        Message::BuildScriptExecuted(script) if script.package_id.repr == package.id => {
            (None, Some(script.out_dir.clone().into_std_path_buf()))
        }
        Message::CompilerArtifact(artifact)
            if artifact.package_id.repr == package.id
                && artifact.target.name == package.target_name =>
        {
            let payload = match package.payload_kind {
                PayloadKind::Binary if artifact.target.is_bin() => artifact.executable.as_ref(),
                PayloadKind::Staticlib => artifact
                    .filenames
                    .iter()
                    .find(|path| path.extension() == Some("a")),
                _ => None,
            };
            (payload.map(|p| p.as_std_path().to_owned()), None)
        }
        _ => (None, None),
    }
}

fn link_staticlib(archive: &Path, allow_marked_got: bool) -> Result<PathBuf, BuildError> {
    let elf = archive.with_extension("elf");
    let linker_script = archive.with_extension("vescpkg-link.ld");
    fs::write(&linker_script, vescpkg_build_support::LINKER_SCRIPT)?;
    let mut command = Command::new("arm-none-eabi-gcc");
    command.args(vescpkg_build_support::ARM_COMPILER_FLAGS);
    command
        .arg(archive)
        .args(vescpkg_build_support::ARM_LD_FLAGS);
    if allow_marked_got {
        // Non-strict staticlibs may emit marked `__vescpkg_image_offset_*` GOT
        // entries validated immediately afterwards by `elf_audit`.
        command.arg("-Wl,--defsym=__vescpkg_allow_got=1");
    }
    command.arg("-T").arg(linker_script).arg("-o").arg(&elf);
    command_output(&mut command)?;
    Ok(elf)
}

fn write_flattened_elf(elf: &Path, output: &Path) -> Result<(), BuildError> {
    let status = Command::new("rust-objcopy")
        .arg(elf)
        .args(["-O", "binary"])
        .arg(output)
        .status()?;
    status.success().then_some(()).ok_or_else(|| {
        BuildError(format!(
            "rust-objcopy failed for {} with {status}",
            elf.display()
        ))
    })
}

pub(crate) fn validate_native_stack(elf: &Path) -> Result<(), BuildError> {
    let elf_bytes = fs::read(elf)?;
    let audit_records = inspect_elf_stack_audit(&elf_bytes).map_err(BuildError)?;
    let output = command_output(
        Command::new("arm-none-eabi-objdump")
            .args(["--disassemble", "--demangle=rust"])
            .arg(elf),
    )?;
    let report = String::from_utf8_lossy(&output.stdout);
    stack_audit::validate_native_stack_report(&report, &audit_records)
}

fn package_slug(name: &str) -> String {
    name.chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || character == '-' || character == '_' {
                character
            } else {
                '-'
            }
        })
        .collect()
}

#[cfg(test)]
pub(crate) fn fixture_metadata(mut raw: Value) -> Metadata {
    use serde_json::json;
    let object = raw.as_object_mut().unwrap();
    object.entry("workspace_root").or_insert(json!("/tmp"));
    object
        .entry("target_directory")
        .or_insert(json!("/tmp/target"));
    object.entry("version").or_insert(json!(1));
    let mut members = Vec::new();
    for pkg in object
        .entry("packages")
        .or_insert(json!([]))
        .as_array_mut()
        .unwrap()
    {
        members.push(pkg["id"].clone());
        let fields = pkg.as_object_mut().unwrap();
        fields.entry("version").or_insert(json!("0.1.0"));
        fields
            .entry("manifest_path")
            .or_insert(json!("/tmp/Cargo.toml"));
        fields.insert("dependencies".into(), json!([]));
        fields.insert("features".into(), json!({}));
        for target in pkg["targets"].as_array_mut().unwrap() {
            target
                .as_object_mut()
                .unwrap()
                .entry("src_path")
                .or_insert(json!("/tmp/main.rs"));
        }
    }
    raw["workspace_members"] = json!(members);
    if let Some(nodes) = raw
        .get_mut("resolve")
        .and_then(|r| r["nodes"].as_array_mut())
    {
        for node in nodes {
            node["dependencies"] = json!([]);
            node["features"] = json!([]);
            for dep in node["deps"].as_array_mut().unwrap() {
                dep["name"] = dep["pkg"].clone();
            }
        }
    }
    serde_json::from_value(raw).expect("Cargo metadata fixture")
}

#[cfg(test)]
fn select_package(metadata: &Value, name: &str) -> Result<PackageMetadata, BuildError> {
    select_payload(
        Path::new("/tmp"),
        &fixture_metadata(metadata.clone()),
        Some(name),
        None,
        &TargetSelection::Auto,
    )
}

#[cfg(test)]
mod strict_metadata_tests {
    use super::select_package;
    use serde_json::json;

    fn package(metadata: serde_json::Value) -> serde_json::Value {
        json!({
            "packages": [{
                "name": "demo",
                "id": "demo 0.1.0 (path+file:///demo)",
                "version": "0.1.0",
                "targets": [{"name": "demo", "kind": ["bin"]}],
                "metadata": metadata
            }]
        })
    }

    #[test]
    fn absent_metadata_fields_use_defaults() {
        let selected =
            select_package(&package(json!({"vescpkg": {}})), "demo").expect("default metadata");
        assert_eq!(selected.display_name, "demo");
        assert_eq!(selected.version, "0.1.0");
        assert!(!selected.qml_fullscreen);
        assert!(selected.audit_builtins);
        assert!(!selected.deny_panic);
        assert!(selected.deny_double_soft_float);
        assert!(!selected.deny_alloc);
    }

    #[test]
    fn present_wrong_typed_metadata_field_is_an_error() {
        let error = select_package(
            &package(json!({"vescpkg": {"qml-fullscreen": "true"}})),
            "demo",
        )
        .expect_err("wrong type must not use the default");

        assert!(
            error
                .to_string()
                .contains("qml-fullscreen must be a boolean")
        );
    }

    #[test]
    fn rejects_unknown_metadata_keys() {
        let error = select_package(&package(json!({"vescpkg": {"unexpected": true}})), "demo")
            .expect_err("unknown key must be rejected");

        assert!(
            error
                .to_string()
                .contains("unknown package.metadata.vescpkg key")
        );
    }
}
