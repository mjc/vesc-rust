use std::collections::BTreeSet;
use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Output};

use serde_json::Value;

use crate::elf_audit::inspect_elf_stack_audit;
use crate::package::Package;
use crate::package_format::{
    PackageCompression, VescPackageBuildOptions, VescPackageInput, build_vesc_package_with_options,
    descriptor_bool_property, descriptor_string_property,
};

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
    Bin(String),
    Lib,
}

/// Safe, non-mutating project capabilities resolved from Cargo metadata and
/// optional `[package.metadata.vescpkg].capabilities` declarations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum Capability {
    Build,
    Test,
    Audit,
    Size,
    Inspect,
    Sim,
    Emulate,
    Debug,
}

impl Capability {
    pub(crate) const ALL: [Self; 8] = [
        Self::Build,
        Self::Test,
        Self::Audit,
        Self::Size,
        Self::Inspect,
        Self::Sim,
        Self::Emulate,
        Self::Debug,
    ];

    pub(crate) const fn as_str(self) -> &'static str {
        match self {
            Self::Build => "build",
            Self::Test => "test",
            Self::Audit => "audit",
            Self::Size => "size",
            Self::Inspect => "inspect",
            Self::Sim => "sim",
            Self::Emulate => "emulate",
            Self::Debug => "debug",
        }
    }

    pub(crate) fn from_metadata_str(raw: &str) -> Result<Self, BuildError> {
        let known = Self::ALL
            .iter()
            .map(|cap| cap.as_str())
            .collect::<Vec<_>>()
            .join(", ");
        match raw {
            "build" => Ok(Self::Build),
            "test" => Ok(Self::Test),
            "audit" => Ok(Self::Audit),
            "size" => Ok(Self::Size),
            "inspect" => Ok(Self::Inspect),
            "sim" => Ok(Self::Sim),
            "emulate" => Ok(Self::Emulate),
            "debug" => Ok(Self::Debug),
            "deploy"
            | "install"
            | "flash"
            | "erase"
            | "write"
            | "upload"
            | "run"
            | "control-loop-deploy"
            | "device-write" => Err(BuildError(format!(
                "capability `{raw}` is a device-write or runtime action and cannot be declared in package.metadata.vescpkg.capabilities (use explicit device commands instead; valid capabilities: {known})"
            ))),
            other => Err(BuildError(format!(
                "unknown package.metadata.vescpkg.capabilities entry `{other}` (expected one of: {known})"
            ))),
        }
    }
}

/// Shared project resolution input used by CLI commands, editor tasks, and CI.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct ResolveOptions {
    pub(crate) package: Option<String>,
    pub(crate) manifest_path: Option<PathBuf>,
    pub(crate) target_selection: TargetSelection,
    pub(crate) features: Option<String>,
}

/// Resolved Cargo package, target entry point, and safe capabilities.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ResolvedProject {
    pub(crate) package: String,
    pub(crate) package_id: String,
    pub(crate) version: String,
    pub(crate) display_name: String,
    pub(crate) manifest_path: Option<PathBuf>,
    pub(crate) target_name: String,
    pub(crate) target_kind: PayloadKind,
    pub(crate) target_src_path: Option<PathBuf>,
    pub(crate) capabilities: Vec<Capability>,
    pub(crate) declared_capabilities: Vec<Capability>,
}

#[cfg(feature = "cli")]
impl ResolvedProject {
    fn from_package_metadata(package: PackageMetadata) -> Self {
        Self {
            package: package.name,
            package_id: package.id,
            version: package.version,
            display_name: package.display_name,
            manifest_path: package.manifest_path,
            target_name: package.target_name,
            target_kind: package.payload_kind,
            target_src_path: package.target_src_path,
            capabilities: package.capabilities.into_iter().collect(),
            declared_capabilities: package.declared_capabilities.into_iter().collect(),
        }
    }

    pub(crate) fn to_json(&self) -> Value {
        let caps = self
            .capabilities
            .iter()
            .map(|cap| cap.as_str())
            .collect::<Vec<_>>();
        let declared = self
            .declared_capabilities
            .iter()
            .map(|cap| cap.as_str())
            .collect::<Vec<_>>();
        serde_json::json!({
            "package": self.package,
            "package_id": self.package_id,
            "version": self.version,
            "display_name": self.display_name,
            "manifest_path": self.manifest_path.as_ref().map(|path| path.display().to_string()),
            "target": {
                "name": self.target_name,
                "kind": self.target_kind.as_str(),
                "src_path": self.target_src_path.as_ref().map(|path| path.display().to_string()),
            },
            "capabilities": caps,
            "declared_capabilities": declared,
        })
    }

    pub(crate) fn format_text(&self) -> String {
        use std::fmt::Write as _;
        let mut out = String::new();
        let _ = writeln!(out, "package: {}", self.package);
        let _ = writeln!(
            out,
            "target: {} ({})",
            self.target_name,
            self.target_kind.as_str()
        );
        if let Some(src_path) = &self.target_src_path {
            let _ = writeln!(out, "src_path: {}", src_path.display());
        }
        if let Some(manifest_path) = &self.manifest_path {
            let _ = writeln!(out, "manifest_path: {}", manifest_path.display());
        }
        let caps = self
            .capabilities
            .iter()
            .map(|cap| cap.as_str())
            .collect::<Vec<_>>()
            .join(", ");
        let _ = writeln!(out, "capabilities: {caps}");
        out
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
struct PackageMetadata {
    id: String,
    name: String,
    manifest_path: Option<PathBuf>,
    target_name: String,
    target_src_path: Option<PathBuf>,
    version: String,
    display_name: String,
    payload_kind: PayloadKind,
    qml_fullscreen: bool,
    audit_builtins: bool,
    deny_panic: bool,
    capabilities: BTreeSet<Capability>,
    declared_capabilities: BTreeSet<Capability>,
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
        }
    }
}

#[derive(Debug)]
struct VescPackageMetadata {
    name: Option<String>,
    version: Option<String>,
    audit_builtins: bool,
    deny_panic: bool,
    qml: Option<String>,
    qml_fullscreen: bool,
    readme: Option<String>,
    description: Option<String>,
    capabilities: BTreeSet<Capability>,
}

impl Default for VescPackageMetadata {
    fn default() -> Self {
        Self {
            name: None,
            version: None,
            audit_builtins: true,
            deny_panic: false,
            qml: None,
            qml_fullscreen: false,
            readme: None,
            description: None,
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
    metadata: &Value,
    dirs: &BuildTargetDirs,
) -> Result<PackageArtifactPaths, BuildError> {
    validate_target(&options.target)?;
    let package = resolve_selection(root, metadata, options)?;
    require_buildable_payload(&package)?;
    let artifacts = cargo_build(
        root,
        options,
        &package,
        dirs.nested_cargo_target_dir.as_deref(),
    )?;
    crate::elf_audit::audit_elf_path(&artifacts.elf, package.audit_options(None, false))?;
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let target_root = match &dirs.artifact_target_dir {
        Some(path) => path.clone(),
        None => metadata_target_dir(metadata)?,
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
    let archive_name = format!("{artifact_name}.vescpkg");
    fs::write(staging.path().join(&archive_name), bytes)?;
    write_build_stamp(
        staging.path(),
        &package.name,
        &package.target_name,
        options,
        &artifacts.elf,
    )?;

    sync_staged_directory(staging, &output_dir, &artifact_root)?;

    let flat_bin_path = output_dir.join("src/package_lib.bin");
    let output = output_dir.join(archive_name);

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

fn build_package_bytes(
    package: &PackageMetadata,
    artifact_name: &str,
    output_dir: &Path,
    compression: PackageCompression,
) -> Result<Vec<u8>, BuildError> {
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
            validate_descriptor_artifacts(&descriptor, artifact_name, qml_path, output_dir)?;
            descriptor
        }
        None => format!(
            "import QtQuick 2.15\n\nItem {{\n    property string pkgName: \"{}\"\n    property string pkgDescriptionMd: \"README.md\"\n    property string pkgLisp: \"code.lisp\"\n    property string pkgQml: \"{}\"\n    property bool pkgQmlIsFullscreen: {}\n    property string pkgOutput: \"{}.vescpkg\"\n}}\n",
            qml_escape_string(&package.display_name),
            qml_escape_string(qml_path),
            package.qml_fullscreen,
            qml_escape_string(artifact_name),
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
    artifact_name: &str,
    qml_path: &str,
    output_dir: &Path,
) -> Result<(), BuildError> {
    let output_name = format!("{artifact_name}.vescpkg");
    for (property, expected) in [
        ("pkgDescriptionMd", "README.md"),
        ("pkgLisp", "code.lisp"),
        ("pkgQml", qml_path),
        ("pkgOutput", output_name.as_str()),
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

fn cargo_program() -> OsString {
    std::env::var_os("CARGO").unwrap_or_else(|| OsString::from("cargo"))
}

#[cfg(feature = "cli")]
fn cargo_metadata(root: &Path, options: &BuildOptions) -> Result<Value, BuildError> {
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
) -> Result<ResolvedProject, BuildError> {
    let metadata = run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        true,
        options.features.as_deref(),
    )?;
    let build_options = BuildOptions {
        package: options.package.clone(),
        manifest_path: options.manifest_path.clone(),
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: options.features.clone(),
        compression: PackageCompression::Fast,
        target_selection: options.target_selection.clone(),
    };
    let package = resolve_selection(root, &metadata, &build_options)?;
    Ok(ResolvedProject::from_package_metadata(package))
}

/// Finds local Cargo package roots that can affect one selected package build.
#[cfg(feature = "cli")]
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
    let target_src_path = package.target_src_path.clone();
    let mut package_ids = std::collections::BTreeSet::from([package.id]);
    let mut pending = package_ids.iter().cloned().collect::<Vec<_>>();
    while let Some(id) = pending.pop() {
        if let Some(dependencies) = metadata["resolve"]["nodes"]
            .as_array()
            .and_then(|nodes| nodes.iter().find(|node| node["id"].as_str() == Some(&id)))
            .and_then(|node| node["deps"].as_array())
        {
            for dependency in dependencies {
                let Some(dependency_id) = dependency["pkg"].as_str() else {
                    continue;
                };
                let dependency_id = dependency_id.to_owned();
                if package_ids.insert(dependency_id.clone()) {
                    pending.push(dependency_id);
                }
            }
        }
    }

    let mut roots = metadata["packages"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|package| {
            package["source"].is_null()
                && package["id"]
                    .as_str()
                    .is_some_and(|id| package_ids.contains(id))
        })
        .filter_map(|package| package["manifest_path"].as_str())
        .filter_map(|manifest| Path::new(manifest).parent().map(Path::to_path_buf))
        .collect::<Vec<_>>();
    if let Some(src_path) = target_src_path {
        roots.push(src_path);
    }
    if let Some(workspace_root) = metadata["workspace_root"].as_str() {
        let workspace_root = PathBuf::from(workspace_root);
        roots.push(workspace_root.join("Cargo.toml"));
        for input in ["Cargo.lock", ".cargo"] {
            let path = workspace_root.join(input);
            if path.exists() {
                roots.push(path);
            }
        }
    } else {
        return Err(BuildError(
            "Cargo metadata has no workspace root".to_owned(),
        ));
    }
    roots.sort();
    roots.dedup();
    Ok(roots)
}

pub(crate) fn cargo_metadata_with_deps(
    root: &Path,
    manifest_path: Option<&Path>,
) -> Result<Value, BuildError> {
    run_cargo_metadata(root, manifest_path, false, None)
}

fn run_cargo_metadata(
    root: &Path,
    manifest_path: Option<&Path>,
    no_deps: bool,
    features: Option<&str>,
) -> Result<Value, BuildError> {
    let mut command = Command::new(cargo_program());
    command.current_dir(root).arg("metadata");
    if no_deps {
        command.arg("--no-deps");
    }
    command.args(["--format-version", "1"]);
    if let Some(path) = manifest_path {
        command.args([
            "--manifest-path",
            path.to_str()
                .ok_or_else(|| BuildError("manifest path is not valid UTF-8".to_owned()))?,
        ]);
    }
    if let Some(features) = features {
        command.args(["--features", features]);
    }
    let output = command_output(&mut command)?;
    serde_json::from_slice(&output.stdout)
        .map_err(|error| BuildError(format!("invalid Cargo metadata JSON: {error}")))
}

#[must_use]
fn is_binary_target(target: &Value) -> bool {
    target["kind"]
        .as_array()
        .is_some_and(|kinds| kinds.iter().any(|kind| kind == "bin"))
}

#[must_use]
fn is_staticlib_target(target: &Value) -> bool {
    target["crate_types"]
        .as_array()
        .is_some_and(|types| types.iter().any(|kind| kind == "staticlib"))
}

#[must_use]
fn is_cdylib_target(target: &Value) -> bool {
    target["crate_types"]
        .as_array()
        .is_some_and(|types| types.iter().any(|kind| kind == "cdylib"))
}

#[must_use]
fn is_testable_target(target: &Value) -> bool {
    target["kind"].as_array().is_some_and(|kinds| {
        kinds.iter().any(|kind| {
            matches!(
                kind.as_str(),
                Some("lib" | "rlib" | "staticlib" | "cdylib" | "bin" | "test" | "proc-macro")
            )
        })
    })
}

fn infer_capabilities(
    has_vescpkg_metadata: bool,
    payload_kind: PayloadKind,
    has_testable_target: bool,
    declared: &BTreeSet<Capability>,
) -> BTreeSet<Capability> {
    let mut caps = BTreeSet::new();
    if has_testable_target {
        caps.insert(Capability::Test);
    }
    if has_vescpkg_metadata && payload_kind.supports_package_build() {
        caps.insert(Capability::Build);
        caps.insert(Capability::Audit);
        caps.insert(Capability::Size);
        caps.insert(Capability::Inspect);
    }
    caps.extend(declared.iter().copied());
    caps
}

fn format_target_candidate(name: &str, kind: PayloadKind, src_path: Option<&Path>) -> String {
    match src_path {
        Some(path) => format!("{name} ({}, {})", kind.as_str(), path.display()),
        None => format!("{name} ({})", kind.as_str()),
    }
}

fn resolve_selection(
    root: &Path,
    metadata: &Value,
    options: &BuildOptions,
) -> Result<PackageMetadata, BuildError> {
    if let Some(name) = &options.package {
        let manifest_filter = options
            .manifest_path
            .as_ref()
            .map(|path| root.join(path).canonicalize())
            .transpose()?;
        return select_package_with_options(
            metadata,
            name,
            manifest_filter.as_deref(),
            &options.target_selection,
        );
    }

    // Cargo metadata lists the whole workspace even when invoked from a member.
    let manifest = match &options.manifest_path {
        Some(path) => root.join(path),
        None => root
            .ancestors()
            .map(|dir| dir.join("Cargo.toml"))
            .find(|path| path.is_file())
            .ok_or_else(|| BuildError("no Cargo.toml found".to_owned()))?,
    }
    .canonicalize()?;
    let mut candidates = Vec::new();
    for package in metadata["packages"].as_array().into_iter().flatten() {
        let Some(name) = package["name"].as_str() else {
            continue;
        };
        // Cargo can retain the symlink spelling of a workspace member.
        let path = package["manifest_path"].as_str().ok_or_else(|| {
            BuildError(format!("missing manifest path for Cargo package `{name}`"))
        })?;
        let current = fs::canonicalize(path)? == manifest;
        if package["metadata"]["vescpkg"].is_null() {
            if current {
                return Err(BuildError(format!(
                    "Cargo package `{name}` has no [package.metadata.vescpkg]. Select a package with -p <NAME>."
                )));
            }
            continue;
        }
        if current {
            return select_package_with_options(
                metadata,
                name,
                Some(&manifest),
                &options.target_selection,
            );
        }
        candidates.push(name);
    }
    candidates.sort_unstable();
    match candidates.as_slice() {
        [] => Err(BuildError(
            "no packages declare [package.metadata.vescpkg]. Select a package with -p <NAME>."
                .to_owned(),
        )),
        [only] => select_package_with_options(metadata, only, None, &options.target_selection),
        [first, ..] => Err(BuildError(format!(
            "multiple VESC packages: {}. Select one with -p <NAME>, for example -p {first}.",
            candidates.join(", ")
        ))),
    }
}

#[cfg(test)]
fn select_package(metadata: &Value, requested: &str) -> Result<PackageMetadata, BuildError> {
    select_package_with_options(metadata, requested, None, &TargetSelection::Auto)
}

fn select_package_with_options(
    metadata: &Value,
    requested: &str,
    manifest_filter: Option<&Path>,
    target_selection: &TargetSelection,
) -> Result<PackageMetadata, BuildError> {
    let mut matching_packages = metadata["packages"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|package| package["name"].as_str() == Some(requested))
        .collect::<Vec<_>>();
    if let Some(manifest) = manifest_filter {
        let by_manifest = matching_packages
            .iter()
            .copied()
            .filter(|package| {
                package["manifest_path"]
                    .as_str()
                    .and_then(|path| fs::canonicalize(path).ok())
                    .as_deref()
                    == Some(manifest)
            })
            .collect::<Vec<_>>();
        if !by_manifest.is_empty() {
            matching_packages = by_manifest;
        }
    }
    if matching_packages.len() > 1
        && let Some(members) = metadata["workspace_members"].as_array()
    {
        let member_ids = members.iter().filter_map(Value::as_str).collect::<Vec<_>>();
        let workspace_matches = matching_packages
            .iter()
            .copied()
            .filter(|package| {
                package["id"]
                    .as_str()
                    .is_some_and(|id| member_ids.contains(&id))
            })
            .collect::<Vec<_>>();
        if !workspace_matches.is_empty() {
            matching_packages = workspace_matches;
        }
    }
    let package = match matching_packages.as_slice() {
        [] => {
            return Err(BuildError(format!(
                "Cargo package `{requested}` was not found"
            )));
        }
        [only] => *only,
        many => {
            let mut labels = many
                .iter()
                .map(|pkg| {
                    let id = pkg["id"].as_str().unwrap_or("<unknown-id>");
                    match pkg["manifest_path"].as_str() {
                        Some(path) => format!("{id} ({path})"),
                        None => id.to_owned(),
                    }
                })
                .collect::<Vec<_>>();
            labels.sort_unstable();
            return Err(BuildError(format!(
                "multiple Cargo packages named `{requested}`: {}. Pass --manifest-path <PATH> to disambiguate.",
                labels.join(", ")
            )));
        }
    };
    let name = package["name"]
        .as_str()
        .ok_or_else(|| BuildError("package has no name".to_owned()))?;
    let id = package["id"]
        .as_str()
        .ok_or_else(|| BuildError(format!("package `{name}` has no package ID")))?;
    let cargo_version = package["version"]
        .as_str()
        .ok_or_else(|| BuildError(format!("package `{name}` has no version")))?;
    let manifest_path = package["manifest_path"].as_str().map(PathBuf::from);
    let has_vescpkg_metadata = !package["metadata"]["vescpkg"].is_null();
    let vescpkg = parse_vescpkg_metadata(package)?;
    let targets = package["targets"].as_array();
    let has_testable_target = targets.into_iter().flatten().any(is_testable_target);
    let mut payload_targets = targets
        .into_iter()
        .flatten()
        .filter_map(|target| {
            let kind = if is_binary_target(target) {
                PayloadKind::Binary
            } else if is_staticlib_target(target) {
                PayloadKind::Staticlib
            } else if is_cdylib_target(target) {
                PayloadKind::Cdylib
            } else {
                return None;
            };
            let target_name = target["name"].as_str()?;
            let src_path = target["src_path"].as_str().map(PathBuf::from);
            Some((target_name, kind, src_path))
        })
        .collect::<Vec<_>>();
    payload_targets.sort_by(|left, right| {
        left.0
            .cmp(right.0)
            .then_with(|| left.1.as_str().cmp(right.1.as_str()))
    });
    let format_all = || {
        if payload_targets.is_empty() {
            "none".to_owned()
        } else {
            payload_targets
                .iter()
                .map(|(target_name, kind, src_path)| {
                    format_target_candidate(target_name, *kind, src_path.as_deref())
                })
                .collect::<Vec<_>>()
                .join(", ")
        }
    };
    let (target_name, payload_kind, target_src_path) = match target_selection {
        TargetSelection::Auto => match payload_targets.as_slice() {
            [(target_name, payload_kind, src_path)] => {
                (*target_name, *payload_kind, src_path.clone())
            }
            [] => {
                return Err(BuildError(format!(
                    "package `{name}` has no binary, staticlib, or cdylib target"
                )));
            }
            many => {
                let all_bins = many.iter().all(|(_, kind, _)| *kind == PayloadKind::Binary);
                let hint = if all_bins {
                    format!(
                        "Select one with --bin <NAME>, for example --bin {}.",
                        many[0].0
                    )
                } else {
                    "Select one with --bin <NAME> or --lib.".to_owned()
                };
                return Err(BuildError(format!(
                    "package `{name}` has multiple targets: {}. {hint}",
                    format_all()
                )));
            }
        },
        TargetSelection::Bin(requested_bin) => {
            let matches = payload_targets
                .iter()
                .filter(|(target_name, kind, _)| {
                    *kind == PayloadKind::Binary && *target_name == requested_bin.as_str()
                })
                .collect::<Vec<_>>();
            match matches.as_slice() {
                [(target_name, payload_kind, src_path)] => {
                    (*target_name, *payload_kind, src_path.clone())
                }
                [] => {
                    return Err(BuildError(format!(
                        "binary target `{requested_bin}` was not found in package `{name}` (available targets: {})",
                        format_all()
                    )));
                }
                _ => {
                    return Err(BuildError(format!(
                        "binary target `{requested_bin}` is ambiguous in package `{name}` (available targets: {})",
                        format_all()
                    )));
                }
            }
        }
        TargetSelection::Lib => {
            let matches = payload_targets
                .iter()
                .filter(|(_, kind, _)| matches!(kind, PayloadKind::Staticlib | PayloadKind::Cdylib))
                .collect::<Vec<_>>();
            match matches.as_slice() {
                [(target_name, payload_kind, src_path)] => {
                    (*target_name, *payload_kind, src_path.clone())
                }
                [] => {
                    return Err(BuildError(format!(
                        "library target (staticlib or cdylib) was not found in package `{name}` (available targets: {})",
                        format_all()
                    )));
                }
                _ => {
                    return Err(BuildError(format!(
                        "library target is ambiguous in package `{name}` (available targets: {})",
                        format_all()
                    )));
                }
            }
        }
    };
    let _ = (&vescpkg.qml, &vescpkg.readme, &vescpkg.description);
    let display_name = vescpkg.name.unwrap_or_else(|| name.to_owned());
    let version = vescpkg.version.unwrap_or_else(|| cargo_version.to_owned());
    validate_path_component("package version", &version)?;
    let capabilities = infer_capabilities(
        has_vescpkg_metadata,
        payload_kind,
        has_testable_target,
        &vescpkg.capabilities,
    );

    Ok(PackageMetadata {
        id: id.to_owned(),
        name: name.to_owned(),
        manifest_path,
        target_name: target_name.to_owned(),
        target_src_path,
        version,
        display_name,
        payload_kind,
        qml_fullscreen: vescpkg.qml_fullscreen,
        audit_builtins: vescpkg.audit_builtins,
        deny_panic: vescpkg.deny_panic,
        capabilities,
        declared_capabilities: vescpkg.capabilities,
    })
}

fn parse_vescpkg_metadata(package: &Value) -> Result<VescPackageMetadata, BuildError> {
    let Some(metadata) = package.get("metadata") else {
        return Ok(VescPackageMetadata::default());
    };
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

    let capabilities = match vescpkg.get("capabilities") {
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
                parsed.insert(Capability::from_metadata_str(raw)?);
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

    Ok(VescPackageMetadata {
        name: optional_string("name")?,
        version: optional_string("version")?,
        audit_builtins: optional_bool("audit-builtins", true)?,
        deny_panic: optional_bool("deny-panic", false)?,
        qml: optional_string("qml")?,
        qml_fullscreen: optional_bool("qml-fullscreen", false)?,
        readme: optional_string("readme")?,
        description: optional_string("description")?,
        capabilities,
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
    let metadata = cargo_metadata(root, options)?;
    let package = resolve_selection(root, &metadata, options)?;
    let target_dir = metadata_target_dir(&metadata)?;
    let profile_dir = match options.profile.as_str() {
        "dev" | "test" => "debug",
        "bench" => "release",
        other => other,
    };
    let elf_name = match package.payload_kind {
        PayloadKind::Binary => package.target_name.clone(),
        PayloadKind::Staticlib => format!("lib{}.elf", package.target_name.replace('-', "_")),
        PayloadKind::Cdylib => return Err(unsupported_cdylib_error(&package)),
    };
    let relative_elf = Path::new(&options.target).join(profile_dir).join(elf_name);
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let output_dir = target_dir.join("vescpkg").join(&artifact_name);
    let elf_path = package_elf_path(
        &target_dir,
        &relative_elf,
        &output_dir,
        &package.name,
        &package.target_name,
        options,
    );
    crate::elf_audit::audit_elf_path(&elf_path, package.audit_options(audit_builtins, deny_panic))?;
    Ok(elf_path)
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

fn write_build_stamp(
    output_dir: &Path,
    package_name: &str,
    target_name: &str,
    options: &BuildOptions,
    elf_path: &Path,
) -> Result<(), BuildError> {
    let elf_bytes = fs::read(elf_path)?;
    let stamp = serde_json::json!({
        "package_name": package_name,
        "target_name": target_name,
        "target": options.target,
        "profile": options.profile,
        "features": normalized_features(options.features.as_deref()),
        "elf_sha256": crate::digest::sha256_hex(&elf_bytes),
    });
    let encoded = serde_json::to_vec_pretty(&stamp)
        .map_err(|error| BuildError(format!("failed to serialize build stamp: {error}")))?;
    fs::write(output_dir.join(BUILD_STAMP_FILENAME), encoded)?;
    Ok(())
}

#[cfg(any(feature = "cli", test))]
fn stamp_matches_options(
    stamp: &Value,
    package_name: &str,
    target_name: &str,
    options: &BuildOptions,
) -> bool {
    let expected_features = normalized_features(options.features.as_deref());
    let stamp_features = stamp["features"].as_array().and_then(|items| {
        items
            .iter()
            .map(|item| item.as_str().map(ToOwned::to_owned))
            .collect::<Option<Vec<String>>>()
    });
    let target_name_matches = match stamp.get("target_name").and_then(Value::as_str) {
        Some(stamped) => stamped == target_name,
        None => !matches!(options.target_selection, TargetSelection::Bin(_)),
    };
    stamp["package_name"].as_str() == Some(package_name)
        && target_name_matches
        && stamp["target"].as_str() == Some(options.target.as_str())
        && stamp["profile"].as_str() == Some(options.profile.as_str())
        && stamp_features.as_deref() == Some(expected_features.as_slice())
}

#[cfg(any(feature = "cli", test))]
fn staged_artifacts_match_stamp(
    output_dir: &Path,
    package_name: &str,
    target_name: &str,
    options: &BuildOptions,
    elf_path: &Path,
) -> bool {
    let Ok(stamp_bytes) = fs::read(output_dir.join(BUILD_STAMP_FILENAME)) else {
        return false;
    };
    let Ok(stamp) = serde_json::from_slice::<Value>(&stamp_bytes) else {
        return false;
    };
    let Ok(elf_bytes) = fs::read(elf_path) else {
        return false;
    };
    let elf_sha256 = crate::digest::sha256_hex(&elf_bytes);
    stamp_matches_options(&stamp, package_name, target_name, options)
        && stamp["elf_sha256"].as_str() == Some(elf_sha256.as_str())
}

#[cfg(any(feature = "cli", test))]
fn package_elf_path(
    target_dir: &Path,
    relative_elf: &Path,
    output_dir: &Path,
    package_name: &str,
    target_name: &str,
    options: &BuildOptions,
) -> PathBuf {
    // A direct build can leave an unrelated ELF in Cargo's ordinary target
    // directory. Prefer the nested build only when its digest and options
    // match the archive. Never read a file path supplied by the stamp.
    let nested = target_dir
        .join(crate::build_script::NESTED_TARGET_DIR_NAME)
        .join(relative_elf);
    if staged_artifacts_match_stamp(output_dir, package_name, target_name, options, &nested) {
        nested
    } else {
        target_dir.join(relative_elf)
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
    let target_dir = metadata_target_dir(&metadata)?;
    let profile_dir = match options.profile.as_str() {
        "dev" | "test" => "debug",
        "bench" => "release",
        other => other,
    };
    let elf_name = match package.payload_kind {
        PayloadKind::Binary => package.target_name.clone(),
        PayloadKind::Staticlib => format!("lib{}.elf", package.target_name.replace('-', "_")),
        PayloadKind::Cdylib => return Err(unsupported_cdylib_error(&package)),
    };
    let relative_elf = Path::new(&options.target).join(profile_dir).join(elf_name);
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let artifact_root = target_dir.join("vescpkg");
    let output_dir = artifact_root.join(&artifact_name);
    if output_dir.parent() != Some(artifact_root.as_path()) {
        return Err(BuildError(
            "package artifact escaped its output root".to_owned(),
        ));
    }
    let elf_path = package_elf_path(
        &target_dir,
        &relative_elf,
        &output_dir,
        &package.name,
        &package.target_name,
        options,
    );
    let staged_matches = staged_artifacts_match_stamp(
        &output_dir,
        &package.name,
        &package.target_name,
        options,
        &elf_path,
    );
    let flat_bin_path = staged_matches.then(|| output_dir.join("src/package_lib.bin"));
    let vescpkg_path = staged_matches.then(|| output_dir.join(format!("{artifact_name}.vescpkg")));
    Ok(PackageArtifactPaths {
        package_name: package.name,
        display_name: package.display_name,
        elf_path,
        flat_bin_path,
        vescpkg_path,
    })
}

fn metadata_target_dir(metadata: &Value) -> Result<PathBuf, BuildError> {
    metadata["target_directory"]
        .as_str()
        .map(PathBuf::from)
        .ok_or_else(|| BuildError("Cargo metadata has no target directory".to_owned()))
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
    let (payload, out_dir) = output
        .stdout
        .split(|byte| *byte == b'\n')
        .filter_map(|line| serde_json::from_slice::<Value>(line).ok())
        .fold((None, None), |(elf, out_dir), message| {
            let (message_elf, message_out_dir) = cargo_message_artifacts(&message, package);
            (message_elf.or(elf), message_out_dir.or(out_dir))
        });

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
    Ok(CargoArtifacts { elf, out_dir })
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
    command.args(["--", "-C", "relocation-model=pic"]);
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
    message: &Value,
    package: &PackageMetadata,
) -> (Option<PathBuf>, Option<PathBuf>) {
    let out_dir = (message["reason"] == "build-script-executed"
        && message["package_id"].as_str() == Some(package.id.as_str()))
    .then(|| message["out_dir"].as_str())
    .flatten()
    .map(PathBuf::from);
    let payload = (message["reason"] == "compiler-artifact"
        && message["package_id"].as_str() == Some(package.id.as_str())
        && message["target"]["name"].as_str() == Some(package.target_name.as_str()))
    .then(|| match package.payload_kind {
        PayloadKind::Binary => message["executable"].as_str().map(PathBuf::from),
        PayloadKind::Staticlib => message["filenames"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .find(|path| Path::new(path).extension().is_some_and(|ext| ext == "a"))
            .map(PathBuf::from),
        PayloadKind::Cdylib => None,
    })
    .flatten();
    (payload, out_dir)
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
