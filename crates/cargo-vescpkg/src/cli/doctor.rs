use std::ffi::OsStr;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

use cargo_metadata::{MetadataCommand, Package};
use clap::Args;

use super::extensions;

const ARM_TARGET: &str = "thumbv7em-none-eabihf";

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct DoctorArgs {
    /// Emit a structured JSON environment report.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ToolCheck {
    name: &'static str,
    required: bool,
    ok: bool,
    path: Option<String>,
    detail: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ProjectSummary {
    workspace_root: String,
    package_count: usize,
    current_package: Option<String>,
    sole_package: Option<String>,
    sdk_source: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct CompanionSummary {
    namespace: String,
    path: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DoctorReport {
    ok: bool,
    arm_target: &'static str,
    checks: Vec<ToolCheck>,
    companions: Vec<CompanionSummary>,
    project: Option<ProjectSummary>,
    project_error: Option<String>,
    remediation: Vec<String>,
    warnings: Vec<String>,
}

impl DoctorReport {
    fn to_json_value(&self) -> serde_json::Value {
        serde_json::json!({
            "ok": self.ok,
            "arm_target": self.arm_target,
            "checks": self.checks.iter().map(|check| serde_json::json!({
                "name": check.name,
                "required": check.required,
                "ok": check.ok,
                "path": check.path,
                "detail": check.detail,
            })).collect::<Vec<_>>(),
            "project": self.project.as_ref().map(|project| serde_json::json!({
                "workspace_root": project.workspace_root,
                "package_count": project.package_count,
                "current_package": project.current_package,
                "sole_package": project.sole_package,
                "sdk_source": project.sdk_source,
            })),
            "project_error": self.project_error,
            "remediation": self.remediation,
            "companions": self.companions.iter().map(|companion| serde_json::json!({
                "namespace": companion.namespace,
                "path": companion.path,
            })).collect::<Vec<_>>(),
            "warnings": self.warnings,
        })
    }
}

pub(super) fn run_doctor(args: DoctorArgs) -> ExitCode {
    let report = collect_report(std::env::var_os("PATH").as_deref());
    if args.json {
        match serde_json::to_string_pretty(&report.to_json_value()) {
            Ok(output) => println!("{output}"),
            Err(error) => {
                eprintln!("cargo vescpkg doctor: failed to encode JSON report: {error}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        println!(
            "cargo vescpkg doctor ({})",
            if report.ok { "ok" } else { "issues found" }
        );
        for check in &report.checks {
            let status = if check.ok {
                "ok"
            } else if check.required {
                "MISSING"
            } else {
                "optional-missing"
            };
            let path = check.path.as_deref().unwrap_or("path unavailable");
            println!("  [{status}] {}: {} ({path})", check.name, check.detail);
        }
        if report.companions.is_empty() {
            println!("  companions: none found on PATH");
            println!(
                "  In the SDK checkout, try `cargo vescpkg --local fob --help` or `cargo vescpkg --local keel --help`."
            );
        } else {
            let names = report
                .companions
                .iter()
                .map(|c| c.namespace.as_str())
                .collect::<Vec<_>>()
                .join(", ");
            println!("  companions: {names}");
        }
        match &report.project {
            Some(project) => {
                println!(
                    "  workspace: {} ({} packages)",
                    project.workspace_root, project.package_count
                );
                if let Some(package) = &project.current_package {
                    println!("  current package: {package}");
                } else if let Some(package) = &project.sole_package {
                    println!("  sole package: {package}");
                } else {
                    println!(
                        "  current package: none selected; pass -p <NAME> for package commands"
                    );
                }
                if let Some(source) = &project.sdk_source {
                    println!("  SDK source: {source}");
                }
            }
            None => {
                if let Some(error) = &report.project_error {
                    println!("  Cargo project: unavailable ({error})");
                } else {
                    println!(
                        "  Cargo project: none found here; run doctor from a package or workspace to show project details"
                    );
                }
            }
        }
        for remediation in &report.remediation {
            println!("  remediation: {remediation}");
        }
        for warning in &report.warnings {
            println!("  {warning}");
        }
    }

    if report.ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn collect_report(path_env: Option<&OsStr>) -> DoctorReport {
    let checks = vec![
        probe_command("rustc", &["--version"], true),
        probe_command("cargo", &["--version"], true),
        probe_arm_target(),
        probe_command("arm-none-eabi-gcc", &["--version"], true),
        probe_command("arm-none-eabi-objdump", &["--version"], true),
        probe_command("rust-objcopy", &["--version"], true),
        probe_command("arm-none-eabi-size", &["--version"], false),
        probe_libclang(std::env::var_os("LIBCLANG_PATH").as_deref()),
    ];
    let discovery = extensions::discover(path_env);
    let companions = discovery
        .companions
        .into_iter()
        .map(|companion| CompanionSummary {
            namespace: companion.namespace,
            path: companion.active.map(|p| p.display().to_string()),
        })
        .collect();
    let ok = checks.iter().all(|check| !check.required || check.ok);
    let (project, project_error) = collect_project(std::env::current_dir().ok().as_deref());
    let remediation = collect_remediation(&checks, project.as_ref());
    DoctorReport {
        ok,
        arm_target: ARM_TARGET,
        checks,
        companions,
        project,
        project_error,
        remediation,
        warnings: discovery.warnings,
    }
}

fn collect_remediation(checks: &[ToolCheck], project: Option<&ProjectSummary>) -> Vec<String> {
    let mut hints = Vec::new();
    if checks.iter().all(|check| !check.required || check.ok) {
        return hints;
    }
    if let Some(root) = std::env::var_os("DEVENV_ROOT").filter(|root| !root.is_empty()) {
        hints.push(format!(
            "DEVENV_ROOT is set to {}. Check that this is the intended checkout, then retry `cargo vescpkg doctor`.",
            root.to_string_lossy()
        ));
    } else if project.map_or_else(
        || {
            std::env::current_dir()
                .is_ok_and(|cwd| cwd.ancestors().any(|dir| dir.join("devenv.nix").is_file()))
        },
        |p| Path::new(&p.workspace_root).join("devenv.nix").is_file(),
    ) {
        hints.push("From the workspace, run `devenv shell -- cargo vescpkg doctor` to check the project's tools.".to_owned());
    }
    for check in checks.iter().filter(|check| check.required && !check.ok) {
        let hint = match check.name {
            "rust-target-thumbv7em-none-eabihf" => {
                "Add the thumbv7em-none-eabihf target to your Rust toolchain."
            }
            "rust-objcopy" => "Install cargo-binutils and the llvm-tools-preview component.",
            "arm-none-eabi-gcc" | "arm-none-eabi-objdump" => {
                "Add the Arm GNU embedded toolchain's bin directory to PATH."
            }
            _ => "Check that Rust and Cargo are on PATH.",
        };
        if !hints.iter().any(|existing| existing == hint) {
            hints.push(hint.to_owned());
        }
    }
    hints
}

fn collect_project(cwd: Option<&Path>) -> (Option<ProjectSummary>, Option<String>) {
    let Some(cwd) = cwd else {
        return (None, Some("could not read current directory".to_owned()));
    };
    let Some(current_manifest) = cwd
        .ancestors()
        .map(|dir| dir.join("Cargo.toml"))
        .find(|path| path.is_file())
    else {
        return (None, None);
    };
    let mut command = MetadataCommand::new();
    command.current_dir(cwd).no_deps();
    command.other_options(vec!["--offline".into()]);
    match command.exec() {
        Ok(metadata) => {
            let members = metadata.workspace_packages();
            let current_manifest = current_manifest.canonicalize().ok();
            let current_package = current_manifest.as_ref().and_then(|manifest| {
                members.iter().copied().find(|package| {
                    package.manifest_path.canonicalize().ok().as_ref() == Some(manifest)
                })
            });
            let eligible = crate::build::eligible_vescpkg_packages(&members);
            let sole_package = match (members.as_slice(), current_package, eligible.as_slice()) {
                ([only], _, _) => Some(*only),
                (_, None, [only]) => Some(*only),
                _ => None,
            };
            let selected = current_package.or(sole_package);
            let sdk_source = selected.and_then(sdk_source);
            (
                Some(ProjectSummary {
                    workspace_root: metadata.workspace_root.to_string(),
                    package_count: members.len(),
                    current_package: current_package.map(package_label),
                    sole_package: sole_package.map(package_label),
                    sdk_source,
                }),
                None,
            )
        }
        Err(error) => (None, Some(error.to_string())),
    }
}

fn package_label(package: &Package) -> String {
    format!("{} {}", package.name, package.version)
}

fn sdk_source(package: &Package) -> Option<String> {
    let mut sdk_dependencies = package
        .dependencies
        .iter()
        .filter(|dependency| {
            matches!(
                dependency.name.as_str(),
                "vescpkg-rs" | "vescpkg-build-support"
            )
        })
        .map(|dependency| {
            let source = if let Some(path) = &dependency.path {
                format!("path {}", path)
            } else if let Some(source) = &dependency.source {
                source.to_string()
            } else {
                "workspace/local".to_owned()
            };
            format!("{}: {source}", dependency.name)
        })
        .collect::<Vec<_>>();
    sdk_dependencies.sort();
    sdk_dependencies.dedup();
    (!sdk_dependencies.is_empty()).then(|| sdk_dependencies.join(", "))
}

fn probe_command(name: &'static str, args: &[&str], required: bool) -> ToolCheck {
    match Command::new(name).args(args).output() {
        Ok(output) if output.status.success() => {
            let stdout = String::from_utf8_lossy(&output.stdout);
            let first_line = stdout
                .lines()
                .find(|line| !line.trim().is_empty())
                .unwrap_or("available")
                .trim()
                .to_owned();
            ToolCheck {
                name,
                required,
                ok: true,
                path: find_command_path(name).map(|path| path.display().to_string()),
                detail: first_line,
            }
        }
        Ok(output) => {
            let stderr = String::from_utf8_lossy(&output.stderr).trim().to_owned();
            ToolCheck {
                name,
                required,
                ok: false,
                path: find_command_path(name).map(|path| path.display().to_string()),
                detail: if stderr.is_empty() {
                    format!("exited with {}", output.status)
                } else {
                    stderr
                },
            }
        }
        Err(error) => ToolCheck {
            name,
            required,
            ok: false,
            path: find_command_path(name).map(|path| path.display().to_string()),
            detail: error.to_string(),
        },
    }
}

fn find_command_path(name: &str) -> Option<PathBuf> {
    let paths = std::env::var_os("PATH")?;
    let executable = format!("{name}{}", std::env::consts::EXE_SUFFIX);
    std::env::split_paths(&paths)
        .map(|directory| directory.join(&executable))
        .find(|candidate| extensions::is_executable_file(candidate))
}

fn is_libclang_library(path: &Path) -> bool {
    let Some(name) = path.file_name().and_then(OsStr::to_str) else {
        return false;
    };
    // Exclude LLVM's static archives and the separate libclang-cpp library.
    let candidate = matches!(name, "libclang.dylib" | "libclang.dll" | "clang.dll")
        || name.split_once(".so").is_some_and(|(stem, suffix)| {
            let version = |s: &str| !s.is_empty() && s.split('.').all(|n| n.parse::<u32>().is_ok());
            (stem == "libclang" || stem.strip_prefix("libclang-").is_some_and(version))
                && (suffix.is_empty() || suffix.strip_prefix('.').is_some_and(version))
        });
    candidate && path.is_file()
}

fn probe_libclang(path: Option<&OsStr>) -> ToolCheck {
    let Some(path) = path else {
        return ToolCheck {
            name: "libclang",
            required: false,
            ok: false,
            path: None,
            detail: "LIBCLANG_PATH is unset. If bindgen cannot find libclang, set it to the shared library or its directory.".to_owned(),
        };
    };

    let path = Path::new(path);
    let library_found = is_libclang_library(path)
        || path.read_dir().is_ok_and(|entries| {
            entries
                .flatten()
                .any(|entry| is_libclang_library(&entry.path()))
        });
    ToolCheck {
        name: "libclang",
        required: false,
        ok: library_found,
        path: Some(path.display().to_string()),
        detail: if library_found {
            "found a shared library candidate. Loadability is not verified.".to_owned()
        } else {
            "Set LIBCLANG_PATH to the libclang shared library or its directory.".to_owned()
        },
    }
}

fn probe_arm_target() -> ToolCheck {
    let output = Command::new("rustc")
        .args(["--print", "target-libdir", "--target", ARM_TARGET])
        .output();
    match output {
        Ok(output) if output.status.success() => {
            let libdir = PathBuf::from(String::from_utf8_lossy(&output.stdout).trim());
            let has_core = libdir.is_dir()
                && std::fs::read_dir(&libdir)
                    .ok()
                    .into_iter()
                    .flatten()
                    .flatten()
                    .any(|entry| {
                        entry
                            .file_name()
                            .to_str()
                            .is_some_and(|name| name.starts_with("libcore-"))
                    });
            if has_core {
                ToolCheck {
                    name: "rust-target-thumbv7em-none-eabihf",
                    required: true,
                    ok: true,
                    path: find_command_path("rustc").map(|path| path.display().to_string()),
                    detail: libdir.display().to_string(),
                }
            } else {
                ToolCheck {
                    name: "rust-target-thumbv7em-none-eabihf",
                    required: true,
                    ok: false,
                    path: find_command_path("rustc").map(|path| path.display().to_string()),
                    detail: format!(
                        "libcore missing in {}; install target `{ARM_TARGET}`",
                        libdir.display()
                    ),
                }
            }
        }
        Ok(output) => ToolCheck {
            name: "rust-target-thumbv7em-none-eabihf",
            required: true,
            ok: false,
            path: find_command_path("rustc").map(|path| path.display().to_string()),
            detail: String::from_utf8_lossy(&output.stderr).trim().to_owned(),
        },
        Err(error) => ToolCheck {
            name: "rust-target-thumbv7em-none-eabihf",
            required: true,
            ok: false,
            path: find_command_path("rustc").map(|path| path.display().to_string()),
            detail: error.to_string(),
        },
    }
}

#[cfg(test)]
mod tests {
    use std::fs;

    use super::{collect_project, collect_report, probe_libclang};

    #[test]
    fn project_summary_reports_workspace_package_and_local_sdk_source() {
        let root = tempfile::tempdir().expect("temporary project root");
        fs::create_dir(root.path().join("src")).unwrap();
        fs::write(root.path().join("src/lib.rs"), "").unwrap();
        let sdk = root.path().join("sdk");
        fs::create_dir_all(sdk.join("vescpkg-rs/src")).expect("SDK crate directory");
        fs::write(
            sdk.join("Cargo.toml"),
            "[workspace]\nmembers = [\"vescpkg-rs\"]\nresolver = \"3\"\n",
        )
        .expect("SDK workspace manifest");
        fs::write(
            sdk.join("vescpkg-rs/Cargo.toml"),
            "[package]\nname = \"vescpkg-rs\"\nversion = \"0.1.0\"\nedition = \"2024\"\n",
        )
        .expect("SDK crate manifest");
        fs::write(sdk.join("vescpkg-rs/src/lib.rs"), "").expect("SDK crate source");
        fs::write(
            root.path().join("Cargo.toml"),
            "[package]\nname = \"standalone-demo\"\nversion = \"0.2.0\"\nedition = \"2024\"\n\n[dependencies]\nvescpkg-rs = { path = \"sdk/vescpkg-rs\" }\n",
        )
        .expect("package manifest");

        let (project, error) = collect_project(Some(root.path()));
        let project = project.unwrap_or_else(|| panic!("missing project summary: {error:?}"));
        assert!(error.is_none());
        assert_eq!(project.package_count, 1);
        assert_eq!(
            project.current_package.as_deref(),
            Some("standalone-demo 0.2.0")
        );
        assert_eq!(
            project.sole_package.as_deref(),
            Some("standalone-demo 0.2.0")
        );
        assert!(
            project
                .sdk_source
                .as_deref()
                .is_some_and(|source| source.contains("vescpkg-rs: path "))
        );
    }

    #[test]
    fn virtual_workspace_selects_sole_vescpkg_member_and_reports_total_count() {
        let root = tempfile::tempdir().expect("temporary project root");
        fs::write(
            root.path().join("Cargo.toml"),
            "[workspace]\nmembers = [\"vesc-app\", \"helper\"]\nexclude = [\"sdk/vescpkg-rs\"]\nresolver = \"3\"\n",
        )
        .expect("workspace manifest");
        let sdk = root.path().join("sdk/vescpkg-rs");
        fs::create_dir_all(sdk.join("src")).expect("SDK crate source directory");
        fs::write(
            sdk.join("Cargo.toml"),
            "[package]\nname = \"vescpkg-rs\"\nversion = \"0.1.0\"\nedition = \"2024\"\n",
        )
        .expect("SDK crate manifest");
        fs::write(sdk.join("src/lib.rs"), "").expect("SDK crate source");
        for (name, vescpkg) in [("vesc-app", true), ("helper", false)] {
            let package = root.path().join(name);
            fs::create_dir_all(package.join("src")).expect("member source directory");
            let metadata = if vescpkg {
                "\n[package.metadata.vescpkg]\n"
            } else {
                ""
            };
            let dependency = if vescpkg {
                "\n[dependencies]\nvescpkg-rs = { path = \"../sdk/vescpkg-rs\" }\n"
            } else {
                ""
            };
            fs::write(
                package.join("Cargo.toml"),
                format!(
                    "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\n{metadata}{dependency}"
                ),
            )
            .expect("member manifest");
            fs::write(package.join("src/lib.rs"), "").expect("member source");
        }
        let (project, error) = collect_project(Some(root.path()));
        let project = project.unwrap_or_else(|| panic!("missing project summary: {error:?}"));
        assert_eq!(project.package_count, 2);
        assert_eq!(project.current_package, None);
        assert_eq!(project.sole_package.as_deref(), Some("vesc-app 0.1.0"));
        assert!(
            project
                .sdk_source
                .as_deref()
                .is_some_and(|source| source.contains("vescpkg-rs: path ")),
            "missing selected SDK source: {project:?}"
        );
    }

    #[test]
    fn missing_cargo_project_is_nonfatal() {
        let root = tempfile::tempdir().expect("temporary non-project directory");
        let (project, error) = collect_project(Some(root.path()));
        assert!(project.is_none());
        assert!(error.is_none());
    }

    #[test]
    fn malformed_cargo_manifest_error_is_preserved() {
        let root = tempfile::tempdir().expect("temporary project root");
        fs::write(root.path().join("Cargo.toml"), "[package\nmalformed").unwrap();
        let (project, error) = collect_project(Some(root.path()));
        assert!(project.is_none());
        assert!(error.is_some(), "malformed manifest error was hidden");
    }

    #[test]
    fn libclang_check_reports_unset_and_checks_explicit_path_without_claiming_loadability() {
        use std::ffi::OsStr;

        let unset = probe_libclang(None);
        assert!(!unset.required && !unset.ok);
        assert!(unset.detail.contains("LIBCLANG_PATH"));

        let root = tempfile::tempdir().expect("temporary library directory");
        for name in ["libclangAST.a", "libclang-cpp.so", "libclang.txt"] {
            fs::write(root.path().join(name), "").unwrap();
        }
        assert!(!probe_libclang(Some(root.path().as_os_str())).ok);
        for name in [
            "libclang-18.so.1",
            "libclang.so.17",
            "libclang.dll",
            "clang.dll",
        ] {
            let library = root.path().join(name);
            fs::write(&library, "").unwrap();
            assert!(probe_libclang(Some(library.as_os_str())).ok, "{name}");
            fs::remove_file(library).unwrap();
        }
        fs::write(root.path().join("libclang.dylib"), "not a real library")
            .expect("candidate library file");
        let found = probe_libclang(Some(OsStr::new(root.path())));
        assert!(found.ok);
        assert!(!found.required);
        assert!(found.detail.contains("Loadability is not verified"));

        let missing = root.path().join("missing");
        let missing = probe_libclang(Some(missing.as_os_str()));
        assert!(!missing.ok);
        assert!(!missing.required);
    }

    #[test]
    fn doctor_report_succeeds_in_configured_dev_environment() {
        let report = collect_report(std::env::var_os("PATH").as_deref());
        assert!(report.ok, "doctor checks should pass: {report:#?}");
        assert!(
            report
                .checks
                .iter()
                .any(|c| c.name == "rust-target-thumbv7em-none-eabihf" && c.ok)
        );
        assert!(
            report
                .checks
                .iter()
                .any(|c| c.name == "arm-none-eabi-gcc" && c.ok)
        );
    }
}
