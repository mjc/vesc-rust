//! Workspace Cargo task runner replacing `Makefile` and shell helper scripts.

use std::collections::BTreeSet;
use std::env;
use std::ffi::{OsStr, OsString};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::{SystemTime, UNIX_EPOCH};

const ARM_TARGET: &str = "thumbv7em-none-eabihf";
const CLIPPY_FLAGS: &[&str] = &["-D", "warnings"];
const CLIPPY_PEDANTIC_FLAGS: &[&str] = &["-D", "warnings", "-W", "clippy::pedantic"];
const PEDANTIC_PACKAGES: &[&str] = &[
    "hk32f030m",
    "refloat-protocol",
    "vesc-protocol",
    "vescpkg-derive",
    "float-out-boy-protocol",
    "keel-protocol",
    "keel-core",
    "keel-sim",
    "vescpkg-build-support",
    "vescpkg-rs-sys",
    "vescpkg-rs-units",
    "vescpkg-rs",
    "vescpkg-client",
    "vescpkg-fob",
    "vesc-ui-schema",
    "qml-components",
    "vesc-ui-macros",
    "vesc-example-alloc-smoke",
    "vesc-example-control-loop-smoke",
    "vesc-example-float-out-boy",
];
const NO_DEPS_PEDANTIC_PACKAGES: &[&str] = &["keel", "vescpkg-keel", "vesc-ui-codegen"];
const LCM_FW_STACK_PACKAGES: &[&str] = &[
    "hk32f030m",
    "refloat-protocol",
    "lcm-protocol",
    "lcm-core",
    "lcm-fw",
];
const ARM_CLIPPY_PACKAGES: &[&str] = &[
    "vesc-example-alloc-smoke",
    "vesc-example-control-loop-smoke",
    "keel",
    "vesc-example-float-out-boy",
    "lcm-bridge",
];
const SAFE_EXAMPLES: &[&str] = &[
    "examples/alloc-smoke",
    "examples/control-loop-smoke",
    "crates/keel",
    "examples/float-out-boy",
];
const PACKAGING_EXAMPLES: &[&str] = &[
    "vesc-example-float-out-boy",
    "vesc-example-alloc-smoke",
    "vesc-example-control-loop-smoke",
    "keel",
    "lcm-bridge",
];

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let result = parse_args(&args).and_then(|task| match task {
        Task::Help => {
            print_usage();
            Ok(())
        }
        task => execute_task(task),
    });

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("xtask error: {error}");
            ExitCode::from(1)
        }
    }
}

fn print_usage() {
    println!(
        "\
Usage: cargo xtask <TASK> [ARGS...]

Tasks:
  check                        fmt, clippy, workspace tests, and doc-test (default)
  check-full                   check, arm-gates, safe-example-check, release/feature tests, doc-all
  pre-commit                   fast staged-diff gate (fmt, targeted clippy/tests, relevant safety audits)
  fmt                          cargo fmt --all --check
  clippy                       pedantic, target, ARM, and workspace clippy checks
  clippy-pedantic              clippy::pedantic across core crates and examples
  vescpkg-rs-sys-target-check  verify zero normal deps and thumbv7em check
  thumb-dispatch-smoke         lower thumbv7em bitcode and verify VescIf dispatch offsets
  lcm                          build, audit, and report budgets for pintv and adv2,bench-ota
  lcm-build [--board B] [--bench-ota] [--out-dir DIR]
                               build and audit lcm-loader, lcm-a, and lcm-b for one board profile
  lcm-ota --slot <0|1> --version <N> --factory <PATH> [--board B] [--ble-name NAME] [--bench-ota] [--dry-run]
                               build, audit, and OTA-update an inactive LCM slot over BLE
  lcm-size                     link all six Cortex-M0 LCM profiles against budget.ld
  arm-gates                    all ARM target checks, thumb smoke, and representative package builds
  arm-noalloc-check            check vescpkg-rs without default features on thumbv7em
  arm-clippy                   pedantic clippy for vescpkg-rs-sys and release ARM examples
  arm-math-check               check vescpkg-rs --features math on thumbv7em
  arm-alloc-check              check vescpkg-rs --features alloc on thumbv7em
  arm-alloc-math-check         check vescpkg-rs --features 'alloc math' on thumbv7em
  arm-embedded-hal-check       check vescpkg-rs --features embedded-hal on thumbv7em
  safe-example-check           verify safe examples deny/forbid unsafe and avoid -sys
  fob-elf-audit [ELF]          run Float Out Boy ARM ELF section, builtin, and stack audit
  fob-contact-replay [ARGS...] replay Profile 2 54 B CCM dumps or lossless JSON/bin fixtures
  fob-contact-score [ARGS...]  score one or more fob-contact-log CSV captures against Phase 2 gates
  test                         cargo nextest run --workspace --features test-support
  release-eeprom-test          release EEPROM lock regression test
  math-test                    vescpkg-rs math feature test suite
  alloc-math-test              vescpkg-rs alloc+math feature test suite
  embedded-hal-test            vescpkg-rs embedded-hal feature test suite
  doc-test                     cargo test --doc --workspace
  doc-all                      cargo doc --workspace --all-features --no-deps
  package                      check + build and audit Float Out Boy .vescpkg
  package-only                 build and audit Float Out Boy .vescpkg without running check
  package-examples             build all representative example packages
  fob-production-loc [ARGS...] count Float Out Boy production Rust LOC via tools/fob-production-rust
  deploy [-p PKG] [--device N|--address A]  build and deploy a package (default: vesc-example-float-out-boy)
  clean                        cargo clean"
    );
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SimpleTask {
    Fmt,
    ArmNoallocCheck,
    ArmMathCheck,
    ArmAllocCheck,
    ArmAllocMathCheck,
    ArmEmbeddedHalCheck,
    Test,
    ReleaseEepromTest,
    MathTest,
    AllocMathTest,
    EmbeddedHalTest,
    DocTest,
    DocAll,
    PackageOnly,
    Clean,
}

impl SimpleTask {
    fn cargo_args(self) -> &'static [&'static str] {
        match self {
            Self::Fmt => &["fmt", "--all", "--check"],
            Self::ArmNoallocCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
            ],
            Self::ArmMathCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "math",
            ],
            Self::ArmAllocCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "alloc",
            ],
            Self::ArmAllocMathCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "alloc math",
            ],
            Self::ArmEmbeddedHalCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "embedded-hal",
            ],
            Self::Test => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "--workspace",
                "--features",
                "test-support",
            ],
            Self::ReleaseEepromTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vesc-example-float-out-boy",
                "--release",
                "--features",
                "test-support",
                "-E",
                "test(flywheel_and_handtest_restore_claim_eeprom_read_lock)",
            ],
            Self::MathTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vescpkg-rs",
                "--features",
                "test-support math",
            ],
            Self::AllocMathTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vescpkg-rs",
                "--features",
                "test-support alloc math",
            ],
            Self::EmbeddedHalTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vescpkg-rs",
                "--features",
                "test-support embedded-hal",
            ],
            Self::DocTest => &["test", "--doc", "--workspace"],
            Self::DocAll => &[
                "doc",
                "--workspace",
                "--exclude",
                "lcm-fw",
                "--all-features",
                "--no-deps",
            ],
            Self::PackageOnly => &[
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "build",
                "-p",
                "vesc-example-float-out-boy",
            ],
            Self::Clean => &["clean"],
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
enum DeployTarget {
    Auto,
    Profile(String),
    Device(String),
    Address(String),
    DeviceAndAddress { device: String, address: String },
    Usb,
    Port(String),
}

#[derive(Debug, PartialEq, Eq)]
struct DeployInvocation {
    package: Option<String>,
    target: DeployTarget,
    forwarded_args: Vec<String>,
    show_help_or_version: bool,
}

#[derive(Debug, PartialEq, Eq)]
enum Task {
    Help,
    Simple(SimpleTask),
    Check,
    CheckFull,
    PreCommit,
    Clippy,
    ClippyPedantic,
    VescpkgRsSysTargetCheck,
    ThumbDispatchSmoke,
    ArmGates,
    LcmSize,
    Lcm,
    LcmBuild(LcmBuildInvocation),
    LcmOta(LcmOtaInvocation),
    ArmClippy,
    SafeExampleCheck,
    FobElfAudit(Option<PathBuf>),
    FobContactReplay(Vec<String>),
    FobContactScore(Vec<String>),
    Package,
    PackageExamples,
    FobProductionLoc(Vec<String>),
    Deploy(DeployInvocation),
}

fn parse_args(args: &[String]) -> Result<Task, String> {
    let (name, rest) = match args.split_first() {
        None => return Ok(Task::Check),
        Some((name, rest)) => (name.as_str(), rest),
    };
    match name {
        "-h" | "--help" | "help" => Ok(Task::Help),
        "fmt" => no_args(name, rest, Task::Simple(SimpleTask::Fmt)),
        "arm-noalloc-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmNoallocCheck)),
        "arm-math-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmMathCheck)),
        "arm-alloc-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmAllocCheck)),
        "arm-alloc-math-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmAllocMathCheck)),
        "arm-embedded-hal-check" => {
            no_args(name, rest, Task::Simple(SimpleTask::ArmEmbeddedHalCheck))
        }
        "test" => no_args(name, rest, Task::Simple(SimpleTask::Test)),
        "release-eeprom-test" => no_args(name, rest, Task::Simple(SimpleTask::ReleaseEepromTest)),
        "math-test" => no_args(name, rest, Task::Simple(SimpleTask::MathTest)),
        "alloc-math-test" => no_args(name, rest, Task::Simple(SimpleTask::AllocMathTest)),
        "embedded-hal-test" => no_args(name, rest, Task::Simple(SimpleTask::EmbeddedHalTest)),
        "doc-test" => no_args(name, rest, Task::Simple(SimpleTask::DocTest)),
        "doc-all" => no_args(name, rest, Task::Simple(SimpleTask::DocAll)),
        "package-only" => no_args(name, rest, Task::Simple(SimpleTask::PackageOnly)),
        "clean" => no_args(name, rest, Task::Simple(SimpleTask::Clean)),
        "check" => no_args(name, rest, Task::Check),
        "check-full" => no_args(name, rest, Task::CheckFull),
        "pre-commit" => no_args(name, rest, Task::PreCommit),
        "clippy" => no_args(name, rest, Task::Clippy),
        "clippy-pedantic" => no_args(name, rest, Task::ClippyPedantic),
        "vescpkg-rs-sys-target-check" => no_args(name, rest, Task::VescpkgRsSysTargetCheck),
        "thumb-dispatch-smoke" => no_args(name, rest, Task::ThumbDispatchSmoke),
        "lcm" => no_args(name, rest, Task::Lcm),
        "lcm-build" => parse_lcm_build(rest).map(Task::LcmBuild),
        "lcm-ota" => parse_lcm_ota(rest).map(Task::LcmOta),
        "lcm-size" => no_args(name, rest, Task::LcmSize),
        "arm-gates" => no_args(name, rest, Task::ArmGates),
        "arm-clippy" => no_args(name, rest, Task::ArmClippy),
        "safe-example-check" => no_args(name, rest, Task::SafeExampleCheck),
        "fob-elf-audit" => match rest {
            [] => Ok(Task::FobElfAudit(None)),
            [path] => Ok(Task::FobElfAudit(Some(PathBuf::from(path)))),
            _ => Err("usage: cargo xtask fob-elf-audit [ELF_PATH]".to_owned()),
        },
        "fob-contact-replay" => Ok(Task::FobContactReplay(rest.to_vec())),
        "fob-contact-score" => Ok(Task::FobContactScore(rest.to_vec())),
        "package" => no_args(name, rest, Task::Package),
        "package-examples" => no_args(name, rest, Task::PackageExamples),
        "fob-production-loc" => Ok(Task::FobProductionLoc(rest.to_vec())),
        "deploy" => parse_deploy(rest).map(Task::Deploy),
        other => Err(format!(
            "unknown xtask `{other}` (run `cargo xtask --help`)"
        )),
    }
}

fn no_args(name: &str, rest: &[String], task: Task) -> Result<Task, String> {
    match rest {
        [] => Ok(task),
        _ => Err(format!(
            "task `{name}` does not accept extra arguments: {rest:?}"
        )),
    }
}

fn parse_deploy(rest: &[String]) -> Result<DeployInvocation, String> {
    let mut package = None;
    let mut target = DeployTarget::Auto;
    let mut forwarded_args = Vec::new();
    let mut show_help_or_version = false;
    let mut args = rest.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--" => {
                forwarded_args.push(arg.clone());
                forwarded_args.extend(args.by_ref().cloned());
                break;
            }
            "-h" | "--help" | "-V" | "--version" => {
                show_help_or_version = true;
                forwarded_args.push(arg.clone());
            }
            "-p" | "--package" => {
                let value = next_deploy_value(&mut args, arg)?;
                package = Some(value.clone());
                forwarded_args.extend([arg.clone(), value]);
            }
            "--device-profile" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Profile(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--device" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Device(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--address" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Address(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--usb" => {
                target = set_deploy_target(target, DeployTarget::Usb)?;
                forwarded_args.push(arg.clone());
            }
            "--port" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Port(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--manifest-path" | "--target" | "--profile" | "--features" => {
                let value = next_deploy_value(&mut args, arg)?;
                forwarded_args.extend([arg.clone(), value]);
            }
            _ if arg.starts_with("--package=") => {
                package = Some(value_after_equals(arg, "--package")?);
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--device-profile=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Profile(value_after_equals(arg, "--device-profile")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--device=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Device(value_after_equals(arg, "--device")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--address=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Address(value_after_equals(arg, "--address")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--port=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Port(value_after_equals(arg, "--port")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("-p") => {
                if let Some(pkg) = arg.strip_prefix("-p") {
                    package = Some(pkg.to_owned());
                }
                forwarded_args.push(arg.clone());
            }
            _ => forwarded_args.push(arg.clone()),
        }
    }
    Ok(DeployInvocation {
        package,
        target,
        forwarded_args,
        show_help_or_version,
    })
}

fn next_deploy_value<'a>(
    args: &mut impl Iterator<Item = &'a String>,
    flag: &str,
) -> Result<String, String> {
    match args.next() {
        Some(value) => Ok(value.clone()),
        None => Err(format!("missing value for `{flag}`")),
    }
}

fn value_after_equals(arg: &str, flag: &str) -> Result<String, String> {
    match arg.split_once('=') {
        Some((_, value)) if !value.is_empty() => Ok(value.to_owned()),
        _ => Err(format!("missing value for `{flag}`")),
    }
}

fn set_deploy_target(current: DeployTarget, next: DeployTarget) -> Result<DeployTarget, String> {
    match (current, next) {
        (DeployTarget::Auto, next) => Ok(next),
        (DeployTarget::Device(device), DeployTarget::Address(address))
        | (DeployTarget::Address(address), DeployTarget::Device(device)) => {
            Ok(DeployTarget::DeviceAndAddress { device, address })
        }
        _ => Err("deploy target flags cannot be combined".to_owned()),
    }
}

fn execute_task(task: Task) -> Result<(), String> {
    match task {
        Task::Help => {
            print_usage();
            Ok(())
        }
        Task::Simple(SimpleTask::DocAll) => run_doc_all(&repo_root()?),
        Task::Simple(simple) => cargo_status(&repo_root()?, simple.cargo_args()),
        Task::Check => run_check(&repo_root()?),
        Task::CheckFull => run_check_full(&repo_root()?),
        Task::PreCommit => run_pre_commit(&repo_root()?),
        Task::Clippy => run_clippy(&repo_root()?),
        Task::ClippyPedantic => run_clippy_pedantic(&repo_root()?),
        Task::VescpkgRsSysTargetCheck => run_vescpkg_rs_sys_target_check(&repo_root()?),
        Task::ThumbDispatchSmoke => run_thumb_dispatch_smoke(&repo_root()?),
        Task::Lcm => run_lcm(&repo_root()?),
        Task::LcmBuild(invocation) => run_lcm_build(&repo_root()?, &invocation),
        Task::LcmOta(invocation) => run_lcm_ota(&repo_root()?, &invocation),
        Task::LcmSize => run_lcm_size(&repo_root()?),
        Task::ArmGates => run_arm_gates(&repo_root()?),
        Task::ArmClippy => run_arm_clippy(&repo_root()?),
        Task::SafeExampleCheck => run_safe_example_check(&repo_root()?),
        Task::FobElfAudit(path) => run_fob_elf_audit(&repo_root()?, path),
        Task::FobContactReplay(args) => run_vescpkg_fob(&repo_root()?, "contact-replay", &args),
        Task::FobContactScore(args) => run_vescpkg_fob(&repo_root()?, "contact-score", &args),
        Task::Package => {
            run_check(&repo_root()?)?;
            cargo_status(&repo_root()?, SimpleTask::PackageOnly.cargo_args())
        }
        Task::PackageExamples => run_package_examples(&repo_root()?),
        Task::FobProductionLoc(args) => run_fob_production_loc(&repo_root()?, &args),
        Task::Deploy(invocation) => run_deploy(&repo_root()?, invocation),
    }
}

fn repo_root() -> Result<PathBuf, String> {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .ok_or_else(|| "failed to resolve repository root from CARGO_MANIFEST_DIR".to_owned())
}

fn cargo_program() -> OsString {
    env::var_os("CARGO").unwrap_or_else(|| OsString::from("cargo"))
}

fn run_check(root: &Path) -> Result<(), String> {
    cargo_status(root, SimpleTask::Fmt.cargo_args())?;
    run_clippy(root)?;
    cargo_status(root, SimpleTask::Test.cargo_args())?;
    cargo_status(root, SimpleTask::DocTest.cargo_args())
}

fn run_check_full(root: &Path) -> Result<(), String> {
    run_check(root)?;
    run_arm_gates_inner(root, false)?;
    run_safe_example_check(root)?;
    cargo_status(
        root,
        &["test", "--locked", "-p", "lcm-fw", "--features", "emulator"],
    )?;
    cargo_status(root, SimpleTask::ReleaseEepromTest.cargo_args())?;
    cargo_status(root, SimpleTask::MathTest.cargo_args())?;
    cargo_status(root, SimpleTask::AllocMathTest.cargo_args())?;
    cargo_status(root, SimpleTask::EmbeddedHalTest.cargo_args())?;
    run_doc_all(root)
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct WorkspaceMember {
    dir: String,
    name: String,
    has_test_support: bool,
}

#[derive(Debug, Default, PartialEq, Eq)]
struct PreCommitPlan {
    touched_packages: BTreeSet<String>,
    touched_lcm_fw_stack: bool,
    touched_safe_example: bool,
    touched_vescpkg_rs_sys: bool,
    touched_root_workspace: bool,
}

fn parse_workspace_member_dirs(cargo_toml: &str) -> Vec<String> {
    let mut dirs = Vec::new();
    let mut in_members = false;
    for raw_line in cargo_toml.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        if !in_members {
            if line.starts_with("members") && line.contains('[') {
                in_members = true;
            }
            continue;
        }
        if line.starts_with(']') {
            break;
        }
        if let Some(start) = line.find('"')
            && let Some(end) = line[start + 1..].find('"')
        {
            let dir = &line[start + 1..start + 1 + end];
            if !dir.is_empty() {
                dirs.push(dir.to_owned());
            }
        }
    }
    dirs
}

fn parse_member_manifest(dir: String, cargo_toml: &str) -> Option<WorkspaceMember> {
    let mut section = "";
    let mut name = None;
    let mut has_test_support = false;
    for raw_line in cargo_toml.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            section = line;
            continue;
        }
        if section == "[package]"
            && name.is_none()
            && let Some(rest) = line.strip_prefix("name")
            && let Some((_, val)) = rest.split_once('=')
        {
            let trimmed = val.trim();
            if let Some(stripped) = trimmed.strip_prefix('"').and_then(|s| s.strip_suffix('"')) {
                name = Some(stripped.to_owned());
            }
        } else if section == "[features]"
            && let Some((key, _)) = line.split_once('=')
            && key.trim() == "test-support"
        {
            has_test_support = true;
        }
    }
    Some(WorkspaceMember {
        dir,
        name: name?,
        has_test_support,
    })
}

fn load_workspace_members(root: &Path) -> Result<Vec<WorkspaceMember>, String> {
    let root_toml = fs::read_to_string(root.join("Cargo.toml"))
        .map_err(|e| format!("read root Cargo.toml: {e}"))?;
    let mut members = Vec::new();
    for dir in parse_workspace_member_dirs(&root_toml) {
        let manifest_path = root.join(&dir).join("Cargo.toml");
        let manifest = fs::read_to_string(&manifest_path)
            .map_err(|e| format!("read {}: {e}", manifest_path.display()))?;
        if let Some(member) = parse_member_manifest(dir, &manifest) {
            members.push(member);
        }
    }
    Ok(members)
}

fn is_code_affecting_path(path: &str) -> bool {
    let lower = path.to_ascii_lowercase();
    !(lower.ends_with(".md") || lower.ends_with(".txt") || lower.ends_with(".svg"))
}

fn plan_pre_commit(staged_paths: &[String], members: &[WorkspaceMember]) -> PreCommitPlan {
    let mut plan = PreCommitPlan::default();
    for path in staged_paths {
        let normalized = path.trim_start_matches("./");
        if matches!(
            normalized,
            "Cargo.toml" | "Cargo.lock" | "devenv.nix" | ".githooks/pre-commit"
        ) {
            plan.touched_root_workspace = true;
        }
        if SAFE_EXAMPLES
            .iter()
            .any(|dir| normalized == *dir || normalized.starts_with(&format!("{dir}/")))
        {
            plan.touched_safe_example = true;
        }
        if !is_code_affecting_path(normalized) {
            continue;
        }
        let matched = members
            .iter()
            .filter(|m| normalized == m.dir || normalized.starts_with(&format!("{}/", m.dir)))
            .max_by_key(|m| m.dir.len());
        if let Some(member) = matched {
            plan.touched_packages.insert(member.name.clone());
        }
    }
    plan.touched_lcm_fw_stack = plan
        .touched_packages
        .iter()
        .any(|p| LCM_FW_STACK_PACKAGES.contains(&p.as_str()));
    plan.touched_vescpkg_rs_sys = plan.touched_packages.contains("vescpkg-rs-sys");
    plan
}

fn staged_git_paths(root: &Path) -> Result<Vec<String>, String> {
    let output = Command::new("git")
        .current_dir(root)
        .args(["diff", "--cached", "--name-only", "--diff-filter=ACMRD"])
        .output()
        .map_err(|e| format!("failed to run git diff --cached: {e}"))?;
    if !output.status.success() {
        return Err(format!("git diff --cached failed with {}", output.status));
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    Ok(stdout
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .map(ToOwned::to_owned)
        .collect())
}

fn run_pre_commit(root: &Path) -> Result<(), String> {
    cargo_status(root, SimpleTask::Fmt.cargo_args())?;

    let staged = staged_git_paths(root)?;
    let members = load_workspace_members(root)?;
    let plan = plan_pre_commit(&staged, &members);

    if plan.touched_packages.is_empty() {
        if plan.touched_root_workspace {
            cargo_status(
                root,
                &[
                    "clippy",
                    "-p",
                    "xtask",
                    "--all-targets",
                    "--",
                    "-D",
                    "warnings",
                ],
            )?;
            cargo_status(
                root,
                &[
                    "nextest",
                    "run",
                    "--no-pager",
                    "--failure-output",
                    "immediate-final",
                    "-p",
                    "xtask",
                ],
            )?;
        }
        return Ok(());
    }

    let mut pedantic = Vec::new();
    let mut no_deps_pedantic = Vec::new();
    let mut standard = Vec::new();
    let mut touched_lcm_fw = false;

    for pkg in &plan.touched_packages {
        if pkg == "lcm-fw" {
            touched_lcm_fw = true;
        } else if PEDANTIC_PACKAGES.contains(&pkg.as_str()) {
            pedantic.push(pkg.as_str());
        } else if NO_DEPS_PEDANTIC_PACKAGES.contains(&pkg.as_str()) {
            no_deps_pedantic.push(pkg.as_str());
        } else {
            standard.push(pkg.as_str());
        }
    }

    if !pedantic.is_empty() {
        let mut args = vec!["clippy"];
        for pkg in &pedantic {
            args.push("-p");
            args.push(pkg);
        }
        args.extend_from_slice(&["--all-targets", "--all-features", "--"]);
        args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
        cargo_status(root, &args)?;
    }

    if !no_deps_pedantic.is_empty() {
        let mut args = vec!["clippy"];
        for pkg in &no_deps_pedantic {
            args.push("-p");
            args.push(pkg);
        }
        args.extend_from_slice(&["--all-targets", "--all-features", "--no-deps", "--"]);
        args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
        cargo_status(root, &args)?;
    }

    if !standard.is_empty() {
        let mut args = vec!["clippy"];
        for pkg in &standard {
            args.push("-p");
            args.push(pkg);
        }
        args.extend_from_slice(&["--all-targets", "--all-features", "--"]);
        args.extend_from_slice(CLIPPY_FLAGS);
        cargo_status(root, &args)?;
    }

    if touched_lcm_fw {
        let mut args = vec!["clippy", "-p", "lcm-fw", "--all-targets", "--"];
        args.extend_from_slice(CLIPPY_FLAGS);
        cargo_status(root, &args)?;
        let mut arm_args = vec![
            "clippy",
            "-p",
            "lcm-fw",
            "--target",
            "thumbv6m-none-eabi",
            "--features",
            "pintv",
            "--",
        ];
        arm_args.extend_from_slice(CLIPPY_FLAGS);
        cargo_status(root, &arm_args)?;
    }

    if plan.touched_packages.contains("hk32f030m") {
        let mut arm_args = vec![
            "clippy",
            "-p",
            "hk32f030m",
            "--target",
            "thumbv6m-none-eabi",
            "--",
        ];
        arm_args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
        cargo_status(root, &arm_args)?;
    }

    if plan.touched_vescpkg_rs_sys {
        run_vescpkg_rs_sys_target_check(root)?;
    }
    if plan.touched_safe_example {
        run_safe_example_check(root)?;
    }

    let mut with_test_support = Vec::new();
    let mut without_test_support = Vec::new();
    for pkg in &plan.touched_packages {
        let has_ts = members
            .iter()
            .find(|m| m.name == *pkg)
            .is_some_and(|m| m.has_test_support);
        if has_ts {
            with_test_support.push(pkg.as_str());
        } else {
            without_test_support.push(pkg.as_str());
        }
    }

    if !with_test_support.is_empty() {
        let mut args = vec![
            "nextest",
            "run",
            "--no-pager",
            "--failure-output",
            "immediate-final",
        ];
        for pkg in &with_test_support {
            args.push("-p");
            args.push(pkg);
        }
        args.extend_from_slice(&["--features", "test-support"]);
        cargo_status(root, &args)?;
    }

    if !without_test_support.is_empty() {
        let mut args = vec![
            "nextest",
            "run",
            "--no-pager",
            "--failure-output",
            "immediate-final",
        ];
        for pkg in &without_test_support {
            args.push("-p");
            args.push(pkg);
        }
        cargo_status(root, &args)?;
    }

    if plan.touched_lcm_fw_stack {
        run_lcm(root)?;
    }

    Ok(())
}

fn run_doc_all(root: &Path) -> Result<(), String> {
    cargo_status(root, SimpleTask::DocAll.cargo_args())?;
    cargo_status(root, &["doc", "-p", "lcm-fw", "--no-deps"])
}

fn run_clippy(root: &Path) -> Result<(), String> {
    run_clippy_pedantic(root)?;
    run_vescpkg_rs_sys_target_check(root)?;
    run_arm_clippy(root)?;
    // Skip crates already checked above under `-W clippy::pedantic` so we don't
    // re-lint them with different flags and bust Cargo's clippy cache.
    let mut args = vec!["clippy", "--workspace", "--exclude", "lcm-fw"];
    for package in PEDANTIC_PACKAGES
        .iter()
        .chain(NO_DEPS_PEDANTIC_PACKAGES.iter())
    {
        args.push("--exclude");
        args.push(package);
    }
    args.extend_from_slice(&["--all-targets", "--all-features", "--"]);
    args.extend_from_slice(CLIPPY_FLAGS);
    cargo_status(root, &args)?;
    let mut lcm_args = vec!["clippy", "-p", "lcm-fw", "--all-targets", "--"];
    lcm_args.extend_from_slice(CLIPPY_FLAGS);
    cargo_status(root, &lcm_args)
}

fn run_clippy_pedantic(root: &Path) -> Result<(), String> {
    let mut args = vec!["clippy"];
    for package in PEDANTIC_PACKAGES {
        args.push("-p");
        args.push(package);
    }
    args.extend_from_slice(&["--all-targets", "--all-features", "--"]);
    args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &args)?;

    // Keel's build script and vescpkg-keel's release integration tests depend
    // on cargo-vescpkg. Check those crates with `--no-deps` so the host CLI's
    // legacy audit modules keep their existing workspace lint policy.
    let mut no_deps = vec!["clippy"];
    for package in NO_DEPS_PEDANTIC_PACKAGES {
        no_deps.push("-p");
        no_deps.push(package);
    }
    no_deps.extend_from_slice(&["--all-targets", "--all-features", "--no-deps", "--"]);
    no_deps.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &no_deps)?;

    // `--all-features` enables `alloc`, so also check the supported host test
    // helpers without it; conditional imports can otherwise escape this gate.
    let mut host_args = vec![
        "clippy",
        "-p",
        "vescpkg-rs",
        "--all-targets",
        "--no-default-features",
        "--features",
        "test-support",
        "--",
    ];
    host_args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &host_args)
}

fn run_vescpkg_rs_sys_target_check(root: &Path) -> Result<(), String> {
    let tree = cargo_output(
        root,
        &[
            "tree",
            "-p",
            "vescpkg-rs-sys",
            "--edges",
            "normal",
            "--no-default-features",
            "--prefix",
            "none",
        ],
    )?;
    let line_count = tree.lines().filter(|line| !line.trim().is_empty()).count();
    if line_count != 1 {
        return Err(format!(
            "vescpkg-rs-sys must have no normal dependencies, found {line_count} dependency lines:\n{tree}"
        ));
    }

    cargo_status(
        root,
        &[
            "check",
            "-p",
            "vescpkg-rs-sys",
            "--target",
            ARM_TARGET,
            "--no-default-features",
        ],
    )
}

fn run_arm_clippy(root: &Path) -> Result<(), String> {
    let mut sys_args = vec![
        "clippy",
        "-p",
        "vescpkg-rs-sys",
        "--target",
        ARM_TARGET,
        "--no-default-features",
        "--",
    ];
    sys_args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &sys_args)?;

    let mut hk32_args = vec![
        "clippy",
        "-p",
        "hk32f030m",
        "--target",
        "thumbv6m-none-eabi",
        "--",
    ];
    hk32_args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &hk32_args)?;

    for package in ARM_CLIPPY_PACKAGES {
        let mut args = vec![
            "clippy",
            "-p",
            package,
            "--bin",
            package,
            "--release",
            "--target",
            ARM_TARGET,
        ];
        if matches!(*package, "keel" | "lcm-bridge") {
            // Keep host packaging and non-pedantic protocol deps out of the ARM lint group.
            args.push("--no-deps");
        }
        args.push("--");
        args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
        cargo_status(root, &args)?;
    }
    Ok(())
}

fn lcm_target_dir(root: &Path, target_dir: Option<&OsStr>) -> PathBuf {
    target_dir.map_or_else(|| root.join("target"), |dir| root.join(dir))
}

fn run_lcm_size(root: &Path) -> Result<(), String> {
    const TARGET: &str = "thumbv6m-none-eabi";
    let target_dir = lcm_target_dir(root, env::var_os("CARGO_TARGET_DIR").as_deref());
    let elf = target_dir.join(TARGET).join("release/lcm-size");
    for board in ["pintv", "xrv", "gtv", "adv-p42a", "adv-dg40", "adv2"] {
        eprintln!("Checking LCM budget for {board}");
        command_status(
            Command::new(cargo_program())
                .current_dir(root)
                .args([
                    "build",
                    "--locked",
                    "--release",
                    "-p",
                    "lcm-fw",
                    "--bin",
                    "lcm-size",
                    "--target",
                    TARGET,
                    "--no-default-features",
                    "--features",
                    board,
                    "--target-dir",
                ])
                .arg(&target_dir),
        )?;
        command_status(
            Command::new("arm-none-eabi-size")
                .current_dir(root)
                .arg(&elf),
        )?;
    }
    Ok(())
}

fn verify_elf_pt_load_bounds(
    elf_bytes: &[u8],
    name: &str,
    flash_start: u32,
    flash_end: u32,
    allow_sram_vma: bool,
) -> Result<(), String> {
    const PT_LOAD: u32 = 1;
    const SRAM_START: u32 = 0x2000_0000;
    const SRAM_END: u32 = 0x2000_0800;

    if elf_bytes.len() < 52 || &elf_bytes[0..4] != b"\x7fELF" {
        return Err(format!("{name}: invalid ELF header"));
    }
    if elf_bytes[4] != 1 || elf_bytes[5] != 1 {
        return Err(format!("{name}: expected 32-bit little-endian ELF"));
    }
    let read_u16 = |off: usize| -> Result<u16, String> {
        let bytes: [u8; 2] = elf_bytes
            .get(off..off + 2)
            .ok_or_else(|| format!("{name}: truncated ELF at offset {off}"))?
            .try_into()
            .map_err(|_| format!("{name}: invalid u16 slice"))?;
        Ok(u16::from_le_bytes(bytes))
    };
    let read_u32 = |off: usize| -> Result<u32, String> {
        let bytes: [u8; 4] = elf_bytes
            .get(off..off + 4)
            .ok_or_else(|| format!("{name}: truncated ELF at offset {off}"))?
            .try_into()
            .map_err(|_| format!("{name}: invalid u32 slice"))?;
        Ok(u32::from_le_bytes(bytes))
    };

    let phoff = read_u32(28)? as usize;
    let phentsize = usize::from(read_u16(42)?);
    let phnum = usize::from(read_u16(44)?);
    if phentsize < 32 || phnum == 0 {
        return Err(format!(
            "{name}: unexpected program header table (phentsize={phentsize}, phnum={phnum})"
        ));
    }

    let mut load_count = 0usize;
    for idx in 0..phnum {
        let base = phoff
            .checked_add(idx * phentsize)
            .ok_or_else(|| format!("{name}: program header offset overflow"))?;
        let p_type = read_u32(base)?;
        if p_type != PT_LOAD {
            continue;
        }
        let p_vaddr = read_u32(base + 8)?;
        let p_paddr = read_u32(base + 12)?;
        let p_filesz = read_u32(base + 16)?;
        let p_memsz = read_u32(base + 20)?;
        if p_filesz == 0 && p_memsz == 0 {
            continue;
        }
        load_count += 1;
        if p_filesz > 0 {
            let p_end = p_paddr
                .checked_add(p_filesz)
                .ok_or_else(|| format!("{name}: PT_LOAD[{idx}] LMA overflow"))?;
            if p_paddr < flash_start || p_end > flash_end {
                return Err(format!(
                    "{name}: PT_LOAD[{idx}] LMA {p_paddr:#010x}..{p_end:#010x} escapes allowed main flash {flash_start:#010x}..{flash_end:#010x}"
                ));
            }
        }
        if p_memsz > 0 {
            let v_end = p_vaddr
                .checked_add(p_memsz)
                .ok_or_else(|| format!("{name}: PT_LOAD[{idx}] VMA overflow"))?;
            let in_flash = p_vaddr >= flash_start && v_end <= flash_end;
            let in_sram = allow_sram_vma && p_vaddr >= SRAM_START && v_end <= SRAM_END;
            if !in_flash && !in_sram {
                return Err(format!(
                    "{name}: PT_LOAD[{idx}] VMA {p_vaddr:#010x}..{v_end:#010x} escapes allowed region"
                ));
            }
        }
    }
    if load_count == 0 {
        return Err(format!("{name}: no non-empty PT_LOAD segments found"));
    }
    Ok(())
}

const FORBIDDEN_LCM_SYMBOLS: &[&str] = &[
    "u32_div_rem",
    "__aeabi_uidiv",
    "__aeabi_uidivmod",
    "__aeabi_idiv",
    "__aeabi_idivmod",
    "__aeabi_uldivmod",
    "__aeabi_ldivmod",
    "memcmp",
    "bcmp",
    "slice_index_fail",
    "panic",
    "panic_explicit",
    "panic_nounwind",
    "panic_bounds_check",
    "panic_fmt",
];

fn normalize_demangled_symbol(symbol: &str) -> &str {
    let mut normalized = symbol.trim();
    loop {
        let mut stripped = false;
        for marker in [".llvm.", ".constprop.", ".cold."] {
            if let Some((prefix, _)) = normalized.rsplit_once(marker) {
                normalized = prefix;
                stripped = true;
                break;
            }
        }
        if !stripped {
            break;
        }
    }
    if let Some((prefix, hash)) = normalized.rsplit_once("::h")
        && hash.len() == 16
        && hash.bytes().all(|b| b.is_ascii_hexdigit())
    {
        return prefix;
    }
    normalized
}

fn is_forbidden_lcm_symbol(normalized: &str) -> bool {
    let tail = normalized.rsplit("::").next().unwrap_or(normalized);
    normalized.contains("::panicking::")
        || tail.starts_with("panic_const_")
        || tail.starts_with("panic_nounwind")
        || FORBIDDEN_LCM_SYMBOLS.contains(&tail)
        || FORBIDDEN_LCM_SYMBOLS.contains(&normalized)
}

#[cfg(test)]
fn find_forbidden_lcm_symbols(nm_output: &str) -> Vec<String> {
    let mut found = Vec::new();
    for line in nm_output.lines() {
        let trimmed = line.trim_start();
        let Some((_addr, rest)) = trimmed.split_once(char::is_whitespace) else {
            continue;
        };
        let rest = rest.trim_start();
        let Some((_kind, rest)) = rest.split_once(char::is_whitespace) else {
            continue;
        };
        let symbol = rest.trim();
        if symbol.is_empty() {
            continue;
        }
        let normalized = normalize_demangled_symbol(symbol);
        if is_forbidden_lcm_symbol(normalized) {
            found.push(symbol.to_owned());
        }
    }
    found
}

fn audit_lcm_nm_output(nm_output: &str, name: &str) -> Result<(), String> {
    let mut defined_count = 0usize;
    let mut has_reset = false;
    let mut forbidden = Vec::new();
    for line in nm_output.lines() {
        let trimmed = line.trim_start();
        let Some((_addr, rest)) = trimmed.split_once(char::is_whitespace) else {
            continue;
        };
        let rest = rest.trim_start();
        let Some((_kind, rest)) = rest.split_once(char::is_whitespace) else {
            continue;
        };
        let symbol = rest.trim();
        if symbol.is_empty() {
            continue;
        }
        defined_count += 1;
        let normalized = normalize_demangled_symbol(symbol);
        let tail = normalized.rsplit("::").next().unwrap_or(normalized);
        if normalized == "Reset" || tail == "Reset" {
            has_reset = true;
        }
        if is_forbidden_lcm_symbol(normalized) {
            forbidden.push(symbol.to_owned());
        }
    }
    if defined_count == 0 {
        return Err(format!(
            "{name}: arm-none-eabi-nm returned zero defined symbols (empty or stripped ELF?)"
        ));
    }
    if !has_reset {
        return Err(format!(
            "{name}: missing required `Reset` entry symbol in arm-none-eabi-nm output"
        ));
    }
    if !forbidden.is_empty() {
        return Err(format!(
            "{name}: forbidden symbol(s) linked into Cortex-M0 ELF: {}",
            forbidden.join(", ")
        ));
    }
    Ok(())
}

fn verify_lcm_forbidden_symbols(elf: &Path, name: &str) -> Result<(), String> {
    let output = Command::new("arm-none-eabi-nm")
        .args(["-C", "--defined-only"])
        .arg(elf)
        .output()
        .map_err(|e| format!("run arm-none-eabi-nm on {}: {e}", elf.display()))?;
    if !output.status.success() {
        return Err(format!(
            "arm-none-eabi-nm failed on {} (status {})",
            elf.display(),
            output.status
        ));
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    audit_lcm_nm_output(&stdout, name)
}

const LCM_TARGET: &str = "thumbv6m-none-eabi";
const LCM_LOADER_LIMIT: u64 = 8_160;
const LCM_APP_LIMIT: u64 = 3_968;
const LCM_RAMCODE_LIMIT: usize = 256;
const LCM_DEFAULT_BLE_NAME: &str = "VESC BLE UART";
const LCM_INLINE_THRESHOLD_ARG: &str = "-Cllvm-args=-inline-threshold=40";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LcmBoard {
    Pintv,
    Adv2,
}

impl LcmBoard {
    fn parse(value: &str) -> Result<Self, String> {
        match value {
            "pintv" => Ok(Self::Pintv),
            "adv2" => Ok(Self::Adv2),
            other => Err(format!(
                "invalid LCM board `{other}` (expected `pintv` or `adv2`)"
            )),
        }
    }

    fn features(self, bench_ota: bool) -> &'static str {
        // `lcm-loader`, `lcm-a`, and `lcm-b` declare `required-features = ["pintv"]`
        // in `crates/lcm-fw/Cargo.toml`; adding `adv2` switches `SelectedBoard`
        // to `lcm_core::Adv2`.
        match (self, bench_ota) {
            (Self::Pintv, false) => "pintv",
            (Self::Pintv, true) => "pintv,bench-ota",
            (Self::Adv2, false) => "pintv,adv2",
            (Self::Adv2, true) => "pintv,adv2,bench-ota",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct LcmProfile {
    board: LcmBoard,
    bench_ota: bool,
}

impl LcmProfile {
    const PINTV: Self = Self {
        board: LcmBoard::Pintv,
        bench_ota: false,
    };
    const ADV2_BENCH_OTA: Self = Self {
        board: LcmBoard::Adv2,
        bench_ota: true,
    };

    fn label(self) -> &'static str {
        match (self.board, self.bench_ota) {
            (LcmBoard::Pintv, false) => "pintv",
            (LcmBoard::Pintv, true) => "pintv,bench-ota",
            (LcmBoard::Adv2, false) => "adv2",
            (LcmBoard::Adv2, true) => "adv2,bench-ota",
        }
    }

    fn features(self) -> &'static str {
        self.board.features(self.bench_ota)
    }

    fn target_subdir(self) -> Option<&'static str> {
        match (self.board, self.bench_ota) {
            // Keep default `target/thumbv6m-none-eabi/release/lcm-*.bin` as `pintv`.
            (LcmBoard::Pintv, false) => None,
            (LcmBoard::Pintv, true) => Some("lcm-profiles/pintv-bench-ota"),
            (LcmBoard::Adv2, false) => Some("lcm-profiles/adv2"),
            (LcmBoard::Adv2, true) => Some("lcm-profiles/adv2-bench-ota"),
        }
    }

    fn build_target_dir(self, base_target_dir: &Path) -> PathBuf {
        match self.target_subdir() {
            Some(subdir) => base_target_dir.join(subdir),
            None => base_target_dir.to_path_buf(),
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
struct LcmBuildInvocation {
    board: LcmBoard,
    bench_ota: bool,
    out_dir: Option<PathBuf>,
}

#[derive(Debug, PartialEq, Eq)]
struct LcmOtaInvocation {
    board: LcmBoard,
    slot: u8,
    version: u32,
    factory: PathBuf,
    ble_name: String,
    bench_ota: bool,
    dry_run: bool,
}

fn parse_lcm_build(rest: &[String]) -> Result<LcmBuildInvocation, String> {
    let mut board = LcmBoard::Pintv;
    let mut bench_ota = false;
    let mut out_dir = None;
    let mut args = rest.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--board" => {
                let value = next_deploy_value(&mut args, arg)?;
                board = LcmBoard::parse(&value)?;
            }
            "--bench-ota" => bench_ota = true,
            "--out-dir" => {
                let value = next_deploy_value(&mut args, arg)?;
                out_dir = Some(PathBuf::from(value));
            }
            _ if arg.starts_with("--board=") => {
                let value = value_after_equals(arg, "--board")?;
                board = LcmBoard::parse(&value)?;
            }
            _ if arg.starts_with("--out-dir=") => {
                let value = value_after_equals(arg, "--out-dir")?;
                out_dir = Some(PathBuf::from(value));
            }
            other => {
                return Err(format!(
                    "unknown argument `{other}` for `cargo xtask lcm-build`"
                ));
            }
        }
    }
    Ok(LcmBuildInvocation {
        board,
        bench_ota,
        out_dir,
    })
}

fn parse_lcm_slot(value: &str) -> Result<u8, String> {
    match value {
        "0" => Ok(0),
        "1" => Ok(1),
        other => Err(format!("invalid --slot `{other}` (expected `0` or `1`)")),
    }
}

fn parse_lcm_version(value: &str) -> Result<u32, String> {
    let version = value
        .parse::<u32>()
        .map_err(|_| format!("invalid --version `{value}` (expected integer >= 1)"))?;
    if version == 0 {
        return Err("invalid --version `0` (must be >= 1)".to_owned());
    }
    Ok(version)
}

fn parse_lcm_ota(rest: &[String]) -> Result<LcmOtaInvocation, String> {
    let mut board = LcmBoard::Adv2;
    let mut slot = None;
    let mut version = None;
    let mut factory = None;
    let mut ble_name = LCM_DEFAULT_BLE_NAME.to_owned();
    let mut bench_ota = false;
    let mut dry_run = false;
    let mut args = rest.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--board" => {
                let value = next_deploy_value(&mut args, arg)?;
                board = LcmBoard::parse(&value)?;
            }
            "--slot" => {
                let value = next_deploy_value(&mut args, arg)?;
                slot = Some(parse_lcm_slot(&value)?);
            }
            "--version" => {
                let value = next_deploy_value(&mut args, arg)?;
                version = Some(parse_lcm_version(&value)?);
            }
            "--factory" => {
                let value = next_deploy_value(&mut args, arg)?;
                factory = Some(PathBuf::from(value));
            }
            "--ble-name" => {
                let value = next_deploy_value(&mut args, arg)?;
                if value.is_empty() {
                    return Err("value for `--ble-name` cannot be empty".to_owned());
                }
                ble_name = value;
            }
            "--bench-ota" => bench_ota = true,
            "--dry-run" => dry_run = true,
            _ if arg.starts_with("--board=") => {
                let value = value_after_equals(arg, "--board")?;
                board = LcmBoard::parse(&value)?;
            }
            _ if arg.starts_with("--slot=") => {
                let value = value_after_equals(arg, "--slot")?;
                slot = Some(parse_lcm_slot(&value)?);
            }
            _ if arg.starts_with("--version=") => {
                let value = value_after_equals(arg, "--version")?;
                version = Some(parse_lcm_version(&value)?);
            }
            _ if arg.starts_with("--factory=") => {
                let value = value_after_equals(arg, "--factory")?;
                factory = Some(PathBuf::from(value));
            }
            _ if arg.starts_with("--ble-name=") => {
                ble_name = value_after_equals(arg, "--ble-name")?;
            }
            other => {
                return Err(format!(
                    "unknown argument `{other}` for `cargo xtask lcm-ota`"
                ));
            }
        }
    }
    let slot = slot.ok_or_else(|| "missing required `--slot <0|1>`".to_owned())?;
    let version = version.ok_or_else(|| "missing required `--version <u32>`".to_owned())?;
    let factory = factory.ok_or_else(|| "missing required `--factory <path>`".to_owned())?;
    Ok(LcmOtaInvocation {
        board,
        slot,
        version,
        factory,
        ble_name,
        bench_ota,
        dry_run,
    })
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct LcmBinaryArtifact {
    name: &'static str,
    elf_path: PathBuf,
    bin_path: PathBuf,
    bytes: u64,
    sha256: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct LcmProfileBuild {
    profile: LcmProfile,
    loader: LcmBinaryArtifact,
    app_a: LcmBinaryArtifact,
    app_b: LcmBinaryArtifact,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct LcmProfileBudget {
    profile: String,
    loader_bytes: u64,
    ramcode_bytes: Option<usize>,
    app_a_bytes: u64,
    app_b_bytes: u64,
    stack_loader_main: Option<usize>,
    stack_maintenance: Option<usize>,
    stack_run_app: Option<usize>,
}

fn format_commas(value: u64) -> String {
    let digits = value.to_string();
    let mut out = String::with_capacity(digits.len() + digits.len() / 3);
    for (idx, ch) in digits.chars().enumerate() {
        if idx > 0 && (digits.len() - idx).is_multiple_of(3) {
            out.push(',');
        }
        out.push(ch);
    }
    out
}

fn format_size_with_headroom(bytes: u64, limit: u64) -> String {
    if bytes <= limit {
        format!(
            "{} B (+{} B)",
            format_commas(bytes),
            format_commas(limit - bytes)
        )
    } else {
        format!(
            "{} B (-{} B)",
            format_commas(bytes),
            format_commas(bytes - limit)
        )
    }
}

fn format_ramcode_with_headroom(bytes: Option<usize>, limit: usize) -> String {
    match bytes {
        Some(value) => format_size_with_headroom(value as u64, limit as u64),
        None => "n/a".to_owned(),
    }
}

fn format_stack_cell(bytes: Option<usize>) -> String {
    match bytes {
        Some(value) => format!("{} B", format_commas(value as u64)),
        None => "inlined".to_owned(),
    }
}

fn format_lcm_budget_table(rows: &[LcmProfileBudget]) -> String {
    let headers = [
        "Profile".to_owned(),
        format!("Loader ({} B)", format_commas(LCM_LOADER_LIMIT)),
        format!(".ramcode ({LCM_RAMCODE_LIMIT} B)"),
        format!("App A ({} B)", format_commas(LCM_APP_LIMIT)),
        format!("App B ({} B)", format_commas(LCM_APP_LIMIT)),
        "Stack (loader / maint / app)".to_owned(),
    ];
    let formatted_rows: Vec<[String; 6]> = rows
        .iter()
        .map(|row| {
            [
                row.profile.clone(),
                format_size_with_headroom(row.loader_bytes, LCM_LOADER_LIMIT),
                format_ramcode_with_headroom(row.ramcode_bytes, LCM_RAMCODE_LIMIT),
                format_size_with_headroom(row.app_a_bytes, LCM_APP_LIMIT),
                format_size_with_headroom(row.app_b_bytes, LCM_APP_LIMIT),
                format!(
                    "{} / {} / {}",
                    format_stack_cell(row.stack_loader_main),
                    format_stack_cell(row.stack_maintenance),
                    format_stack_cell(row.stack_run_app),
                ),
            ]
        })
        .collect();
    let mut widths = [0usize; 6];
    for col in 0..6 {
        widths[col] = headers[col].len();
        for row in &formatted_rows {
            widths[col] = widths[col].max(row[col].len());
        }
    }
    let sep_len: usize = widths.iter().sum::<usize>() + 2 * 5;
    let mut out = String::new();
    out.push_str("LCM Flash & Stack Budget Summary\n");
    push_table_row(&mut out, &headers, &widths);
    out.push_str(&"-".repeat(sep_len));
    out.push('\n');
    for row in &formatted_rows {
        push_table_row(&mut out, row, &widths);
    }
    out
}

fn push_table_row(out: &mut String, cols: &[String; 6], widths: &[usize; 6]) {
    for col in 0..6 {
        if col > 0 {
            out.push_str("  ");
        }
        out.push_str(&cols[col]);
        if col < 5 {
            let pad = widths[col].saturating_sub(cols[col].len());
            for _ in 0..pad {
                out.push(' ');
            }
        }
    }
    out.push('\n');
}

fn parse_ramcode_size(size_a_output: &str) -> Option<usize> {
    for line in size_a_output.lines() {
        let mut parts = line.split_whitespace();
        if parts.next() == Some(".ramcode")
            && let Some(size_str) = parts.next()
            && let Ok(size) = size_str.parse::<usize>()
        {
            return Some(size);
        }
    }
    None
}

fn is_rust_hash_segment(segment: &str) -> bool {
    let Some(hex) = segment.strip_prefix('h') else {
        return false;
    };
    hex.len() >= 8 && hex.bytes().all(|b| b.is_ascii_hexdigit())
}

fn header_symbol_matches(header_line: &str, target: &str) -> bool {
    let trimmed = header_line.trim();
    let Some(start) = trimmed.rfind('<') else {
        return false;
    };
    let Some(rest) = trimmed.get(start + 1..) else {
        return false;
    };
    let Some(symbol) = rest.strip_suffix(">:") else {
        return false;
    };
    let symbol = symbol.split(".llvm.").next().unwrap_or(symbol);
    let mut parts: Vec<&str> = symbol.split("::").collect();
    if let Some(last) = parts.last()
        && is_rust_hash_segment(last)
    {
        parts.pop();
    }
    parts.last().copied() == Some(target)
}

fn strip_disasm_instruction(line: &str) -> Option<&str> {
    let no_comment = line
        .split(';')
        .next()
        .unwrap_or(line)
        .split('@')
        .next()
        .unwrap_or(line)
        .split("//")
        .next()
        .unwrap_or(line);
    let (_, after_addr) = no_comment.split_once(':')?;
    // In `arm-none-eabi-objdump -d`, columns are `<addr>:\t<hex words>\t<insn>`.
    // Prefer tab splitting when available; fall back to skipping 1-2 hex tokens.
    if after_addr.contains('\t') {
        let mut fields = after_addr
            .split('\t')
            .map(str::trim)
            .filter(|s| !s.is_empty());
        let first = fields.next()?;
        let is_hex_bytes = first
            .split_whitespace()
            .all(|tok| !tok.is_empty() && tok.bytes().all(|b| b.is_ascii_hexdigit()));
        if is_hex_bytes {
            let rest_start = after_addr.find(first)? + first.len();
            let insn = after_addr.get(rest_start..)?.trim();
            return (!insn.is_empty()).then_some(insn);
        }
    }
    let mut remaining = after_addr.trim_start();
    let mut skipped_hex = 0usize;
    while skipped_hex < 2 {
        let Some((tok, tail)) = remaining.split_once(char::is_whitespace) else {
            break;
        };
        if (tok.len() == 4 || tok.len() == 8) && tok.bytes().all(|b| b.is_ascii_hexdigit()) {
            remaining = tail.trim_start();
            skipped_hex += 1;
        } else {
            break;
        }
    }
    let insn = remaining.trim();
    (!insn.is_empty()).then_some(insn)
}

fn parse_register_list_count(insn: &str) -> Option<usize> {
    let open = insn.find('{')?;
    let close = insn.find('}')?;
    if close <= open {
        return None;
    }
    let body = insn.get(open + 1..close)?;
    let mut count = 0usize;
    for item in body.split(',') {
        let reg = item.trim();
        if reg.is_empty() {
            continue;
        }
        if let Some((start, end)) = reg.split_once('-') {
            let start_num = start
                .trim()
                .strip_prefix('r')
                .and_then(|s| s.parse::<usize>().ok());
            let end_num = end
                .trim()
                .strip_prefix('r')
                .and_then(|s| s.parse::<usize>().ok());
            match (start_num, end_num) {
                (Some(s), Some(e)) if e >= s => count += e - s + 1,
                _ => return None,
            }
        } else {
            count += 1;
        }
    }
    Some(count)
}

fn parse_sub_sp_immediate(operands: &str) -> Option<usize> {
    let first_op = operands.split(',').next()?.trim();
    if first_op != "sp" {
        return None;
    }
    let (_, after_hash) = operands.split_once('#')?;
    let token = after_hash
        .split(|ch: char| ch.is_whitespace() || ch == ',')
        .next()?
        .trim();
    if let Some(hex) = token
        .strip_prefix("0x")
        .or_else(|| token.strip_prefix("0X"))
    {
        usize::from_str_radix(hex, 16).ok()
    } else {
        token.parse::<usize>().ok()
    }
}

fn is_high_or_sp_reg(reg: &str) -> bool {
    let r = reg.trim().to_ascii_lowercase();
    r == "r8"
        || r == "r9"
        || r == "r10"
        || r == "r11"
        || r == "r12"
        || r == "sl"
        || r == "fp"
        || r == "ip"
        || r == "sp"
}

fn parse_thumb_stack_frame(disassembly: &str, function_name: &str) -> Option<usize> {
    let mut in_func = false;
    let mut frame_bytes = 0usize;
    let mut saw_alloc = false;

    for line in disassembly.lines() {
        let trimmed = line.trim();
        if !in_func {
            if header_symbol_matches(trimmed, function_name) {
                in_func = true;
            }
            continue;
        }
        if trimmed.is_empty() || (trimmed.ends_with(">:") && trimmed.contains('<')) {
            break;
        }
        let Some(insn) = strip_disasm_instruction(line) else {
            continue;
        };
        let (mnemonic, operands) = match insn.split_once(char::is_whitespace) {
            Some((m, rest)) => (m.trim().to_ascii_lowercase(), rest.trim()),
            None => (insn.to_ascii_lowercase(), ""),
        };
        if mnemonic == "push" || mnemonic == "push.w" {
            if let Some(regs) = parse_register_list_count(operands) {
                frame_bytes = frame_bytes.saturating_add(regs.saturating_mul(4));
                saw_alloc = true;
                continue;
            }
            break;
        }
        if (mnemonic == "sub" || mnemonic == "sub.w")
            && let Some(imm) = parse_sub_sp_immediate(operands)
        {
            frame_bytes = frame_bytes.saturating_add(imm);
            saw_alloc = true;
            continue;
        }
        if mnemonic == "mov"
            && let Some((_, src)) = operands.split_once(',')
            && is_high_or_sp_reg(src)
        {
            continue;
        }
        if mnemonic == "add" && operands.starts_with("r7, sp") {
            continue;
        }
        if mnemonic == "nop" {
            continue;
        }
        if saw_alloc
            || mnemonic == "pop"
            || mnemonic == "pop.w"
            || mnemonic == "bx"
            || mnemonic == "bl"
            || mnemonic == "blx"
            || mnemonic == "b"
            || mnemonic.starts_with("b.")
        {
            break;
        }
    }

    in_func.then_some(frame_bytes)
}

fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a_2f98,
        0x7137_4491,
        0xb5c0_fbcf,
        0xe9b5_dba5,
        0x3956_c25b,
        0x59f1_11f1,
        0x923f_82a4,
        0xab1c_5ed5,
        0xd807_aa98,
        0x1283_5b01,
        0x2431_85be,
        0x550c_7dc3,
        0x72be_5d74,
        0x80de_b1fe,
        0x9bdc_06a7,
        0xc19b_f174,
        0xe49b_69c1,
        0xefbe_4786,
        0x0fc1_9dc6,
        0x240c_a1cc,
        0x2de9_2c6f,
        0x4a74_84aa,
        0x5cb0_a9dc,
        0x76f9_88da,
        0x983e_5152,
        0xa831_c66d,
        0xb003_27c8,
        0xbf59_7fc7,
        0xc6e0_0bf3,
        0xd5a7_9147,
        0x06ca_6351,
        0x1429_2967,
        0x27b7_0a85,
        0x2e1b_2138,
        0x4d2c_6dfc,
        0x5338_0d13,
        0x650a_7354,
        0x766a_0abb,
        0x81c2_c92e,
        0x9272_2c85,
        0xa2bf_e8a1,
        0xa81a_664b,
        0xc24b_8b70,
        0xc76c_51a3,
        0xd192_e819,
        0xd699_0624,
        0xf40e_3585,
        0x106a_a070,
        0x19a4_c116,
        0x1e37_6c08,
        0x2748_774c,
        0x34b0_bcb5,
        0x391c_0cb3,
        0x4ed8_aa4a,
        0x5b9c_ca4f,
        0x682e_6ff3,
        0x748f_82ee,
        0x78a5_636f,
        0x84c8_7814,
        0x8cc7_0208,
        0x90be_fffa,
        0xa450_6ceb,
        0xbef9_a3f7,
        0xc671_78f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09_e667,
        0xbb67_ae85,
        0x3c6e_f372,
        0xa54f_f53a,
        0x510e_527f,
        0x9b05_688c,
        0x1f83_d9ab,
        0x5be0_cd19,
    ];

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut padded = data.to_vec();
    padded.push(0x80);
    while (padded.len() % 64) != 56 {
        padded.push(0);
    }
    padded.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in padded.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for (slot, word_bytes) in w.iter_mut().take(16).zip(chunk.as_chunks::<4>().0) {
            *slot = u32::from_be_bytes(*word_bytes);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    let mut hex = String::with_capacity(64);
    for word in h {
        for byte in word.to_be_bytes() {
            const HEX: &[u8; 16] = b"0123456789abcdef";
            hex.push(char::from(HEX[usize::from(byte >> 4)]));
            hex.push(char::from(HEX[usize::from(byte & 0x0f)]));
        }
    }
    hex
}

fn ensure_lcm_flash(root: &Path, base_target_dir: &Path) -> Result<PathBuf, String> {
    command_status(
        Command::new(cargo_program())
            .current_dir(root)
            .args(["build", "--locked", "-p", "lcm-flash", "--target-dir"])
            .arg(base_target_dir),
    )?;
    Ok(base_target_dir.join("debug").join("lcm-flash"))
}

fn build_and_audit_lcm_profile(
    root: &Path,
    base_target_dir: &Path,
    lcm_flash: &Path,
    profile: LcmProfile,
) -> Result<LcmProfileBuild, String> {
    let target_dir = profile.build_target_dir(base_target_dir);
    let release_dir = target_dir.join(LCM_TARGET).join("release");
    let features = profile.features();
    let mut built = Vec::with_capacity(3);
    for (name, flash_start, flash_end, allow_sram_vma) in [
        ("lcm-loader", 0x0800_0000u32, 0x0800_1fe0u32, true),
        ("lcm-a", 0x0800_2000u32, 0x0800_2f80u32, false),
        ("lcm-b", 0x0800_3000u32, 0x0800_3f80u32, false),
    ] {
        // Tune inlining only for these final Cortex-M0 binaries. With the pinned
        // toolchain this reduces both flash use and the loader's peak stack.
        command_status(
            Command::new(cargo_program())
                .current_dir(root)
                .args([
                    "rustc",
                    "--locked",
                    "--release",
                    "-p",
                    "lcm-fw",
                    "--target",
                    LCM_TARGET,
                    "--no-default-features",
                    "--features",
                    features,
                    "--bin",
                    name,
                    "--target-dir",
                ])
                .arg(&target_dir)
                .args(["--", LCM_INLINE_THRESHOLD_ARG]),
        )?;
        let elf = release_dir.join(name);
        let elf_bytes = fs::read(&elf).map_err(|e| format!("read {}: {e}", elf.display()))?;
        let label = format!("{name} ({features})");
        verify_elf_pt_load_bounds(&elf_bytes, &label, flash_start, flash_end, allow_sram_vma)?;
        verify_lcm_forbidden_symbols(&elf, &label)?;
        let bin = elf.with_extension("bin");
        command_status(
            Command::new("arm-none-eabi-objcopy")
                .current_dir(root)
                .args(["-O", "binary"])
                .arg(&elf)
                .arg(&bin),
        )?;
        let bin_bytes = fs::read(&bin).map_err(|e| format!("read {}: {e}", bin.display()))?;
        let bytes = bin_bytes.len() as u64;
        let sha256 = sha256_hex(&bin_bytes);
        eprintln!("[{}] {} ({bytes} bytes)", profile.label(), bin.display());
        built.push(LcmBinaryArtifact {
            name,
            elf_path: elf,
            bin_path: bin,
            bytes,
            sha256,
        });
    }

    let mut iter = built.into_iter();
    let loader = iter
        .next()
        .ok_or_else(|| "missing built lcm-loader artifact".to_owned())?;
    let app_a = iter
        .next()
        .ok_or_else(|| "missing built lcm-a artifact".to_owned())?;
    let app_b = iter
        .next()
        .ok_or_else(|| "missing built lcm-b artifact".to_owned())?;

    command_status(
        Command::new(lcm_flash)
            .current_dir(root)
            .arg("audit")
            .arg(&loader.bin_path),
    )?;
    for (bin_path, slot) in [(&app_a.bin_path, "0"), (&app_b.bin_path, "1")] {
        command_status(
            Command::new(lcm_flash)
                .current_dir(root)
                .args(["audit", "--slot", slot])
                .arg(bin_path),
        )?;
    }

    Ok(LcmProfileBuild {
        profile,
        loader,
        app_a,
        app_b,
    })
}

fn collect_lcm_profile_budget(
    root: &Path,
    build: &LcmProfileBuild,
) -> Result<LcmProfileBudget, String> {
    let size_out = command_stdout(
        Command::new("arm-none-eabi-size")
            .current_dir(root)
            .arg("-A")
            .arg(&build.loader.elf_path),
    )?;
    let loader_disasm = command_stdout(
        Command::new("arm-none-eabi-objdump")
            .current_dir(root)
            .args(["-d", "-C"])
            .arg(&build.loader.elf_path),
    )?;
    let app_a_disasm = command_stdout(
        Command::new("arm-none-eabi-objdump")
            .current_dir(root)
            .args(["-d", "-C"])
            .arg(&build.app_a.elf_path),
    )?;
    Ok(LcmProfileBudget {
        profile: build.profile.label().to_owned(),
        loader_bytes: build.loader.bytes,
        ramcode_bytes: parse_ramcode_size(&size_out),
        app_a_bytes: build.app_a.bytes,
        app_b_bytes: build.app_b.bytes,
        stack_loader_main: parse_thumb_stack_frame(&loader_disasm, "loader_main"),
        stack_maintenance: parse_thumb_stack_frame(&loader_disasm, "maintenance"),
        stack_run_app: parse_thumb_stack_frame(&app_a_disasm, "run_app"),
    })
}

fn copy_lcm_bins_to_out_dir(
    build: &LcmProfileBuild,
    out_dir: &Path,
) -> Result<(PathBuf, PathBuf, PathBuf), String> {
    fs::create_dir_all(out_dir)
        .map_err(|e| format!("create output dir `{}`: {e}", out_dir.display()))?;
    let loader_dst = out_dir.join("lcm-loader.bin");
    let app_a_dst = out_dir.join("lcm-a.bin");
    let app_b_dst = out_dir.join("lcm-b.bin");
    for (src, dst) in [
        (&build.loader.bin_path, &loader_dst),
        (&build.app_a.bin_path, &app_a_dst),
        (&build.app_b.bin_path, &app_b_dst),
    ] {
        fs::copy(src, dst)
            .map_err(|e| format!("copy {} -> {}: {e}", src.display(), dst.display()))?;
    }
    Ok((loader_dst, app_a_dst, app_b_dst))
}

fn run_lcm(root: &Path) -> Result<(), String> {
    let base_target_dir = lcm_target_dir(root, env::var_os("CARGO_TARGET_DIR").as_deref());
    let lcm_flash = ensure_lcm_flash(root, &base_target_dir)?;

    // Build `adv2,bench-ota` into its own subdir and `pintv` into the default
    // target dir last so existing callers see `pintv` at `target/.../release/lcm-*.bin`.
    let adv2_build = build_and_audit_lcm_profile(
        root,
        &base_target_dir,
        &lcm_flash,
        LcmProfile::ADV2_BENCH_OTA,
    )?;
    let pintv_build =
        build_and_audit_lcm_profile(root, &base_target_dir, &lcm_flash, LcmProfile::PINTV)?;

    let budgets = vec![
        collect_lcm_profile_budget(root, &pintv_build)?,
        collect_lcm_profile_budget(root, &adv2_build)?,
    ];
    print!("{}", format_lcm_budget_table(&budgets));
    Ok(())
}

fn run_lcm_build(root: &Path, invocation: &LcmBuildInvocation) -> Result<(), String> {
    let base_target_dir = lcm_target_dir(root, env::var_os("CARGO_TARGET_DIR").as_deref());
    let lcm_flash = ensure_lcm_flash(root, &base_target_dir)?;
    let profile = LcmProfile {
        board: invocation.board,
        bench_ota: invocation.bench_ota,
    };
    let build = build_and_audit_lcm_profile(root, &base_target_dir, &lcm_flash, profile)?;
    let copied = match &invocation.out_dir {
        Some(dir) => {
            let resolved = resolve_caller_path(dir)?;
            Some(copy_lcm_bins_to_out_dir(&build, &resolved)?)
        }
        None => None,
    };
    let paths = match copied {
        Some((loader, app_a, app_b)) => [loader, app_a, app_b],
        None => [
            build.loader.bin_path.clone(),
            build.app_a.bin_path.clone(),
            build.app_b.bin_path.clone(),
        ],
    };
    println!(
        "Built LCM profile `{}` (features: {})",
        profile.label(),
        profile.features()
    );
    for (artifact, path) in [
        (&build.loader, &paths[0]),
        (&build.app_a, &paths[1]),
        (&build.app_b, &paths[2]),
    ] {
        println!(
            "  {}: {} ({} bytes, sha256 {})",
            artifact.name,
            path.display(),
            artifact.bytes,
            artifact.sha256
        );
    }
    Ok(())
}

fn build_lcm_ota_args(
    ble_name: &str,
    slot: u8,
    factory: &Path,
    version: u32,
    app_a: &Path,
    app_b: &Path,
) -> Vec<String> {
    // `lcm-flash ota ble` uses `vescpkg_client::DeviceArgs`, whose BLE name flag is `--device`.
    vec![
        "ota".to_owned(),
        "ble".to_owned(),
        "--device".to_owned(),
        ble_name.to_owned(),
        "--slot".to_owned(),
        slot.to_string(),
        factory.display().to_string(),
        version.to_string(),
        app_a.display().to_string(),
        app_b.display().to_string(),
    ]
}

fn format_command_arg(arg: &str) -> String {
    if arg.is_empty()
        || arg
            .chars()
            .any(|ch| ch.is_whitespace() || ch == '"' || ch == '\'' || ch == '\\')
    {
        format!("'{}'", arg.replace('\'', "'\\''"))
    } else {
        arg.to_owned()
    }
}

fn format_lcm_ota_command(lcm_flash: &Path, ota_args: &[String]) -> String {
    let mut parts = Vec::with_capacity(1 + ota_args.len());
    parts.push(format_command_arg(&lcm_flash.display().to_string()));
    parts.extend(ota_args.iter().map(|arg| format_command_arg(arg)));
    parts.join(" ")
}

fn run_lcm_ota(root: &Path, invocation: &LcmOtaInvocation) -> Result<(), String> {
    let base_target_dir = lcm_target_dir(root, env::var_os("CARGO_TARGET_DIR").as_deref());
    let lcm_flash = ensure_lcm_flash(root, &base_target_dir)?;
    let profile = LcmProfile {
        board: invocation.board,
        bench_ota: invocation.bench_ota,
    };
    let build = build_and_audit_lcm_profile(root, &base_target_dir, &lcm_flash, profile)?;
    let factory = resolve_caller_path(&invocation.factory)?;
    let ota_args = build_lcm_ota_args(
        &invocation.ble_name,
        invocation.slot,
        &factory,
        invocation.version,
        &build.app_a.bin_path,
        &build.app_b.bin_path,
    );
    if invocation.dry_run {
        println!("Dry run (no BLE access). Would execute:");
        println!("  {}", format_lcm_ota_command(&lcm_flash, &ota_args));
        println!(
            "  profile: {} (features: {})",
            profile.label(),
            profile.features()
        );
        println!(
            "  lcm-a.bin: {} ({} bytes, sha256 {})",
            build.app_a.bin_path.display(),
            build.app_a.bytes,
            build.app_a.sha256
        );
        println!(
            "  lcm-b.bin: {} ({} bytes, sha256 {})",
            build.app_b.bin_path.display(),
            build.app_b.bytes,
            build.app_b.sha256
        );
        return Ok(());
    }
    command_status(Command::new(&lcm_flash).current_dir(root).args(&ota_args))
}

fn run_arm_gates(root: &Path) -> Result<(), String> {
    run_arm_gates_inner(root, true)
}

fn run_arm_gates_inner(root: &Path, include_clippy: bool) -> Result<(), String> {
    run_lcm(root)?;
    run_lcm_size(root)?;
    if include_clippy {
        run_vescpkg_rs_sys_target_check(root)?;
    }
    run_thumb_dispatch_smoke(root)?;
    cargo_status(root, SimpleTask::ArmNoallocCheck.cargo_args())?;
    if include_clippy {
        run_arm_clippy(root)?;
    }
    cargo_status(root, SimpleTask::ArmMathCheck.cargo_args())?;
    cargo_status(root, SimpleTask::ArmAllocCheck.cargo_args())?;
    cargo_status(root, SimpleTask::ArmAllocMathCheck.cargo_args())?;
    cargo_status(root, SimpleTask::ArmEmbeddedHalCheck.cargo_args())?;
    run_package_examples(root)
}

fn run_package_examples(root: &Path) -> Result<(), String> {
    let target_dir = lcm_target_dir(root, env::var_os("CARGO_TARGET_DIR").as_deref());
    cargo_status(root, &["build", "-p", "cargo-vescpkg"])?;
    let tool = target_dir.join("debug").join("cargo-vescpkg");
    for package in PACKAGING_EXAMPLES {
        command_status(
            Command::new(&tool)
                .current_dir(root)
                .args(["build", "-p", package]),
        )?;
    }
    Ok(())
}

fn run_vescpkg_fob(root: &Path, subcommand: &str, args: &[String]) -> Result<(), String> {
    let program = cargo_program();
    run_vescpkg_fob_with(&program, root, subcommand, args)
}

fn run_vescpkg_fob_with(
    program: &OsStr,
    root: &Path,
    subcommand: &str,
    args: &[String],
) -> Result<(), String> {
    let owned_args = build_vescpkg_fob_args(subcommand, args);
    let mut cmd = Command::new(program);
    cmd.current_dir(root).args(&owned_args);
    command_status(&mut cmd)
}

fn build_vescpkg_fob_args(subcommand: &str, args: &[String]) -> Vec<String> {
    let mut owned_args = Vec::with_capacity(6 + args.len());
    owned_args.extend([
        "run".to_owned(),
        "-q".to_owned(),
        "-p".to_owned(),
        "vescpkg-fob".to_owned(),
        "--".to_owned(),
        subcommand.to_owned(),
    ]);
    owned_args.extend(args.iter().cloned());
    owned_args
}

fn run_fob_elf_audit(root: &Path, elf: Option<PathBuf>) -> Result<(), String> {
    match elf {
        None => {
            cargo_status(root, SimpleTask::PackageOnly.cargo_args())?;
            cargo_status(
                root,
                &[
                    "run",
                    "-p",
                    "cargo-vescpkg",
                    "--",
                    "elf-audit",
                    "--deny-panic",
                    "-p",
                    "vesc-example-float-out-boy",
                ],
            )
        }
        Some(elf) => {
            let resolved = resolve_caller_path(&elf)?;
            let elf_arg = format!("--elf={}", resolved.display());
            cargo_status(
                root,
                &[
                    "run",
                    "-p",
                    "cargo-vescpkg",
                    "--",
                    "elf-audit",
                    "--deny-panic",
                    &elf_arg,
                ],
            )
        }
    }
}

fn resolve_caller_path(candidate: &Path) -> Result<PathBuf, String> {
    if candidate.is_absolute() {
        return Ok(candidate.to_path_buf());
    }
    env::current_dir()
        .map(|cwd| cwd.join(candidate))
        .map_err(|error| format!("failed to resolve current directory: {error}"))
}

fn run_fob_production_loc(root: &Path, rest: &[String]) -> Result<(), String> {
    let temp = TempDir::new("fob-production")?;
    let source = Path::new("examples/float-out-boy/src");
    let destination = temp.path().join(source);
    let src_arg = source.to_string_lossy().into_owned();
    let dst_arg = destination.to_string_lossy().into_owned();
    cargo_status(
        root,
        &[
            "run",
            "--quiet",
            "--manifest-path",
            "tools/fob-production-rust/Cargo.toml",
            "--",
            &src_arg,
            &dst_arg,
        ],
    )?;

    let tokei_path = temp.path().to_string_lossy().into_owned();
    let mut command = if command_available("tokei") {
        let mut cmd = Command::new("tokei");
        cmd.arg(&tokei_path).args(["--types", "Rust"]);
        cmd
    } else {
        let mut cmd = Command::new("nix");
        cmd.args(["run", "nixpkgs#tokei", "--", &tokei_path, "--types", "Rust"]);
        cmd
    };
    command.current_dir(root).args(rest);
    command_status(&mut command)
}

fn build_deploy_args(
    invocation: DeployInvocation,
    env_device_name: Option<&str>,
    env_device_address: Option<&str>,
) -> Result<Vec<String>, String> {
    let mut owned_args = vec![
        "run".to_owned(),
        "-p".to_owned(),
        "cargo-vescpkg".to_owned(),
        "--".to_owned(),
        "deploy".to_owned(),
    ];
    if !invocation.show_help_or_version {
        if invocation.package.is_none() {
            owned_args.push("-p".to_owned());
            owned_args.push("vesc-example-float-out-boy".to_owned());
        }
        match invocation.target {
            DeployTarget::Auto => match (
                env_device_name.filter(|name| !name.is_empty()),
                env_device_address.filter(|address| !address.is_empty()),
            ) {
                (Some(name), None) => {
                    owned_args.push("--device".to_owned());
                    owned_args.push(name.to_owned());
                }
                (None, Some(address)) => {
                    owned_args.push("--address".to_owned());
                    owned_args.push(address.to_owned());
                }
                (None, None) => {}
                (Some(_), Some(_)) => {
                    return Err(
                        "both DEVICE_NAME and DEVICE_ADDRESS are set; choose one deploy target"
                            .to_owned(),
                    );
                }
            },
            DeployTarget::Profile(_)
            | DeployTarget::Device(_)
            | DeployTarget::Address(_)
            | DeployTarget::DeviceAndAddress { .. }
            | DeployTarget::Usb
            | DeployTarget::Port(_) => {}
        }
    }

    owned_args.extend(invocation.forwarded_args);
    Ok(owned_args)
}

fn run_deploy(root: &Path, invocation: DeployInvocation) -> Result<(), String> {
    let device_name = env::var("DEVICE_NAME").ok();
    let device_address = env::var("DEVICE_ADDRESS").ok();
    let owned_args = build_deploy_args(
        invocation,
        device_name.as_deref(),
        device_address.as_deref(),
    )?;
    let refs: Vec<&str> = owned_args.iter().map(String::as_str).collect();
    cargo_status(root, &refs)
}

fn run_safe_example_check(root: &Path) -> Result<(), String> {
    for rel in SAFE_EXAMPLES {
        let example_dir = root.join(rel);
        let cargo_toml = example_dir.join("Cargo.toml");
        if !cargo_toml.is_file() {
            return Err(format!(
                "missing example manifest: {}",
                cargo_toml.display()
            ));
        }
        let src_dir = example_dir.join("src");
        if !src_dir.join("main.rs").is_file() && !src_dir.join("lib.rs").is_file() {
            return Err(format!(
                "missing src/main.rs or src/lib.rs in {}",
                example_dir.display()
            ));
        }

        let mut files = Vec::new();
        collect_files(&src_dir, &mut files)?;
        let mut has_unsafe_guard = false;
        for file in &files {
            let bytes = fs::read(file)
                .map_err(|error| format!("failed to read `{}`: {error}", file.display()))?;
            let contents = String::from_utf8_lossy(&bytes);
            if file
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("rs"))
                && has_forbid_or_deny_unsafe(&contents)
            {
                has_unsafe_guard = true;
            }
            if contains_sys_crate_reference(&contents) {
                return Err(format!(
                    "safe example reaches vescpkg-rs-sys in {}",
                    file.display()
                ));
            }
        }
        if !has_unsafe_guard {
            return Err(format!(
                "safe example missing `#![forbid(unsafe_code)]` or `#![deny(unsafe_code)]`: {}",
                example_dir.display()
            ));
        }
        let manifest = read_text(&cargo_toml)?;
        if contains_sys_crate_reference(&manifest) {
            return Err(format!(
                "safe example reaches vescpkg-rs-sys in {}",
                cargo_toml.display()
            ));
        }
    }

    Ok(())
}

fn has_forbid_or_deny_unsafe(source: &str) -> bool {
    let stripped = strip_rust_comments_and_strings(source);
    let compact: String = stripped
        .chars()
        .filter(|ch| !ch.is_ascii_whitespace())
        .collect();
    compact.contains("#![forbid(unsafe_code)]") || compact.contains("#![deny(unsafe_code)]")
}

fn strip_rust_comments_and_strings(source: &str) -> String {
    let bytes = source.as_bytes();
    let mut out = String::with_capacity(source.len());
    let mut idx = 0;

    while idx < bytes.len() {
        // Line comment `//...`
        if bytes.get(idx..idx + 2) == Some(b"//") {
            idx += 2;
            while idx < bytes.len() && bytes[idx] != b'\n' {
                idx += 1;
            }
            out.push(' ');
            continue;
        }
        // Nested block comment `/* ... */`
        if bytes.get(idx..idx + 2) == Some(b"/*") {
            idx += 2;
            let mut depth = 1usize;
            while idx < bytes.len() && depth > 0 {
                if bytes.get(idx..idx + 2) == Some(b"/*") {
                    depth += 1;
                    idx += 2;
                } else if bytes.get(idx..idx + 2) == Some(b"*/") {
                    depth -= 1;
                    idx += 2;
                } else {
                    idx += 1;
                }
            }
            out.push(' ');
            continue;
        }
        // Raw string literal `r"..."` / `r#"..."#` / `br#"..."#` / `cr#"..."#`
        if let Some((prefix_len, hashes)) = raw_string_prefix(bytes, idx) {
            idx += prefix_len;
            while idx < bytes.len() {
                if bytes[idx] == b'"' {
                    let closing_end = idx + 1 + hashes;
                    if bytes
                        .get(idx + 1..closing_end)
                        .is_some_and(|slice| slice.iter().all(|&b| b == b'#'))
                    {
                        idx = closing_end;
                        break;
                    }
                }
                idx += 1;
            }
            out.push(' ');
            continue;
        }
        // Normal or byte/C string literal `"..."`
        if bytes[idx] == b'"' {
            idx += 1;
            while idx < bytes.len() {
                if bytes[idx] == b'\\' {
                    idx = (idx + 2).min(bytes.len());
                } else if bytes[idx] == b'"' {
                    idx += 1;
                    break;
                } else {
                    idx += 1;
                }
            }
            out.push(' ');
            continue;
        }
        // Character literal `'x'` / `'\n'` (avoid swallowing lifetimes like `'a`)
        if bytes[idx] == b'\''
            && let Some(char_lit_len) = char_literal_len(bytes, idx)
        {
            idx += char_lit_len;
            out.push(' ');
            continue;
        }

        if let Some(ch) = source.get(idx..).and_then(|s| s.chars().next()) {
            out.push(ch);
            idx += ch.len_utf8();
        } else {
            break;
        }
    }
    out
}

fn raw_string_prefix(bytes: &[u8], idx: usize) -> Option<(usize, usize)> {
    let prev_is_ident = idx
        .checked_sub(1)
        .and_then(|p| bytes.get(p))
        .is_some_and(|&b| b.is_ascii_alphanumeric() || b == b'_');
    if prev_is_ident {
        return None;
    }
    let after_prefix = if bytes.get(idx) == Some(&b'r') {
        1
    } else if bytes.get(idx..idx + 2) == Some(b"br") || bytes.get(idx..idx + 2) == Some(b"cr") {
        2
    } else {
        return None;
    };
    let mut pos = idx + after_prefix;
    let mut hashes = 0usize;
    while bytes.get(pos) == Some(&b'#') {
        hashes += 1;
        pos += 1;
    }
    (bytes.get(pos) == Some(&b'"')).then_some((pos + 1 - idx, hashes))
}

fn char_literal_len(bytes: &[u8], idx: usize) -> Option<usize> {
    let after_quote = idx + 1;
    if bytes.get(after_quote) == Some(&b'\\') {
        let mut pos = after_quote + 2;
        while pos < bytes.len() && pos <= idx + 12 {
            if bytes[pos] == b'\'' {
                return Some(pos + 1 - idx);
            }
            if bytes[pos] == b'\n' {
                return None;
            }
            pos += 1;
        }
        None
    } else if let Some(&ch) = bytes.get(after_quote)
        && ch != b'\''
        && ch != b'\n'
        && bytes.get(after_quote + 1) == Some(&b'\'')
    {
        Some(3)
    } else {
        None
    }
}

fn contains_sys_crate_reference(text: &str) -> bool {
    const PREFIX: &[u8] = b"vescpkg";
    const SUFFIX: &[u8] = b"sys";
    const WINDOW_LEN: usize = PREFIX.len() + 1 + 2 + 1 + SUFFIX.len();

    text.as_bytes()
        .windows(WINDOW_LEN)
        .any(|window| match window {
            [
                prefix @ ..,
                first_separator,
                b'r',
                b's',
                second_separator,
                b's',
                b'y',
                b's',
            ] => {
                prefix.starts_with(PREFIX)
                    && is_crate_separator(first_separator)
                    && is_crate_separator(second_separator)
            }
            _ => false,
        })
}

fn is_crate_separator(byte: &u8) -> bool {
    *byte == b'-' || *byte == b'_'
}

fn run_thumb_dispatch_smoke(root: &Path) -> Result<(), String> {
    let temp = TempDir::new("thumb-dispatch-smoke")?;
    let mut cmd = Command::new(cargo_program());
    cmd.current_dir(root)
        .env("CARGO_TARGET_DIR", temp.path())
        .args([
            "rustc",
            "-p",
            "vescpkg-rs-sys",
            "--target",
            ARM_TARGET,
            "--no-default-features",
            "--lib",
            "--release",
            "--",
            "--emit=llvm-bc",
            "-C",
            "link-dead-code=yes",
        ]);
    command_status(&mut cmd)?;

    let release_dir = temp.path().join(ARM_TARGET).join("release");
    let bitcode = find_first_matching(&release_dir, &|path| {
        path.file_name()
            .and_then(|name| name.to_str())
            .is_some_and(|name| name.starts_with("vescpkg_rs_sys-"))
            && path
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("bc"))
    })?
    .ok_or_else(|| "failed to locate vescpkg_rs_sys LLVM bitcode output".to_owned())?;

    let manifest = find_first_matching(&release_dir.join("build"), &|path| {
        path.file_name().and_then(|name| name.to_str()) == Some("c_vesc_if.rs")
    })?
    .ok_or_else(|| "failed to locate generated c_vesc_if.rs".to_owned())?;

    let llvm_dir = resolve_sysroot_llvm_dir(root)?;
    let object = temp.path().join("vescpkg-rs-sys.o");
    command_status(
        Command::new(llvm_dir.join("llc"))
            .arg(format!("-mtriple={ARM_TARGET}"))
            .arg("-filetype=obj")
            .arg(&bitcode)
            .arg("-o")
            .arg(&object),
    )?;
    let disassembly = command_stdout(
        Command::new(llvm_dir.join("llvm-objdump"))
            .args(["-d", "--symbol-description"])
            .arg(&object),
    )?;
    let manifest_text = read_text(&manifest)?;
    verify_thumb_dispatch(&manifest_text, &disassembly)
}

fn resolve_sysroot_llvm_dir(root: &Path) -> Result<PathBuf, String> {
    let rustc = env::var_os("RUSTC").unwrap_or_else(|| OsString::from("rustc"));
    let version = command_stdout(Command::new(&rustc).current_dir(root).arg("-vV"))?;
    let host = version
        .lines()
        .find_map(|line| line.strip_prefix("host: "))
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .ok_or_else(|| "failed to determine rustc host tuple".to_owned())?;
    let sysroot = command_stdout(
        Command::new(&rustc)
            .current_dir(root)
            .args(["--print", "sysroot"]),
    )?;
    let llvm_dir = PathBuf::from(sysroot.trim())
        .join("lib")
        .join("rustlib")
        .join(host)
        .join("bin");
    if !llvm_dir.is_dir() {
        return Err(format!(
            "missing sysroot LLVM bin dir `{}` (install llvm-tools-preview)",
            llvm_dir.display()
        ));
    }
    Ok(llvm_dir)
}

fn verify_thumb_dispatch(manifest: &str, disassembly: &str) -> Result<(), String> {
    for (symbol, slot_name) in [
        ("sleep_us", "sleep_us"),
        ("can_transmit_sid", "can_transmit_sid"),
        ("can_get_status_msg_id", "can_get_status_msg_id"),
        ("printf", "printf"),
        ("f_i", "f_i"),
        ("system_time_ticks", "system_time_ticks"),
        ("thread_set_priority", "thread_set_priority"),
    ] {
        let slot = manifest_slot_index(manifest, slot_name)?;
        let expected_offset = format!("#0x{:x}", slot * 4);
        let block = function_disassembly(disassembly, symbol).ok_or_else(|| {
            format!("missing `{symbol}` disassembly block in thumb-dispatch-smoke")
        })?;
        let has_ldr_offset = block
            .lines()
            .any(|line| line.contains("ldr.w") && line_has_exact_offset(line, &expected_offset));
        if !has_ldr_offset {
            return Err(format!(
                "`{symbol}` disassembly missing `ldr.w ... {expected_offset}` (slot {slot})"
            ));
        }
    }

    let sleep_block = function_disassembly(disassembly, "sleep_us")
        .ok_or_else(|| "missing `sleep_us` disassembly block".to_owned())?;
    if !contains_bx_r1(&sleep_block) {
        return Err("`sleep_us` missing `bx r1` indirect branch".to_owned());
    }

    let ticks_block = function_disassembly(disassembly, "system_time_ticks")
        .ok_or_else(|| "missing `system_time_ticks` disassembly block".to_owned())?;
    if !ticks_block.contains("cbz") || !ticks_block.contains("blx") {
        return Err("`system_time_ticks` missing `cbz`/`blx` dispatch sequence".to_owned());
    }

    let status_block = function_disassembly(disassembly, "can_get_status_msg_id")
        .ok_or_else(|| "missing `can_get_status_msg_id` disassembly block".to_owned())?;
    if !status_block.contains("cbz") {
        return Err("`can_get_status_msg_id` missing `cbz` null check".to_owned());
    }
    Ok(())
}

fn line_has_exact_offset(line: &str, expected_offset: &str) -> bool {
    let mut rest = line;
    while let Some(pos) = rest.find(expected_offset) {
        let Some(tail) = rest.get(pos + expected_offset.len()..) else {
            break;
        };
        if !tail
            .bytes()
            .next()
            .is_some_and(|byte| byte.is_ascii_alphanumeric() || byte == b'_')
        {
            return true;
        }
        rest = tail;
    }
    false
}

fn contains_bx_r1(block: &str) -> bool {
    block.lines().any(|line| {
        let tokens: Vec<&str> = line.split_whitespace().collect();
        tokens.windows(2).any(|pair| pair == ["bx", "r1"])
    })
}

fn manifest_slot_index(manifest: &str, slot_name: &str) -> Result<usize, String> {
    let prefix = format!("crate::VescIfSlot::with_header_line(\"{slot_name}\",");
    for line in manifest.lines() {
        let Some((_, after)) = line.split_once(&prefix) else {
            continue;
        };
        let digits: String = after
            .trim_start()
            .chars()
            .take_while(char::is_ascii_digit)
            .collect();
        if digits.is_empty() {
            return Err(format!(
                "invalid byte offset for `{slot_name}` ({line}): missing digits"
            ));
        }
        let byte_offset = digits
            .parse::<usize>()
            .map_err(|error| format!("invalid byte offset for `{slot_name}` ({line}): {error}"))?;
        if byte_offset % 4 != 0 {
            return Err(format!(
                "unaligned byte offset `{byte_offset}` for `{slot_name}`"
            ));
        }
        return Ok(byte_offset / 4);
    }
    Err(format!(
        "failed to resolve slot `{slot_name}` in generated c_vesc_if.rs"
    ))
}

fn function_disassembly(disassembly: &str, symbol: &str) -> Option<String> {
    let target = format!("{symbol}>:");
    let mut captured = String::new();
    let mut in_block = false;
    for line in disassembly.lines() {
        if !in_block {
            if line.contains('<') && line.ends_with(&target) {
                in_block = true;
                captured.push_str(line);
                captured.push('\n');
            }
            continue;
        }
        if line.trim().is_empty() {
            in_block = false;
            continue;
        }
        captured.push_str(line);
        captured.push('\n');
    }
    match captured.is_empty() {
        true => None,
        false => Some(captured),
    }
}

fn cargo_status(root: &Path, args: &[&str]) -> Result<(), String> {
    let mut cmd = Command::new(cargo_program());
    cmd.current_dir(root).args(args);
    command_status(&mut cmd)
}

fn cargo_output(root: &Path, args: &[&str]) -> Result<String, String> {
    let mut cmd = Command::new(cargo_program());
    cmd.current_dir(root).args(args);
    command_stdout(&mut cmd)
}

fn command_status(cmd: &mut Command) -> Result<(), String> {
    let status = cmd
        .status()
        .map_err(|error| format!("failed to spawn `{}`: {error}", cmd.get_program().display()))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!(
            "command `{}` failed with {status}",
            cmd.get_program().display()
        ))
    }
}

fn command_stdout(cmd: &mut Command) -> Result<String, String> {
    let output = cmd
        .output()
        .map_err(|error| format!("failed to spawn `{}`: {error}", cmd.get_program().display()))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "command `{}` failed with {}: {}",
            cmd.get_program().display(),
            output.status,
            stderr.trim()
        ));
    }
    String::from_utf8(output.stdout).map_err(|error| format!("non-UTF-8 command stdout: {error}"))
}

fn command_available(program: &str) -> bool {
    Command::new(program)
        .arg("--version")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

fn collect_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    for entry in
        fs::read_dir(dir).map_err(|error| format!("failed to read `{}`: {error}", dir.display()))?
    {
        let entry = entry.map_err(|error| format!("directory entry error: {error}"))?;
        let path = entry.path();
        if path.is_dir() {
            collect_files(&path, out)?;
        } else if path.is_file() {
            out.push(path);
        }
    }
    Ok(())
}

fn find_first_matching(
    dir: &Path,
    predicate: &dyn Fn(&Path) -> bool,
) -> Result<Option<PathBuf>, String> {
    if !dir.is_dir() {
        return Ok(None);
    }
    for entry in
        fs::read_dir(dir).map_err(|error| format!("failed to read `{}`: {error}", dir.display()))?
    {
        let entry = entry.map_err(|error| format!("directory entry error: {error}"))?;
        let path = entry.path();
        if path.is_file() && predicate(&path) {
            return Ok(Some(path));
        }
        if path.is_dir()
            && let Some(found) = find_first_matching(&path, predicate)?
        {
            return Ok(Some(found));
        }
    }
    Ok(None)
}

fn read_text(path: &Path) -> Result<String, String> {
    fs::read_to_string(path)
        .map_err(|error| format!("failed to read `{}`: {error}", path.display()))
}

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Result<Self, String> {
        let base = env::temp_dir();
        let base = if base.is_absolute() {
            base
        } else {
            env::current_dir()
                .map_err(|error| format!("failed to resolve current directory: {error}"))?
                .join(base)
        };
        let pid = std::process::id();
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |duration| duration.as_nanos());
        for attempt in 0..32u32 {
            let candidate = base.join(format!("{prefix}-{pid}-{nanos}-{attempt}"));
            match fs::create_dir(&candidate) {
                Ok(()) => return Ok(Self { path: candidate }),
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(error) => {
                    return Err(format!(
                        "failed to create temp dir `{}`: {error}",
                        candidate.display()
                    ));
                }
            }
        }
        Err(format!(
            "failed to create unique temp directory with prefix `{prefix}`"
        ))
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

#[cfg(test)]
mod tests {
    #[cfg(unix)]
    use std::os::unix::fs::PermissionsExt as _;

    use super::{
        DeployTarget, SimpleTask, Task, TempDir, build_deploy_args, build_vescpkg_fob_args,
        contains_bx_r1, contains_sys_crate_reference, function_disassembly,
        has_forbid_or_deny_unsafe, manifest_slot_index, parse_args, repo_root,
        run_safe_example_check, run_vescpkg_fob_with, verify_thumb_dispatch,
    };

    #[test]
    fn manifest_slot_index_parses_generated_all_slots_entry() {
        let manifest = "\
pub(crate) const ALL_SLOTS: [crate::VescIfSlot; 2] = [
    crate::VescIfSlot::with_header_line(\"other\", 396, 100),
    crate::VescIfSlot::with_header_line(\"sleep_us\", 48, 105),
];
";
        assert_eq!(manifest_slot_index(manifest, "sleep_us").expect("slot"), 12);
        assert!(manifest_slot_index(manifest, "missing").is_err());
    }

    #[test]
    fn function_disassembly_extracts_exact_block() {
        let asm = "\
00000000 <sleep_us>:
   0: ldr.w r1, [r0, #0x30]
   4: bx r1

00000008 <can_get_status_msg_id>:
   8: cbz r1, 0x10
";
        let block = function_disassembly(asm, "sleep_us").expect("sleep block");
        assert!(block.contains("ldr.w r1, [r0, #0x30]"));
        assert!(contains_bx_r1(&block));
        assert!(!block.contains("can_get_status_msg_id"));
    }

    #[test]
    fn thumb_dispatch_smoke_validator_enforces_offsets_and_branches() {
        let manifest = "\
pub(crate) const ALL_SLOTS: [crate::VescIfSlot; 7] = [
    crate::VescIfSlot::with_header_line(\"sleep_us\", 4, 10),
    crate::VescIfSlot::with_header_line(\"can_transmit_sid\", 8, 11),
    crate::VescIfSlot::with_header_line(\"can_get_status_msg_id\", 12, 12),
    crate::VescIfSlot::with_header_line(\"printf\", 16, 13),
    crate::VescIfSlot::with_header_line(\"f_i\", 20, 14),
    crate::VescIfSlot::with_header_line(\"system_time_ticks\", 24, 15),
    crate::VescIfSlot::with_header_line(\"thread_set_priority\", 28, 16),
];
";
        let asm = "\
0 <sleep_us>:
  ldr.w r1, [r0, #0x4]
  bx r1

10 <can_transmit_sid>:
  ldr.w r1, [r0, #0x8]

20 <can_get_status_msg_id>:
  ldr.w r1, [r0, #0xc]
  cbz r1, 0x24

30 <printf>:
  ldr.w r1, [r0, #0x10]

40 <f_i>:
  ldr.w r1, [r0, #0x14]

50 <system_time_ticks>:
  ldr.w r1, [r0, #0x18]
  cbz r1, 0x56
  blx r1

60 <thread_set_priority>:
  ldr.w r1, [r0, #0x1c]
";
        verify_thumb_dispatch(manifest, asm).expect("valid thumb dispatch");
        assert!(verify_thumb_dispatch(manifest, &asm.replace("bx r1", "bx r2")).is_err());
        assert!(verify_thumb_dispatch(manifest, &asm.replace("#0x1c", "#0x20")).is_err());
    }

    #[test]
    fn safe_example_checks_pass_on_workspace_examples() {
        assert!(has_forbid_or_deny_unsafe("#![forbid(unsafe_code)]\n"));
        assert!(has_forbid_or_deny_unsafe("#![deny(unsafe_code)]\n"));
        assert!(has_forbid_or_deny_unsafe(
            "// comment\n#![forbid(unsafe_code)]\n"
        ));
        assert!(!has_forbid_or_deny_unsafe("// #![forbid(unsafe_code)]\n"));
        assert!(!has_forbid_or_deny_unsafe("/* #![deny(unsafe_code)] */\n"));
        assert!(!has_forbid_or_deny_unsafe(
            "/* outer /* inner */ #![forbid(unsafe_code)] */\n"
        ));
        assert!(!has_forbid_or_deny_unsafe(
            "const S: &str = \"#![forbid(unsafe_code)]\";\n"
        ));
        assert!(!has_forbid_or_deny_unsafe(
            "const R: &str = r#\"#![deny(unsafe_code)]\"#;\n"
        ));
        assert!(!has_forbid_or_deny_unsafe("fn main() {}\n"));
        assert!(contains_sys_crate_reference("vescpkg-rs-sys = \"0.1\""));
        assert!(contains_sys_crate_reference("use vescpkg_rs_sys::raw;"));
        assert!(contains_sys_crate_reference("vescpkg-rs_sys = \"0.1\""));
        assert!(contains_sys_crate_reference("vescpkg_rs-sys = \"0.1\""));

        run_safe_example_check(&repo_root().expect("repo root"))
            .expect("workspace safe examples should pass");
    }

    #[test]
    fn parse_args_defaults_to_check_and_accepts_help_aliases() {
        assert_eq!(parse_args(&[]), Ok(Task::Check));
        for help in ["-h", "--help", "help"] {
            assert_eq!(parse_args(&[help.to_owned()]), Ok(Task::Help));
        }
        assert_eq!(parse_args(&["lcm".to_owned()]), Ok(Task::Lcm));
        assert_eq!(parse_args(&["lcm-size".to_owned()]), Ok(Task::LcmSize));
        assert_eq!(parse_args(&["pre-commit".to_owned()]), Ok(Task::PreCommit));
        assert_eq!(parse_args(&["check-full".to_owned()]), Ok(Task::CheckFull));
        assert_eq!(
            parse_args(&["fmt".to_owned()]),
            Ok(Task::Simple(SimpleTask::Fmt))
        );
    }

    #[test]
    fn pre_commit_plan_maps_staged_files_to_longest_matching_crates() {
        use std::collections::BTreeSet;

        let members = super::load_workspace_members(&repo_root().expect("repo root"))
            .expect("workspace members");
        assert!(members.iter().any(|m| m.name == "lcm-fw"));
        assert!(members.iter().any(|m| m.name == "vescpkg-fob"));
        assert!(members.iter().any(|m| m.name == "vescpkg-keel"));

        // Nested CLI crates resolve to the CLI, not the parent firmware crate.
        let cli_plan = super::plan_pre_commit(
            &[
                "examples/float-out-boy/cli/src/main.rs".to_owned(),
                "crates/keel/cli/src/main.rs".to_owned(),
            ],
            &members,
        );
        assert_eq!(
            cli_plan.touched_packages,
            BTreeSet::from(["vescpkg-fob".to_owned(), "vescpkg-keel".to_owned()])
        );
        assert!(!cli_plan.touched_lcm_fw_stack);
        assert!(cli_plan.touched_safe_example);

        // Docs-only edits skip compilation and tests.
        let docs_plan = super::plan_pre_commit(&["crates/lcm-fw/README.md".to_owned()], &members);
        assert!(docs_plan.touched_packages.is_empty());
        assert!(!docs_plan.touched_lcm_fw_stack);

        // LCM firmware edits trigger targeted LCM audits without the rest of the workspace.
        let lcm_plan = super::plan_pre_commit(&["crates/lcm-fw/src/lib.rs".to_owned()], &members);
        assert_eq!(
            lcm_plan.touched_packages,
            BTreeSet::from(["lcm-fw".to_owned()])
        );
        assert!(lcm_plan.touched_lcm_fw_stack);
        assert!(!lcm_plan.touched_vescpkg_rs_sys);
    }

    #[test]
    fn parse_args_rejects_unknown_and_extra_zero_arg_arguments() {
        assert_eq!(
            parse_args(&["missing".to_owned()]),
            Err("unknown xtask `missing` (run `cargo xtask --help`)".to_owned())
        );
        assert!(parse_args(&["clean".to_owned(), "extra".to_owned()]).is_err());
    }

    #[test]
    fn parse_args_typed_deploy_flags_and_rejects_invalid_target_input() {
        let parsed = parse_args(&[
            "deploy".to_owned(),
            "-p".to_owned(),
            "vesc-example-loopback".to_owned(),
            "--device".to_owned(),
            "VESC BLE UART".to_owned(),
        ])
        .expect("valid deploy invocation");
        match parsed {
            Task::Deploy(invocation) => {
                assert_eq!(invocation.package.as_deref(), Some("vesc-example-loopback"));
                assert_eq!(
                    invocation.target,
                    DeployTarget::Device("VESC BLE UART".to_owned())
                );
            }
            task => panic!("expected deploy task, got {task:?}"),
        }
        assert!(parse_args(&["deploy".to_owned(), "--device".to_owned()]).is_err());
        assert!(parse_args(&["deploy".to_owned(), "--address".to_owned()]).is_err());
        assert!(parse_args(&["deploy".to_owned(), "--device-profile".to_owned()]).is_err());
        let combined = parse_args(&[
            "deploy".to_owned(),
            "--device=one".to_owned(),
            "--address=two".to_owned(),
        ])
        .expect("combined --device and --address");
        match combined {
            Task::Deploy(invocation) => assert_eq!(
                invocation.target,
                DeployTarget::DeviceAndAddress {
                    device: "one".to_owned(),
                    address: "two".to_owned(),
                }
            ),
            task => panic!("expected deploy task, got {task:?}"),
        }
        let profile = parse_args(&[
            "deploy".to_owned(),
            "--device-profile=bench-pintv".to_owned(),
        ])
        .expect("profile deploy invocation");
        match profile {
            Task::Deploy(invocation) => assert_eq!(
                invocation.target,
                DeployTarget::Profile("bench-pintv".to_owned())
            ),
            task => panic!("expected deploy task, got {task:?}"),
        }
        assert!(
            parse_args(&[
                "deploy".to_owned(),
                "--device-profile=bench".to_owned(),
                "--device=one".to_owned(),
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "deploy".to_owned(),
                "--usb".to_owned(),
                "--device=one".to_owned(),
            ])
            .is_err()
        );
        let address = parse_args(&[
            "deploy".to_owned(),
            "--address=AA:BB:CC:DD:EE:FF".to_owned(),
        ])
        .expect("address deploy invocation");
        match address {
            Task::Deploy(invocation) => assert_eq!(
                invocation.target,
                DeployTarget::Address("AA:BB:CC:DD:EE:FF".to_owned())
            ),
            task => panic!("expected deploy task, got {task:?}"),
        }
    }

    #[test]
    fn deploy_defaults_to_float_out_boy_and_honors_explicit_package() {
        let default = parse_args(&["deploy".to_owned()]).expect("deploy");
        let Task::Deploy(default) = default else {
            panic!("expected deploy")
        };
        let default_args = build_deploy_args(default, Some("VESC BLE UART"), None).expect("args");
        assert_eq!(
            default_args,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-float-out-boy",
                "--device",
                "VESC BLE UART",
            ]
        );

        let explicit = parse_args(&["deploy".to_owned(), "--skip-qml".to_owned()]).expect("deploy");
        let Task::Deploy(explicit) = explicit else {
            panic!("expected deploy")
        };
        let extra_flag_args =
            build_deploy_args(explicit, Some("VESC BLE UART"), None).expect("args");
        assert_eq!(
            extra_flag_args,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-float-out-boy",
                "--device",
                "VESC BLE UART",
                "--skip-qml",
            ]
        );

        let explicit_package =
            parse_args(&["deploy".to_owned(), "-pvesc-example-loopback".to_owned()])
                .expect("deploy");
        let Task::Deploy(explicit_package) = explicit_package else {
            panic!("expected deploy")
        };
        let explicit_pkg_with_env =
            build_deploy_args(explicit_package, Some("VESC BLE UART"), None).expect("args");
        assert_eq!(
            explicit_pkg_with_env,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "--device",
                "VESC BLE UART",
                "-pvesc-example-loopback",
            ]
        );

        let explicit_target = parse_args(&[
            "deploy".to_owned(),
            "-p".to_owned(),
            "vesc-example-loopback".to_owned(),
            "--usb".to_owned(),
        ])
        .expect("deploy");
        let Task::Deploy(explicit_target) = explicit_target else {
            panic!("expected deploy")
        };
        let override_args = build_deploy_args(
            explicit_target,
            Some("VESC BLE UART"),
            Some("AA:BB:CC:DD:EE:FF"),
        )
        .expect("args");
        assert_eq!(
            override_args,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-loopback",
                "--usb",
            ]
        );

        let help = parse_args(&["deploy".to_owned(), "--help".to_owned()]).expect("deploy");
        let Task::Deploy(help) = help else {
            panic!("expected deploy")
        };
        let help_args = build_deploy_args(help, Some("VESC BLE UART"), None).expect("args");
        assert_eq!(
            help_args,
            vec!["run", "-p", "cargo-vescpkg", "--", "deploy", "--help"]
        );

        let device_named_like_flag =
            parse_args(&["deploy".to_owned(), "--device".to_owned(), "-p".to_owned()])
                .expect("deploy");
        let Task::Deploy(device_named_like_flag) = device_named_like_flag else {
            panic!("expected deploy")
        };
        let device_named_like_flag =
            build_deploy_args(device_named_like_flag, Some("Ignored"), None).expect("args");
        assert_eq!(
            device_named_like_flag,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-float-out-boy",
                "--device",
                "-p",
            ]
        );
    }

    #[test]
    fn fob_contact_tasks_build_vescpkg_fob_forwarder_args() {
        assert_eq!(
            parse_args(&[
                "fob-contact-replay".to_owned(),
                "fixture.json".to_owned(),
                "--json".to_owned(),
            ]),
            Ok(Task::FobContactReplay(vec![
                "fixture.json".to_owned(),
                "--json".to_owned(),
            ]))
        );
        assert_eq!(
            parse_args(&[
                "fob-contact-score".to_owned(),
                "capture.csv".to_owned(),
                "--cruise-gate".to_owned(),
            ]),
            Ok(Task::FobContactScore(vec![
                "capture.csv".to_owned(),
                "--cruise-gate".to_owned(),
            ]))
        );
        assert_eq!(
            build_vescpkg_fob_args(
                "contact-replay",
                &["fixture.json".to_owned(), "--json".to_owned()]
            ),
            vec![
                "run",
                "-q",
                "-p",
                "vescpkg-fob",
                "--",
                "contact-replay",
                "fixture.json",
                "--json",
            ]
        );
        assert_eq!(
            build_vescpkg_fob_args("contact-score", &["capture.csv".to_owned()]),
            vec![
                "run",
                "-q",
                "-p",
                "vescpkg-fob",
                "--",
                "contact-score",
                "capture.csv",
            ]
        );
    }

    #[cfg(unix)]
    #[test]
    fn fob_contact_forwarders_preserve_cwd_args_and_exit_status() {
        let root = repo_root().expect("repo root");
        let temp = TempDir::new("xtask-fob-forwarder").expect("temp dir");
        let log_path = temp.path().join("invocations.log");
        let script_path = temp.path().join("fake-cargo.sh");
        let script = format!(
            "#!/bin/sh\nprintf '%s\\n' \"$PWD\" \"$*\" > \"{}\"\nfor arg in \"$@\"; do\n  if [ \"$arg\" = \"--fail\" ]; then\n    exit 2\n  fi\ndone\n",
            log_path.display()
        );
        std::fs::write(&script_path, script).expect("write fake cargo script");
        let mut perms = std::fs::metadata(&script_path)
            .expect("script metadata")
            .permissions();
        perms.set_mode(0o755);
        std::fs::set_permissions(&script_path, perms).expect("chmod fake cargo script");

        run_vescpkg_fob_with(
            script_path.as_os_str(),
            &root,
            "contact-replay",
            &["--help".to_owned()],
        )
        .expect("zero exit status should succeed");
        let recorded = std::fs::read_to_string(&log_path).expect("read recorded invocation");
        let mut lines = recorded.lines();
        let recorded_cwd = lines.next().expect("recorded cwd");
        let recorded_args = lines.next().expect("recorded args");
        assert_eq!(
            std::fs::canonicalize(recorded_cwd).expect("canonical recorded cwd"),
            std::fs::canonicalize(&root).expect("canonical root")
        );
        assert_eq!(
            recorded_args,
            "run -q -p vescpkg-fob -- contact-replay --help"
        );

        let err = run_vescpkg_fob_with(
            script_path.as_os_str(),
            &root,
            "contact-score",
            &["--fail".to_owned()],
        )
        .expect_err("non-zero exit status should propagate");
        assert!(err.contains("failed with"), "unexpected error: {err}");
    }

    #[test]
    fn lcm_target_dir_resolves_unset_relative_and_absolute_paths() {
        let root = std::path::Path::new("/workspace/repo");
        let abs = std::path::PathBuf::from("/custom/target");
        assert_eq!(super::lcm_target_dir(root, None), root.join("target"));
        assert_eq!(
            super::lcm_target_dir(root, Some(std::ffi::OsStr::new("target/devenv"))),
            root.join("target/devenv")
        );
        assert_eq!(super::lcm_target_dir(root, Some(abs.as_os_str())), abs);
    }

    #[test]
    fn verify_elf_pt_load_bounds_accepts_flash_and_ramcode_and_rejects_option_bytes() {
        fn make_elf(segments: &[(u32, u32, u32, u32)]) -> Vec<u8> {
            let mut elf = vec![0u8; 52 + segments.len() * 32];
            elf[0..4].copy_from_slice(b"\x7fELF");
            elf[4] = 1; // ELFCLASS32
            elf[5] = 1; // ELFDATA2LSB
            elf[28..32].copy_from_slice(&52u32.to_le_bytes()); // e_phoff
            elf[42..44].copy_from_slice(&32u16.to_le_bytes()); // e_phentsize
            elf[44..46].copy_from_slice(&(segments.len() as u16).to_le_bytes()); // e_phnum
            for (i, &(vaddr, paddr, filesz, memsz)) in segments.iter().enumerate() {
                let off = 52 + i * 32;
                elf[off..off + 4].copy_from_slice(&1u32.to_le_bytes()); // PT_LOAD
                elf[off + 8..off + 12].copy_from_slice(&vaddr.to_le_bytes());
                elf[off + 12..off + 16].copy_from_slice(&paddr.to_le_bytes());
                elf[off + 16..off + 20].copy_from_slice(&filesz.to_le_bytes());
                elf[off + 20..off + 24].copy_from_slice(&memsz.to_le_bytes());
            }
            elf
        }

        // Valid loader: text in flash + .ramcode VMA in SRAM with LMA in flash
        let loader = make_elf(&[
            (0x0800_0000, 0x0800_0000, 2000, 2000),
            (0x2000_0000, 0x0800_0800, 164, 164),
        ]);
        super::verify_elf_pt_load_bounds(&loader, "lcm-loader", 0x0800_0000, 0x0800_1fe0, true)
            .expect("valid loader ELF");

        // Reject Option Bytes segment
        let opt_bytes = make_elf(&[
            (0x0800_0000, 0x0800_0000, 256, 256),
            (0x1fff_f800, 0x1fff_f800, 16, 16),
        ]);
        assert!(
            super::verify_elf_pt_load_bounds(
                &opt_bytes,
                "lcm-loader",
                0x0800_0000,
                0x0800_1fe0,
                true
            )
            .is_err()
        );

        // Reject app segment overlapping manifest page or SRAM VMA
        let bad_app = make_elf(&[(0x0800_2000, 0x0800_2000, 4000, 4000)]);
        assert!(
            super::verify_elf_pt_load_bounds(&bad_app, "lcm-a", 0x0800_2000, 0x0800_2f80, false)
                .is_err()
        );
    }

    #[test]
    fn find_forbidden_lcm_symbols_matches_exact_symbol_names_and_rust_tails() {
        let nm = "\
080020c0 T Reset
08002200 t lcm_fw::board::run_app::h0123456789abcdef
08002af0 T memcmp.constprop.0
08002b10 t core::panicking::panic_bounds_check::h0123456789abcdef
08002b20 t core::panicking::panic_fmt::h0123456789abcdef.llvm.1234567890
08002b28 t core::panicking::panic_const::panic_const_div_by_zero::h0123456789abcdef.cold.0
08002b2c t core::panicking::custom_helper::h0123456789abcdef
08002b30 t custom_memcmp_helper
08002b40 T __aeabi_uidivmod
08002b44 T __aeabi_uldivmod
08002b48 T __aeabi_ldivmod
08002b50 T __aeabi_memcpy
08002b60 t core::panicking::panic_nounwind_fmt::h0123456789abcdef
";
        assert_eq!(
            super::find_forbidden_lcm_symbols(nm),
            vec![
                "memcmp.constprop.0",
                "core::panicking::panic_bounds_check::h0123456789abcdef",
                "core::panicking::panic_fmt::h0123456789abcdef.llvm.1234567890",
                "core::panicking::panic_const::panic_const_div_by_zero::h0123456789abcdef.cold.0",
                "core::panicking::custom_helper::h0123456789abcdef",
                "__aeabi_uidivmod",
                "__aeabi_uldivmod",
                "__aeabi_ldivmod",
                "core::panicking::panic_nounwind_fmt::h0123456789abcdef",
            ]
        );
        let nm_err = super::audit_lcm_nm_output(nm, "lcm-a")
            .expect_err("forbidden symbols must make audit_lcm_nm_output fail");
        assert!(
            nm_err.contains("memcmp.constprop.0") && nm_err.contains("__aeabi_uidivmod"),
            "expected forbidden symbol names in error: {nm_err}"
        );
        let clean = "\
080020c0 T Reset
08002200 t lcm_fw::board::run_app::h0123456789abcdef
";
        assert!(super::find_forbidden_lcm_symbols(clean).is_empty());
        super::audit_lcm_nm_output(clean, "lcm-a").expect("clean ELF with Reset should pass");
        assert!(
            super::audit_lcm_nm_output("", "stripped").is_err(),
            "empty/stripped nm output must fail"
        );
        assert!(
            super::audit_lcm_nm_output(
                "08002200 t lcm_fw::board::run_app::h0123456789abcdef\n",
                "no-reset"
            )
            .is_err(),
            "nm output missing Reset must fail"
        );
    }

    #[test]
    fn lcm_board_feature_selection_and_target_subdirs() {
        assert_eq!(super::LcmBoard::Pintv.features(false), "pintv");
        assert_eq!(super::LcmBoard::Pintv.features(true), "pintv,bench-ota");
        assert_eq!(super::LcmBoard::Adv2.features(false), "pintv,adv2");
        assert_eq!(super::LcmBoard::Adv2.features(true), "pintv,adv2,bench-ota");

        let base = std::path::Path::new("/repo/target");
        assert_eq!(super::LcmProfile::PINTV.build_target_dir(base), base);
        assert_eq!(
            super::LcmProfile::ADV2_BENCH_OTA.build_target_dir(base),
            base.join("lcm-profiles/adv2-bench-ota")
        );
    }

    #[test]
    fn parse_args_lcm_build_defaults_options_and_errors() {
        assert_eq!(
            parse_args(&["lcm-build".to_owned()]),
            Ok(Task::LcmBuild(super::LcmBuildInvocation {
                board: super::LcmBoard::Pintv,
                bench_ota: false,
                out_dir: None,
            }))
        );
        assert_eq!(
            parse_args(&[
                "lcm-build".to_owned(),
                "--board".to_owned(),
                "adv2".to_owned(),
                "--bench-ota".to_owned(),
                "--out-dir".to_owned(),
                "/tmp/out".to_owned(),
            ]),
            Ok(Task::LcmBuild(super::LcmBuildInvocation {
                board: super::LcmBoard::Adv2,
                bench_ota: true,
                out_dir: Some(std::path::PathBuf::from("/tmp/out")),
            }))
        );
        assert_eq!(
            parse_args(&[
                "lcm-build".to_owned(),
                "--board=pintv".to_owned(),
                "--out-dir=/tmp/eq".to_owned(),
            ]),
            Ok(Task::LcmBuild(super::LcmBuildInvocation {
                board: super::LcmBoard::Pintv,
                bench_ota: false,
                out_dir: Some(std::path::PathBuf::from("/tmp/eq")),
            }))
        );
        assert!(
            parse_args(&[
                "lcm-build".to_owned(),
                "--board".to_owned(),
                "xrv".to_owned()
            ])
            .is_err()
        );
        assert!(parse_args(&["lcm-build".to_owned(), "--out-dir".to_owned()]).is_err());
        assert!(parse_args(&["lcm-build".to_owned(), "--bogus".to_owned()]).is_err());
    }

    #[test]
    fn parse_args_lcm_ota_defaults_options_and_errors() {
        assert_eq!(
            parse_args(&[
                "lcm-ota".to_owned(),
                "--slot".to_owned(),
                "1".to_owned(),
                "--version".to_owned(),
                "6".to_owned(),
                "--factory".to_owned(),
                "/tmp/lcm-bench-factory.bin".to_owned(),
            ]),
            Ok(Task::LcmOta(super::LcmOtaInvocation {
                board: super::LcmBoard::Adv2,
                slot: 1,
                version: 6,
                factory: std::path::PathBuf::from("/tmp/lcm-bench-factory.bin"),
                ble_name: "VESC BLE UART".to_owned(),
                bench_ota: false,
                dry_run: false,
            }))
        );
        assert_eq!(
            parse_args(&[
                "lcm-ota".to_owned(),
                "--board=pintv".to_owned(),
                "--slot=0".to_owned(),
                "--version=42".to_owned(),
                "--factory=/tmp/f.bin".to_owned(),
                "--ble-name=Bench Board".to_owned(),
                "--bench-ota".to_owned(),
                "--dry-run".to_owned(),
            ]),
            Ok(Task::LcmOta(super::LcmOtaInvocation {
                board: super::LcmBoard::Pintv,
                slot: 0,
                version: 42,
                factory: std::path::PathBuf::from("/tmp/f.bin"),
                ble_name: "Bench Board".to_owned(),
                bench_ota: true,
                dry_run: true,
            }))
        );
        assert!(parse_args(&["lcm-ota".to_owned()]).is_err());
        assert!(
            parse_args(&[
                "lcm-ota".to_owned(),
                "--slot".to_owned(),
                "2".to_owned(),
                "--version".to_owned(),
                "1".to_owned(),
                "--factory".to_owned(),
                "f.bin".to_owned(),
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "lcm-ota".to_owned(),
                "--slot".to_owned(),
                "0".to_owned(),
                "--version".to_owned(),
                "0".to_owned(),
                "--factory".to_owned(),
                "f.bin".to_owned(),
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "lcm-ota".to_owned(),
                "--slot".to_owned(),
                "0".to_owned(),
                "--version".to_owned(),
                "1".to_owned(),
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "lcm-ota".to_owned(),
                "--slot".to_owned(),
                "0".to_owned(),
                "--version".to_owned(),
                "1".to_owned(),
                "--factory".to_owned(),
                "f.bin".to_owned(),
                "--ble-name=".to_owned(),
            ])
            .is_err()
        );

        let args = super::build_lcm_ota_args(
            "VESC BLE UART",
            1,
            std::path::Path::new("/tmp/factory.bin"),
            6,
            std::path::Path::new("/tmp/lcm-a.bin"),
            std::path::Path::new("/tmp/lcm-b.bin"),
        );
        assert_eq!(
            args,
            vec![
                "ota",
                "ble",
                "--device",
                "VESC BLE UART",
                "--slot",
                "1",
                "/tmp/factory.bin",
                "6",
                "/tmp/lcm-a.bin",
                "/tmp/lcm-b.bin",
            ]
        );
        assert_eq!(
            super::format_lcm_ota_command(std::path::Path::new("/bin/lcm-flash"), &args),
            "/bin/lcm-flash ota ble --device 'VESC BLE UART' --slot 1 /tmp/factory.bin 6 /tmp/lcm-a.bin /tmp/lcm-b.bin"
        );
    }

    #[test]
    fn parse_ramcode_size_extracts_exact_section() {
        let output = "\
lcm-loader  :
section              size        addr
.vectors              192   134217728
.marker                 8   134217920
.text                7120   134217928
.ramcode_extra         32   536870912
.ramcode              164   536870912
Total                7516
";
        assert_eq!(super::parse_ramcode_size(output), Some(164));
        assert_eq!(
            super::parse_ramcode_size("section size addr\n.text 100 0\n"),
            None
        );
    }

    #[test]
    fn parse_thumb_stack_frame_handles_push_sub_and_inlined_symbols() {
        let asm = "\
08000200 <lcm_loader::target::loader_main::h0123456789abcdef>:
 8000200:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}
 8000202:\t4646      \tmov\tr6, r8
 8000204:\tb440      \tpush\t{r6}
 8000206:\tb0be      \tsub\tsp, #248\t@ 0xf8
 8000208:\t4810      \tldr\tr0, [pc, #64]
 800020a:\tf000 f810 \tbl\t8000230 <helper>

08000300 <lcm_loader::target::maintenance::hdeadbeefcafebabe>:
 8000300:\tb5f0      \tpush\t{r4-r7, lr}
 8000302:\tb0ff      \tsub\tsp, #0x1fc
 8000304:\tb084      \tsub\tsp, #16
 8000306:\taf00      \tadd\tr7, sp, #0
 8000308:\t4604      \tmov\tr4, r0

08000400 <lcm_loader::target::maintenance::{{closure}}>:
 8000400:\tb510      \tpush\t{r4, lr}

08000500 <lcm_fw::board::run_app>:
 8000500:\tb580      \tpush\t{r7, lr}
 8000502:\tb090      \tsub\tsp, #64
 8000504:\t2000      \tmovs\tr0, #0
";
        assert_eq!(
            super::parse_thumb_stack_frame(asm, "loader_main"),
            Some(272)
        );
        assert_eq!(
            super::parse_thumb_stack_frame(asm, "maintenance"),
            Some(544)
        );
        assert_eq!(super::parse_thumb_stack_frame(asm, "run_app"), Some(72));
        assert_eq!(super::parse_thumb_stack_frame(asm, "inlined_fn"), None);
    }

    #[test]
    fn sha256_hex_matches_fips_180_4_vectors() {
        assert_eq!(
            super::sha256_hex(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            super::sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            super::sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
    }

    #[test]
    fn format_lcm_budget_table_aligns_columns_and_marks_missing_values() {
        let table = super::format_lcm_budget_table(&[
            super::LcmProfileBudget {
                profile: "pintv".to_owned(),
                loader_bytes: 7_412,
                ramcode_bytes: Some(164),
                app_a_bytes: 3_620,
                app_b_bytes: 3_620,
                stack_loader_main: Some(272),
                stack_maintenance: Some(544),
                stack_run_app: Some(72),
            },
            super::LcmProfileBudget {
                profile: "adv2,bench-ota".to_owned(),
                loader_bytes: 8_170,
                ramcode_bytes: None,
                app_a_bytes: 3_612,
                app_b_bytes: 3_612,
                stack_loader_main: Some(260),
                stack_maintenance: None,
                stack_run_app: None,
            },
        ]);
        assert!(table.contains("LCM Flash & Stack Budget Summary"));
        assert!(table.contains("7,412 B (+748 B)"));
        assert!(table.contains("8,170 B (-10 B)"));
        assert!(table.contains("164 B (+92 B)"));
        assert!(table.contains("n/a"));
        assert!(table.contains("272 B / 544 B / 72 B"));
        assert!(table.contains("260 B / inlined / inlined"));
    }

    #[test]
    fn find_forbidden_lcm_symbols_preserves_spaced_demangled_names() {
        let nm = "\
08002c00 t <lcm_fw::Foo as core::cmp::PartialEq>::eq::h0123456789abcdef
08002c10 t <lcm_fw::Foo as core::fmt::Debug>::panic_fmt::h0123456789abcdef.llvm.999
08002c20 t <core::ops::Range<usize> as core::slice::index::SliceIndex<[u8]>>::slice_index_fail::h0123456789abcdef
08002c30 t <alloc::vec::Vec<u8> as core::ops::Index<usize>>::index::h0123456789abcdef
";
        assert_eq!(
            super::find_forbidden_lcm_symbols(nm),
            vec![
                "<lcm_fw::Foo as core::fmt::Debug>::panic_fmt::h0123456789abcdef.llvm.999",
                "<core::ops::Range<usize> as core::slice::index::SliceIndex<[u8]>>::slice_index_fail::h0123456789abcdef",
            ]
        );
    }
}
