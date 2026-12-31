use std::fs;
use std::path::{Component, Path, PathBuf};
use std::process::ExitCode;

use clap::{Args, ValueEnum};

const DEFAULT_SDK_GIT: &str = "https://github.com/mjc/vesc-rust";
const DEFAULT_SDK_REV: &str = "109cccfae6fa0ef92a632f707ddf023b554324f6";

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(super) enum PackageTemplate {
    /// Stateless echo app-data package with host `FirmwareTest` coverage.
    #[default]
    Minimal,
    /// Stateful telemetry responder returning a typed `VescMessage` snapshot.
    Monitor,
    /// Periodic `Worker` thread with shared state and typed status responses.
    Worker,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct SdkSourceArgs {
    /// Package template to scaffold (`minimal`, `monitor`, or `worker`).
    #[arg(long, value_enum, default_value_t = PackageTemplate::Minimal)]
    pub(super) template: PackageTemplate,
    /// VESC Rust SDK checkout to use for local path dependencies.
    #[arg(long, conflicts_with_all = ["sdk_git", "sdk_rev", "sdk_branch", "sdk_tag"])]
    pub(super) sdk_path: Option<PathBuf>,
    /// Git repository URL for pinned SDK dependencies (`vescpkg-rs`, `vescpkg-build-support`).
    #[arg(long, conflicts_with = "sdk_path")]
    pub(super) sdk_git: Option<String>,
    /// Git revision (commit SHA) to pin when using `--sdk-git`.
    #[arg(long, requires = "sdk_git", conflicts_with_all = ["sdk_branch", "sdk_tag"])]
    pub(super) sdk_rev: Option<String>,
    /// Git branch to track when using `--sdk-git`.
    #[arg(long, requires = "sdk_git", conflicts_with_all = ["sdk_rev", "sdk_tag"])]
    pub(super) sdk_branch: Option<String>,
    /// Git tag to pin when using `--sdk-git`.
    #[arg(long, requires = "sdk_git", conflicts_with_all = ["sdk_rev", "sdk_branch"])]
    pub(super) sdk_tag: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum SdkSource {
    LocalPath(PathBuf),
    Git { url: String, spec: Option<GitRef> },
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum GitRef {
    Rev(String),
    Branch(String),
    Tag(String),
}

impl SdkSourceArgs {
    fn resolve(&self) -> Result<SdkSource, String> {
        if let Some(url) = &self.sdk_git {
            validate_git_token("SDK git URL", url)?;
            let spec = if let Some(rev) = &self.sdk_rev {
                validate_git_token("SDK git rev", rev)?;
                Some(GitRef::Rev(rev.clone()))
            } else if let Some(branch) = &self.sdk_branch {
                validate_git_token("SDK git branch", branch)?;
                Some(GitRef::Branch(branch.clone()))
            } else if let Some(tag) = &self.sdk_tag {
                validate_git_token("SDK git tag", tag)?;
                Some(GitRef::Tag(tag.clone()))
            } else {
                None
            };
            return Ok(SdkSource::Git {
                url: url.clone(),
                spec,
            });
        }
        if let Some(sdk_root) = &self.sdk_path {
            validate_sdk_root(sdk_root)?;
            return Ok(SdkSource::LocalPath(sdk_root.clone()));
        }

        Ok(SdkSource::Git {
            url: DEFAULT_SDK_GIT.to_owned(),
            spec: Some(GitRef::Rev(DEFAULT_SDK_REV.to_owned())),
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct NewArgs {
    /// Cargo package name.
    pub(super) name: String,
    /// Directory to create. Defaults to a directory named after the package.
    #[arg(long)]
    pub(super) path: Option<PathBuf>,
    #[command(flatten)]
    pub(super) sdk: SdkSourceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct InitArgs {
    /// Existing directory to initialize (defaults to the current directory).
    pub(super) path: Option<PathBuf>,
    /// Cargo package name (defaults to the directory name).
    #[arg(long)]
    pub(super) name: Option<String>,
    #[command(flatten)]
    pub(super) sdk: SdkSourceArgs,
}

pub(super) fn run_new(args: NewArgs) -> ExitCode {
    let path = args.path.unwrap_or_else(|| PathBuf::from(&args.name));
    run_initialize(&args.name, &path, &args.sdk, true)
}

pub(super) fn run_init(args: InitArgs) -> ExitCode {
    let path = args.path.unwrap_or_else(|| PathBuf::from("."));
    let name = args.name.or_else(|| {
        let directory = if path.file_name().is_some() {
            path.clone()
        } else {
            path.canonicalize().ok()?
        };
        directory.file_name()?.to_str().map(str::to_owned)
    });
    let Some(name) = name else {
        eprintln!("cargo vescpkg init failed: cannot infer the package name, pass --name");
        return ExitCode::FAILURE;
    };
    run_initialize(&name, &path, &args.sdk, false)
}

fn run_initialize(
    name: &str,
    path: &Path,
    sdk: &SdkSourceArgs,
    create_directory: bool,
) -> ExitCode {
    match initialize(name, path, sdk, create_directory) {
        Ok(()) => {
            println!(
                "Initialized Rust VESC package `{name}` ({}) in {}",
                template_name(sdk.template),
                path.display()
            );
            println!("Next steps:");
            println!("  cd {}", shell_quote(&path.display().to_string()));
            println!("  cargo test");
            println!("  cargo vesc build");
            println!("  cargo vesc size");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg init failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn initialize(
    name: &str,
    path: &Path,
    sdk: &SdkSourceArgs,
    create_directory: bool,
) -> Result<(), String> {
    validate_package_name(name)?;
    let source = sdk.resolve()?;

    if create_directory {
        if path.exists()
            && (!path.is_dir()
                || fs::read_dir(path)
                    .map_err(|error| error.to_string())?
                    .next()
                    .is_some())
        {
            return Err(format!(
                "destination `{}` already exists and is not empty",
                path.display()
            ));
        }
        fs::create_dir_all(path).map_err(|error| error.to_string())?;
    } else if !path.is_dir() {
        return Err(format!("directory `{}` does not exist", path.display()));
    }

    let manifest_dir = path.canonicalize().map_err(|error| error.to_string())?;
    let (sdk_source, build_source) = match &source {
        SdkSource::LocalPath(sdk_root) => {
            let sdk_root = sdk_root.canonicalize().map_err(|error| error.to_string())?;
            let path_clause = |name: &str| -> Result<String, String> {
                let path = relative_path(&manifest_dir, &sdk_root.join("crates").join(name))?;
                Ok(format!("path = {}", toml_string(&path)))
            };
            (
                path_clause("vescpkg-rs")?,
                path_clause("vescpkg-build-support")?,
            )
        }
        SdkSource::Git { url, spec } => {
            let clause = format_git_dependency_clause(url, spec.as_ref());
            (clause.clone(), clause)
        }
    };
    let rs_dep = format!(
        "{{ {sdk_source}, default-features = false, features = [\"macros\", \"panic-never\"] }}"
    );
    let rs_dev_dep = format!("{{ {sdk_source}, features = [\"macros\", \"test-support\"] }}");
    let build_support_dep = format!("{{ {build_source} }}");

    let display_name = display_name(name);
    let mut files = vec![
        (
            ".cargo/config.toml",
            "[target.thumbv7em-none-eabihf]\nlinker = \"arm-none-eabi-gcc\"\n".to_owned(),
        ),
        (
            "Cargo.toml",
            format!(
                "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\ndescription = \"Rust VESC package\"\npublish = false\n\n[package.metadata.vescpkg]\nname = {}\nversion = \"0.1.0\"\naudit-builtins = true\ndeny-panic = true\n\n[dependencies]\nvescpkg-rs = {rs_dep}\n\n[dev-dependencies]\nvescpkg-rs = {rs_dev_dep}\n\n[build-dependencies]\nvescpkg-build-support = {build_support_dep}\n\n[profile.release]\npanic = \"abort\"\nlto = true\ncodegen-units = 1\nopt-level = \"z\"\n\n[workspace]\n",
                toml_string(&display_name),
            ),
        ),
        (
            "build.rs",
            "fn main() {\n    vescpkg_build_support::build_current_package();\n}\n".to_owned(),
        ),
        ("src/main.rs", render_template_main(sdk.template).to_owned()),
        (
            "package/README.md",
            format!(
                "# {display_name}\n\n{}\n",
                template_readme_summary(sdk.template)
            ),
        ),
        (
            "README.md",
            render_project_readme(&display_name, sdk.template),
        ),
        (".gitignore", "/target\n".to_owned()),
    ];
    if sdk.template == PackageTemplate::Monitor {
        files.push(("package/ui.qml", include_str!("monitor.qml").to_owned()));
    }
    // An existing project can have its own editor configuration.
    if !manifest_dir.join(".vscode").exists() {
        files.extend([
            (
                ".vscode/extensions.json",
                include_str!("vscode/extensions.json").to_owned(),
            ),
            (
                ".vscode/launch.json",
                include_str!("vscode/launch.json").to_owned(),
            ),
            (
                ".vscode/settings.json",
                include_str!("vscode/settings.json").to_owned(),
            ),
            (
                ".vscode/tasks.json",
                include_str!("vscode/tasks.json").to_owned(),
            ),
        ]);
    }
    for (relative, _) in &files {
        if manifest_dir.join(relative).exists() {
            return Err(format!(
                "refusing to overwrite `{}`",
                manifest_dir.join(relative).display()
            ));
        }
    }
    for (relative, contents) in files {
        let destination = manifest_dir.join(relative);
        if let Some(parent) = destination.parent() {
            fs::create_dir_all(parent).map_err(|error| error.to_string())?;
        }
        fs::write(destination, contents).map_err(|error| error.to_string())?;
    }
    Ok(())
}

fn format_git_dependency_clause(url: &str, spec: Option<&GitRef>) -> String {
    let git = format!("git = {}", toml_string(url));
    let (key, value) = match spec {
        Some(GitRef::Rev(rev)) => ("rev", rev),
        Some(GitRef::Branch(branch)) => ("branch", branch),
        Some(GitRef::Tag(tag)) => ("tag", tag),
        None => return git,
    };
    format!("{git}, {key} = {}", toml_string(value))
}

fn template_name(template: PackageTemplate) -> &'static str {
    match template {
        PackageTemplate::Minimal => "minimal",
        PackageTemplate::Monitor => "monitor",
        PackageTemplate::Worker => "worker",
    }
}

fn template_readme_summary(template: PackageTemplate) -> &'static str {
    match template {
        PackageTemplate::Minimal => "A minimal no-alloc Rust VESC package.",
        PackageTemplate::Monitor => {
            "Change `gauge_voltage` in `src/main.rs` to calibrate the voltage reading. Edit `package/ui.qml` to change the gauge in VESC Tool."
        }
        PackageTemplate::Worker => "A periodic worker Rust VESC package with typed status replies.",
    }
}

fn render_project_readme(display_name: &str, template: PackageTemplate) -> String {
    format!(
        "# {display_name}\n\n{}\n\n## Build and test\n\nRun these commands from this project directory:\n\n```sh\ncargo test\ncargo vesc build\ncargo vesc size\n```\n\n`cargo vesc build` creates and audits the installable `.vescpkg` package. `cargo vesc size` reports the compiled package size.\n",
        template_readme_summary(template)
    )
}

fn shell_quote(value: &str) -> String {
    format!("'{}'", value.replace('\'', "'\\''"))
}

fn render_template_main(template: PackageTemplate) -> &'static str {
    match template {
        PackageTemplate::Minimal => {
            r#"#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use vescpkg_rs::AppDataReplyBuffer;
use vescpkg_rs::prelude::*;

struct Package;
struct Shared;
struct EchoAppData;

impl VescPackage for Package {
    type Shared = Shared;
    type Imu = ();
    type AppData = EchoAppData;
    type AppDataReply = AppDataReplyBuffer;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(Shared);
        payload.write_app_data(EchoAppData);
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

vescpkg_rs::vesc_package!(Package);

impl AppDataHandler<Shared> for EchoAppData {
    fn handle(
        &mut self,
        _shared: &Shared,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) {
        let _ = reply.write_bytes(packet.as_bytes());
    }
}

#[cfg(test)]
mod tests {
    use super::Package;
    use vescpkg_rs::PackageStopDisposition;
    use vescpkg_rs::test_support::{FirmwareTest, TestPackage};

    #[test]
    fn echoes_app_data_packets_through_production_handler() {
        let fw = FirmwareTest::new();
        let mut pkg = TestPackage::<Package>::start(&fw).expect("start package");

        let reply = pkg.send_app_data(b"vesc").expect("reply");
        assert_eq!(reply, b"vesc");
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}
"#
        }
        PackageTemplate::Monitor => {
            r#"#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use core::sync::atomic::{AtomicU32, Ordering};

use vescpkg_rs::AppDataReplyBuffer;
use vescpkg_rs::prelude::*;

const STATUS_COMMAND: u8 = 1;

#[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
#[vesc_message(id = STATUS_COMMAND, endian = "be")]
struct MonitorStatus {
    #[vesc_message(wire = u16, scale = 100.0)]
    voltage_v: f32,
    #[vesc_message(wire = i16, scale = 10.0)]
    mosfet_temp_c: f32,
    #[vesc_message(wire = i16, scale = 10.0)]
    motor_temp_c: f32,
    queries: u32,
}

// Adjust this offset to calibrate the display against a reference reading.
fn gauge_voltage(input: vescpkg_rs::InputVoltage) -> f32 {
    const OFFSET_V: f32 = 0.0;
    input.voltage().as_volts() + OFFSET_V
}

struct MonitorShared {
    queries: AtomicU32,
}

struct Package;
struct MonitorAppData;

impl VescPackage for Package {
    type Shared = MonitorShared;
    type Imu = ();
    type AppData = MonitorAppData;
    type AppDataReply = AppDataReplyBuffer<{ MonitorStatus::WIRE_LEN }>;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(MonitorShared {
            queries: AtomicU32::new(0),
        });
        payload.write_app_data(MonitorAppData);
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

vescpkg_rs::vesc_package!(Package);

impl AppDataHandler<MonitorShared> for MonitorAppData {
    fn handle(
        &mut self,
        shared: &MonitorShared,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) {
        if packet.as_bytes() != [STATUS_COMMAND] {
            return;
        }
        let telemetry = fw.telemetry();
        let status = MonitorStatus {
            voltage_v: gauge_voltage(telemetry.input_voltage()),
            mosfet_temp_c: telemetry
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            motor_temp_c: telemetry
                .motor_temperature()
                .temperature()
                .as_degrees_celsius(),
            queries: shared
                .queries
                .fetch_add(1, Ordering::AcqRel)
                .saturating_add(1),
        };
        let mut encoded = [0_u8; MonitorStatus::WIRE_LEN];
        if status.encode(&mut encoded).is_some() {
            let _ = reply.write_bytes(&encoded);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{MonitorStatus, Package, STATUS_COMMAND};
    use vescpkg_rs::prelude::{Temperature, Voltage};
    use vescpkg_rs::test_support::{FirmwareTest, TestPackage};
    use vescpkg_rs::{InputVoltage, MosfetTemperature, MotorTemperature, PackageStopDisposition};

    #[test]
    fn monitor_reports_live_telemetry_through_production_handler() {
        let fw = FirmwareTest::new();
        fw.set_input_voltage_and_temperatures(
            InputVoltage::new(Voltage::from_volts(50.4)),
            MosfetTemperature::new(Temperature::from_degrees_celsius(32.5)),
            MotorTemperature::new(Temperature::from_degrees_celsius(41.0)),
        );
        let mut pkg = TestPackage::<Package>::start(&fw).expect("start package");

        let reply = pkg.send_app_data(&[STATUS_COMMAND]).expect("reply");
        let status = MonitorStatus::decode(&reply).expect("decode status");
        assert!((status.voltage_v - 50.4).abs() < 0.02);
        assert!((status.mosfet_temp_c - 32.5).abs() < 0.2);
        assert!((status.motor_temp_c - 41.0).abs() < 0.2);
        assert_eq!(status.queries, 1);

        fw.set_input_voltage_and_temperatures(
            InputVoltage::new(Voltage::from_volts(48.0)),
            MosfetTemperature::new(Temperature::from_degrees_celsius(30.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(-5.0)),
        );
        let reply = pkg.send_app_data(&[STATUS_COMMAND]).expect("second reply");
        // Big-endian fields read by package/ui.qml, including the command ID.
        assert_eq!(reply, [1_u8, 0x12, 0xc0, 1, 44, 0xff, 0xce, 0, 0, 0, 2]);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}
"#
        }
        PackageTemplate::Worker => {
            r#"#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use core::sync::atomic::{AtomicU32, Ordering};
use core::time::Duration;

use vescpkg_rs::AppDataReplyBuffer;
use vescpkg_rs::prelude::*;

const STATUS_COMMAND: u8 = 1;
const WORKER_PERIOD: Duration = Duration::from_millis(50);

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
#[vesc_message(id = STATUS_COMMAND, endian = "le")]
struct WorkerStatus {
    ticks: u32,
}

struct WorkerShared {
    ticks: AtomicU32,
}

struct Package;
struct LoopWorker;
struct WorkerAppData;

impl Worker<WorkerShared> for LoopWorker {
    type Seed = ();

    fn start(
        _shared: &WorkerShared,
        (): (),
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        Some(Self)
    }

    fn step(
        &mut self,
        shared: &WorkerShared,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        shared.ticks.fetch_add(1, Ordering::AcqRel);
        Some(WORKER_PERIOD)
    }
}

impl AppDataHandler<WorkerShared> for WorkerAppData {
    fn handle(
        &mut self,
        shared: &WorkerShared,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) {
        if packet.as_bytes() != [STATUS_COMMAND] {
            return;
        }
        let status = WorkerStatus {
            ticks: shared.ticks.load(Ordering::Acquire),
        };
        let mut encoded = [0_u8; WorkerStatus::WIRE_LEN];
        if status.encode(&mut encoded).is_some() {
            let _ = reply.write_bytes(&encoded);
        }
    }
}

impl VescPackage for Package {
    type Shared = WorkerShared;
    type Imu = ();
    type AppData = WorkerAppData;
    type AppDataReply = AppDataReplyBuffer<{ WorkerStatus::WIRE_LEN }>;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(WorkerShared {
            ticks: AtomicU32::new(0),
        });
        payload.write_app_data(WorkerAppData);
        Ok(())
    }

    fn start(ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        const STACK_BYTES: usize = 1_024;
        ctx.spawn_worker::<LoopWorker, STACK_BYTES>(
            vescpkg_rs::thread_name!("Package Worker"),
            (),
        )
    }
}

vescpkg_rs::vesc_package!(Package);

#[cfg(test)]
mod tests {
    use super::{LoopWorker, Package, STATUS_COMMAND, WORKER_PERIOD, WorkerStatus};
    use vescpkg_rs::PackageStopDisposition;
    use vescpkg_rs::test_support::{FirmwareTest, TestPackage};

    #[test]
    fn worker_advances_state_and_reports_status() {
        let fw = FirmwareTest::new();
        let mut pkg = TestPackage::<Package>::start(&fw).expect("start package");
        {
            let mut worker = pkg
                .spawn_worker_harness::<LoopWorker>(())
                .expect("spawned worker");
            assert_eq!(worker.step(), Some(WORKER_PERIOD));
            assert_eq!(worker.step(), Some(WORKER_PERIOD));
        }

        let reply = pkg.send_app_data(&[STATUS_COMMAND]).expect("reply");
        let status = WorkerStatus::decode(&reply).expect("decode status");
        assert_eq!(status.ticks, 2);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}
"#
        }
    }
}

fn validate_package_name(name: &str) -> Result<(), String> {
    if name.is_empty()
        || !name.as_bytes()[0].is_ascii_alphanumeric()
        || !name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'-' || byte == b'_')
    {
        return Err(format!(
            "invalid Cargo package name `{name}`; use ASCII letters, digits, `-`, or `_`"
        ));
    }
    Ok(())
}

fn validate_git_token(label: &str, value: &str) -> Result<(), String> {
    if value.is_empty()
        || value
            .chars()
            .any(|ch| ch.is_whitespace() || ch.is_control())
    {
        return Err(format!(
            "invalid {label} `{value}`; must be non-empty without whitespace or control characters"
        ));
    }
    Ok(())
}

fn validate_sdk_root(root: &Path) -> Result<(), String> {
    for relative in [
        "crates/vescpkg-rs/Cargo.toml",
        "crates/vescpkg-build-support/Cargo.toml",
    ] {
        if !root.join(relative).is_file() {
            return Err(format!(
                "SDK checkout `{}` is missing `{relative}`",
                root.display()
            ));
        }
    }
    Ok(())
}

fn relative_path(from: &Path, to: &Path) -> Result<String, String> {
    let from_components = from.components().collect::<Vec<_>>();
    let to_components = to.components().collect::<Vec<_>>();
    let common = from_components
        .iter()
        .zip(&to_components)
        .take_while(|(left, right)| left == right)
        .count();
    if common == 0
        || is_prefix_component(from_components.first())
            != is_prefix_component(to_components.first())
    {
        return Err(
            "SDK checkout and package directory must be on a compatible filesystem root".to_owned(),
        );
    }
    let mut parts = vec!["..".to_owned(); from_components.len() - common];
    parts.extend(
        to_components[common..]
            .iter()
            .map(|component| component.as_os_str().to_string_lossy().into_owned()),
    );
    if parts.is_empty() {
        parts.push(".".to_owned());
    }
    Ok(parts.join("/"))
}

const fn is_prefix_component(component: Option<&Component<'_>>) -> bool {
    match component {
        Some(Component::Prefix(_)) => true,
        Some(
            Component::RootDir | Component::CurDir | Component::ParentDir | Component::Normal(_),
        )
        | None => false,
    }
}

fn display_name(name: &str) -> String {
    name.split(['-', '_'])
        .map(|part| {
            let mut chars = part.chars();
            chars.next().map_or_else(String::new, |first| {
                first.to_uppercase().chain(chars).collect()
            })
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn toml_string(value: &str) -> String {
    use toml_writer::{ToTomlValue, TomlStringBuilder};
    TomlStringBuilder::new(value).as_basic().to_toml_value()
}

#[cfg(test)]
mod tests {
    use super::{GitRef, PackageTemplate, SdkSource, SdkSourceArgs, initialize};
    use std::path::{Path, PathBuf};

    fn read_manifest(dir: &Path) -> toml_edit::DocumentMut {
        std::fs::read_to_string(dir.join("Cargo.toml"))
            .unwrap()
            .parse()
            .unwrap()
    }

    #[test]
    fn git_dependency_round_trips_quoted_toml_values() {
        let url = "https://example.invalid/a\"b\\c";
        let branch = "escapes\tand\nquotes\"";
        let clause = super::format_git_dependency_clause(url, Some(&GitRef::Branch(branch.into())));
        let doc = format!("sdk = {{ {clause} }}")
            .parse::<toml_edit::DocumentMut>()
            .unwrap();
        assert_eq!(doc["sdk"]["git"].as_str(), Some(url));
        assert_eq!(doc["sdk"]["branch"].as_str(), Some(branch));
    }

    fn sdk_root() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .find(|ancestor| {
                ancestor.join("crates/vescpkg-rs/Cargo.toml").is_file()
                    && ancestor
                        .join("crates/vescpkg-build-support/Cargo.toml")
                        .is_file()
            })
            .expect("locate SDK checkout")
            .to_path_buf()
    }

    #[test]
    fn sdk_source_defaults_to_portable_pinned_git_checkout() {
        let source = SdkSourceArgs {
            template: PackageTemplate::Minimal,
            sdk_path: None,
            sdk_git: None,
            sdk_rev: None,
            sdk_branch: None,
            sdk_tag: None,
        }
        .resolve()
        .expect("resolve default SDK source");

        assert_eq!(
            source,
            SdkSource::Git {
                url: "https://github.com/mjc/vesc-rust".to_owned(),
                spec: Some(GitRef::Rev(
                    "109cccfae6fa0ef92a632f707ddf023b554324f6".to_owned()
                )),
            }
        );
    }

    #[test]
    fn sdk_source_preserves_explicit_local_path() {
        let sdk_root = sdk_root();
        let source = SdkSourceArgs {
            template: PackageTemplate::Minimal,
            sdk_path: Some(sdk_root.clone()),
            sdk_git: None,
            sdk_rev: None,
            sdk_branch: None,
            sdk_tag: None,
        }
        .resolve()
        .expect("resolve explicit local SDK source");

        assert_eq!(source, SdkSource::LocalPath(sdk_root));
    }

    #[test]
    fn sdk_source_preserves_explicit_git_ref_kinds() {
        for (rev, branch, tag, expected) in [
            (
                Some("0123456789abcdef"),
                None,
                None,
                GitRef::Rev("0123456789abcdef".to_owned()),
            ),
            (
                None,
                Some("release/1.x"),
                None,
                GitRef::Branch("release/1.x".to_owned()),
            ),
            (None, None, Some("v1.2.3"), GitRef::Tag("v1.2.3".to_owned())),
        ] {
            let source = SdkSourceArgs {
                template: PackageTemplate::Minimal,
                sdk_path: None,
                sdk_git: Some("https://example.invalid/vesc-rust.git".to_owned()),
                sdk_rev: rev.map(str::to_owned),
                sdk_branch: branch.map(str::to_owned),
                sdk_tag: tag.map(str::to_owned),
            }
            .resolve()
            .expect("resolve explicit git source");

            assert_eq!(
                source,
                SdkSource::Git {
                    url: "https://example.invalid/vesc-rust.git".to_owned(),
                    spec: Some(expected),
                }
            );
        }
    }

    fn local_sdk(template: PackageTemplate) -> SdkSourceArgs {
        SdkSourceArgs {
            template,
            sdk_path: Some(sdk_root()),
            sdk_git: None,
            sdk_rev: None,
            sdk_branch: None,
            sdk_tag: None,
        }
    }

    #[test]
    fn new_creates_buildable_minimal_package_from_native_template() {
        let root = tempfile::tempdir().expect("temp root");
        let package = root.path().join("sample-package");

        initialize(
            "sample-package",
            &package,
            &local_sdk(PackageTemplate::Minimal),
            true,
        )
        .expect("initialize package");

        assert!(package.join(".cargo/config.toml").is_file());
        assert!(package.join("Cargo.toml").is_file());
        assert!(package.join("build.rs").is_file());
        assert!(package.join("src/main.rs").is_file());
        assert!(package.join("package/README.md").is_file());
        let manifest = read_manifest(&package);
        let meta = &manifest["package"]["metadata"]["vescpkg"];
        assert_eq!(meta["audit-builtins"].as_bool(), Some(true));
        assert_eq!(meta["deny-panic"].as_bool(), Some(true));
        assert!(manifest["workspace"].is_table());
        for (section, feature) in [
            ("dependencies", "panic-never"),
            ("dev-dependencies", "test-support"),
        ] {
            let sdk = &manifest[section]["vescpkg-rs"];
            assert!(sdk["path"].as_str().unwrap().starts_with("../"));
            let features = sdk["features"].as_array().unwrap();
            assert_eq!(features.len(), 2);
            for wanted in ["macros", feature] {
                assert!(features.iter().any(|value| value.as_str() == Some(wanted)));
            }
        }
        let release = &manifest["profile"]["release"];
        assert_eq!(release["panic"].as_str(), Some("abort"));
        assert_eq!(release["lto"].as_bool(), Some(true));
        assert_eq!(release["codegen-units"].as_integer(), Some(1));
        assert_eq!(release["opt-level"].as_str(), Some("z"));
        let entrypoint = std::fs::read_to_string(package.join("src/main.rs")).expect("entrypoint");
        assert!(entrypoint.contains("#![forbid(unsafe_code)]"));
        assert!(entrypoint.contains("vescpkg_rs::vesc_package!(Package);"));
        assert!(entrypoint.contains("FirmwareTest::new()"));
    }

    #[test]
    fn new_supports_monitor_worker_and_pinned_git_sdk_templates() {
        let root = tempfile::tempdir().expect("temp root");
        let monitor_dir = root.path().join("battery-monitor");
        initialize(
            "battery-monitor",
            &monitor_dir,
            &SdkSourceArgs {
                template: PackageTemplate::Monitor,
                sdk_path: None,
                sdk_git: Some("https://example.invalid/vesc-rust.git".to_owned()),
                sdk_rev: Some("0123456789abcdef".to_owned()),
                sdk_branch: None,
                sdk_tag: None,
            },
            true,
        )
        .expect("initialize git monitor");
        let manifest = read_manifest(&monitor_dir);
        let sdk = &manifest["dependencies"]["vescpkg-rs"];
        assert_eq!(
            sdk["git"].as_str(),
            Some("https://example.invalid/vesc-rust.git")
        );
        assert_eq!(sdk["rev"].as_str(), Some("0123456789abcdef"));
        let monitor_main =
            std::fs::read_to_string(monitor_dir.join("src/main.rs")).expect("monitor main");
        assert!(monitor_main.contains("struct MonitorStatus"));
        assert!(monitor_main.contains("VescMessage"));

        let worker_dir = root.path().join("periodic-worker");
        initialize(
            "periodic-worker",
            &worker_dir,
            &local_sdk(PackageTemplate::Worker),
            true,
        )
        .expect("initialize worker");
        let worker_main =
            std::fs::read_to_string(worker_dir.join("src/main.rs")).expect("worker main");
        assert!(worker_main.contains("impl Worker<WorkerShared> for LoopWorker"));
        assert!(worker_main.contains("spawn_worker::<LoopWorker, STACK_BYTES>"));
    }

    #[test]
    fn init_adds_scaffold_to_existing_directory_without_overwriting_files() {
        let root = tempfile::tempdir().expect("temp root");
        let editor = root.path().join(".vscode");
        std::fs::create_dir(&editor).expect("editor directory");
        std::fs::write(editor.join("settings.json"), "{}").expect("user settings");

        initialize(
            "sample-package",
            root.path(),
            &local_sdk(PackageTemplate::Minimal),
            false,
        )
        .expect("initialize package");

        assert!(root.path().join("Cargo.toml").is_file());
        assert_eq!(
            std::fs::read_to_string(editor.join("settings.json")).expect("user settings"),
            "{}"
        );
        assert!(!editor.join("tasks.json").exists());
    }

    #[test]
    fn init_refuses_to_overwrite_a_manifest() {
        let root = tempfile::tempdir().expect("temp root");
        std::fs::write(root.path().join("Cargo.toml"), "keep manifest").expect("manifest");

        let error = initialize(
            "sample-package",
            root.path(),
            &local_sdk(PackageTemplate::Minimal),
            false,
        )
        .expect_err("existing manifest must be rejected");

        assert!(error.contains("refusing to overwrite"));
        assert_eq!(
            std::fs::read_to_string(root.path().join("Cargo.toml")).expect("manifest"),
            "keep manifest"
        );
    }

    #[test]
    fn package_name_validation_rejects_paths_and_leading_punctuation() {
        for name in ["../escape", "-leading", "bad name"] {
            let root = tempfile::tempdir().expect("temp root");
            assert!(
                initialize(
                    name,
                    &root.path().join("package"),
                    &local_sdk(PackageTemplate::Minimal),
                    true,
                )
                .is_err()
            );
        }
    }

    #[test]
    fn templates_use_v2_vesc_package_lifecycle() {
        const REMOVED_API: [&str; 11] = [
            "PackageRuntimeState",
            "PackageStart<",
            "StatefulPackageStart",
            "StatefulCallbackContext",
            "FirmwareMutex",
            "install_runtime_state",
            "install_stateless",
            "ThreadSpec",
            "ThreadContext",
            "write_prefix",
            "vescpkg_rs::testing",
        ];
        for template in [
            PackageTemplate::Minimal,
            PackageTemplate::Monitor,
            PackageTemplate::Worker,
        ] {
            let source = super::render_template_main(template);
            for removed in REMOVED_API {
                assert!(
                    !source.contains(removed),
                    "{template:?} template still uses `{removed}`"
                );
            }
            assert!(source.contains("impl VescPackage for Package"));
            assert!(source.contains("type Imu = ();"));
            assert!(source.contains("type CustomConfig = ();"));
            assert!(source.contains("vescpkg_rs::vesc_package!(Package);"));
            assert!(source.contains("TestPackage::<Package>::start(&fw)"));
        }
    }
}
