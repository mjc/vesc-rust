use std::num::NonZeroU16;
use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Args, CommandFactory, FromArgMatches, Parser, Subcommand, ValueEnum};
use vescpkg_client::DeviceArgs;
#[cfg(test)]
use vescpkg_client::{BleSelector, DeviceTarget};

use crate::package_format::PackageCompression;
use crate::package_transport::motion::{MonitorFormat, MonitorOptions, monitor};

mod appconf;
mod can;
mod completions;
mod discovery;
mod doctor;
mod extensions;
mod init;
mod lisp;
mod packages;
mod probes;
mod profiles;
mod qml;
pub(crate) mod unsupported;

#[cfg(test)]
mod tests;

#[derive(Debug, Parser)]
#[command(
    name = "cargo-vescpkg",
    version,
    bin_name = "cargo vescpkg",
    about = "Build, audit, install, and probe Rust VESC packages without VESC Tool",
    after_help = "\
From the workspace root:
  cargo vescpkg doctor
  cargo vescpkg build -p float-out-boy
  cargo vescpkg size -p float-out-boy
  cargo vescpkg --local fob --help

Inside a VESC package, omit -p for build, check, audit and size.
Deploy replaces the installed package. Use run to start or stop it without uploading.",
    arg_required_else_help = true
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum Command {
    /// Generate shell completions for this CLI.
    Completions { shell: clap_complete::Shell },
    /// Open an interactive LispBM prompt on a controller. Expressions run on the device.
    Lisp(lisp::LispArgs),
    /// List vescpkg-* companions on PATH without running them (offline).
    #[command(display_order = 13)]
    Extensions(ExtensionsArgs),
    /// Check host Rust, ARM toolchain, and companion readiness (offline).
    #[command(display_order = 12)]
    Doctor(doctor::DoctorArgs),
    /// Resolve package, target entry point, and capabilities from Cargo metadata (offline).
    #[command(display_order = 14)]
    Resolve(ResolveArgs),
    /// Discover nearby VESC BLE and USB serial devices (read-only).
    #[command(display_order = 40)]
    Scan(discovery::ScanArgs),
    /// Compile, audit, assemble, and validate a package artifact (offline).
    #[command(display_order = 20)]
    Check(BuildArgs<false>),
    /// Build and audit a package, then print the archive path (offline).
    #[command(display_order = 21)]
    Build(BuildArgs<false>),
    /// Audit an ARM ELF32 binary for layout, relocations, and stack rules (offline).
    #[command(name = "elf-audit", visible_alias = "audit", display_order = 22)]
    ElfAudit(ElfAuditArgs),
    /// Report ELF section, symbol, and `.vescpkg` archive sizes (offline).
    #[command(name = "size-report", visible_alias = "size", display_order = 23)]
    SizeReport(SizeReportArgs),
    /// Rebuild on input changes; install on a device only with --auto-install.
    #[command(display_order = 26)]
    Watch(WatchArgs),
    /// Validate and summarize a `.vescpkg` archive (offline).
    #[command(display_order = 24)]
    Inspect(InspectArgs),
    /// Create a Rust VESC package from a template: minimal, monitor, worker (offline).
    #[command(display_order = 10)]
    New(init::NewArgs),
    /// Add a package scaffold to an existing directory without overwriting (offline).
    #[command(display_order = 11)]
    Init(init::InitArgs),
    /// Pack a `pkgdesc.qml` descriptor and assets into a `.vescpkg` archive (offline).
    #[command(name = "package-pack", display_order = 25)]
    PackagePack(PackagePackArgs),
    /// Play one short FOC-audio beep via the installed loopback package (device).
    #[command(display_order = 51)]
    AudioBeep(DeviceArgs),
    /// Probe the installed loopback package and check responses (device).
    #[command(name = "loopback", display_order = 50)]
    Probe(DeviceArgs),
    /// Send package app-data bytes (alias: `device message app-data`).
    #[command(display_order = 60)]
    CustomAppData(CustomAppDataArgs),
    /// Read raw custom-config bytes (alias: `device config custom read`).
    #[command(display_order = 61)]
    CustomConfig(CustomConfigArgs),
    /// Read odometer and uptime (alias: `device firmware values`).
    #[command(display_order = 62)]
    FirmwareValues(DeviceArgs),
    /// Stream read-only IMU and setup samples to a new CSV (device).
    #[command(display_order = 42)]
    MotionLog {
        #[command(flatten)]
        device: DeviceArgs,
        #[arg(long)]
        output: PathBuf,
        #[arg(long, default_value = "100")]
        samples: NonZeroU16,
    },
    /// Read or update firmware IMU gains (alias: `device config imu`).
    #[command(display_order = 63)]
    FirmwareImu(FirmwareImuArgs),
    /// Read LispBM runtime statistics (alias: `device firmware lisp-stats`).
    #[command(display_order = 64)]
    LispStats(DeviceArgs),
    /// Read and verify QML App UI bytes (alias: `device qml read`).
    #[command(name = "qml-read", display_order = 65)]
    QmlRead(QmlReadArgs),
    /// Probe the installed control-loop package for timing (device).
    #[command(name = "control-loop", display_order = 52)]
    ControlLoopProbe(DeviceArgs),
    /// Build, install, and probe the control-loop package (device).
    #[command(name = "control-loop-deploy", display_order = 53)]
    ControlLoopDeploy(DeployArgs),
    /// Run CAN, config, firmware, message, monitor, profile, and QML commands.
    #[command(display_order = 41)]
    Device(DeviceCliArgs),
    /// Install an existing `.vescpkg` archive on a device and request start.
    #[command(display_order = 31)]
    PackageInstall(PackageInstallArgs),
    /// Start or stop the installed LispBM package without uploading (device).
    #[command(display_order = 32)]
    Run(PackageRunArgs),
    /// Stop and erase installed package data from a device.
    #[command(display_order = 33)]
    ErasePackage(PackageEraseArgs),
    /// Build a Cargo package and install it on a device (replaces package).
    #[command(display_order = 30)]
    Deploy(DeployArgs),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum LispRunAction {
    Start,
    Stop,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackageRunArgs {
    /// Start or stop the installed package.
    action: LispRunAction,
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceCliArgs {
    #[command(subcommand)]
    command: DeviceCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceCommand {
    /// Discover CAN-connected VESC nodes via the local bridge controller.
    Can(can::DeviceCanArgs),
    /// Export, inspect, patch, import, or verify firmware and custom configs.
    Config(DeviceConfigArgs),
    /// Read firmware identity, setup values, and LispBM runtime stats.
    Firmware(DeviceFirmwareArgs),
    /// Send package app-data bytes or raw VESC protocol commands.
    Message(DeviceMessageArgs),
    /// Stream read-only firmware setup values as a table, JSONL, or CSV.
    Monitor(DeviceMonitorArgs),
    /// Manage saved user-owned VESC device profiles (add, rename, remove, list, show, resolve).
    Profile(profiles::DeviceProfileArgs),
    /// Read and verify the installed QML App UI.
    Qml(DeviceQmlArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct DeviceMonitorArgs {
    #[command(flatten)]
    device: DeviceArgs,
    /// Output format (`table`, `jsonl`, or `csv`).
    #[arg(long, value_enum, default_value_t = MonitorFormat::Table)]
    format: MonitorFormat,
    /// Polling interval in milliseconds (50–60000).
    #[arg(long, default_value_t = 250, value_parser = clap::value_parser!(u16).range(50..=60000))]
    interval_ms: u16,
    /// Optional finite number of samples to record before exiting.
    #[arg(long)]
    samples: Option<NonZeroU16>,
    /// Write samples to a new file instead of stdout.
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceFirmwareArgs {
    #[command(subcommand)]
    command: DeviceFirmwareCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceFirmwareCommand {
    /// Read hardware name, firmware version, and the reported controller UUID.
    Identity(DeviceArgs),
    /// Read odometer and uptime from firmware setup values.
    Values(DeviceArgs),
    /// Read LispBM runtime statistics.
    LispStats(DeviceArgs),
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceConfigArgs {
    #[command(subcommand)]
    command: DeviceConfigCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceConfigCommand {
    /// Export, inspect, patch, import, or verify durable firmware `app_configuration`.
    #[command(name = "appconf", visible_alias = "app")]
    AppConf(appconf::DeviceAppConfArgs),
    /// Read firmware IMU gains, or update them with --set-live [--store].
    Imu(FirmwareImuArgs),
    /// Read raw bytes from indexed firmware custom configs.
    Custom(DeviceCustomConfigArgs),
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceCustomConfigArgs {
    #[command(subcommand)]
    command: DeviceCustomConfigCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceCustomConfigCommand {
    /// Read raw bytes from an indexed firmware custom configuration.
    Read(CustomConfigArgs),
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceMessageArgs {
    #[command(subcommand)]
    command: DeviceMessageCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceMessageCommand {
    /// Send package-defined payload bytes to the installed package app-data handler.
    AppData(CustomAppDataArgs),
    /// Send one raw VESC command and wait for a matching reply; command effects are firmware-defined.
    Raw(RawMessageArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct RawMessageArgs {
    /// Raw VESC command byte.
    #[arg(long)]
    command: u8,
    /// Raw command payload bytes as decimal values, comma separated (maximum 511 bytes).
    #[arg(long, value_delimiter = ',', num_args = 1.., value_parser = clap::value_parser!(u8))]
    payload: Vec<u8>,
    /// Expected reply command byte; defaults to --command.
    #[arg(long)]
    reply_command: Option<u8>,
    /// Reply wait timeout in milliseconds (1–60000). Requests are never retried.
    #[arg(long, default_value_t = 2000, value_parser = clap::value_parser!(u16).range(1..=60000))]
    timeout_ms: u16,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceQmlArgs {
    #[command(subcommand)]
    command: DeviceQmlCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceQmlCommand {
    /// Read and verify QML App UI metadata and bytes from a device.
    Read(QmlReadArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct WatchArgs {
    #[command(flatten)]
    build: BuildArgs,
    #[command(flatten)]
    device: DeviceArgs,
    /// Install each successfully rebuilt package on the selected VESC.
    #[arg(long)]
    auto_install: bool,
    #[arg(long, default_value = "500")]
    /// Poll interval used while watching package inputs, in milliseconds.
    poll_interval_ms: NonZeroU16,
    #[arg(long)]
    skip_qml: bool,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ExtensionsArgs {
    /// Emit a JSON inventory.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ResolveArgs {
    /// Cargo package name. Defaults to the current or sole VESC package.
    #[arg(short = 'p', long)]
    package: Option<String>,
    /// Path to `Cargo.toml`.
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    /// Select a specific binary target when a package defines multiple targets.
    #[arg(long, conflicts_with = "lib")]
    bin: Option<String>,
    /// Select the package's library target when a package defines multiple targets.
    #[arg(long, conflicts_with = "bin")]
    lib: bool,
    /// Cargo features to pass to `cargo metadata`.
    #[arg(long)]
    features: Option<String>,
    /// Emit machine-readable JSON instead of text.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
#[group(skip)]
struct BuildArgs<const EXPLICIT: bool = true> {
    /// Cargo package name. Required for deploy and watch.
    #[arg(short = 'p', long, required = EXPLICIT)]
    package: Option<String>,
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    /// Select a specific binary target when a package defines multiple targets.
    #[arg(long, conflicts_with = "lib")]
    bin: Option<String>,
    /// Select the package's library target when a package defines multiple targets.
    #[arg(long, conflicts_with = "bin")]
    lib: bool,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long)]
    features: Option<String>,
    /// Compression strategy for `.vescpkg` and QML `qCompress` payloads.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct CustomAppDataArgs {
    /// Bytes passed to the installed package; their meaning is package-defined.
    #[arg(value_delimiter = ',', num_args = 1..)]
    payload: Vec<u8>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct CustomConfigArgs {
    /// Custom configuration index to read.
    #[arg(long, default_value_t = 0)]
    index: u8,
    /// Atomically replace this file with the exact response bytes; existing files are overwritten.
    #[arg(short, long)]
    output: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct FirmwareImuArgs {
    #[arg(long, num_args = 3, value_names = ["KP", "KI", "DECAY"])]
    set_live: Option<Vec<f32>>,
    #[arg(long, requires = "set_live")]
    store: bool,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ElfAuditArgs {
    /// Cargo package name. Defaults to the current VESC package.
    #[arg(short = 'p', long)]
    package: Option<String>,
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    /// Select a specific binary target when a package defines multiple targets.
    #[arg(long, conflicts_with_all = ["lib", "elf"])]
    bin: Option<String>,
    /// Select the package's library target when a package defines multiple targets.
    #[arg(long, conflicts_with_all = ["bin", "elf"])]
    lib: bool,
    #[arg(long, conflicts_with_all = ["manifest_path", "features", "target", "profile"])]
    elf: Option<PathBuf>,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long)]
    features: Option<String>,
    #[arg(long)]
    no_builtins: bool,
    #[arg(long)]
    deny_panic: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct SizeReportArgs {
    /// Cargo package name. Defaults to the current VESC package.
    #[arg(short = 'p', long)]
    package: Option<String>,
    #[arg(long, conflicts_with_all = ["elf", "vescpkg"])]
    manifest_path: Option<PathBuf>,
    /// Select a specific binary target when a package defines multiple targets.
    #[arg(long, conflicts_with_all = ["lib", "elf", "vescpkg"])]
    bin: Option<String>,
    /// Select the package's library target when a package defines multiple targets.
    #[arg(long, conflicts_with_all = ["bin", "elf", "vescpkg"])]
    lib: bool,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long, conflicts_with_all = ["elf", "vescpkg"])]
    features: Option<String>,
    /// Build the package before collecting size metrics.
    #[arg(long, conflicts_with_all = ["elf", "vescpkg"])]
    build: bool,
    /// Inspect an explicit ARM ELF32 file directly instead of resolving via Cargo metadata.
    #[arg(long, conflicts_with_all = ["manifest_path", "features", "target", "profile"])]
    elf: Option<PathBuf>,
    /// Inspect an explicit `.vescpkg` file directly instead of resolving via Cargo metadata.
    #[arg(long)]
    vescpkg: Option<PathBuf>,
    /// Compare against a supplied upstream `.vescpkg` archive without rebuilding upstream.
    #[arg(long, value_name = "PATH")]
    compare: Option<PathBuf>,
    /// Number of largest loaded symbols to display.
    #[arg(long, default_value = "20")]
    top: usize,
    /// Emit machine-readable JSON instead of text tables.
    #[arg(long)]
    json: bool,
    /// Compression strategy for `--build` archives and QML `qCompress` measurement.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct InspectArgs {
    /// Package archive to inspect.
    package: PathBuf,
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum ExplicitArtifacts {
    Elf(PathBuf),
    Vescpkg(PathBuf),
    ElfAndVescpkg { elf: PathBuf, vescpkg: PathBuf },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum SizeReportInput {
    PackageBuild {
        package: Option<String>,
        manifest_path: Option<PathBuf>,
        bin: Option<String>,
        lib: bool,
        target: String,
        profile: String,
        features: Option<String>,
        build: bool,
    },
    Explicit {
        package: String,
        artifacts: ExplicitArtifacts,
    },
}

impl SizeReportArgs {
    pub(super) fn try_into_input(self) -> Result<SizeReportInput, String> {
        let Self {
            package,
            manifest_path,
            bin,
            lib,
            target,
            profile,
            features,
            build,
            elf,
            vescpkg,
            ..
        } = self;
        let has_build_options =
            build || manifest_path.is_some() || features.is_some() || bin.is_some() || lib;
        match (elf, vescpkg) {
            (None, None) => Ok(SizeReportInput::PackageBuild {
                package,
                manifest_path,
                bin,
                lib,
                target,
                profile,
                features,
                build,
            }),
            (Some(_), _) | (_, Some(_)) if has_build_options => Err(
                "--elf/--vescpkg cannot be combined with --build, --manifest-path, or --features"
                    .to_owned(),
            ),
            (Some(path), None) => Ok(SizeReportInput::Explicit {
                package: package.unwrap_or_default(),
                artifacts: ExplicitArtifacts::Elf(path),
            }),
            (None, Some(path)) => Ok(SizeReportInput::Explicit {
                package: package.unwrap_or_default(),
                artifacts: ExplicitArtifacts::Vescpkg(path),
            }),
            (Some(elf), Some(vescpkg)) => Ok(SizeReportInput::Explicit {
                package: package.unwrap_or_default(),
                artifacts: ExplicitArtifacts::ElfAndVescpkg { elf, vescpkg },
            }),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackagePackArgs {
    descriptor_path: PathBuf,
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
    #[arg(long)]
    reduce_lisp: bool,
    /// Compression strategy for the `.vescpkg` `qCompress` archive stream.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackageInstallArgs {
    package_path: PathBuf,
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    skip_qml: bool,
    /// Compression strategy for the QML App UI `qCompress` upload payload.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct DeployArgs {
    #[command(flatten)]
    build: BuildArgs,
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    skip_qml: bool,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct QmlReadArgs {
    #[arg(long)]
    vescpkg: Option<PathBuf>,
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackageEraseArgs {
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    no_preflight: bool,
    #[arg(long)]
    plain_progress: bool,
}

/// Run a parsed CLI invocation and return the process exit code.
pub fn run_args<I, S>(args: I) -> ExitCode
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    run_os_args(
        args.into_iter()
            .map(|arg| std::ffi::OsString::from(arg.as_ref())),
    )
}

/// Run CLI arguments without requiring them to be valid UTF-8.
pub fn run_os_args<I>(args: I) -> ExitCode
where
    I: IntoIterator<Item = std::ffi::OsString>,
{
    let args = normalize_args(args);
    if args.get(1).is_some_and(|arg| arg == "--local") {
        if args.len() < 3 {
            eprintln!("cargo vescpkg: usage: cargo vescpkg --local <namespace> <args...>");
            return ExitCode::FAILURE;
        }
        return extensions::run_local(&args[2], &args[3..]);
    }
    match Cli::try_parse_from(args.iter()) {
        Ok(cli) => run_command(cli.command),
        Err(error) if error.kind() == clap::error::ErrorKind::InvalidSubcommand => {
            let Some(name) = legacy_dispatch_name(&args) else {
                return print_clap_error(error);
            };
            let forwarded_args = args
                .iter()
                .skip_while(|arg| arg != &name)
                .skip(1)
                .cloned()
                .collect::<Vec<_>>();
            extensions::run_legacy(name, &forwarded_args)
        }
        Err(error) => print_clap_error(error),
    }
}

fn short_command() -> clap::Command {
    let full = Cli::command();
    let commands = crate::vesc::SHORT_COMMANDS.iter().map(|&name| {
        full.find_subcommand(name)
            .expect("short commands must have a matching package command")
            .clone()
            .alias(None)
            .name(name)
    });
    clap::Command::new("cargo-vesc")
        .bin_name("cargo vesc")
        .version(env!("CARGO_PKG_VERSION"))
        .about("Create, build and inspect Rust VESC packages")
        .subcommands(commands)
        .subcommand(clap::Command::new("test").about("Forward arguments to cargo test"))
        .after_help("Try cargo vesc build -p float-out-boy\nUse cargo vesc --local <NS> --help for companion help, cargo vescpkg for device commands and cargo xtask for repository checks.")
}

pub(crate) fn run_short_args(args: Vec<std::ffi::OsString>) -> ExitCode {
    let matches = match short_command().try_get_matches_from(args) {
        Ok(matches) => matches,
        Err(error) => return print_clap_error(error),
    };
    // The short CLI displays the aliases as the actual subcommand names.
    let parsed = match matches.subcommand() {
        Some(("audit", args)) => ElfAuditArgs::from_arg_matches(args).map(Command::ElfAudit),
        Some(("size", args)) => SizeReportArgs::from_arg_matches(args).map(Command::SizeReport),
        _ => Command::from_arg_matches(&matches),
    };
    match parsed {
        Ok(Command::Completions { shell }) => completions::run(shell, true),
        Ok(command) => run_command(command),
        Err(error) => print_clap_error(error),
    }
}

fn run_command(command: Command) -> ExitCode {
    match command {
        Command::Completions { shell } => completions::run(shell, false),
        Command::Lisp(args) => lisp::run(args),
        Command::Extensions(args) => extensions::run_discovery(args.json),
        Command::Doctor(args) => doctor::run_doctor(args),
        Command::Resolve(args) => packages::run_resolve(args),
        Command::Scan(args) => discovery::run_scan(args),
        Command::Check(args) => packages::run_check(args),
        Command::Build(args) => packages::run_build(args),
        Command::ElfAudit(args) => packages::run_elf_audit(&args),
        Command::SizeReport(args) => packages::run_size_report(args),
        Command::Watch(args) => packages::run_watch(args),
        Command::Inspect(args) => packages::run_inspect(args),
        Command::New(args) => init::run_new(args),
        Command::Init(args) => init::run_init(args),
        Command::PackagePack(command) => packages::run_package_pack(&command),
        Command::AudioBeep(command) => probes::run_audio_beep(command),
        Command::Probe(command) => probes::run_probe(command),
        Command::CustomAppData(command) => probes::run_custom_app_data(command),
        Command::CustomConfig(command) => probes::run_custom_config(command),
        Command::FirmwareValues(command) => probes::run_firmware_values(command),
        Command::MotionLog {
            device,
            output,
            samples,
        } => match device.try_into_loopback_target() {
            Err(error) => {
                eprintln!("Motion capture failed: {error}");
                ExitCode::FAILURE
            }
            Ok(target) => match crate::package_transport::motion::log(target, &output, samples) {
                Ok(()) => {
                    println!("Recorded {samples} motion samples in {}", output.display());
                    ExitCode::SUCCESS
                }
                Err(error) => {
                    eprintln!("Motion capture failed: {error}");
                    ExitCode::FAILURE
                }
            },
        },
        Command::FirmwareImu(command) => probes::run_firmware_imu(command),
        Command::LispStats(command) => probes::run_lisp_stats(command),
        Command::QmlRead(command) => qml::run_qml_read(&command),
        Command::ControlLoopProbe(command) => probes::run_control_loop_probe(command),
        Command::ControlLoopDeploy(command) => packages::run_control_loop_deploy(command),
        Command::Device(command) => match command.command {
            DeviceCommand::Can(args) => can::run_device_can(args),
            DeviceCommand::Config(config) => match config.command {
                DeviceConfigCommand::AppConf(args) => appconf::run_device_appconf(args),
                DeviceConfigCommand::Imu(args) => probes::run_firmware_imu(args),
                DeviceConfigCommand::Custom(config) => match config.command {
                    DeviceCustomConfigCommand::Read(args) => probes::run_custom_config(args),
                },
            },
            DeviceCommand::Firmware(firmware) => match firmware.command {
                DeviceFirmwareCommand::Identity(args) => probes::run_firmware_identity(args),
                DeviceFirmwareCommand::Values(args) => probes::run_firmware_values(args),
                DeviceFirmwareCommand::LispStats(args) => probes::run_lisp_stats(args),
            },
            DeviceCommand::Message(message) => match message.command {
                DeviceMessageCommand::AppData(args) => probes::run_custom_app_data(args),
                DeviceMessageCommand::Raw(args) => probes::run_raw_message(args),
            },
            DeviceCommand::Monitor(args) => match args.device.try_into_loopback_target() {
                Err(error) => {
                    eprintln!("Device monitor failed: {error}");
                    ExitCode::FAILURE
                }
                Ok(target) => {
                    let options = MonitorOptions {
                        format: args.format,
                        interval: std::time::Duration::from_millis(u64::from(args.interval_ms)),
                        samples: args.samples,
                        output: args.output.clone(),
                    };
                    match monitor(target, &options) {
                        Ok(count) => {
                            if let Some(path) = &args.output {
                                eprintln!("Recorded {count} monitor samples in {}", path.display());
                            }
                            ExitCode::SUCCESS
                        }
                        Err(error) => {
                            eprintln!("Device monitor failed: {error}");
                            ExitCode::FAILURE
                        }
                    }
                }
            },
            DeviceCommand::Profile(args) => profiles::run_device_profile(args),
            DeviceCommand::Qml(qml) => match qml.command {
                DeviceQmlCommand::Read(args) => qml::run_qml_read(&args),
            },
        },
        Command::Deploy(command) => packages::run_deploy(command),
        Command::PackageInstall(command) => packages::run_package_install(command),
        Command::Run(command) => packages::run_package_run(command),
        Command::ErasePackage(command) => packages::run_package_erase(command),
    }
}

fn print_clap_error(error: clap::Error) -> ExitCode {
    let exit_code = u8::try_from(error.exit_code()).unwrap_or(2);
    let _ = error.print();
    ExitCode::from(exit_code)
}

fn normalize_args<I>(args: I) -> Vec<std::ffi::OsString>
where
    I: IntoIterator<Item = std::ffi::OsString>,
{
    let mut args = args.into_iter().collect::<Vec<_>>();
    if args.get(1).is_some_and(|arg| arg == "vescpkg") {
        args.remove(1);
    }
    args
}

#[cfg(test)]
fn parse_args<I, S>(args: I) -> Result<Command, clap::Error>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let args = normalize_args(
        args.into_iter()
            .map(|arg| std::ffi::OsString::from(arg.as_ref())),
    );
    Cli::try_parse_from(args).map(|cli| cli.command)
}

fn first_subcommand_token(args: &[std::ffi::OsString]) -> Option<&std::ffi::OsStr> {
    args.iter()
        .skip(1)
        .find(|arg| !arg.to_string_lossy().starts_with('-'))
        .map(std::ffi::OsString::as_os_str)
}

fn legacy_dispatch_name(args: &[std::ffi::OsString]) -> Option<&std::ffi::OsStr> {
    let name = first_subcommand_token(args)?;
    let mut command = <Cli as clap::CommandFactory>::command();
    command.build();
    command
        .find_subcommand(name.to_str()?)
        .is_none()
        .then_some(name)
}
