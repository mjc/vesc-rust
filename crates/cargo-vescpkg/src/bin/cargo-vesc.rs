//! Standalone Cargo subcommand entrypoint for `cargo vesc`.

fn main() -> std::process::ExitCode {
    cargo_vescpkg::vesc::run_os_args(std::env::args_os())
}
